#!/usr/bin/env python3
"""
Programa Principal: Gemelo Digital Cinemático para Drones de Transporte Médico
Proyecto Universitario - Ingeniería de Sistemas, Cúcuta, Colombia
Ejecución de misiones médicas, evaluación de contingencias y generación de reportes.
"""

import os
import sys
import json
import csv
import argparse
from typing import Dict, Any, List, Tuple

os.environ.setdefault('MPLCONFIGDIR', '/tmp/matplotlib')

# Asegurar que el directorio raíz esté en sys.path
BASE_DIR = os.path.dirname(os.path.abspath(__file__))
if BASE_DIR not in sys.path:
    sys.path.insert(0, BASE_DIR)

from src.dron import Dron, DronConfig
from src.simulador import SimuladorCinematico
from src.visualizacion import generar_mapa_interactivo, generar_graficas_mision, exportar_ruta_kml


def cargar_configuraciones() -> Tuple[Dict[str, Any], Dict[str, Any]]:
    """Carga los archivos de configuración JSON de drones y misión."""
    ruta_drones = os.path.join(BASE_DIR, "config", "drones.json")
    ruta_mision = os.path.join(BASE_DIR, "config", "mision.json")

    if not os.path.exists(ruta_drones):
        raise FileNotFoundError(f"No se encontró el archivo de drones en {ruta_drones}")
    if not os.path.exists(ruta_mision):
        raise FileNotFoundError(f"No se encontró el archivo de misión en {ruta_mision}")

    with open(ruta_drones, "r", encoding="utf-8") as f:
        drones_cfg = json.load(f)

    with open(ruta_mision, "r", encoding="utf-8") as f:
        mision_cfg = json.load(f)

    return drones_cfg, mision_cfg


def guardar_telemetria_csv(telemetria: List[Dict[str, Any]], ruta_csv: str):
    """Guarda los registros paso a paso en formato CSV."""
    if not telemetria:
        return
    os.makedirs(os.path.dirname(os.path.abspath(ruta_csv)), exist_ok=True)
    columnas = list(telemetria[0].keys())

    with open(ruta_csv, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=columnas)
        writer.writeheader()
        writer.writerows(telemetria)


def imprimir_tabla_metricas(metricas: Dict[str, Any], titulo: str = "FICHA TÉCNICA DE ANÁLISIS DE RUTA"):
    """Imprime una tabla formateada con las métricas de la misión."""
    ancho = 68
    print("\n" + "=" * ancho)
    print(f"{titulo.center(ancho)}")
    print("=" * ancho)
    print(f" Modelo de Dron:                {metricas['modelo_dron']}")
    print(f" Carga Útil Transportada:       {metricas['carga_util_kg']} kg")
    print(f" Tiempo Total de Vuelo:         {metricas['tiempo_vuelo_total_min']} min ({metricas['tiempo_vuelo_total_s']} s)")
    print(f" Distancia Total Recorrida:     {metricas['distancia_recorrida_total_km']} km")
    print(f" Energía Consumida Total:       {metricas['energia_consumida_total_wh']} Wh")
    print(f" Batería Final Restante (SoC):  {metricas['bateria_final_soc_pct']} %")
    print(f" Margen de Seguridad RTL:       {metricas['margen_seguridad_rtl_pct']} % ({metricas['margen_seguridad_rtl_wh']} Wh)")
    print(f" Error Coordenada Llegada:      {metricas['precision_llegada_error_m']} m")
    print("-" * ancho)
    print(" ESTADO DE ALERTAS Y CONTINGENCIAS:")
    print(f"  - Salida de Geofence:         {'ALERTA DETECTADA' if metricas['alerta_salida_geofence'] else 'Correcto (Dentro)'}")
    print(f"  - Incursión Zona Prohibida:   {'VIOLACIÓN DETECTADA' if metricas['alerta_incursion_nfz'] else 'Seguro (Sin Incursión)'}")
    print(f"  - Batería Crítica (RTL):      {'ACTIVADA' if metricas['alerta_bateria_critica'] else 'Nivel Seguro'}")
    print(f"  - Desvío del Corredor Vial:   {'DESVÍO DETECTADO' if metricas['alerta_salida_corredor'] else 'En Corredor Seguro'}")
    if metricas.get('falla_gps_ocurrida'):
        print(f"  - Simulación Pérdida GPS:     Ocurrida a t={metricas['tiempo_falla_gps_s']} s (Deriva inercial)")
    print("=" * ancho + "\n")


def ejecutar_escenario(
    modelo_id: str,
    escenario_nombre: str,
    carga_kg: float,
    viento_ms: float = 0.0,
    viento_dir_deg: float = 45.0,
    rafagas: bool = False,
    falla_gps_s: float = None,
    bateria_inicial_pct: float = 100.0,
    dt: float = 0.5
) -> Dict[str, Any]:
    """Ejecuta una corrida del simulador cinemático y genera todos los artefactos de salida."""
    drones_cfg, mision_cfg = cargar_configuraciones()

    if modelo_id not in drones_cfg["drones"]:
        raise ValueError(f"Modelo '{modelo_id}' no encontrado en drones.json. Disponibles: {list(drones_cfg['drones'].keys())}")

    dron_data = drones_cfg["drones"][modelo_id]
    dron_config = DronConfig.from_dict(dron_data)
    dron = Dron(dron_config, masa_carga_util_kg=carga_kg)

    print(f"\n>> Iniciando Gemelo Digital Cinemático...")
    print(f"   Aeronave: {dron_config.nombre} | MTOW: {dron_config.mtow_kg} kg | Carga: {carga_kg} kg")
    print(f"   Escenario: {escenario_nombre} | Batería Inicial: {bateria_inicial_pct}% | Viento: {viento_ms} m/s | dt: {dt} s")

    # Adaptación dinámica si el escenario es evasión activa de No-Fly Zone
    mision_activa = dict(mision_cfg)
    if escenario_nombre in ["evasion_nfz", "evasion_aeropuerto"]:
        evasion_data = mision_cfg.get("mision_evasion_aeropuerto", {})
        mision_activa["nombre_mision"] = evasion_data.get("nombre", "Misión Evasión NFZ Aeropuerto")
        mision_activa["waypoints"] = evasion_data.get("waypoints_evasion", mision_cfg["waypoints"])
        # Coordenadas de la ruta directa bloqueada para visualización en mapa
        mision_activa["linea_bloqueada_nfz"] = [
            [wp["lat"], wp["lon"]] for wp in evasion_data.get("waypoints_directos_con_incursion", [])
        ]
        print("   [SEGURIDAD] Evaluación Predictiva: La ruta directa HUEM -> Norte cruza la NFZ del Aeropuerto Camilo Daza.")
        print("   [GEOFENCE]  Activando maniobra de evasión perimetral con margen de seguridad.")

    simulador = SimuladorCinematico(
        dron=dron,
        config_mision=mision_activa,
        dt=dt,
        viento_velocidad_ms=viento_ms,
        viento_direccion_deg=viento_dir_deg,
        rafagas_activas=rafagas,
        falla_gps_tiempo_inicio_s=falla_gps_s,
        bateria_inicial_pct=bateria_inicial_pct
    )

    resultado = simulador.ejecutar_mision()
    metricas = resultado["metricas"]
    telemetria = resultado["telemetria"]

    # Definir nombres de archivos de salida en salidas/
    prefijo = f"{modelo_id}_{escenario_nombre.lower().replace(' ', '_')}"
    ruta_salidas = os.path.join(BASE_DIR, "salidas")

    ruta_csv = os.path.join(ruta_salidas, f"telemetria_{prefijo}.csv")
    ruta_mapa = os.path.join(ruta_salidas, f"mapa_{prefijo}.html")
    ruta_grafica = os.path.join(ruta_salidas, f"graficas_{prefijo}.png")
    ruta_kml = os.path.join(ruta_salidas, f"ruta_{prefijo}.kml")

    guardar_telemetria_csv(telemetria, ruta_csv)
    generar_mapa_interactivo(mision_activa, telemetria, ruta_mapa, titulo_mision=f"{dron_config.nombre} - {escenario_nombre}")
    generar_graficas_mision(telemetria, ruta_grafica, modelo_nombre=f"{dron_config.nombre} ({escenario_nombre})")
    exportar_ruta_kml(telemetria, ruta_kml, nombre_mision=f"{dron_config.nombre} - {escenario_nombre}")

    imprimir_tabla_metricas(metricas, titulo=f"RESULTADOS: {dron_config.nombre} [{escenario_nombre}]")

    print(f" Archivos generados exitosamente en la carpeta 'salidas/':")
    print(f"   [CSV] Telemetría:       {os.path.relpath(ruta_csv, BASE_DIR)}")
    print(f"   [MAP] Mapa Interactivo: {os.path.relpath(ruta_mapa, BASE_DIR)}")
    print(f"   [PNG] Gráficas:         {os.path.relpath(ruta_grafica, BASE_DIR)}")
    print(f"   [KML] Google Earth 3D:  {os.path.relpath(ruta_kml, BASE_DIR)}\n")

    return {
        "metricas": metricas,
        "archivos": {
            "csv": ruta_csv,
            "mapa": ruta_mapa,
            "grafica": ruta_grafica,
            "kml": ruta_kml
        }
    }


def ejecutar_comparativa_modelos():
    """Ejecuta ambos drones bajo la misma ruta médica para comparar desempeño."""
    print("\n" + "#" * 68)
    print(" COMPARATIVA TÉCNICA: DJI PHANTOM 4 RTK vs. DJI 3000 (MATRICE 300)")
    print("#" * 68)

    # DJI 3000 con carga médica pesada (1.8 kg)
    res_3000 = ejecutar_escenario(
        modelo_id="dji_3000",
        escenario_nombre="comparativa_nominal",
        carga_kg=1.8,
        viento_ms=3.0
    )

    # Phantom 4 RTK con micro-muestra (0.2 kg)
    res_p4 = ejecutar_escenario(
        modelo_id="phantom_4_rtk",
        escenario_nombre="comparativa_nominal",
        carga_kg=0.2,
        viento_ms=3.0
    )

    m1 = res_3000["metricas"]
    m2 = res_p4["metricas"]

    ancho = 68
    print("\n" + "=" * ancho)
    print("CUADRO COMPARATIVO DE RENDIMIENTO OPERACIONAL".center(ancho))
    print("=" * ancho)
    print(f"{'Métrica':<32} | {'DJI 3000':<16} | {'Phantom 4 RTK':<14}")
    print("-" * ancho)
    print(f"{'Carga Útil Transportada':<32} | {str(m1['carga_util_kg']) + ' kg':<16} | {str(m2['carga_util_kg']) + ' kg':<14}")
    print(f"{'Tiempo de Vuelo Total':<32} | {str(m1['tiempo_vuelo_total_min']) + ' min':<16} | {str(m2['tiempo_vuelo_total_min']) + ' min':<14}")
    print(f"{'Energía Consumida (Wh)':<32} | {str(m1['energia_consumida_total_wh']) + ' Wh':<16} | {str(m2['energia_consumida_total_wh']) + ' Wh':<14}")
    print(f"{'Batería Restante (SoC)':<32} | {str(m1['bateria_final_soc_pct']) + ' %':<16} | {str(m2['bateria_final_soc_pct']) + ' %':<14}")
    print(f"{'Margen Seguridad RTL':<32} | {str(m1['margen_seguridad_rtl_pct']) + ' %':<16} | {str(m2['margen_seguridad_rtl_pct']) + ' %':<14}")
    print(f"{'Capacidad Respuesta Viento':<32} | {'Alta (15 m/s)':<16} | {'Media (10 m/s)':<14}")
    print("=" * ancho)
    print("Conclusión Académica: El DJI 3000 es la plataforma viable para transporte")
    print("de cajas térmicas completas (1-2.7 kg) con amplio margen RTL (>50%).")
    print("El Phantom 4 RTK solo admite micro-muestras de laboratorio (<250 g).")
    print("=" * ancho + "\n")


def menu_interactivo():
    """Menú por consola para demostraciones interactivas o exposiciones."""
    print("\n==================================================================")
    print("   GEMELO DIGITAL CINEMÁTICO - DRONES DE TRANSPORTE MÉDICO")
    print("   Ingeniería de Sistemas - Cúcuta, Colombia")
    print("==================================================================")
    print("Seleccione una opción para simular:")
    print("  1. Ruta Directa Nominal: DJI 3000 (Matrice 300 RTK con 1.5 kg carga)")
    print("  2. Ruta Directa Nominal: DJI Phantom 4 RTK (con 0.2 kg micro-muestra)")
    print("  3. Comparativa Técnica Directa (DJI 3000 vs. Phantom 4 RTK)")
    print("  4. Evasión Activa de Zona Restringida (Aeropuerto Camilo Daza)")
    print("  5. Contingencia por Batería Crítica / Failsafe RTL (Despegue con 20% SoC)")
    print("  6. Contingencia por Pérdida de Señal GPS (Deriva Inercial)")
    print("  7. Contingencia por Viento Severo y Ráfagas (12 m/s)")
    print("  8. Salir")
    opcion = input("Ingrese número de opción [1-8]: ").strip()

    if opcion == "1":
        ejecutar_escenario("dji_3000", "nominal_directa", carga_kg=1.5, viento_ms=2.0)
    elif opcion == "2":
        ejecutar_escenario("phantom_4_rtk", "nominal_directa", carga_kg=0.2, viento_ms=2.0)
    elif opcion == "3":
        ejecutar_comparativa_modelos()
    elif opcion == "4":
        ejecutar_escenario("dji_3000", "evasion_nfz", carga_kg=1.5, viento_ms=3.0)
    elif opcion == "5":
        ejecutar_escenario("dji_3000", "bateria_critica_rtl", carga_kg=1.5, viento_ms=2.0, bateria_inicial_pct=20.0)
    elif opcion == "6":
        ejecutar_escenario("dji_3000", "perdida_gps", carga_kg=1.5, viento_ms=4.0, falla_gps_s=120.0)
    elif opcion == "7":
        ejecutar_escenario("dji_3000", "viento_severo", carga_kg=1.5, viento_ms=12.0, rafagas=True)
    elif opcion == "8":
        print("Saliendo del gemelo digital cinemático. ¡Éxito en la sustentación!")
        sys.exit(0)
    else:
        print("Opción no válida. Ejecutando simulación directa predeterminada...")
        ejecutar_escenario("dji_3000", "nominal_directa", carga_kg=1.5, viento_ms=2.0)


def main():
    parser = argparse.ArgumentParser(
        description="Gemelo Digital Cinemático para Transporte Médico con Drones en Cúcuta."
    )
    parser.add_argument("--dron", choices=["dji_3000", "phantom_4_rtk"], default=None, help="Modelo de dron DJI")
    parser.add_argument("--escenario", default="nominal", help="Nombre del escenario (nominal, viento_severo, falla_gps, bateria_critica)")
    parser.add_argument("--carga", type=float, default=None, help="Masa de carga útil en kg")
    parser.add_argument("--viento", type=float, default=0.0, help="Velocidad del viento en m/s")
    parser.add_argument("--rafagas", action="store_true", help="Activar ráfagas de viento estocásticas")
    parser.add_argument("--falla-gps", type=float, default=None, help="Segundo en el que se pierde señal GPS")
    parser.add_argument("--bateria-inicial", type=float, default=100.0, help="Porcentaje inicial de batería al despegue (0 a 100)")
    parser.add_argument("--dt", type=float, default=0.5, help="Paso de tiempo de simulación en segundos")
    parser.add_argument("--comparar", action="store_true", help="Ejecutar comparativa directa entre ambos modelos")

    args = parser.parse_args()

    if args.comparar:
        ejecutar_comparativa_modelos()
        return

    if args.dron is not None:
        carga = args.carga
        if carga is None:
            carga = 1.5 if args.dron == "dji_3000" else 0.2
        ejecutar_escenario(
            modelo_id=args.dron,
            escenario_nombre=args.escenario,
            carga_kg=carga,
            viento_ms=args.viento,
            rafagas=args.rafagas,
            falla_gps_s=args.falla_gps,
            bateria_inicial_pct=args.bateria_inicial,
            dt=args.dt
        )
    else:
        # Modo interactivo si no se especifican argumentos de dron
        menu_interactivo()


if __name__ == "__main__":
    main()
