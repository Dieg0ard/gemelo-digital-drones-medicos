"""
Módulo: visualizacion.py
Descripción: Generación de visualizaciones del gemelo digital cinemático:
             1. Mapa interactivo HTML con Folium (Rutas, Geofence, NFZ Aeropuerto, Waypoints).
             2. Gráficas de rendimiento con Matplotlib (Altitud, Batería, Velocidad, Potencia).
             3. Exportación 3D a KML para visualización en Google Earth.
Autor: Proyecto Transporte Médico con Drones - Cúcuta
"""

import os
import math
from typing import Dict, Any, List

os.environ.setdefault('MPLCONFIGDIR', '/tmp/matplotlib')

# Configurar Matplotlib para modo no interactivo (servidores / terminal)
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

import folium
from folium import plugins


CARTODB_API_KEY = "cb1_550j_1_9839cdd2f346a63417f7fc77"


def generar_mapa_interactivo(
    config_mision: Dict[str, Any],
    telemetria: List[Dict[str, Any]],
    ruta_salida_html: str,
    titulo_mision: str = "Gemelo Digital - Ruta Médica Dron Cúcuta"
) -> str:
    """
    Crea un mapa Folium interactivo centrado en Cúcuta con:
    - Polígono de Geofence permitido
    - Zona Restringida (NFZ Aeropuerto Camilo Daza)
    - Ruta planificada y ruta real volada
    - Trayectoria estimada vs real (en caso de falla GPS)
    - Puntos de salud (HUEM, Clínica San José, Laboratorio)
    """
    os.makedirs(os.path.dirname(os.path.abspath(ruta_salida_html)), exist_ok=True)

    # Centro de la misión (Cúcuta)
    centro_lat = 7.8980
    centro_lon = -72.5000
    if telemetria:
        centro_lat = telemetria[len(telemetria) // 2]["lat_real"]
        centro_lon = telemetria[len(telemetria) // 2]["lon_real"]

    m = folium.Map(
        location=[centro_lat, centro_lon],
        zoom_start=14,
        tiles=None,
        control_scale=True
    )

    # 1. Capa CartoDB Positron (Claro / Académico, autenticado con API Key)
    folium.TileLayer(
        tiles=f'https://{{s}}.basemaps.cartocdn.com/light_all/{{z}}/{{x}}/{{y}}{{r}}.png?key={CARTODB_API_KEY}',
        attr='&copy; <a href="https://www.openstreetmap.org/copyright">OpenStreetMap</a> contributors &copy; <a href="https://carto.com/attributions">CARTO</a>',
        name='CartoDB Positron (Claro)',
        control=True,
        subdomains='abcd'
    ).add_to(m)

    # 2. Capa Satelital de Alta Resolución (Esri)
    folium.TileLayer(
        tiles='https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}',
        attr='Esri World Imagery',
        name='Satélite (Esri)',
        control=True
    ).add_to(m)

    # 3. Capa CartoDB Voyager (Calles Detalladas, autenticado con API Key)
    folium.TileLayer(
        tiles=f'https://{{s}}.basemaps.cartocdn.com/rastertiles/voyager/{{z}}/{{x}}/{{y}}{{r}}.png?key={CARTODB_API_KEY}',
        attr='&copy; <a href="https://www.openstreetmap.org/copyright">OpenStreetMap</a> contributors &copy; <a href="https://carto.com/attributions">CARTO</a>',
        name='CartoDB Voyager (Colorido)',
        control=True,
        subdomains='abcd'
    ).add_to(m)

    # 4. Capa de Calles Urbana (Esri World Street Map)
    folium.TileLayer(
        tiles='https://server.arcgisonline.com/ArcGIS/rest/services/World_Street_Map/MapServer/tile/{z}/{y}/{x}',
        attr='Esri World Street Map',
        name='Mapa de Calles (Esri)',
        control=True
    ).add_to(m)

    # 1. Capa: Geofence Permitido (Verde)
    geofence_coords = config_mision["geofence_permitido"]["coordenadas"]
    folium.Polygon(
        locations=geofence_coords,
        color="#27ae60",
        weight=2,
        fill=True,
        fill_color="#2ecc71",
        fill_opacity=0.15,
        tooltip=f"<b>Geofence Autorizado</b><br>{config_mision['geofence_permitido'].get('nombre', '')}"
    ).add_to(m)

    # 2. Capa: Zonas Restringidas (Aeropuerto - Rojo)
    for nfz in config_mision.get("zonas_restringidas", []):
        folium.Polygon(
            locations=nfz["coordenadas"],
            color="#c0392b",
            weight=3,
            fill=True,
            fill_color="#e74c3c",
            fill_opacity=0.35,
            tooltip=f"<b style='color:red;'>ZONA RESTRINGIDA NO-FLY ZONE</b><br>{nfz['nombre']}"
        ).add_to(m)

    # 3. Capa: Puntos de Interés de Salud (Hospitales y Laboratorio)
    puntos_salud = config_mision.get("puntos_interes", {})
    iconos_salud = {
        "origen": ("plus-sign", "darkred", "Hospital Erasmo Meoz (HUEM) - Despegue"),
        "intermedio": ("medkit", "blue", "Clínica San José - Punto Intermedio"),
        "destino": ("tint", "green", "Laboratorio Av. Cero - Destino / Entrega"),
        "puesto_norte_aeropuerto": ("flag", "purple", "Puesto de Salud Comuneros (Sector Norte)")
    }

    for key, pto in puntos_salud.items():
        icon_name, color, desc = iconos_salud.get(key, ("info-sign", "cadetblue", pto.get("nombre", "")))
        folium.Marker(
            location=[pto["lat"], pto["lon"]],
            popup=folium.Popup(f"<b>{pto['nombre']}</b><br>ID: {pto.get('id', '')}<br>{desc}", max_width=250),
            tooltip=f"🏥 {pto['nombre']}",
            icon=folium.Icon(color=color, icon=icon_name, prefix='glyphicon')
        ).add_to(m)

    # 4. Capa: Corredor de Waypoints Planificado
    waypoints = config_mision.get("waypoints", [])
    coords_wp = [[wp["lat"], wp["lon"]] for wp in waypoints]
    folium.PolyLine(
        locations=coords_wp,
        color="#7f8c8d",
        weight=3,
        dash_array="5, 10",
        opacity=0.7,
        tooltip="Ruta de Plan de Vuelo Nominal"
    ).add_to(m)

    # 4.1 Traza de ruta directa bloqueada por NFZ (si aplica en escenario de evasión)
    if "linea_bloqueada_nfz" in config_mision:
        folium.PolyLine(
            locations=config_mision["linea_bloqueada_nfz"],
            color="#c0392b",
            weight=3,
            dash_array="4, 8",
            opacity=0.8,
            tooltip="⚠️ RUTA DIRECTA DESCARTADA: Cruza la No-Fly Zone del Aeropuerto"
        ).add_to(m)

    for i, wp in enumerate(waypoints):
        folium.CircleMarker(
            location=[wp["lat"], wp["lon"]],
            radius=5,
            color="#2980b9",
            fill=True,
            fill_color="#3498db",
            fill_opacity=0.9,
            tooltip=f"<b>WP{i}: {wp['id']}</b><br>{wp.get('nombre', '')}<br>Altitud: {wp.get('altitud_m', 0)} m"
        ).add_to(m)

    # 5. Capa: Trayectoria Real Volada y Estimada
    if telemetria:
        coords_real = [[row["lat_real"], row["lon_real"]] for row in telemetria]
        coords_estimada = [[row["lat_estimada"], row["lon_estimada"]] for row in telemetria]

        # Verificar si hubo discrepancia por falla de GPS
        hubo_deriva = any(row["error_posicion_m"] > 5.0 for row in telemetria)

        if hubo_deriva:
            # Línea estimada (lo que pensaba el dron)
            folium.PolyLine(
                locations=coords_estimada,
                color="#f39c12",
                weight=3,
                dash_array="6, 6",
                opacity=0.85,
                tooltip="Posición Estimada (Deriva por Pérdida de GPS)"
            ).add_to(m)

            # Línea real (desviada)
            folium.PolyLine(
                locations=coords_real,
                color="#e74c3c",
                weight=4,
                opacity=0.9,
                tooltip="Trayectoria Real con Deriva (Peligro de salida de corredor)"
            ).add_to(m)
        else:
            # Trayectoria normal
            folium.PolyLine(
                locations=coords_real,
                color="#2980b9",
                weight=4,
                opacity=0.9,
                tooltip="Trayectoria Cinemática Real"
            ).add_to(m)

    # Leyenda HTML flotante en la esquina
    leyenda_html = f"""
    <div style="position: fixed;
                bottom: 20px; right: 20px; width: 280px; height: auto;
                background-color: white; z-index:9999; font-size:12px;
                border:2px solid #bdc3c7; border-radius: 8px; padding: 10px;
                box-shadow: 2px 2px 6px rgba(0,0,0,0.3);">
        <h4 style="margin:0 0 8px 0; font-size: 14px; color: #2c3e50;">🚁 Gemelo Digital Cinemático</h4>
        <b>Misión:</b> {config_mision.get('nombre_mision', 'Ruta Médica')[:30]}...<br>
        <span style="color:#27ae60;">■</span> Geofence Autorizado<br>
        <span style="color:#c0392b;">■</span> Zona Restringida (Aeropuerto)<br>
        <span style="color:#2980b9;">―</span> Trayectoria Cinemática Dron<br>
        <span style="color:#7f8c8d;">- -</span> Plan de Vuelo Nominal<br>
        <span style="color:#f39c12;">- -</span> Estimación Inercial (Deriva)<br>
        <hr style="margin:6px 0;">
        <small style="color: #7f8c8d;">Modelo Cinemático para Transporte Médico - Cúcuta</small>
    </div>
    """
    m.get_root().html.add_child(folium.Element(leyenda_html))
    folium.LayerControl().add_to(m)

    m.save(ruta_salida_html)
    return ruta_salida_html


def generar_graficas_mision(
    telemetria: List[Dict[str, Any]],
    ruta_salida_png: str,
    modelo_nombre: str = "DJI Dron"
) -> str:
    """
    Genera 4 gráficas analíticas esenciales para la presentación universitaria:
    1. Perfil de Altitud vs Tiempo
    2. Batería (SoC %) y Margen RTL vs Tiempo
    3. Velocidad de Avance (Suelo vs Aire) vs Tiempo
    4. Potencia Eléctrica (Watts) vs Tiempo
    """
    os.makedirs(os.path.dirname(os.path.abspath(ruta_salida_png)), exist_ok=True)

    tiempos = [r["tiempo_s"] for r in telemetria]
    altitudes = [r["altitud_m"] for r in telemetria]
    soc = [r["soc_pct"] for r in telemetria]
    margen_rtl = [r["margen_rtl_pct"] for r in telemetria]
    v_suelo = [r["velocidad_suelo_ms"] for r in telemetria]
    v_aire = [r["velocidad_aire_ms"] for r in telemetria]
    potencia = [r["potencia_w"] for r in telemetria]

    fig, axs = plt.subplots(2, 2, figsize=(14, 9))
    fig.suptitle(f"Análisis Cinemático y Energético - {modelo_nombre}", fontsize=15, fontweight="bold")

    # 1. Perfil de Altitud
    axs[0, 0].plot(tiempos, altitudes, color="#2980b9", lw=2, label="Altitud de Vuelo (m AGL)")
    axs[0, 0].axhline(y=120, color="red", linestyle="--", alpha=0.7, label="Límite Máx AGL (120m)")
    axs[0, 0].set_title("1. Perfil de Altitud vs. Tiempo", fontweight="semibold")
    axs[0, 0].set_xlabel("Tiempo (s)")
    axs[0, 0].set_ylabel("Altitud (m AGL)")
    axs[0, 0].grid(True, linestyle=":", alpha=0.6)
    axs[0, 0].legend(loc="upper right", fontsize=9)

    # 2. Batería y Margen RTL
    axs[0, 1].plot(tiempos, soc, color="#27ae60", lw=2, label="Batería Remanente (% SoC)")
    axs[0, 1].plot(tiempos, margen_rtl, color="#f39c12", lw=1.8, linestyle="-.", label="Margen Retorno RTL (%)")
    axs[0, 1].axhline(y=25, color="orange", linestyle="--", alpha=0.7, label="Umbral Crítico RTL (25%)")
    axs[0, 1].axhline(y=15, color="red", linestyle="--", alpha=0.7, label="Umbral Emergencia (15%)")
    axs[0, 1].set_title("2. Consumo de Batería y Margen RTL vs. Tiempo", fontweight="semibold")
    axs[0, 1].set_xlabel("Tiempo (s)")
    axs[0, 1].set_ylabel("Estado de Carga (%)")
    axs[0, 1].set_ylim(0, 105)
    axs[0, 1].grid(True, linestyle=":", alpha=0.6)
    axs[0, 1].legend(loc="lower left", fontsize=9)

    # 3. Velocidades
    axs[1, 0].plot(tiempos, v_suelo, color="#8e44ad", lw=2, label="Velocidad Terrestre (m/s)")
    axs[1, 0].plot(tiempos, v_aire, color="#3498db", lw=1.5, linestyle="--", label="Velocidad Aire (m/s)")
    axs[1, 0].set_title("3. Velocidad Cinemática vs. Tiempo", fontweight="semibold")
    axs[1, 0].set_xlabel("Tiempo (s)")
    axs[1, 0].set_ylabel("Velocidad (m/s)")
    axs[1, 0].grid(True, linestyle=":", alpha=0.6)
    axs[1, 0].legend(loc="lower right", fontsize=9)

    # 4. Potencia Eléctrica
    axs[1, 1].plot(tiempos, potencia, color="#d35400", lw=2, label="Potencia Consumida (W)")
    axs[1, 1].set_title("4. Demanda de Potencia Eléctrica vs. Tiempo", fontweight="semibold")
    axs[1, 1].set_xlabel("Tiempo (s)")
    axs[1, 1].set_ylabel("Potencia (Watts)")
    axs[1, 1].grid(True, linestyle=":", alpha=0.6)
    axs[1, 1].legend(loc="upper right", fontsize=9)

    plt.tight_layout(rect=[0, 0.03, 1, 0.95])
    plt.savefig(ruta_salida_png, dpi=200)
    plt.close()

    return ruta_salida_png


def exportar_ruta_kml(
    telemetria: List[Dict[str, Any]],
    ruta_salida_kml: str,
    nombre_mision: str = "Ruta Medica Dron Cucuta"
) -> str:
    """
    Exporta la trayectoria en 3D en formato KML estándar compatible con Google Earth.
    Permite visualizar la altitud AGL de vuelo sobre la topografía de Cúcuta.
    """
    os.makedirs(os.path.dirname(os.path.abspath(ruta_salida_kml)), exist_ok=True)

    coords_kml = []
    for r in telemetria:
        coords_kml.append(f"{r['lon_real']},{r['lat_real']},{r['altitud_m']}")
    coords_str = " ".join(coords_kml)

    kml_content = f"""<?xml version="1.0" encoding="UTF-8"?>
<kml xmlns="http://www.opengis.net/kml/2.2">
  <Document>
    <name>{nombre_mision}</name>
    <description>Gemelo Digital Cinemático: Transporte Médico con Dron en Cúcuta</description>
    <Style id="rutaDronEstilo">
      <LineStyle>
        <color>ff0088ff</color>
        <width>4</width>
      </LineStyle>
      <PolyStyle>
        <color>7f0000ff</color>
      </PolyStyle>
    </Style>
    <Placemark>
      <name>Trayectoria 3D del Vuelo Médico</name>
      <styleUrl>#rutaDronEstilo</styleUrl>
      <LineString>
        <extrude>1</extrude>
        <tessellate>1</tessellate>
        <altitudeMode>relativeToGround</altitudeMode>
        <coordinates>
          {coords_str}
        </coordinates>
      </LineString>
    </Placemark>
  </Document>
</kml>
"""
    with open(ruta_salida_kml, "w", encoding="utf-8") as f:
        f.write(kml_content)

    return ruta_salida_kml
