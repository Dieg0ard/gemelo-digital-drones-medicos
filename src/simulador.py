"""
Módulo: simulador.py
Descripción: Motor de simulación cinemática por pasos discretos de tiempo (dt).
             Integra navegación por waypoints, rampa trapezoidal de velocidad,
             influencia vectorial del viento, modelo de deriva por pérdida de señal GPS
             y telemetría completa para análisis técnico.
Autor: Proyecto Transporte Médico con Drones - Cúcuta
"""

import math
import numpy as np
from typing import List, Dict, Any, Optional, Tuple

from .dron import Dron, DronConfig
from .seguridad import MonitorSeguridad, distancia_haversine, azimut_rumbo


class SimuladorCinematico:
    """
    Simulador cinemático de trayectoria y energía para drones de transporte médico.
    No requiere acoplamiento con simuladores dinámicos pesados ni hardware cerrado.
    """

    def __init__(
        self,
        dron: Dron,
        config_mision: Dict[str, Any],
        dt: float = 0.5,
        viento_velocidad_ms: float = 0.0,
        viento_direccion_deg: float = 0.0,  # Dirección de donde proviene el viento (convención meteorológica)
        rafagas_activas: bool = False,
        falla_gps_tiempo_inicio_s: Optional[float] = None,
        falla_gps_tasa_deriva_ms: float = 0.8,  # Desviación inercial acumulativa (m/s de deriva)
        bateria_inicial_pct: float = 100.0
    ):
        self.dron = dron
        self.config_mision = config_mision
        self.dt = dt
        self.viento_velocidad_ms = viento_velocidad_ms
        self.viento_direccion_deg = viento_direccion_deg
        self.rafagas_activas = rafagas_activas
        self.falla_gps_tiempo_inicio_s = falla_gps_tiempo_inicio_s
        self.falla_gps_tasa_deriva_ms = falla_gps_tasa_deriva_ms
        self.bateria_inicial_pct = max(0.0, min(100.0, float(bateria_inicial_pct)))

        self.monitor = MonitorSeguridad(config_mision)
        self.waypoints = config_mision.get("waypoints", [])

        # Origen de referencia (Home)
        if self.waypoints:
            self.home_lat = self.waypoints[0]["lat"]
            self.home_lon = self.waypoints[0]["lon"]
        else:
            self.home_lat = 0.0
            self.home_lon = 0.0

    def _convertir_desplazamiento_a_coordenadas(
        self, lat: float, lon: float, dx_m: float, dy_m: float
    ) -> Tuple[float, float]:
        """Convierte desplazamientos cartesianos locales (dx en Este, dy en Norte) a latitud/longitud."""
        lat_ref = lat
        m_por_deg_lat = 111132.954 - 559.822 * math.cos(2 * math.radians(lat_ref))
        m_por_deg_lon = 111412.84 * math.cos(math.radians(lat_ref))

        nueva_lat = lat + (dy_m / m_por_deg_lat)
        nueva_lon = lon + (dx_m / m_por_deg_lon)
        return nueva_lat, nueva_lon

    def ejecutar_mision(self) -> Dict[str, Any]:
        """
        Ejecuta la simulación completa de la misión médica.
        Registra paso a paso la telemetría y calcula las métricas finales.
        """
        if not self.waypoints:
            raise ValueError("La misión no contiene waypoints configurados.")

        # Reiniciar dron en el primer waypoint con el nivel de batería configurado
        wp_inicial = self.waypoints[0]
        self.dron.reiniciar(
            lat_inicial=wp_inicial["lat"],
            lon_inicial=wp_inicial["lon"],
            altitud_inicial=wp_inicial.get("altitud_m", 0.0),
            bateria_inicial_pct=self.bateria_inicial_pct
        )

        registros_telemetria: List[Dict[str, Any]] = []

        tiempo_actual = 0.0
        distancia_total_m = 0.0
        v_actual = 0.0

        # Coordenada estimada por GPS / Filtro inercial
        lat_estimada = self.dron.lat
        lon_estimada = self.dron.lon

        # Indicadores de contingencias
        hubo_salida_geofence = False
        hubo_incursion_nfz = False
        hubo_alerta_bateria = False
        hubo_salida_corredor = False
        tiempo_falla_gps_detectada = None

        # Desviación de viento base
        # Dirección hacia donde empuja el viento:
        viento_hacia_deg = (self.viento_direccion_deg + 180.0) % 360.0
        viento_rad = math.radians(viento_hacia_deg)

        # Iterar secuencialmente entre waypoints
        for idx_wp in range(len(self.waypoints) - 1):
            wp_origen = self.waypoints[idx_wp]
            wp_destino = self.waypoints[idx_wp + 1]

            lat_dst = wp_destino["lat"]
            lon_dst = wp_destino["lon"]
            alt_dst = wp_destino.get("altitud_m", 60.0)
            espera_s = wp_destino.get("espera_segundos", 0.0)
            nombre_tramo = f"{wp_origen['id']} -> {wp_destino['id']}"

            # Distancia horizontal y rumbo hacia el siguiente waypoint
            dist_tramo_m = distancia_haversine(self.dron.lat, self.dron.lon, lat_dst, lon_dst)
            rumbo_deg = azimut_rumbo(self.dron.lat, self.dron.lon, lat_dst, lon_dst)
            rumbo_rad = math.radians(rumbo_deg)

            # Velocidad objetivo para este tramo
            vel_crucero = self.dron.config.velocidad_crucero_ms
            accel = self.dron.config.aceleracion_max_ms2
            decel = self.dron.config.desaceleracion_max_ms2

            # Distancia de frenado requerida para llegar a 0 o reducir en destino
            es_ultimo_tramo = (idx_wp == len(self.waypoints) - 2)
            dist_frenado = (vel_crucero ** 2) / (2.0 * decel)

            distancia_restante_tramo = dist_tramo_m

            # Simulación paso a paso del tramo
            while distancia_restante_tramo > 1.0 or abs(self.dron.altitud_m - alt_dst) > 0.5:
                # 1. Rampa cinemática de velocidad horizontal
                if distancia_restante_tramo <= dist_frenado and es_ultimo_tramo:
                    # Rampa de desaceleración
                    v_actual = max(1.0, v_actual - decel * self.dt)
                elif v_actual < vel_crucero:
                    # Rampa de aceleración
                    v_actual = min(vel_crucero, v_actual + accel * self.dt)

                # Paso de desplazamiento nominal deseado (sobre el suelo)
                ds_nominal = min(distancia_restante_tramo, v_actual * self.dt)
                if dist_tramo_m > 0:
                    distancia_restante_tramo -= ds_nominal
                distancia_total_m += ds_nominal

                # 2. Desplazamiento vertical (altitud)
                dz = 0.0
                diff_alt = alt_dst - self.dron.altitud_m
                if abs(diff_alt) > 0.1:
                    if diff_alt > 0:
                        vz = min(self.dron.config.velocidad_ascenso_max_ms, diff_alt / self.dt)
                    else:
                        vz = max(-self.dron.config.velocidad_descenso_max_ms, diff_alt / self.dt)
                    dz = vz * self.dt
                    self.dron.altitud_m += dz
                else:
                    vz = 0.0
                    self.dron.altitud_m = alt_dst

                # 3. Vector viento instantáneo (con ráfagas si aplica)
                viento_magnitud = self.viento_velocidad_ms
                if self.rafagas_activas:
                    viento_magnitud += float(np.random.normal(0.0, 1.5))
                    viento_magnitud = max(0.0, viento_magnitud)

                # Desplazamiento del dron en el suelo
                dx_ground = ds_nominal * math.sin(rumbo_rad)
                dy_ground = ds_nominal * math.cos(rumbo_rad)

                # Actualizar posición física real del dron
                self.dron.lat, self.dron.lon = self._convertir_desplazamiento_a_coordenadas(
                    self.dron.lat, self.dron.lon, dx_ground, dy_ground
                )
                self.dron.distancia_recorrida_m = distancia_total_m
                self.dron.velocidad_ms = v_actual
                self.dron.heading_deg = rumbo_deg

                # 4. Simulación de Falla de GPS y Deriva Inercial
                gps_ok = True
                if self.falla_gps_tiempo_inicio_s is not None and tiempo_actual >= self.falla_gps_tiempo_inicio_s:
                    gps_ok = False
                    if tiempo_falla_gps_detectada is None:
                        tiempo_falla_gps_detectada = tiempo_actual

                    # El estimador inercial asume que sigue el rumbo, pero el viento o deriva sensorial desvía la realidad
                    t_sin_gps = tiempo_actual - self.falla_gps_tiempo_inicio_s
                    # Deriva lateral creciente
                    deriva_dx = self.falla_gps_tasa_deriva_ms * t_sin_gps * 0.1 * self.dt
                    deriva_dy = self.falla_gps_tasa_deriva_ms * t_sin_gps * 0.05 * self.dt

                    # La posición real se desvía más por el viento no compensado
                    self.dron.lat, self.dron.lon = self._convertir_desplazamiento_a_coordenadas(
                        self.dron.lat, self.dron.lon, deriva_dx, deriva_dy
                    )
                    # La posición estimada (lo que cree el dron) solo ve el avance nominal
                    lat_estimada, lon_estimada = self._convertir_desplazamiento_a_coordenadas(
                        lat_estimada, lon_estimada, dx_ground, dy_ground
                    )
                else:
                    lat_estimada = self.dron.lat
                    lon_estimada = self.dron.lon

                # 5. Cálculo aerodinámico y consumo de potencia eléctrica
                # Velocidad aerodinámica relativa al aire: V_aire = V_ground - V_viento
                vx_aire = (v_actual * math.sin(rumbo_rad)) - (viento_magnitud * math.sin(viento_rad))
                vy_aire = (v_actual * math.cos(rumbo_rad)) - (viento_magnitud * math.cos(viento_rad))
                v_aire_ms = math.sqrt(vx_aire ** 2 + vy_aire ** 2)

                potencia_w = self.dron.calcular_potencia_instantanea(v_aire_ms, vz_ms=vz)
                self.dron.actualizar_energia(potencia_w, self.dt)

                # 6. Verificaciones de seguridad (Geofence, NFZ, Margen RTL, Corredor)
                dentro_geofence = self.monitor.verificar_geofence(self.dron.lat, self.dron.lon)
                nfz_incurrida = self.monitor.verificar_zonas_restringidas(self.dron.lat, self.dron.lon)
                en_corredor, desviacion_corredor_m = self.monitor.verificar_corredor(self.dron.lat, self.dron.lon)

                margen_rtl = self.monitor.calcular_margen_seguridad_rtl(
                    lat_actual=self.dron.lat,
                    lon_actual=self.dron.lon,
                    lat_home=self.home_lat,
                    lon_home=self.home_lon,
                    velocidad_crucero_ms=vel_crucero,
                    potencia_consumo_w=potencia_w,
                    energia_actual_wh=self.dron.energia_disponible_wh,
                    energia_total_wh=self.dron.config.bateria.energia_wh
                )

                # Determinar etiqueta de alerta
                alerta = "NORMAL"
                if not dentro_geofence:
                    alerta = "ALERTA_GEOFENCE"
                    hubo_salida_geofence = True
                elif nfz_incurrida:
                    alerta = f"ALERTA_NFZ_{nfz_incurrida}"
                    hubo_incursion_nfz = True
                elif margen_rtl["requiere_rtl_inmediato"]:
                    alerta = "ALERTA_BATERIA_RTL"
                    hubo_alerta_bateria = True
                elif not gps_ok:
                    alerta = "ALERTA_GPS_LOST"
                elif not en_corredor:
                    alerta = "ALERTA_DESVIO_CORREDOR"
                    hubo_salida_corredor = True

                # Registrar telemetría
                registros_telemetria.append({
                    "tiempo_s": round(tiempo_actual, 2),
                    "tramo": nombre_tramo,
                    "waypoint_objetivo": wp_destino["id"],
                    "lat_real": self.dron.lat,
                    "lon_real": self.dron.lon,
                    "altitud_m": round(self.dron.altitud_m, 2),
                    "lat_estimada": lat_estimada,
                    "lon_estimada": lon_estimada,
                    "error_posicion_m": round(distancia_haversine(self.dron.lat, self.dron.lon, lat_estimada, lon_estimada), 2),
                    "velocidad_suelo_ms": round(v_actual, 2),
                    "velocidad_aire_ms": round(v_aire_ms, 2),
                    "heading_deg": round(rumbo_deg, 1),
                    "distancia_total_m": round(distancia_total_m, 1),
                    "desviacion_corredor_m": round(desviacion_corredor_m, 2),
                    "potencia_w": round(potencia_w, 1),
                    "energia_consumida_wh": round(self.dron.energia_consumida_wh, 2),
                    "energia_remanente_wh": round(self.dron.energia_disponible_wh, 2),
                    "soc_pct": round(self.dron.soc_pct, 2),
                    "margen_rtl_wh": round(margen_rtl["margen_wh"], 2),
                    "margen_rtl_pct": round(margen_rtl["margen_pct"], 2),
                    "viento_ms": round(viento_magnitud, 1),
                    "gps_activo": 1 if gps_ok else 0,
                    "geofence_ok": 1 if dentro_geofence else 0,
                    "alerta": alerta
                })

                tiempo_actual += self.dt
                self.dron.tiempo_vuelo_s = tiempo_actual

                # Si se agotó la batería críticamente (SoC < 5%), forzar corte
                if self.dron.soc_pct <= 5.0:
                    alerta = "FALLO_BATERIA_AGOTADA"
                    break

            # 7. Tiempo de espera / Hover en el waypoint (por ejemplo entrega o descarga médica)
            if espera_s > 0 and self.dron.soc_pct > 5.0:
                pasos_espera = int(espera_s / self.dt)
                for _ in range(pasos_espera):
                    potencia_hover = self.dron.calcular_potencia_instantanea(velocidad_relativa_aire_ms=self.viento_velocidad_ms)
                    self.dron.actualizar_energia(potencia_hover, self.dt)

                    registros_telemetria.append({
                        "tiempo_s": round(tiempo_actual, 2),
                        "tramo": f"ESPERA_{wp_destino['id']}",
                        "waypoint_objetivo": wp_destino["id"],
                        "lat_real": self.dron.lat,
                        "lon_real": self.dron.lon,
                        "altitud_m": round(self.dron.altitud_m, 2),
                        "lat_estimada": lat_estimada,
                        "lon_estimada": lon_estimada,
                        "error_posicion_m": round(distancia_haversine(self.dron.lat, self.dron.lon, lat_estimada, lon_estimada), 2),
                        "velocidad_suelo_ms": 0.0,
                        "velocidad_aire_ms": round(self.viento_velocidad_ms, 2),
                        "heading_deg": round(rumbo_deg, 1),
                        "distancia_total_m": round(distancia_total_m, 1),
                        "desviacion_corredor_m": round(self.monitor.calcular_desviacion_corredor_m(self.dron.lat, self.dron.lon), 2),
                        "potencia_w": round(potencia_hover, 1),
                        "energia_consumida_wh": round(self.dron.energia_consumida_wh, 2),
                        "energia_remanente_wh": round(self.dron.energia_disponible_wh, 2),
                        "soc_pct": round(self.dron.soc_pct, 2),
                        "margen_rtl_wh": round(margen_rtl["margen_wh"], 2),
                        "margen_rtl_pct": round(margen_rtl["margen_pct"], 2),
                        "viento_ms": round(self.viento_velocidad_ms, 1),
                        "gps_activo": 1 if gps_ok else 0,
                        "geofence_ok": 1 if dentro_geofence else 0,
                        "alerta": "HOVER_OPERACION_MEDICA"
                    })
                    tiempo_actual += self.dt
                    self.dron.tiempo_vuelo_s = tiempo_actual

        # Métricas consolidadas finales
        wp_final = self.waypoints[-1]
        error_llegada_m = distancia_haversine(self.dron.lat, self.dron.lon, wp_final["lat"], wp_final["lon"])

        margen_final = self.monitor.calcular_margen_seguridad_rtl(
            lat_actual=self.dron.lat,
            lon_actual=self.dron.lon,
            lat_home=self.home_lat,
            lon_home=self.home_lon,
            velocidad_crucero_ms=self.dron.config.velocidad_crucero_ms,
            potencia_consumo_w=self.dron.config.consumo_potencia.potencia_base_hover_w,
            energia_actual_wh=self.dron.energia_disponible_wh,
            energia_total_wh=self.dron.config.bateria.energia_wh
        )

        metricas = {
            "modelo_dron": self.dron.config.nombre,
            "carga_util_kg": self.dron.masa_carga_util_kg,
            "tiempo_vuelo_total_s": round(tiempo_actual, 1),
            "tiempo_vuelo_total_min": round(tiempo_actual / 60.0, 2),
            "distancia_recorrida_total_km": round(distancia_total_m / 1000.0, 3),
            "energia_consumida_total_wh": round(self.dron.energia_consumida_wh, 2),
            "bateria_final_soc_pct": round(self.dron.soc_pct, 2),
            "margen_seguridad_rtl_pct": round(margen_final["margen_pct"], 2),
            "margen_seguridad_rtl_wh": round(margen_final["margen_wh"], 2),
            "precision_llegada_error_m": round(error_llegada_m, 2),
            "alerta_salida_geofence": hubo_salida_geofence,
            "alerta_incursion_nfz": hubo_incursion_nfz,
            "alerta_bateria_critica": hubo_alerta_bateria,
            "alerta_salida_corredor": hubo_salida_corredor,
            "falla_gps_ocurrida": tiempo_falla_gps_detectada is not None,
            "tiempo_falla_gps_s": tiempo_falla_gps_detectada
        }

        return {
            "metricas": metricas,
            "telemetria": registros_telemetria
        }
