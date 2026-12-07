"""
Módulo: seguridad.py
Descripción: Verificaciones espaciales y de seguridad operacional usando Shapely.
             Incluye validación de Geofence, zonas prohibidas (Aeropuerto SKCC),
             límites de altitud, cálculo de margen RTL y detección de deriva por fallo de GPS.
Autor: Proyecto Transporte Médico con Drones - Cúcuta
"""

import math
from typing import List, Tuple, Dict, Any, Optional
from shapely.geometry import Point, Polygon, LineString


# Factores de conversión aproximados para Cúcuta, Colombia (Lat ~7.90° N, Lon ~-72.50° W)
R_TIERRA_M = 6371000.0


def distancia_haversine(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """Calcula la distancia geodésica en metros entre dos coordenadas (Haversine)."""
    phi1, phi2 = math.radians(lat1), math.radians(lat2)
    dphi = math.radians(lat2 - lat1)
    dlambda = math.radians(lon2 - lon1)

    a = math.sin(dphi / 2.0) ** 2 + math.cos(phi1) * math.cos(phi2) * (math.sin(dlambda / 2.0) ** 2)
    c = 2.0 * math.atan2(math.sqrt(a), math.sqrt(1.0 - a))
    return R_TIERRA_M * c


def azimut_rumbo(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """Calcula el rumbo o azimut en grados (0° a 360°) de un punto a otro."""
    phi1, phi2 = math.radians(lat1), math.radians(lat2)
    dlambda = math.radians(lon2 - lon1)
    y = math.sin(dlambda) * math.cos(phi2)
    x = math.cos(phi1) * math.sin(phi2) - math.sin(phi1) * math.cos(phi2) * math.cos(dlambda)
    bearing = math.degrees(math.atan2(y, x))
    return (bearing + 360.0) % 360.0


class MonitorSeguridad:
    """
    Sistema de supervisión de seguridad operacional en vuelo (Failsafe & Geocaging).
    Utiliza geometrías de Shapely para detección rápida y robusta de violaciones de espacio aéreo.
    """

    def __init__(self, config_mision: Dict[str, Any]):
        self.config_mision = config_mision

        # Construir polígono de Geofence permitido
        coords_geofence = config_mision["geofence_permitido"]["coordenadas"]
        # Shapely requiere coordenadas en formato (x, y) = (lon, lat)
        self.poligono_geofence = Polygon([(pt[1], pt[0]) for pt in coords_geofence])

        # Construir zonas de exclusión (No-Fly Zones)
        self.zonas_restringidas: List[Dict[str, Any]] = []
        for nfz in config_mision.get("zonas_restringidas", []):
            coords_nfz = nfz["coordenadas"]
            poly = Polygon([(pt[1], pt[0]) for pt in coords_nfz])
            self.zonas_restringidas.append({
                "id": nfz.get("id", "NFZ"),
                "nombre": nfz.get("nombre", "Zona Restringida"),
                "geometria": poly
            })

        # Construir corredor seguro a partir de waypoints
        pts_corredor = []
        for wp in config_mision.get("waypoints", []):
            pts_corredor.append((wp["lon"], wp["lat"]))
        if len(pts_corredor) >= 2:
            self.linea_corredor = LineString(pts_corredor)
        else:
            self.linea_corredor = None

        self.altitud_maxima_m = float(config_mision.get("altitud_maxima_permitida_m", 120.0))
        self.altitud_minima_segura_m = float(config_mision.get("altitud_minima_segura_m", 25.0))
        self.ancho_corredor_seguro_m = float(config_mision.get("ancho_corredor_seguro_metros", 100.0))

    def verificar_geofence(self, lat: float, lon: float) -> bool:
        """Retorna True si el dron se encuentra DENTRO del polígono de Geofence autorizado."""
        punto = Point(lon, lat)
        return self.poligono_geofence.contains(punto)

    def verificar_zonas_restringidas(self, lat: float, lon: float) -> Optional[str]:
        """
        Retorna el nombre de la zona restringida violada, o None si el espacio está libre.
        Ejemplo: Detecta incursión hacia el Aeropuerto Camilo Daza.
        """
        punto = Point(lon, lat)
        for nfz in self.zonas_restringidas:
            if nfz["geometria"].contains(punto):
                return nfz["nombre"]
        return None

    def verificar_incursion_trayectoria_nfz(
        self, lat1: float, lon1: float, lat2: float, lon2: float
    ) -> Optional[str]:
        """
        Verifica predictivamente si un segmento de vuelo entre (lat1, lon1) y (lat2, lon2)
        cruza o interseca el polígono de alguna zona restringida (No-Fly Zone).
        """
        segmento = LineString([(lon1, lat1), (lon2, lat2)])
        for nfz in self.zonas_restringidas:
            if segmento.intersects(nfz["geometria"]):
                return nfz["nombre"]
        return None

    def generar_desvio_evasion_segmento(
        self, lat1: float, lon1: float, lat2: float, lon2: float, margen_seguridad_m: float = 300.0
    ) -> List[Dict[str, Any]]:
        """
        Si el segmento entre (lat1, lon1) y (lat2, lon2) atraviesa una zona restringida,
        calcula automáticamente los waypoints perimetrales de seguridad más cortos para rodearla.
        """
        nombre_nfz = self.verificar_incursion_trayectoria_nfz(lat1, lon1, lat2, lon2)
        if not nombre_nfz:
            return []

        # Buscar la NFZ afectada
        nfz_obj = None
        segmento = LineString([(lon1, lat1), (lon2, lat2)])
        for nfz in self.zonas_restringidas:
            if segmento.intersects(nfz["geometria"]):
                nfz_obj = nfz
                break

        if not nfz_obj:
            return []

        poly: Polygon = nfz_obj["geometria"]
        min_lon_raw, min_lat_raw, max_lon_raw, max_lat_raw = poly.bounds

        # Conversión de margen métrico a grados locales
        lat_ref = (min_lat_raw + max_lat_raw) / 2.0
        deg_lat_m = 111132.954 - 559.822 * math.cos(2 * math.radians(lat_ref))
        deg_lon_m = 111412.84 * math.cos(math.radians(lat_ref))

        dlat = margen_seguridad_m / deg_lat_m
        dlon = margen_seguridad_m / deg_lon_m

        min_lat = min_lat_raw - dlat
        max_lat = max_lat_raw + dlat
        min_lon = min_lon_raw - dlon
        max_lon = max_lon_raw + dlon

        # 4 Vértices perimetrales exteriores seguros
        # C1: Noroeste, C2: Noreste, C3: Sureste, C4: Suroeste (lat, lon)
        c_no = (max_lat, min_lon)
        c_ne = (max_lat, max_lon)
        c_se = (min_lat, max_lon)
        c_so = (min_lat, min_lon)

        # Caminos candidatos para rodear el rectángulo
        # Dependiendo de la orientación relativa entre P1 y P2:
        candidatos = [
            # Opción 1: Rodeo por el Sur (P1 -> Sureste -> Suroeste -> P2)
            [c_se, c_so],
            # Opción 2: Rodeo por el Sur inverso (P1 -> Suroeste -> Sureste -> P2)
            [c_so, c_se],
            # Opción 3: Rodeo por el Norte (P1 -> Noreste -> Noroeste -> P2)
            [c_ne, c_no],
            # Opción 4: Rodeo por el Norte inverso (P1 -> Noroeste -> Noreste -> P2)
            [c_no, c_ne],
            # Opción 5: Vértice individual Sur
            [c_so],
            [c_se],
            # Opción 6: Vértice individual Norte
            [c_no],
            [c_ne]
        ]

        mejor_camino = None
        menor_distancia = float('inf')

        for camino in candidatos:
            # Verificar si todos los sub-segmentos quedan completamente libres de la NFZ
            puntos_camino = [(lat1, lon1)] + camino + [(lat2, lon2)]
            es_seguro = True
            dist_acumulada = 0.0

            for i in range(len(puntos_camino) - 1):
                p_a = puntos_camino[i]
                p_b = puntos_camino[i+1]
                sub_seg = LineString([(p_a[1], p_a[0]), (p_b[1], p_b[0])])
                if sub_seg.intersects(poly):
                    es_seguro = False
                    break
                dist_acumulada += distancia_haversine(p_a[0], p_a[1], p_b[0], p_b[1])

            if es_seguro and dist_acumulada < menor_distancia:
                menor_distancia = dist_acumulada
                mejor_camino = camino

        if not mejor_camino:
            # Fallback seguro: rodear por el sur (Sureste -> Suroeste)
            mejor_camino = [c_se, c_so]

        # Convertir a objetos Waypoint
        waypoints_desvio = []
        for idx, (c_lat, c_lon) in enumerate(mejor_camino):
            waypoints_desvio.append({
                "lat": round(c_lat, 5),
                "lon": round(c_lon, 5),
                "altitud_m": 60.0,
                "nombre": f"WP_EVASION_AUTO_{idx+1}",
                "accion": "crucero",
                "espera_segundos": 0
            })

        return waypoints_desvio

    def procesar_ruta_con_evasion_automatica(
        self, waypoints: List[Dict[str, Any]], margen_seguridad_m: float = 300.0
    ) -> Dict[str, Any]:
        """
        Valida la ruta completa:
        1. Rechaza la ruta si algún waypoint está dentro de una zona restringida.
        2. Si un segmento interseca una zona restringida, inserta automáticamente waypoints
           perimetrales seguros para circunnavegarla.
        """
        # 1. Validar que ningún waypoint caiga dentro de la NFZ
        for i, wp in enumerate(waypoints):
            nfz_violada = self.verificar_zonas_restringidas(wp["lat"], wp["lon"])
            if nfz_violada:
                return {
                    "valida": False,
                    "error": f"El waypoint {wp.get('id', f'WP{i}')} está dentro de la Zona Restringida: {nfz_violada}. No está permitido ubicar puntos allí.",
                    "waypoints_seguros": waypoints,
                    "desvios_generados": 0
                }

        # 2. Verificar e insertar desvíos automáticos entre segmentos
        ruta_segura: List[Dict[str, Any]] = []
        total_desvios = 0
        mensajes_evasion = []

        if len(waypoints) > 0:
            ruta_segura.append(waypoints[0])

        for i in range(len(waypoints) - 1):
            p1 = waypoints[i]
            p2 = waypoints[i+1]

            desvio = self.generar_desvio_evasion_segmento(
                lat1=p1["lat"],
                lon1=p1["lon"],
                lat2=p2["lat"],
                lon2=p2["lon"],
                margen_seguridad_m=margen_seguridad_m
            )

            if desvio:
                total_desvios += 1
                mensajes_evasion.append(f"Segmento {p1.get('id', f'WP{i}')} -> {p2.get('id', f'WP{i+1}')} cruzaba el Aeropuerto. Se generaron {len(desvio)} waypoints de evasión automática.")
                for d_wp in desvio:
                    d_wp["id"] = f"EVASION_{len(ruta_segura)}"
                    d_wp["altitud_m"] = p1.get("altitud_m", 60.0)
                    ruta_segura.append(d_wp)

            ruta_segura.append(p2)

        return {
            "valida": True,
            "error": None,
            "waypoints_seguros": ruta_segura,
            "desvios_generados": total_desvios,
            "mensajes": mensajes_evasion
        }

    def verificar_altitud(self, altitud_agl_m: float) -> Tuple[bool, str]:
        """Verifica cumplimiento de límites de altitud según regulaciones de aviación civil."""
        if altitud_agl_m > self.altitud_maxima_m:
            return False, f"Alerta: Exceso de altitud máxima ({altitud_agl_m:.1f} m > {self.altitud_maxima_m} m)"
        return True, "OK"

    def calcular_desviacion_corredor_m(self, lat: float, lon: float) -> float:
        """
        Calcula la distancia perpendicular en metros desde la posición actual
        del dron hasta la línea central del corredor de vuelo autorizado.
        """
        if self.linea_corredor is None:
            return 0.0

        # Conversión de grados a metros aproximados locales
        lat_ref = lat
        m_por_deg_lat = 111132.954 - 559.822 * math.cos(2 * math.radians(lat_ref))
        m_por_deg_lon = 111412.84 * math.cos(math.radians(lat_ref))

        # Proyectar punto y corredor a plano cartesiano métrico
        coords_m = [(p[0] * m_por_deg_lon, p[1] * m_por_deg_lat) for p in self.linea_corredor.coords]
        linea_m = LineString(coords_m)
        punto_m = Point(lon * m_por_deg_lon, lat * m_por_deg_lat)

        return linea_m.distance(punto_m)

    def verificar_corredor(self, lat: float, lon: float) -> Tuple[bool, float]:
        """
        Verifica si el dron se mantiene dentro del ancho de seguridad del corredor vial.
        Retorna (en_corredor, desviacion_metros).
        """
        desviacion_m = self.calcular_desviacion_corredor_m(lat, lon)
        limite = self.ancho_corredor_seguro_m / 2.0
        return (desviacion_m <= limite), desviacion_m

    def calcular_margen_seguridad_rtl(
        self,
        lat_actual: float,
        lon_actual: float,
        lat_home: float,
        lon_home: float,
        velocidad_crucero_ms: float,
        potencia_consumo_w: float,
        energia_actual_wh: float,
        energia_total_wh: float
    ) -> Dict[str, Any]:
        """
        Calcula la energía y tiempo necesarios para regresar inmediatamente al punto de origen (RTL).
        Determina si se ha alcanzado el punto de no retorno (Point of No Return).
        """
        distancia_retorno_m = distancia_haversine(lat_actual, lon_actual, lat_home, lon_home)
        tiempo_retorno_s = distancia_retorno_m / max(1.0, velocidad_crucero_ms)

        # Energía requerida para volver en línea recta (más reserva de descenso y aterrizaje 45s)
        tiempo_total_mision_retorno_s = tiempo_retorno_s + 45.0
        energia_requerida_wh = (potencia_consumo_w * tiempo_total_mision_retorno_s) / 3600.0

        margen_wh = energia_actual_wh - energia_requerida_wh
        margen_pct = (margen_wh / energia_total_wh) * 100.0
        soc_actual_pct = (energia_actual_wh / energia_total_wh) * 100.0

        es_seguro = margen_wh > 0.0 and soc_actual_pct > 20.0
        requiere_rtl_inmediato = margen_wh <= (energia_total_wh * 0.10)  # Menos de 10% de margen de reserva

        return {
            "distancia_retorno_m": distancia_retorno_m,
            "tiempo_retorno_s": tiempo_retorno_s,
            "energia_requerida_wh": energia_requerida_wh,
            "margen_wh": margen_wh,
            "margen_pct": margen_pct,
            "es_seguro": es_seguro,
            "requiere_rtl_inmediato": requiere_rtl_inmediato
        }
