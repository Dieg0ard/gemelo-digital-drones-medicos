"""
Módulo: dron.py
Descripción: Modelado de parámetros y estado del dron en el gemelo digital cinemático.
             Parametrizado con fichas técnicas oficiales de DJI y supuestos técnicos documentados.
Autor: Proyecto Transporte Médico con Drones - Cúcuta
"""

from dataclasses import dataclass, field
from typing import Dict, Any, Optional
import math


@dataclass
class ConsumoPotenciaConfig:
    """Configuración del modelo cinemático de consumo de potencia eléctrica."""
    potencia_base_hover_w: float
    factor_potencia_carga_w_por_kg: float
    factor_parasito_velocidad: float
    comentario: str = ""


@dataclass
class BateriaConfig:
    """Especificaciones de la batería del dron."""
    tipo: str
    capacidad_mah: float
    voltaje_nominal_v: float
    energia_wh: float
    umbral_critico_rtl_pct: float = 25.0
    umbral_emergencia_aterrizaje_pct: float = 15.0


@dataclass
class DronConfig:
    """Parámetros cinemáticos y operativos del modelo de dron."""
    nombre: str
    modelo_id: str
    fabricante: str
    categoria: str
    masa_vacio_kg: float
    mtow_kg: float
    carga_util_max_kg: float
    velocidad_crucero_ms: float
    velocidad_max_ms: float
    aceleracion_max_ms2: float
    desaceleracion_max_ms2: float
    velocidad_ascenso_max_ms: float
    velocidad_descenso_max_ms: float
    autonomia_nominal_min: float
    resistencia_viento_max_ms: float
    techo_servicio_msnm: float
    altura_operacion_agl_max_m: float
    bateria: BateriaConfig
    consumo_potencia: ConsumoPotenciaConfig
    carga_util_supuesto: str = ""
    nota_modelo: str = ""

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> "DronConfig":
        """Construye una instancia de DronConfig a partir de un diccionario."""
        bat_data = data["bateria"]
        bat_cfg = BateriaConfig(
            tipo=bat_data.get("tipo", "LiPo"),
            capacidad_mah=float(bat_data.get("capacidad_mah", 5000)),
            voltaje_nominal_v=float(bat_data.get("voltaje_nominal_v", 15.2)),
            energia_wh=float(bat_data.get("energia_wh", 80.0)),
            umbral_critico_rtl_pct=float(bat_data.get("umbral_critico_rtl_pct", 25.0)),
            umbral_emergencia_aterrizaje_pct=float(bat_data.get("umbral_emergencia_aterrizaje_pct", 15.0)),
        )

        pwr_data = data["consumo_potencia"]
        pwr_cfg = ConsumoPotenciaConfig(
            potencia_base_hover_w=float(pwr_data.get("potencia_base_hover_w", 180.0)),
            factor_potencia_carga_w_por_kg=float(pwr_data.get("factor_potencia_carga_w_por_kg", 50.0)),
            factor_parasito_velocidad=float(pwr_data.get("factor_parasito_velocidad", 0.2)),
            comentario=pwr_data.get("comentario", ""),
        )

        return cls(
            nombre=data.get("nombre", "Dron"),
            modelo_id=data.get("modelo_id", "custom"),
            fabricante=data.get("fabricante", "DJI"),
            categoria=data.get("categoria", "Multirrotor"),
            masa_vacio_kg=float(data.get("masa_vacio_kg", 1.5)),
            mtow_kg=float(data.get("mtow_kg", 2.0)),
            carga_util_max_kg=float(data.get("carga_util_max_kg", 0.5)),
            velocidad_crucero_ms=float(data.get("velocidad_crucero_ms", 10.0)),
            velocidad_max_ms=float(data.get("velocidad_max_ms", 15.0)),
            aceleracion_max_ms2=float(data.get("aceleracion_max_ms2", 2.0)),
            desaceleracion_max_ms2=float(data.get("desaceleracion_max_ms2", 2.0)),
            velocidad_ascenso_max_ms=float(data.get("velocidad_ascenso_max_ms", 5.0)),
            velocidad_descenso_max_ms=float(data.get("velocidad_descenso_max_ms", 3.0)),
            autonomia_nominal_min=float(data.get("autonomia_nominal_min", 30.0)),
            resistencia_viento_max_ms=float(data.get("resistencia_viento_max_ms", 10.0)),
            techo_servicio_msnm=float(data.get("techo_servicio_msnm", 5000.0)),
            altura_operacion_agl_max_m=float(data.get("altura_operacion_agl_max_m", 120.0)),
            bateria=bat_cfg,
            consumo_potencia=pwr_cfg,
            carga_util_supuesto=data.get("carga_util_supuesto", ""),
            nota_modelo=data.get("nota_modelo", ""),
        )


@dataclass
class EstadoDron:
    """Estado instantáneo del dron en la simulación cinemática."""
    tiempo_s: float = 0.0
    lat: float = 0.0
    lon: float = 0.0
    altitud_m: float = 0.0
    velocidad_ms: float = 0.0
    heading_deg: float = 0.0
    energia_consumida_wh: float = 0.0
    soc_pct: float = 100.0
    potencia_w: float = 0.0
    distancia_recorrida_m: float = 0.0
    alerta_activa: str = "NORMAL"


class Dron:
    """
    Representación cinemática y energética de la aeronave.
    Calcula consumo de energía, autonomía remanente y verifica límites físicos.
    """

    def __init__(self, config: DronConfig, masa_carga_util_kg: float = 0.0):
        self.config = config
        self.masa_carga_util_kg = max(0.0, masa_carga_util_kg)

        # Validación con respecto al MTOW
        self.masa_total_kg = self.config.masa_vacio_kg + self.masa_carga_util_kg
        self.sobrepeso_mtow = self.masa_total_kg > self.config.mtow_kg

        # Estado inicial de batería
        self.energia_disponible_wh = self.config.bateria.energia_wh
        self.soc_pct = 100.0  # State of Charge en porcentaje
        self.energia_consumida_wh = 0.0

        # Estado cinemático
        self.lat = 0.0
        self.lon = 0.0
        self.altitud_m = 0.0
        self.velocidad_ms = 0.0
        self.heading_deg = 0.0
        self.distancia_recorrida_m = 0.0
        self.tiempo_vuelo_s = 0.0

    def reiniciar(
        self,
        lat_inicial: float,
        lon_inicial: float,
        altitud_inicial: float = 0.0,
        bateria_inicial_pct: float = 100.0
    ):
        """Reinicia el estado del dron a los valores iniciales de despegue."""
        self.soc_pct = max(0.0, min(100.0, float(bateria_inicial_pct)))
        self.energia_disponible_wh = (self.soc_pct / 100.0) * self.config.bateria.energia_wh
        self.energia_consumida_wh = 0.0
        self.lat = lat_inicial
        self.lon = lon_inicial
        self.altitud_m = altitud_inicial
        self.velocidad_ms = 0.0
        self.heading_deg = 0.0
        self.distancia_recorrida_m = 0.0
        self.tiempo_vuelo_s = 0.0

    def calcular_potencia_instantanea(self, velocidad_relativa_aire_ms: float, vz_ms: float = 0.0) -> float:
        """
        Calcula la potencia eléctrica consumida (en Watts) en función de:
        - Masa total (hover inducido proporcional al empuje requerido).
        - Velocidad aerodinámica (resistencia parásita del fuselaje y contenedor).
        - Ascenso vertical (energía potencial gravitatoria).
        """
        p_cfg = self.config.consumo_potencia

        # Potencia base en sustentación (hover) afectada por el peso de la carga
        p_hover = p_cfg.potencia_base_hover_w + (p_cfg.factor_potencia_carga_w_por_kg * self.masa_carga_util_kg)

        # Potencia parásita por avance frente al aire (cuadrática con la velocidad del aire)
        p_avance = p_cfg.factor_parasito_velocidad * (velocidad_relativa_aire_ms ** 2)

        # Potencia adicional en maniobra de ascenso (P = m * g * vz / eficiencia_propulsiva ~0.65)
        p_ascenso = 0.0
        if vz_ms > 0:
            g = 9.81
            p_ascenso = (self.masa_total_kg * g * vz_ms) / 0.65

        potencia_total = p_hover + p_avance + p_ascenso
        return max(50.0, potencia_total)

    def actualizar_energia(self, potencia_w: float, dt_s: float) -> float:
        """
        Deduce el consumo energético en un intervalo dt y actualiza el SoC.
        Retorna la energía consumida en Wh durante el intervalo.
        """
        # Potencia (W) * tiempo (h) = Energía (Wh)
        energia_paso_wh = (potencia_w * dt_s) / 3600.0
        self.energia_consumida_wh += energia_paso_wh
        self.energia_disponible_wh = max(0.0, self.energia_disponible_wh - energia_paso_wh)

        # Actualiza SoC %
        self.soc_pct = max(0.0, (self.energia_disponible_wh / self.config.bateria.energia_wh) * 100.0)
        return energia_paso_wh

    def obtener_estado(self, alerta: str = "NORMAL") -> EstadoDron:
        """Devuelve una instantánea del estado actual del dron."""
        return EstadoDron(
            tiempo_s=self.tiempo_vuelo_s,
            lat=self.lat,
            lon=self.lon,
            altitud_m=self.altitud_m,
            velocidad_ms=self.velocidad_ms,
            heading_deg=self.heading_deg,
            energia_consumida_wh=self.energia_consumida_wh,
            soc_pct=self.soc_pct,
            potencia_w=0.0,
            distancia_recorrida_m=self.distancia_recorrida_m,
            alerta_activa=alerta
        )
