# Gemelo Digital Cinemático para Drones de Transporte Médico
**Proyecto de Grado / Seminario - Ingeniería de Sistemas**  
**Cúcuta, Norte de Santander, Colombia**

---

## 1. Descripción del Proyecto

Este software implementa un **Gemelo Digital Cinemático en Python** para modelar, simular y visualizar rutas de transporte médico aéreo no tripulado en la ciudad de Cúcuta, Colombia.

Surgió como la solución de prototipado rápido ante la imposibilidad de controlar directamente el hardware propietario de los drones de la universidad (**DJI Phantom 4 RTK** y **DJI 3000 / Matrice 300 RTK**) con software libre como ArduPilot SITL / Webots.

> [!NOTE]
> **Alcance del Modelo:**
> Es un modelo cinemático y energético parametrizado con especificaciones oficiales de DJI y supuestos técnicos documentados. No simula la dinámica de cuerpo rígido no lineal ni los lazos internos de control PID/EKF, los cuales quedan proyectados para hardware de arquitectura abierta.

---

## 2. Escenario del Mundo Real Modelado (Cúcuta)

- **Puntos de Interés de Salud:**
  1. **Hospital Universitario Erasmo Meoz (HUEM):** Punto de origen y despegue (recolección de muestras/fármacos).
  2. **Clínica San José:** Punto intermedio en el centro de Cúcuta (entrega parcial / verificación).
  3. **Laboratorio Clínico y Banco de Sangre (Avenida Cero):** Destino final y aterrizaje.
- **Corredores de Vuelo Autorizados:** Avenida Sevilla, Diagonal Santander y Avenida Cero.
- **Zona de Exclusión Aérea (No-Fly Zone):** Aeropuerto Internacional Camilo Daza (SKCC), restringido para operaciones urbanas de drones.
- **Geofence de Seguridad:** Polígono perimetral con margen de contención urbana supervisado mediante geometrías espaciales (`shapely`).

---

## 3. Estructura del Código

```text
├── config/
│   ├── drones.json      # Fichas técnicas oficiales de DJI y supuestos de consumo
│   └── mision.json      # Waypoints, polígono de Geofence y zonas restringidas
├── src/
│   ├── __init__.py
│   ├── dron.py          # Clases DronConfig, Dron, estado cinemático y balance de potencia
│   ├── simulador.py     # Integración temporal (dt), rampas cinemáticas, viento y telemetría
│   ├── seguridad.py     # Chequeos espaciales (Shapely), Geofence, NFZ, margen RTL y deriva GPS
│   └── visualizacion.py # Mapas interactivos Folium, gráficas Matplotlib y exportación KML 3D
├── gui/
│   └── index.html       # Interfaz web interactiva con mapa Leaflet
├── salidas/             # Reportes generados (CSV, HTML, PNG, KML)
├── main.py              # Punto de entrada por consola y CLI
├── app_gui.py           # Servidor local HTTP y API REST de la GUI
├── run.sh               # Lanzador ejecutable de la CLI
├── gui.sh               # Lanzador ejecutable de la interfaz gráfica
└── requirements.txt     # Dependencias de Python
```

---

## 4. Modelos de Dron Parametrizados

| Parámetro | DJI Phantom 4 RTK | DJI 3000 (Matrice 300 RTK) |
| :--- | :--- | :--- |
| **Categoría** | Cuadricóptero ligero | Multirrotor industrial de carga pesada |
| **Masa en Vacío (kg)** | 1.391 kg | 6.30 kg (con 2 baterías TB60) |
| **MTOW (kg)** | 1.391 kg | 9.00 kg |
| **Carga Útil Máx.** | ~0.25 kg *(supuesto micro-tubos)* | 2.70 kg *(contenedor isotérmico UN 3373)* |
| **Velocidad Crucero** | 10.0 m/s (36 km/h) | 15.0 m/s (54 km/h) |
| **Energía de Batería** | 89.2 Wh (LiPo 4S 5870 mAh) | 548.0 Wh (2x TB60 12S 5935 mAh) |
| **Resistencia al Viento** | 10 m/s | 15 m/s |
| **Autonomía Nominal** | ~30 min | ~55 min (vacío) / ~31 min (plena carga) |

---

## 5. Instrucciones de Ejecución

### Opción 1: Interfaz Gráfica Interactiva en el Navegador (Recomendada)
Para definir y editar rutas directamente sobre el mapa de Cúcuta:
```bash
./gui.sh
```
O bien:
```bash
python3 app_gui.py
```
Abre automáticamente la aplicación en tu navegador web (`http://localhost:8050`). Podrás:
- **Hacer clic en el mapa de Cúcuta** para agregar waypoints en cualquier calle o punto de salud.
- **Arrastrar los marcadores** con el ratón para ajustar su ubicación con precisión.
- Ajustar la altitud ($m$), la masa de la carga médica ($kg$), la velocidad/rumbo del viento y contingencias de GPS.
- Ejecutar la simulación en tiempo real y ver la trayectoria cinemática trazada al instante con las alertas de Geofence y Aeropuerto.
- Guardar la ruta diseñada directamente como la misión oficial del proyecto.

---

### Opción 2: Menú por Consola (CLI Interactivo)
```bash
./run.sh
```
Abre un menú interactivo por consola para elegir entre:
1. **Ruta Directa Nominal:** DJI 3000 (1.5 kg de carga médica).
2. **Ruta Directa Nominal:** DJI Phantom 4 RTK (0.2 kg micro-muestra).
3. **Cuadro Comparativo Técnico Directo.**
4. **Evasión Activa de Zona Restringida (Aeropuerto Camilo Daza - NFZ).**
5. **Contingencia por Pérdida de Señal GPS (deriva inercial acumulada).**
6. **Contingencia por Viento Severo y Ráfagas (12 m/s).**

---

### Opción 3: Ejecución mediante CLI con Parámetros Personalizados
```bash
# Comparativa técnica automática
./run.sh --comparar

# Simular escenario de evasión activa de la No-Fly Zone del aeropuerto
./run.sh --dron dji_3000 --escenario evasion_nfz

# Simular DJI 3000 con 2 kg de carga médica y viento adverso de 6 m/s
./run.sh --dron dji_3000 --carga 2.0 --viento 6.0 --escenario viento_moderado

# Simular contingencia de pérdida de GPS a partir del segundo 90
./run.sh --dron dji_3000 --falla-gps 90.0 --escenario falla_gps
```

---

## 6. Salidas y Entregables Generados

Todos los resultados se exportan automáticamente a la carpeta `salidas/`:

1. **Telemetría CSV (`salidas/telemetria_*.csv`):**
   - Registro segundo a segundo: coordenadas geográficas, altitud, velocidad respecto al suelo y al aire, potencia consumida ($W$), energía restante ($Wh$), estado de carga ($\% \text{SoC}$), margen de retorno RTL ($\%$), desviación del corredor vial y alertas activas.
2. **Mapa Interactivo HTML (`salidas/mapa_*.html`):**
   - Construido con `folium`, visualiza en navegador web la topografía urbana de Cúcuta, el polígono verde del Geofence, la zona roja de exclusión del Aeropuerto Camilo Daza, los centros de salud y la trayectoria volada (con comparativa real vs estimada si hubo fallo de GPS).
3. **Panel de Gráficas PNG (`salidas/graficas_*.png`):**
   - 4 gráficos de alta resolución con Matplotlib:
     - Altitud vs. Tiempo (límites AGL).
     - Batería ($\% \text{SoC}$) y Margen RTL vs. Tiempo.
     - Velocidades (terrestre vs. aerodinámica) vs. Tiempo.
     - Demanda de potencia eléctrica ($W$) vs. Tiempo.
4. **Archivo 3D Google Earth (`salidas/ruta_*.kml`):**
   - Archivo KML con la traza 3D extruida respecto al suelo para inspección tridimensional.
