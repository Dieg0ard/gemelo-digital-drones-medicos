#!/usr/bin/env python3
"""
Servidor y API de la Interfaz Gráfica del Gemelo Digital Cinemático.
Permite definir interactivamente rutas sobre el mapa de Cúcuta,
ajustar waypoints arrastrándolos, simular el vuelo y monitorear métricas.
"""

import os
import sys
import json
import webbrowser
from http.server import HTTPServer, BaseHTTPRequestHandler
from urllib.parse import urlparse

# Directorio base
BASE_DIR = os.path.dirname(os.path.abspath(__file__))
if BASE_DIR not in sys.path:
    sys.path.insert(0, BASE_DIR)

from src.dron import Dron, DronConfig
from src.simulador import SimuladorCinematico
from src.seguridad import MonitorSeguridad
from src.visualizacion import generar_mapa_interactivo, generar_graficas_mision, exportar_ruta_kml
import main as runner_main


PUERTO = 8050


class GUIRequestHandler(BaseHTTPRequestHandler):

    def _responder_json(self, data, status=200):
        self.send_response(status)
        self.send_header('Content-Type', 'application/json; charset=utf-8')
        self.send_header('Access-Control-Allow-Origin', '*')
        self.send_header('Access-Control-Allow-Methods', 'GET, POST, OPTIONS')
        self.send_header('Access-Control-Allow-Headers', 'Content-Type')
        self.end_headers()
        self.wfile.write(json.dumps(data, ensure_ascii=False).encode('utf-8'))

    def _responder_archivo(self, ruta_archivo, content_type='text/html'):
        if not os.path.exists(ruta_archivo):
            self.send_error(404, f"Archivo no encontrado: {ruta_archivo}")
            return
        self.send_response(200)
        self.send_header('Content-Type', f'{content_type}; charset=utf-8')
        self.end_headers()
        with open(ruta_archivo, 'rb') as f:
            self.wfile.write(f.read())

    def do_OPTIONS(self):
        self.send_response(200)
        self.send_header('Access-Control-Allow-Origin', '*')
        self.send_header('Access-Control-Allow-Methods', 'GET, POST, OPTIONS')
        self.send_header('Access-Control-Allow-Headers', 'Content-Type')
        self.end_headers()

    def do_GET(self):
        parsed = urlparse(self.path)
        path = parsed.path

        if path in ['/', '/index.html']:
            ruta_html = os.path.join(BASE_DIR, 'gui', 'index.html')
            self._responder_archivo(ruta_html, 'text/html')

        elif path == '/api/config':
            try:
                drones_cfg, mision_cfg = runner_main.cargar_configuraciones()
                self._responder_json({
                    "drones": drones_cfg,
                    "mision": mision_cfg
                })
            except Exception as e:
                self._responder_json({"error": str(e)}, status=500)

        elif path.startswith('/salidas/'):
            nombre_archivo = os.path.basename(path)
            ruta_salida = os.path.join(BASE_DIR, 'salidas', nombre_archivo)
            if nombre_archivo.endswith('.html'):
                self._responder_archivo(ruta_salida, 'text/html')
            elif nombre_archivo.endswith('.png'):
                self._responder_archivo(ruta_salida, 'image/png')
            elif nombre_archivo.endswith('.csv'):
                self._responder_archivo(ruta_salida, 'text/csv')
            elif nombre_archivo.endswith('.kml'):
                self._responder_archivo(ruta_salida, 'application/vnd.google-earth.kml+xml')
            else:
                self._responder_archivo(ruta_salida, 'application/octet-stream')

        else:
            self.send_error(404, "Ruta no encontrada")

    def do_POST(self):
        parsed = urlparse(self.path)
        path = parsed.path

        content_length = int(self.headers.get('Content-Length', 0))
        post_data = self.rfile.read(content_length)

        try:
            req_data = json.loads(post_data.decode('utf-8'))
        except Exception:
            self._responder_json({"error": "JSON no válido"}, status=400)
            return

        if path == '/api/validar_waypoint':
            try:
                _, mision_cfg = runner_main.cargar_configuraciones()
                monitor = MonitorSeguridad(mision_cfg)
                lat = float(req_data.get('lat', 0.0))
                lon = float(req_data.get('lon', 0.0))

                nfz = monitor.verificar_zonas_restringidas(lat, lon)
                if nfz:
                    self._responder_json({
                        "permitido": False,
                        "mensaje": f"No se puede colocar un waypoint dentro de la zona restringida: {nfz}."
                    })
                else:
                    self._responder_json({"permitido": True})
            except Exception as e:
                self._responder_json({"error": str(e)}, status=500)

        elif path == '/api/evadir_ruta':
            try:
                _, mision_cfg = runner_main.cargar_configuraciones()
                monitor = MonitorSeguridad(mision_cfg)
                wps = req_data.get('waypoints', [])
                res_proc = monitor.procesar_ruta_con_evasion_automatica(wps)
                self._responder_json(res_proc)
            except Exception as e:
                self._responder_json({"error": str(e)}, status=500)

        elif path == '/api/simular':
            try:
                drones_cfg, mision_cfg = runner_main.cargar_configuraciones()
                monitor = MonitorSeguridad(mision_cfg)

                modelo_id = req_data.get('modelo_id', 'dji_3000')
                carga_kg = float(req_data.get('carga_kg', 1.5))
                viento_ms = float(req_data.get('viento_ms', 0.0))
                viento_dir = float(req_data.get('viento_dir_deg', 45.0))
                bateria_inicial = float(req_data.get('bateria_inicial_pct', 100.0))
                falla_gps = req_data.get('falla_gps', None)
                wps = req_data.get('waypoints', [])

                if not wps or len(wps) < 2:
                    self._responder_json({"error": "Se requieren al menos 2 waypoints para simular."}, status=400)
                    return

                # Validación de seguridad operacional y auto-evasión de zonas restringidas
                analisis_evasion = monitor.procesar_ruta_con_evasion_automatica(wps)
                if not analisis_evasion["valida"]:
                    self._responder_json({"error": analisis_evasion["error"]}, status=400)
                    return

                wps_a_volar = analisis_evasion["waypoints_seguros"]

                # Configurar dron
                dron_data = drones_cfg["drones"][modelo_id]
                dron_config = DronConfig.from_dict(dron_data)
                dron = Dron(dron_config, masa_carga_util_kg=carga_kg)

                # Clonar config de mision e inyectar waypoints seguros (con evasión si aplicó)
                mision_sim = dict(mision_cfg)
                mision_sim["waypoints"] = wps_a_volar

                simulador = SimuladorCinematico(
                    dron=dron,
                    config_mision=mision_sim,
                    dt=0.5,
                    viento_velocidad_ms=viento_ms,
                    viento_direccion_deg=viento_dir,
                    falla_gps_tiempo_inicio_s=falla_gps,
                    bateria_inicial_pct=bateria_inicial
                )

                res = simulador.ejecutar_mision()
                res["waypoints_seguros"] = wps_a_volar
                res["desvios_generados"] = analisis_evasion["desvios_generados"]
                res["mensajes_evasion"] = analisis_evasion.get("mensajes", [])
                self._responder_json(res)

            except Exception as e:
                self._responder_json({"error": str(e)}, status=500)

        elif path == '/api/guardar_mision':
            try:
                wps = req_data.get('waypoints', [])
                if not wps:
                    self._responder_json({"error": "Lista de waypoints vacía"}, status=400)
                    return

                ruta_mision = os.path.join(BASE_DIR, 'config', 'mision.json')
                with open(ruta_mision, 'r', encoding='utf-8') as f:
                    mision_cfg = json.load(f)

                mision_cfg["waypoints"] = wps
                with open(ruta_mision, 'w', encoding='utf-8') as f:
                    json.dump(mision_cfg, f, indent=2, ensure_ascii=False)

                # Ejecutar simulación nominal para actualizar reportes
                runner_main.ejecutar_escenario("dji_3000", "mision_personalizada", carga_kg=1.5)

                self._responder_json({"status": "OK", "mensaje": "Misión guardada con éxito."})

            except Exception as e:
                self._responder_json({"error": str(e)}, status=500)

        else:
            self.send_error(404, "Endpoint POST no encontrado")


def iniciar_servidor(abrir_navegador=True):
    HTTPServer.allow_reuse_address = True
    servidor = HTTPServer(('127.0.0.1', PUERTO), GUIRequestHandler)
    url = f"http://localhost:{PUERTO}"
    print("\n" + "=" * 68)
    print(" 🚁 INTERFAZ GRÁFICA DEL GEMELO DIGITAL CINEMÁTICO INICIADA")
    print("=" * 68)
    print(f" URL de la aplicación:   {url}")
    print(" Abre la dirección en tu navegador para trazar rutas sobre el mapa.")
    print(" Presiona Ctrl+C en esta terminal para detener el servidor.")
    print("=" * 68 + "\n")

    if abrir_navegador:
        try:
            webbrowser.open(url)
        except Exception:
            pass

    try:
        servidor.serve_forever()
    except KeyboardInterrupt:
        print("\nServidor web detenido.")
        servidor.server_close()


if __name__ == '__main__':
    iniciar_servidor(abrir_navegador=True)
