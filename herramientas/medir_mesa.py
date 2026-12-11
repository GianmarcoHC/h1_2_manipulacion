"""Medir y colocar la mesa con la camara (Hito 1). Solo camara: no mueve nada.

    ./camara.sh                                                   # servidor de camara (en el robot; o sim)
    ./ejecutar.sh herramientas/medir_mesa.py                      # EN EL ROBOT: mide una vez y guarda
    ./ejecutar.sh herramientas/medir_mesa.py --vivo               # colocar: instrucciones cada ~1 s
    ./pc.sh herramientas/medir_mesa.py --dataset datos/dataset_<fecha>_mesa_vacia     # sobre una grabacion

Mide con reto/mesa.py (plano del tablero + ArUco de las esquinas) y compara con donde deberia estar la mesa
(config: escena.d_borde_mesa, centrada y recta). En --vivo escribe que mover ("ACERCA la mesa 2.1 cm", "gira...")
hasta "MESA EN SU SITIO", y sirve la imagen anotada en http://<robot>:5001 (--vista 0 para no servirla):
  verde = donde deberia estar la mesa, rojo = donde la mide, amarillo = lo que ve la camara del tablero.

OJO: la posicion depende de la pose de la camara (--camara). Antes de la calibracion del Hito 2 la nominal se
equivoca en centimetros (en el gemelo con la camara del equipo anterior: 5 cm). Pre-calibracion del Hito 1:
  --ajustar-plano   la mesa tiene que salir horizontal y a su altura: corrige la inclinacion y la altura de la
                    camara (con --imu usa la inclinacion del torso de rt/lowstate; sin ella supone el torso derecho)
  --regla D [LAT [GIRO]]  d medida con la regla (pecho -> borde cercano, cm), y si se mide, el desplazamiento
                    lateral del centro de la mesa (cm, + = a la izquierda del robot) y su giro (grados): corrige x, y
                    y el giro de la camara. Guarda datos/camara_provisional.json (--camara provisional la usa;
                  ./desplegar.sh --traer la trae a la laptop).
    ./ejecutar.sh herramientas/medir_mesa.py --imu robot --ajustar-plano --regla 20.0 0 0

Guarda en datos/mesa_<fecha>/: medida.json y vista.png.
"""
import argparse
import http.server
import json
import math
import os
import socketserver
import sys
import threading
import time
from dataclasses import asdict

import cv2
import numpy as np

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, RAIZ)
from reto import config, mesa  # noqa: E402


def proyectar(p_torso, R, t, meta):
    fx, fy, cx, cy = mesa.intrinsecos(meta)
    pc = (np.asarray(p_torso, float) - t) @ R
    z = np.maximum(pc[:, 2], 1e-6)
    return np.stack([fx * pc[:, 0] / z + cx, fy * pc[:, 1] / z + cy], axis=1), pc[:, 2] > 0.05


def contorno_mesa(cfg, centro, yaw_deg, z):
    """Esquinas del tablero (torso) para una mesa con ese centro y giro, a la altura z."""
    m = cfg["escena"]["mesa"]
    hx, hy = m["largo_x"] / 2, m["ancho_y"] / 2
    a = math.radians(yaw_deg)
    Rz = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
    pts = np.array([[-hx, -hy], [hx, -hy], [hx, hy], [-hx, hy]]) @ Rz.T + np.asarray(centro)
    return np.column_stack([pts, np.full(4, z)])


def dibujar(f, med, cfg, R, t, lineas):
    img = f.color.copy()
    meta = f.meta
    z = med.z_mesa_torso if med.ok or not math.isnan(med.z_mesa_torso) else \
        cfg["escena"]["mesa"]["alto"] - cfg["cinematica"]["altura_pelvis"]

    def poli(P, col, grosor=2):
        uv, ok = proyectar(P, R, t, meta)
        if ok.all():
            cv2.polylines(img, [np.round(uv).astype(np.int32)], True, col, grosor, cv2.LINE_AA)

    e = mesa.esperada(cfg)
    poli(contorno_mesa(cfg, e["centro"], 0.0, z), (0, 200, 0), 2)
    if med.ok:
        poli(contorno_mesa(cfg, med.centro, med.yaw_deg, z), (0, 0, 255), 2)
    # Bandejas: donde tienen que ir (PDF §4: 12 x 12 cm, centro a 30 cm de la linea media), en verde fino
    lado = cfg["escena"]["bandeja"]["lado"] / 2
    for letra, (bx, by) in mesa.bandejas(cfg).items():
        cuad = np.array([[bx - lado, by - lado, z], [bx + lado, by - lado, z], [bx + lado, by + lado, z],
                         [bx - lado, by + lado, z]])
        poli(cuad, (0, 200, 0), 1)
        uv, ok = proyectar(np.array([[bx, by, z]]), R, t, meta)
        if ok.all():
            cv2.putText(img, letra, tuple(int(v) for v in uv[0]), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 200, 0), 2)
    if len(med.huella_imagen) == 4:
        poli(np.column_stack([np.array(med.huella_imagen), np.full(4, z)]), (0, 220, 220), 1)
    for i, (c, esq) in mesa.detectar_aruco(f.color, cfg["escena"]["aruco"]["diccionario"]).items():
        cv2.polylines(img, [np.round(esq).astype(np.int32)], True, (255, 120, 0), 2)
        cv2.putText(img, str(i), tuple(int(v) for v in c), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 120, 0), 2)
    for k, txt in enumerate(lineas):
        cv2.putText(img, txt, (8, 20 + 20 * k), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(img, txt, (8, 20 + 20 * k), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
    return img


class Vista:
    """La ultima imagen anotada por HTTP (MJPEG): http://<maquina>:<puerto>."""

    def __init__(self, puerto, refresco_ms=500):
        self.jpg, self.cond = None, threading.Condition()
        vista = self

        class H(http.server.BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def _enviar(self, codigo, tipo, cuerpo):
                self.send_response(codigo)
                self.send_header("Content-Type", tipo)
                self.send_header("Content-Length", str(len(cuerpo)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(cuerpo)

            def do_GET(self):
                # La raiz es un HTML que recarga /ultima.jpg cada 0.5 s (funciona en cualquier navegador);
                # /flujo es el MJPEG por si se quiere en otro visor
                if self.path in ("/", "/index.html"):
                    html = (b"<!doctype html><meta charset='utf-8'><title>medir_mesa</title>"
                            b"<body style='margin:0;background:#222;color:#ccc;font-family:sans-serif'>"
                            b"<img id='i' style='max-width:100%;display:block;margin:auto'>"
                            b"<p id='e' style='text-align:center'>esperando la primera medida...</p><script>"
                            b"const i=document.getElementById('i'),e=document.getElementById('e');"
                            b"function otra(){i.src='/ultima.jpg?'+Date.now();}"
                            b"i.onload=()=>{e.textContent='';setTimeout(otra,REFRESCO);};"
                            b"i.onerror=()=>{e.textContent='sin imagen (medir_mesa corriendo?)';setTimeout(otra,1000);};"
                            b"otra();</script></body>").replace(b"REFRESCO", str(int(refresco_ms)).encode())
                    self._enviar(200, "text/html; charset=utf-8", html)
                    return
                if self.path.startswith("/ultima.jpg"):
                    with vista.cond:
                        jpg = vista.jpg
                    if jpg is None:
                        self.send_error(503)
                    else:
                        self._enviar(200, "image/jpeg", jpg)
                    return
                if self.path != "/flujo":
                    self.send_error(404)
                    return
                self.send_response(200)
                self.send_header("Cache-Control", "no-cache")
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=f")
                self.end_headers()
                # cada imagen se cierra con el separador en cuanto se manda (Firefox no la pinta hasta verlo)
                # y al conectar se manda la ultima sin esperar a la siguiente medida
                try:
                    self.wfile.write(b"--f\r\n")
                    ultimo = None
                    while True:
                        with vista.cond:
                            if vista.jpg is ultimo:
                                vista.cond.wait(2.0)
                            jpg = vista.jpg
                        if jpg is None or jpg is ultimo:
                            continue
                        ultimo = jpg
                        self.wfile.write(b"Content-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(jpg)
                                         + jpg + b"\r\n--f\r\n")
                        self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError):
                    return

        socketserver.ThreadingTCPServer.allow_reuse_address = True
        self.srv = socketserver.ThreadingTCPServer(("0.0.0.0", puerto), H)
        self.srv.daemon_threads = True
        threading.Thread(target=self.srv.serve_forever, daemon=True).start()

    def poner(self, img):
        ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 80])
        if ok:
            with self.cond:
                self.jpg = buf.tobytes()
                self.cond.notify_all()


def leer(fuente, n, timeout_s=10.0):
    fs, t0 = [], time.time()
    while len(fs) < n and time.time() - t0 < timeout_s:
        try:
            f = fuente.siguiente()
        except OSError:                    # servidor de camara parado o reiniciandose: esperar y reconectar
            if hasattr(fuente, "reiniciar"):
                fuente.reiniciar()
            time.sleep(0.5)
            continue
        if f is not None:
            fs.append(f)
    return fs


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dataset", help="carpeta de un dataset grabado (si no, la camara en vivo)")
    ap.add_argument("--puerto", type=int, default=None, help="puerto del servidor de camara (por defecto el de config)")
    ap.add_argument("--n", type=int, default=10, help="fotogramas por medida")
    ap.add_argument("--camara", choices=mesa.POSES, default="nominal",
                    help="pose de la camara en el torso (hasta la calibracion del Hito 2)")
    ap.add_argument("--vivo", action="store_true", help="medir sin parar e indicar como colocar la mesa")
    ap.add_argument("--vista", type=int, default=5001, help="--vivo: puerto HTTP de la imagen anotada (0 = no)")
    ap.add_argument("--tol-cm", type=float, default=1.0)
    ap.add_argument("--tol-deg", type=float, default=1.0)
    ap.add_argument("--salida", help="carpeta de salida (por defecto datos/mesa_<fecha>)")
    ap.add_argument("--imu", choices=("sim", "robot"), help="leer la inclinacion del torso de rt/lowstate")
    ap.add_argument("--dominio", type=int, help="--imu sim: dominio DDS del gemelo")
    ap.add_argument("--inclinacion", type=float, nargs=2, metavar=("ROLL", "PITCH"),
                    help="inclinacion del torso en grados, a mano (sin DDS: p. ej. desde la laptop por tunel)")
    ap.add_argument("--altura-pelvis", type=float, metavar="M",
                    help="altura de la pelvis de ESTA postura (altura_pelvis.py); por defecto la de config")
    ap.add_argument("--ajustar-plano", action="store_true", help="corregir inclinacion y altura de la camara")
    ap.add_argument("--regla", type=float, nargs="+", metavar="CM",
                    help="d [lateral [giro]] medidos a mano: corrige la camara y guarda la pose provisional")
    args = ap.parse_args()

    cfg = config.cargar()
    if args.altura_pelvis:
        print(f"Altura de la pelvis {args.altura_pelvis:.3f} m (config: {cfg['cinematica']['altura_pelvis']})")
        cfg["cinematica"]["altura_pelvis"] = args.altura_pelvis
    R, t = mesa.pose_camara(cfg, args.camara)
    if args.dataset:
        from reto.camara import FuenteDataset
        fuente = FuenteDataset(args.dataset)
    else:
        from reto.camara import FuenteServidor
        fuente = FuenteServidor(args.puerto or cfg["camara"]["puerto"])
    e = mesa.esperada(cfg)
    print(f"Camara {args.camara}: en el torso {np.round(t, 3)}. Mesa esperada: borde a x = {e['x_borde']:.3f} "
          f"(d = {e['d'] * 100:.1f} cm del pecho), centrada y recta.", flush=True)

    roll_t = pitch_t = 0.0
    if args.inclinacion:
        roll_t, pitch_t = (math.radians(v) for v in args.inclinacion)
    elif args.imu:
        from reto.robot import LectorRobot
        lr = LectorRobot(args.imu, args.dominio)
        e0 = lr.esperar(5.0)
        if e0 is None:
            print("Sin rt/lowstate: no se lee la inclinacion del torso")
            return 1
        rs, ps = [], []
        t_fin = time.time() + 1.0
        while time.time() < t_fin:
            e1 = lr.estado()
            rs.append(e1.imu.roll)
            ps.append(e1.imu.pitch)
            time.sleep(0.02)
        roll_t, pitch_t = float(np.mean(rs)), float(np.mean(ps))
        print(f"Torso (IMU, media 1 s): roll {math.degrees(roll_t):+.2f}, pitch {math.degrees(pitch_t):+.2f} grados")
    if not (args.imu or args.inclinacion) and (args.ajustar_plano or args.regla):
        print("AVISO: sin --imu se supone el torso derecho (roll = pitch = 0) al ajustar con el plano")

    if not args.vivo:
        fs = leer(fuente, args.n)
        med = mesa.medir(fs, cfg, R, t)
        pasos = [("inicial (" + args.camara + ")", med)]
        if med.ok and (args.ajustar_plano or args.regla):
            R, t = mesa.corregir_con_plano(R, t, med, cfg, roll_t, pitch_t)
            med = mesa.medir(fs, cfg, R, t)
            pasos.append(("ajustada con el plano", med))
        if med.ok and args.regla:
            r = list(args.regla) + [None] * (3 - len(args.regla))
            for _ in range(2):                    # la correccion es aproximada con giro: una segunda pasada converge
                R, t = mesa.corregir_con_regla(R, t, med, r[0] / 100, None if r[1] is None else r[1] / 100, r[2])
                med = mesa.medir(fs, cfg, R, t)
            pasos.append(("ajustada con la regla", med))
            prov = {"fecha": time.strftime("%Y-%m-%d %H:%M"), "origen": "medir_mesa.py --regla (Hito 1)",
                    "partida": args.camara, "regla_cm_cm_grados": args.regla,
                    "torso_roll_pitch_deg": [math.degrees(roll_t), math.degrees(pitch_t)],
                    "R": R.tolist(), "t": t.tolist(),
                    "nota": "provisional hasta la calibracion camara-torso del Hito 2"}
            ruta = os.path.join(config.DATOS, mesa.CAMARA_PROVISIONAL)
            with open(ruta, "w", encoding="utf-8") as fj:
                json.dump(prov, fj, indent=1)
            print(f"Pose provisional de la camara guardada en {ruta}: t = {np.round(t, 4)}, eje optico "
                  f"{math.degrees(math.asin(-R[2, 2])):.2f} grados bajo la horizontal del torso")
        if len(pasos) > 1:
            for nombre, mm in pasos:
                print(f"  [{nombre}] {mm.texto()}")
        lineas, bien = mesa.instrucciones(med, cfg, args.tol_cm, args.tol_deg)
        print(med.texto())
        for li in lineas:
            print("  " + li)
        if med.ok and med.huella_imagen:
            xs = [p[0] for p in med.huella_imagen]
            print(f"  la camara ve el tablero desde x = {min(xs):.3f} hasta x = {max(xs):.3f} (torso), a "
                  f"{med.prof_rango_m[0]:.2f}-{med.prof_rango_m[1]:.2f} m; profundidad valida {med.validos * 100:.0f} %, "
                  f"ruido del plano {med.plano_residuo_mm:.1f} mm")
        sim = str(fs[0].meta.get("origen", "")).startswith("gemelo") if fs else False
        salida = args.salida or os.path.join(config.DATOS, "mesa_" + time.strftime("%Y%m%d_%H%M%S")
                                             + ("_sim" if sim else ""))
        os.makedirs(salida, exist_ok=True)
        with open(os.path.join(salida, "medida.json"), "w", encoding="utf-8") as fj:
            json.dump({"camara": args.camara, "camara_torso_R": R.tolist(), "camara_torso_t": t.tolist(), "esperada": e,
                       "pasos": [(nm, mm.texto()) for nm, mm in pasos],
                       "en_su_sitio": bien, "instrucciones": lineas,
                       "fuente": args.dataset or "en vivo", **asdict(med)}, fj, indent=1, ensure_ascii=False,
                      default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))
        if fs:
            cv2.imwrite(os.path.join(salida, "vista.png"), dibujar(fs[-1], med, cfg, R, t, lineas))
        print(f"Guardado en {salida}")
        return 0 if med.ok else 1

    vista = Vista(args.vista) if args.vista else None
    if vista:
        print(f"Imagen anotada en http://<esta maquina>:{args.vista} (verde = objetivo, rojo = medida)", flush=True)
    print("Ctrl+C para terminar.\n", flush=True)
    try:
        while True:
            fs = leer(fuente, max(3, args.n // 2), 5.0)
            if not fs:
                print("\rsin fotogramas de la camara...\033[K", end="", flush=True)
                continue
            med = mesa.medir(fs, cfg, R, t)
            lineas, bien = mesa.instrucciones(med, cfg, args.tol_cm, args.tol_deg)
            print("\r" + (" | ".join(lineas))[:160] + "\033[K", end="", flush=True)
            if vista:
                resumen = (f"d {med.d * 100:.1f} cm  lateral {med.lateral * 100:+.1f} cm  giro {med.yaw_deg:+.1f}  "
                           f"({med.metodo})") if med.ok else "sin medida"
                vista.poner(dibujar(fs[-1], med, cfg, R, t, [resumen] + [li[:75] for li in lineas]))
    except KeyboardInterrupt:
        print()
    return 0


if __name__ == "__main__":
    sys.exit(main())
