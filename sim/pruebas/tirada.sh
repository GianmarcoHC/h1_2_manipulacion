#!/usr/bin/env bash
# Una tirada completa en el gemelo, sin ventana: gemelo + camara virtual + arnes automatico + el programa del nivel.
#   sim/pruebas/tirada.sh NIVEL SEMILLA [DOMINIO] [EXTRA.yaml]
#   NIVEL: 1 (dianas), 2 (objetos), 3 (objetos, --nivel3, con el "instructor" moviendo un objeto), tapar, giro,
#          agarre (OBJ=esfera AGARGS='--agarre dz=0.01' : nivel2.py --probar-agarre)
#   EXTRA: un yaml que se mezcla con la config (RETO_CONFIG_EXTRA), p. ej. sim/pruebas/dos_manos.yaml
# Deja el registro en datos/nivelN_<fecha>_sim/ y en sim/pruebas/salida/ los logs de esta tirada.
set -u
NIVEL=$1; SEM=$2; DOM=${3:-7}; EXTRA=${4:-}
R=$(cd "$(dirname "$0")/../.." && pwd); cd "$R"
O=$R/sim/pruebas/salida/d$DOM; mkdir -p "$O"
[ -n "$EXTRA" ] && export RETO_CONFIG_EXTRA=$(realpath "$EXTRA")
PCAM=$((5562 + DOM)); PCTL=$((5589 + DOM))
case $NIVEL in 1|tapar|giro|pausa|calib) ESC=dianas ;; calaltura) ESC=vacia ;; *) ESC=objetos ;; esac
IMPA="--imperfecciones ${IMP:-robot_real}"; MESA=${MESA:-"-7.5 0 0"}   # MESA="0 0 0": en su sitio (17 cm)
while ps -eo args | grep -v grep | grep -q "gemelo.py --dominio $DOM "; do sleep 2; done
./sim/gemelo.sh --dominio $DOM --sin-visor --escena $ESC --semilla $SEM $IMPA --mesa $MESA --mesa-despues --hz-lowstate 100 --sincrono 100 > $O/gemelo.log 2>&1 &
G=$!; sleep 10
./pc.sh camara_servidor.py --sim --gemelo --dominio $DOM --escena $ESC --semilla $SEM $IMPA --mesa $MESA --puerto $PCAM --fps-sim 3 > $O/camara.log 2>&1 &
C=$!; sleep 3
./pc.sh herramientas/arnes.py --sim --dominio $DOM --sincrono --hz 100 --operador-auto --auto-prestar 6000 > $O/arnes.log 2>&1 &
A=$!
for i in $(seq 1 900); do grep -q "PRESTADOS" $O/arnes.log && break; kill -0 $A 2>/dev/null || break; sleep 1; done
sleep 3
# Como en el robot: la mesa llega con el robot ya de pie y los brazos en la pose de espera
python3 -c "import socket,json; s=socket.socket(socket.AF_INET,socket.SOCK_DGRAM); s.settimeout(2); s.sendto(json.dumps({'poner_mesa':1}).encode(),('127.0.0.1',$PCTL)); print(s.recv(1000))" >> $O/gemelo.log 2>&1
sleep 3
: > $O/programa.log
case $NIVEL in
  1)     PROG="herramientas/nivel1.py --sim --dominio $DOM --camara calibracion --puerto-camara $PCAM" ;;
  calib) PROG="herramientas/calibrar_camara.py --sim --dominio $DOM --puerto-camara $PCAM --camara-inicial nominal" ;;
  pausa) PROG="herramientas/nivel1.py --sim --dominio $DOM --camara calibracion --puerto-camara $PCAM --pausa-arriba" ;;
  tapar|giro) PROG="herramientas/nivel1.py --sim --dominio $DOM --camara calibracion --puerto-camara $PCAM" ;;
  2)     PROG="herramientas/nivel2.py --sim --dominio $DOM --camara calibracion --puerto-camara $PCAM" ;;
  3)     PROG="herramientas/nivel2.py --sim --dominio $DOM --camara calibracion --puerto-camara $PCAM --nivel3" ;;
  calaltura) PROG="herramientas/nivel2.py --sim --dominio $DOM --camara calibracion --puerto-camara $PCAM --calibrar-altura ${OBJ:-cubo} ${AGARGS:-}" ;;
  agarre) PROG="herramientas/nivel2.py --sim --dominio $DOM --camara calibracion --puerto-camara $PCAM --probar-agarre ${OBJ:-cubo} ${AGARGS:-}" ;;
esac
timeout 6000 ./pc.sh $PROG < ${ENTRADA:-/dev/null} > $O/programa.log 2>&1 &
P=$!
if [ "$NIVEL" = tapar ]; then      # tapar la camara al bajar a la segunda diana
  for i in $(seq 1 600); do grep -q "diana 1: bajando\|diana [0-9]: bajando.*" $O/programa.log && break; sleep 0.5; done; sleep 2
  python3 -c "import socket; s=socket.create_connection(('127.0.0.1',$PCAM)); s.sendall(b'T'); s.recv(100)"
elif [ "$NIVEL" = giro ]; then     # salto de 6 grados en la IMU (no debe parar: el giro se mide con la camara)
  for i in $(seq 1 600); do grep -q "diana 2: mano" $O/programa.log && break; sleep 0.5; done; sleep 3
  python3 -c "import socket,json; socket.socket(socket.AF_INET,socket.SOCK_DGRAM).sendto(json.dumps({'giro_imu_deg':6}).encode(),('127.0.0.1',$PCTL))"
elif [ "$NIVEL" = 3 ]; then        # el "instructor": a la primera TRANSPORTAR mueve otro objeto que aun no se toco
  python3 - "$O/programa.log" "$PCTL" <<'PY' &
import sys, time, re, json, socket, random, math
log, puerto = sys.argv[1], int(sys.argv[2]); random.seed(int(time.time()))
for _ in range(5000):
    t = open(log).read()
    if re.search(r"-> TRANSPORTAR \((\w+)\)", t):
        tocados = set(re.findall(r"vuelta \d+: (\w+) con la mano", t))
        cand = [n for n in ("cubo", "esfera", "cilindro", "prisma") if n not in tocados]
        if cand:
            n = random.choice(cand); a = random.uniform(0, 2 * math.pi)
            msg = {"mover_objeto": {"nombre": n, "dx": 0.07 * math.cos(a), "dy": 0.07 * math.sin(a), "giro_deg": 30}}
            socket.socket(socket.AF_INET, socket.SOCK_DGRAM).sendto(json.dumps(msg).encode(), ("127.0.0.1", puerto))
            print("INSTRUCTOR movio", n, flush=True)
        break
    time.sleep(1)
PY
fi
wait $P; echo "programa salio $?"
for i in $(seq 1 400); do kill -0 $A 2>/dev/null || break; sleep 1; done
kill $A 2>/dev/null; sleep 2; kill $C $G 2>/dev/null; sleep 3; kill -9 $C $G 2>/dev/null
d=$(grep -o "Registro en .*" $O/programa.log | tail -1 | sed "s|Registro en ||; s|$R/||"); echo "registro: $d"
