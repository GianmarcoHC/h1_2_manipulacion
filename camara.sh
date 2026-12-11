#!/usr/bin/env bash
# Servidor de la camara del reto (camara_servidor.py) en segundo plano.
#   ./camara.sh              en el robot: la D435i (pide sudo). Desde la laptop se reenvia solo por SSH.
#   ./camara.sh sim          en la laptop: camara virtual de la estacion (sin sudo)
#   ./camara.sh sim --escena dianas --semilla 3     la misma escena que el gemelo
#   ./camara.sh estado       ¿esta corriendo? y un fotograma de prueba
#   ./camara.sh parar            (desde la laptop, la del robot: ./camara.sh parar robot)
#   ./camara.sh log
#   ./camara.sh usb          en el robot: ¿a que velocidad enumero la camara? (tiene que decir 5000 Mbps)
# Log en /tmp/reto_camara.log. Los clientes (usuario normal) leen con reto/camara.py en 127.0.0.1:5556.
# Antes en el robot: cerrar la camara del curso (~/robotics40/camara.sh parar) o la teleoperacion: la camara
# solo la puede abrir un programa a la vez.
source "$(dirname "$0")/comun.sh"
LOG=/tmp/reto_camara.log
PATRON="camara_servidor[.]py"
orden="${1:-}"
case "$orden" in
    sim)
        pkill -f "$PATRON" 2>/dev/null
        nohup "$RETO_PC/pc.sh" camara_servidor.py --sim "${@:2}" > $LOG 2>&1 &
        echo "camara virtual en marcha (log $LOG)" ;;
    ""|robot)
        reenviar_al_robot "$@"
        sudo -n true 2>/dev/null || sudo -v || exit 1     # sin pedir clave si el robot tiene NOPASSWD
        sudo pkill -f "$PATRON" 2>/dev/null
        PY=$(python_robot)
        sudo PYTHONNOUSERSITE=1 PYTHONPATH="$RETO_ROBOT" nohup "$PY" -u "$RETO_ROBOT/camara_servidor.py" --realsense > $LOG 2>&1 &
        sleep 4; tail -3 $LOG ;;
    parar)
        [ "${2:-}" = robot ] && reenviar_al_robot parar      # desde la laptop: ./camara.sh parar robot
        if en_robot; then sudo pkill -f "$PATRON"; else pkill -f "$PATRON"; fi && echo "parado" || echo "no estaba corriendo" ;;
    log)
        tail -20 $LOG ;;
    estado)
        if en_robot; then PY=$(python_robot); else PY="$RETO_PC/pc.sh"; fi
        pgrep -af "$PATRON" | grep -v pgrep || echo "no esta corriendo"
        cd "$RETO_PC" && PYTHONPATH="$RETO_PC" $PY -c "
from reto.camara import FuenteServidor
try:
    f = FuenteServidor(); x = f.siguiente()
    print('sin fotogramas' if x is None else f'fotograma {x.n}: {x.color.shape[1]}x{x.color.shape[0]}, profundidad valida {x.validos()*100:.0f} %, edad {x.edad()*1000:.0f} ms, origen {f.meta()[\"origen\"]}')
except OSError as e:
    print('no responde:', e)
" ;;
    usb)
        reenviar_al_robot "$@"
        for d in /sys/bus/usb/devices/*; do
            [ "$(cat $d/idVendor 2>/dev/null)" = 8086 ] && echo "$(basename $d): $(cat $d/product) a $(cat $d/speed) Mbps"
        done; true ;;
    *) sed -n '2,11p' "$0"; exit 1 ;;
esac
