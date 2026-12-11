#!/usr/bin/env bash
# Entorno comun de los lanzadores del reto. Se carga con:  source "$(dirname "$0")/comun.sh"
# No lanza nada: fija rutas y variables, y define funciones.
#
# Dos sitios donde corre el codigo:
#   - LAPTOP (simulacion): ./pc.sh <script.py>        -> python con .deps/ (instalar_entorno_pc.sh)
#   - ROBOT  (PC del robot): ./ejecutar.sh <script.py> -> desde la laptop se reenvia solo por SSH y
#     ejecuta la copia que hay en el robot (antes: ./desplegar.sh).
# Patron tomado de ~/unitree_scripts/comun.sh (curso) y del repo del companero.

RETO_PC="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROBOT_SSH=${ROBOT_SSH:-unitree@192.168.0.143}          # Wi-Fi UTEC_H1_2; por cable: unitree@192.168.123.164
ROBOT_HOST=unitree-h1-2-pc4                            # hostname del PC del robot
RETO_ROBOT_REL=${RETO_ROBOT_REL:-retos_Pastor_Humpiri/manipulacion}   # carpeta propia en el robot (nunca ~/robotics40)
RETO_ROBOT=/home/unitree/$RETO_ROBOT_REL

en_robot() { [ "$(hostname)" = "$ROBOT_HOST" ]; }

# Desde la laptop: reenvia ESTE lanzador al robot por SSH, con los mismos argumentos, y termina.
reenviar_al_robot() {
    en_robot && return 0
    local yo rel args=""
    yo="$(cd "$(dirname "$0")" && pwd)/$(basename "$0")"
    rel="${yo#"$RETO_PC"/}"
    for a in "$@"; do args+=" $(printf '%q' "$a")"; done
    echo "(en el robot $ROBOT_SSH) ~/$RETO_ROBOT_REL/$rel$args" >&2
    exec ssh -t -o ConnectTimeout=10 -o ServerAliveInterval=5 -o ServerAliveCountMax=3 \
         "$ROBOT_SSH" "cd ~/$RETO_ROBOT_REL && ./$rel$args"
}

# Python del robot: el entorno propio si existe (instalar_entorno.sh); si no, el del curso
# (teleop_venv: SDK + pymodbus + pyrealsense2), que ya esta en el robot.
python_robot() {
    if [ -x "$RETO_ROBOT/.venv/bin/python" ]; then echo "$RETO_ROBOT/.venv/bin/python"
    else echo /home/unitree/teleop_venv/bin/python; fi
}

# ~/.local se cuela en cualquier python 3.10; el CYCLONEDDS_URI del .bashrc del robot es el del SLAM
export PYTHONNOUSERSITE=1
unset CYCLONEDDS_URI RMW_IMPLEMENTATION
