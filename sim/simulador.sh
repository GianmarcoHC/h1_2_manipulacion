#!/usr/bin/env bash
# Simulador del reto: unitree_mujoco (C++) con la escena del reto (mesa, bandejas y objetos).
# Habla DDS igual que el robot (rt/lowcmd, rt/lowstate) en el dominio 1 sobre lo.
#   ./sim/simulador.sh
# Antes, si cambiaste config/reto.yaml:  ./pc.sh sim/generar_escena.py
#
# La "banda elastica" de unitree_mujoco hace de ARNES: tira del torso hacia arriba.
#   9            soltar / enganchar la banda
#   7 o flecha arriba   acortar la banda (sube el robot)
#   8 o flecha abajo    alargar la banda (baja el robot)
#   Retroceso    reiniciar la escena
# El simulador no es parte de este repositorio: es el binario compilado en ~/unitree_mujoco.
AQUI="$(cd "$(dirname "$0")" && pwd)"
BIN=${UNITREE_MUJOCO:-$HOME/unitree_mujoco/simulate/build/unitree_mujoco}
ESCENA="$AQUI/escena/escena_reto.xml"
[ -x "$BIN" ] || { echo "No esta el simulador en $BIN"; exit 1; }
[ -f "$ESCENA" ] || { echo "Falta $ESCENA: ./pc.sh sim/generar_escena.py"; exit 1; }
cd "$(dirname "$BIN")" && exec "$BIN" -r h1_2 -s "$ESCENA" -i "${DOMINIO_SIM:-1}" -n lo
