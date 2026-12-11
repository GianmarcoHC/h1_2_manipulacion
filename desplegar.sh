#!/usr/bin/env bash
# Copia el reto de la laptop al robot (o trae los datos del robot).
#   ./desplegar.sh            codigo, config y modelo -> ~/retos_Pastor_Humpiri/manipulacion/ del robot
#   ./desplegar.sh --traer    datos/ del robot -> datos/ de la laptop
# La configuracion se escribe en la laptop y se despliega; el robot solo graba en datos/.
# No copia: .deps (librerias de la laptop), .venv (entorno del robot), datos, .git, el modelo del
# simulador ni los PDF.
source "$(dirname "$0")/comun.sh"
set -e
en_robot && { echo "Esto se lanza desde la laptop, no en el robot."; exit 1; }
if [ "${1:-}" = "--traer" ]; then
    rsync -av "$ROBOT_SSH:$RETO_ROBOT_REL/datos/" "$RETO_PC/datos/"
    exit 0
fi
"$RETO_PC/pc.sh" -c "from reto import config; config.exportar_json()"   # copia JSON para el robot sin pyyaml
ssh "$ROBOT_SSH" "mkdir -p $RETO_ROBOT_REL/datos"
rsync -av --delete \
    --exclude .deps --exclude .venv --exclude datos --exclude .git --exclude __pycache__ \
    --exclude modelo/h1_2_unitree_mujoco --exclude sim --exclude '*.pdf' \
    "$RETO_PC/" "$ROBOT_SSH:$RETO_ROBOT_REL/"
echo "Desplegado en $ROBOT_SSH:~/$RETO_ROBOT_REL"
