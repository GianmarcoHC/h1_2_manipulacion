#!/usr/bin/env bash
# Ejecuta un programa del reto EN EL ROBOT, como usuario unitree y con el python correcto.
#   ./ejecutar.sh herramientas/comprobar_entorno.py
#   ./ejecutar.sh -m pytest tests/
# Desde la laptop se reenvia solo por SSH (antes ./desplegar.sh si cambiaste algo).
# Nunca con sudo: el DDS de Unitree no arranca como root.
source "$(dirname "$0")/comun.sh"
[ $# -gt 0 ] || { sed -n '2,6p' "$0"; exit 1; }
reenviar_al_robot "$@"
[ "$(id -u)" -ne 0 ] || { echo "No lo lances como root: el DDS no arranca con sudo."; exit 1; }
PY=$(python_robot)
echo "(python: $PY)" >&2
export PYTHONPATH="$RETO_ROBOT${PYTHONPATH:+:$PYTHONPATH}"
cd "$RETO_ROBOT" && exec "$PY" -u "$@"
