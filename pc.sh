#!/usr/bin/env bash
# Ejecuta Python en la LAPTOP con las librerias del reto (.deps/) y el SDK de Unitree.
#   ./pc.sh herramientas/comprobar_entorno.py
#   ./pc.sh -m pytest tests/
source "$(dirname "$0")/comun.sh"
[ $# -gt 0 ] || { sed -n '2,4p' "$0"; exit 1; }
D="$RETO_PC/.deps"
[ -d "$D" ] || { echo "Falta $D: ./instalar_entorno_pc.sh"; exit 1; }
export PYTHONPATH="$RETO_PC:$D:$D/cmeel.prefix/lib/python3.10/site-packages:$HOME/unitree_sdk2_python"
cd "$RETO_PC" && exec python3 -u "$@"
