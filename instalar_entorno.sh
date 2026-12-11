#!/usr/bin/env bash
# SIN PROBAR TODAVIA (revisar en el robot con un companero): crea el entorno propio
# ~/retos_Pastor_Humpiri/manipulacion/.venv en el PC del robot. Desde la laptop se reenvia solo por SSH;
# antes hay que haber desplegado (./desplegar.sh). Necesita internet en el robot (pypi).
# Mientras no exista, ejecutar.sh usa el python del curso (teleop_venv).
# Patron tomado del repo del companero (retos_capacitacion/manipulacion/instalar_entorno.sh):
# el PC del robot no tiene python3-venv con pip, asi que el pip lo pone el de teleop_venv.
source "$(dirname "$0")/comun.sh"
reenviar_al_robot "$@"
set -e
[ "$(id -u)" -ne 0 ] || { echo "Como usuario unitree, no con sudo."; exit 1; }
cd "$RETO_ROBOT"
SDK=""
for s in /home/unitree/pc2_offline/src/unitree_sdk2_python /home/unitree/unitree_sdk2_python; do
    [ -d "$s/unitree_sdk2py" ] && { SDK=$s; break; }
done
[ -n "$SDK" ] || { echo "No encuentro unitree_sdk2_python en el robot"; exit 1; }
if [ ! -x .venv/bin/pip ]; then
    rm -rf .venv
    python3 -m venv --without-pip .venv
    /home/unitree/teleop_venv/bin/python -m pip --python .venv/bin/python install pip
fi
.venv/bin/python -m pip install -r requisitos_robot.txt
SITE=$(.venv/bin/python -c 'import sysconfig; print(sysconfig.get_paths()["purelib"])')
echo "$SDK" > "$SITE/unitree_sdk2py_robot.pth"
.venv/bin/python herramientas/comprobar_entorno.py
