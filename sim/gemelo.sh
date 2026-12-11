#!/usr/bin/env bash
# Gemelo propio del H1-2 (fisica + arnes + DDS). Opciones: ./sim/gemelo.sh --help
#   ./sim/gemelo.sh                 con ventana, dominio 1 (cerrar antes unitree_mujoco si esta abierto)
#   ./sim/gemelo.sh --dominio 7     otro dominio
AQUI="$(cd "$(dirname "$0")/.." && pwd)"
exec "$AQUI/pc.sh" sim/gemelo/gemelo.py "$@"
