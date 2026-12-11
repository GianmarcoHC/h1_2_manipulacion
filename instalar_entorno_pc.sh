#!/usr/bin/env bash
# Instala en .deps/ las librerias de requisitos_pc.txt, aisladas del python del sistema.
# Solo laptop. Tarda unos minutos (descarga ~400 MB). Se puede repetir: completa lo que falte.
set -e
cd "$(dirname "$0")"
python3 -m pip install --target .deps --upgrade -r requisitos_pc.txt
./pc.sh herramientas/comprobar_entorno.py
