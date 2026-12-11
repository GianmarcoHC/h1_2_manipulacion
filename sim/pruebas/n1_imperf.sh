#!/usr/bin/env bash
# Nivel 1 en el gemelo con lo medido en el robot el 11 dic (robot_real_11dic) y la doble correccion del retraso
cd "$(dirname "$0")/../.."; S=sim/pruebas/salida; rm -f $S/reales/FIN_n1imp
IMP=robot_real_11dic sim/pruebas/lote.sh 1 7 - ${SEMILLAS:-1 2 4 5 6}
echo FIN > $S/reales/FIN_n1imp
