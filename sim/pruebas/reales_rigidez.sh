#!/usr/bin/env bash
# kp brazos 120/60 + bandejas reales (alto por color): nivel 1 (d7) y nivel 2 (d8) en el gemelo
cd "$(dirname "$0")/../.."; S=sim/pruebas/salida; rm -f $S/lote_1_d7.txt $S/lote_2_d8.txt $S/reales/FIN_rigidez
sim/pruebas/lote.sh 1 7 - 1 2 &
sleep 30; sim/pruebas/lote.sh 2 8 - 1201 1202 1203 1204 &
wait; echo FIN > $S/reales/FIN_rigidez
