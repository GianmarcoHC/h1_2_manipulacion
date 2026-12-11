#!/usr/bin/env bash
# Bandejas reales (12.5 cm, bordes 4.5 cm) y masas medidas: nivel 2 en el gemelo
cd "$(dirname "$0")/../.."; S=sim/pruebas/salida; rm -f $S/lote_2_d8.txt $S/reales/FIN_bandejas
sim/pruebas/lote.sh 2 8 - 1201 1202 1203 1204
echo FIN > $S/reales/FIN_bandejas
