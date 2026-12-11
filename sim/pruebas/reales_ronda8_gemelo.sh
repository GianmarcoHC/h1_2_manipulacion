#!/usr/bin/env bash
# Gemelo, configuracion final + subida vigilada antes de abrir: nivel 2 (dom 8) y nivel 3 (dom 9)
cd "$(dirname "$0")/../.."; S=sim/pruebas/salida; rm -f $S/lote_2_d8.txt $S/lote_3_d9.txt $S/reales/FIN_ronda8
sim/pruebas/lote.sh 2 8 - 1101 1102 1103 1104 1105 1106 &
sleep 30; sim/pruebas/lote.sh 3 9 sim/pruebas/nivel3.yaml 1101 1102 1103 1104 &
wait; echo FIN > $S/reales/FIN_ronda8
