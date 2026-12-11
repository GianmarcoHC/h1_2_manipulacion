#!/usr/bin/env bash
# Repite las escenas con corte/peor resultado de la ronda 8 con la subida de reintento vigilada
cd "$(dirname "$0")/../.."; S=sim/pruebas/salida; rm -f $S/lote_2_d8.txt $S/lote_3_d9.txt $S/reales/FIN_ronda9
sim/pruebas/lote.sh 2 8 - 1103 1106 &
sleep 30; sim/pruebas/lote.sh 3 9 sim/pruebas/nivel3.yaml 1103 1101 &
wait; echo FIN > $S/reales/FIN_ronda9
