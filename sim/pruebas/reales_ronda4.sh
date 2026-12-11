#!/usr/bin/env bash
# Gemelo con la configuracion final de los objetos reales: nivel 2 (dom 8) y nivel 3 (dom 9), una tirada a la vez por dominio
cd "$(dirname "$0")/../.."; S=sim/pruebas/salida; rm -f $S/lote_2_d8.txt $S/lote_3_d9.txt $S/reales/FIN_ronda4
sim/pruebas/lote.sh 2 8 - 701 702 703 704 705 706 &
sleep 30; sim/pruebas/lote.sh 3 9 sim/pruebas/nivel3.yaml 701 702 703 704 &
wait; echo FIN > $S/reales/FIN_ronda4
