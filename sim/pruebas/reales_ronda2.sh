#!/usr/bin/env bash
# Ronda 2 con los objetos reales y la asignacion nueva: altura del agarre del prisma (banco) + nivel 2 y 3 en el gemelo
cd "$(dirname "$0")/../.."; S=sim/pruebas/salida; D=$S/reales
rm -f $S/lote_2_d8.txt $S/lote_2_d9.txt $S/lote_3_d10.txt $D/FIN_ronda2
sim/pruebas/lote.sh 2 8 - 601 602 603 604 &
sleep 30; sim/pruebas/lote.sh 2 9 - 605 606 607 608 &
sleep 30; sim/pruebas/lote.sh 3 10 sim/pruebas/nivel3.yaml 601 602 603 &
for dz in 0.01 0.02 0.03; do for s in 1 2 3 4; do echo "$dz $s"; done; done | xargs -P 6 -L 1 bash -c \
  'timeout 3600 ./pc.sh sim/pruebas/banco_ciclo.py $1 --objetos prisma --agarre prisma.dz=$0 2>&1 | grep semilla | sed "s/^/dz $0: /" > '$D'/prisma_dz$0_$1.txt'
wait; echo FIN > $D/FIN_ronda2
