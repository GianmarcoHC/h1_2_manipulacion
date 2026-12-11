#!/usr/bin/env bash
# Gemelo, nivel 2 con el prisma cogido mas alto (dz 0.03): por que la mano "toca algo" al bajar sobre el prisma tumbado
cd "$(dirname "$0")/../.."; S=sim/pruebas/salida; rm -f $S/lote_2_d8.txt $S/lote_2_d9.txt $S/reales/FIN_prisma
sim/pruebas/lote.sh 2 8 sim/pruebas/prisma_alto.yaml 601 602 603 604 &
sleep 30; sim/pruebas/lote.sh 2 9 sim/pruebas/prisma_alto.yaml 605 606 607 608 &
wait; echo FIN > $S/reales/FIN_prisma
