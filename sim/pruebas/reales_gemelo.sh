#!/usr/bin/env bash
# Tiradas largas en el GEMELO con los objetos reales, todo en paralelo (durable: setsid nohup).
#   nivel 1 (dom 7), nivel 2 (dom 8 y 9), nivel 3 (dom 10), nivel 4 en el banco (prisma tumbado)
cd "$(dirname "$0")/../.."; S=sim/pruebas/salida; mkdir -p $S/reales
rm -f $S/lote_1_d7.txt $S/lote_2_d8.txt $S/lote_2_d9.txt $S/lote_3_d10.txt $S/reales/n4_*.txt
sim/pruebas/lote.sh 1 7 - 501 502 503 504 505 &
sleep 20; sim/pruebas/lote.sh 2 8 - 501 502 503 504 &
sleep 20; sim/pruebas/lote.sh 2 9 - 505 506 507 508 &
sleep 20; sim/pruebas/lote.sh 3 10 sim/pruebas/nivel3.yaml 501 502 503 &
for s in 1 2 3 4; do timeout 2400 ./pc.sh sim/pruebas/nivel4_banco.py $s 2>&1 | grep -v Warn | tail -6 > $S/reales/n4_$s.txt & done
wait; echo FIN > $S/reales/FIN_gemelo
