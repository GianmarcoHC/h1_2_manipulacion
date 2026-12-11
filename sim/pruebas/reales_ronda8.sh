#!/bin/bash
# Ronda 8: prisma con el lado largo hacia delante (semillas 1002-1005 del gemelo): desvios mayores y mano derecha
cd ~/unitree_scripts/reto_manipulacion
S=sim/pruebas/salida/ronda8
run() { n=$1; shift; for s in 1001 1002 1003 1004 1005 1006; do ./pc.sh sim/pruebas/banco_ciclo.py $s --objetos prisma "$@" 2>&1 | grep "semilla" | sed "s/^/$n: /"; done > $S/$n.txt; }
run actual --lados izquierda --friccion 0.5 &
run desv45 --lados izquierda --friccion 0.5 --agarre prisma.psi_desvios=10:20:30:40:45 &
run desv60 --lados izquierda --friccion 0.5 --agarre prisma.psi_desvios=10:20:30:40:50:60 &
run derecha --lados derecha --friccion 0.5 &
wait
touch $S/FIN
