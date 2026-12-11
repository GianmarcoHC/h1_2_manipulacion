#!/usr/bin/env bash
# Cadena tras el apagado (11-12 dic). Cada paso deja su salida y un FIN en sim/pruebas/salida/cadena12/
cd "$(dirname "$0")/../.."; S=sim/pruebas/salida/cadena12; mkdir -p $S
# 1) nivel 1 con imperfecciones, semillas 5 y 6 (deteccion por otros dedos), dominio 7  ||  2) bench en paralelo
( IMP=robot_real_11dic sim/pruebas/lote.sh 1 7 - 5 6; cp sim/pruebas/salida/lote_1_d7.txt $S/n1imp_56.txt; touch $S/FIN_n1 ) &
corre() { n=$1; shift; for s in 1 2 3 4 5 6 7 8; do ./pc.sh sim/pruebas/banco_ciclo.py $s --friccion 0.5 --lados derecha "$@" 2>&1 | grep semilla | sed "s/^/$n /"; done > $S/b_$n.txt; }
export -f corre; export S
cat <<L | xargs -P 4 -L 1 bash -c 'corre "$@"' _
cil_base --objetos cilindro
cil_sub0 --objetos cilindro --agarre cilindro.der.subir_antes_de_abrir=0
cil_sub15 --objetos cilindro --agarre cilindro.der.subir_antes_de_abrir=0.015
cil_dl3 --objetos cilindro --agarre cilindro.der.dl=0.03
pri_base --objetos prisma --bandeja prisma=D,cubo=B
pri_desv --objetos prisma --bandeja prisma=D,cubo=B --agarre prisma.der.psi_desvios=10:20:30:45
pri_desv_alfa --objetos prisma --bandeja prisma=D,cubo=B --agarre prisma.der.psi_desvios=10:20:30:45,prisma.der.alfas=0:10:20:30
pri_C_desv --objetos prisma --bandeja prisma=C,cilindro=D --agarre prisma.der.psi_desvios=10:20:30:45
L
touch $S/FIN_banco
wait
# 3) Hito 2 en el gemelo con las imperfecciones: calibrar con los ArUco de la mano y luego nivel 1 con esa calibracion
IMP=robot_real_11dic timeout 2400 sim/pruebas/tirada.sh calib 3 7 > $S/calib.txt 2>&1
cp sim/pruebas/salida/d7/programa.log $S/calib_programa.log
IMP=robot_real_11dic sim/pruebas/lote.sh 1 7 - 1 3 4; cp sim/pruebas/salida/lote_1_d7.txt $S/n1_tras_calib.txt
touch $S/FIN
