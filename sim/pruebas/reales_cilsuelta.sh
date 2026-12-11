#!/usr/bin/env bash
# 11 dic: el cilindro (8 cm, derecha) queda TUMBADO en su bandeja azul real (borde 4.5 cm). Variantes de la suelta.
cd "$(dirname "$0")/../.."; S=sim/pruebas/salida/cilsuelta; mkdir -p $S; rm -f $S/FIN
until [ -f sim/pruebas/salida/pulgar/FIN ]; do sleep 60; done
corre() { n=$1; shift; for s in 1 2 3 4 5 6 7 8; do ./pc.sh sim/pruebas/banco_ciclo.py $s --friccion 0.5 --lados derecha --objetos cilindro "$@" 2>&1 | grep semilla | sed "s/^/$n /"; done > $S/$n.txt; }
export -f corre; export S
cat <<L | xargs -P 5 -L 1 bash -c 'corre "$@"' _
base
sub0 --agarre cilindro.der.subir_antes_de_abrir=0
sub15 --agarre cilindro.der.subir_antes_de_abrir=0.015
sub0_dz1 --agarre cilindro.der.subir_antes_de_abrir=0,cilindro.der.dz=0.01
dl3 --agarre cilindro.der.dl=0.03
L
touch $S/FIN
