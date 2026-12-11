#!/usr/bin/env bash
# Banco, rozamiento 0.5 (PLA): asignacion actual (cubo con la derecha) frente a cubo con la IZQUIERDA (esfera a la derecha),
# esta con la fuerza de siempre y con mas fuerza en el cubo. 8 semillas, como mucho 5 a la vez (memoria: ~1.3 GB cada uno)
cd "$(dirname "$0")/../.."; D=sim/pruebas/salida/ronda3; mkdir -p $D; rm -f $D/*
X=$PWD/sim/pruebas/asig_cubo_izq.yaml
{
for s in 1 2 3 4 5 6 7 8; do
  echo "actual $s -"
  echo "cubo_izq $s $X"
  echo "cubo_izq_fuerte $s $X --agarre cubo.fuerza_gf=200:200:200:200:400:400"
done
} | xargs -P 5 -L 1 bash -c 'n=$0; s=$1; x=$2; shift 2; [ "$x" = - ] && x=; RETO_CONFIG_EXTRA=$x timeout 3600 ./pc.sh sim/pruebas/banco_ciclo.py $s --friccion 0.5 "$@" 2>&1 | grep "^semilla" | sed "s/^/$n /" > '$D'/${n}_$s.txt'
echo FIN > $D/FIN
