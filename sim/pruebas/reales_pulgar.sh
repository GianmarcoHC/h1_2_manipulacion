#!/usr/bin/env bash
# 11 dic: la mano derecha solo sujeta el cilindro en el real. Su pulgar DOBLA (hasta ~400) aunque no gira: probar agarres
# de la derecha con el pulgar doblando (banco, rozamiento 0.5, el objeto en la bandeja C, semillas 1-8). Espera al barrido.
cd "$(dirname "$0")/../.."; S=sim/pruebas/salida/pulgar; mkdir -p $S; rm -f $S/FIN
until [ -f sim/pruebas/salida/asig2/FIN ]; do sleep 60; done
corre() { n=$1; o=$2; shift 2; for s in 1 2 3 4 5 6 7 8; do ./pc.sh sim/pruebas/banco_ciclo.py $s --friccion 0.5 --lados derecha --objetos $o --bandeja $o=C "$@" 2>&1 | grep semilla | sed "s/^/$n /"; done > $S/${n}_$o.txt; }
export -f corre; export S
for o in esfera cubo prisma; do
  echo "fijo $o"
  echo "p400 $o --pulgar-libre --agarre $o.der.cerrar=0:0:0:0:400:1000"
  echo "p0 $o --pulgar-libre --agarre $o.der.cerrar=0:0:0:0:0:1000"
done | xargs -P 5 -L 1 bash -c 'corre "$@"' _
touch $S/FIN
