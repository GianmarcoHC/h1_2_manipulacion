#!/usr/bin/env bash
# 11 dic: la ESFERA con la mano DERECHA no se sujeta en el robot real -> esfera a la izquierda. 12 asignaciones
# (A,B izquierda cerca/lejos; C,D derecha cerca/lejos), banco a rozamiento ${FRIC:-0.5}, semillas 1-8, 5 a la vez.
cd "$(dirname "$0")/../.."; S=sim/pruebas/salida/asig2${SUF:-}; mkdir -p $S; rm -f $S/FIN
lista() {
  for X in cubo prisma cilindro; do
    R=$(for o in cubo prisma cilindro; do [ $o != $X ] && echo $o; done | tr '\n' ' ')
    set -- $R; R1=$1; R2=$2
    for izq in "esfera=A,$X=B" "$X=A,esfera=B"; do
      for der in "$R1=C,$R2=D" "$R2=C,$R1=D"; do
        n=$(echo "$izq,$der" | sed 's/esfera/es/;s/cubo/cu/;s/prisma/pr/;s/cilindro/ci/;s/=//g;s/,/_/g')
        echo "$n $izq,$der"
      done
    done
  done
}
corre() { n=$1; b=$2; for s in 1 2 3 4 5 6 7 8; do ./pc.sh sim/pruebas/banco_ciclo.py $s --friccion ${FRIC:-0.5} --bandeja $b 2>&1 | grep semilla | sed "s/^/$n /"; done > $S/$n.txt; }
export -f corre; export S FRIC
lista | xargs -P 5 -L 1 bash -c 'corre "$0" "$1"'
touch $S/FIN
