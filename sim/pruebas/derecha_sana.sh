#!/usr/bin/env bash
# 12 dic: si el giro del pulgar derecho funcionara, la derecha usaria el agarre normal. Cada objeto con la derecha
# en C (cerca) y en D (lejos), banco rozamiento 0.5, semillas 1-8.
cd "$(dirname "$0")/../.."; S=sim/pruebas/salida/cadena12/sana; mkdir -p $S; rm -f $S/FIN
corre() { o=$1; b=$2; for s in 1 2 3 4 5 6 7 8; do ./pc.sh sim/pruebas/banco_ciclo.py $s --friccion 0.5 --lados derecha --objetos $o --bandeja $o=$b --derecha-sana 2>&1 | grep semilla | sed "s/^/sana_$o$b /"; done > $S/${o}_$b.txt; }
export -f corre; export S
for o in esfera cubo prisma cilindro; do for b in C D; do echo "$o $b"; done; done | xargs -P 4 -L 1 bash -c 'corre "$@"' _
touch $S/FIN
