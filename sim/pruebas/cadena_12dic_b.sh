#!/usr/bin/env bash
# Tras el prisma/cilindro del banco: cubo con preforma estrecha (banco) y tanda nueva del gemelo (semillas 7-12).
set -u
R=$(cd "$(dirname "$0")/../.." && pwd); cd "$R"
S=sim/pruebas/salida
until [ -f $S/alternativos2/FIN ]; do sleep 20; done
mkdir -p $S/cubo_estrecha; rm -f $S/cubo_estrecha/FIN $S/cubo_estrecha/resultados.txt
for s in 1 2 3 4; do
  ( r=$(timeout 900 ./pc.sh sim/pruebas/banco_ciclo.py $s --lados izquierda --objetos cubo --friccion 0.5 \
        --agarre cubo.preforma=650:650:650:650:1000:0 2>&1 | grep semilla | tail -1); echo "cubo_estrecha | $r" >> $S/cubo_estrecha/resultados.txt ) &
done; wait
echo FIN > $S/cubo_estrecha/FIN
mkdir -p $S/solo_izq_v1; mv $S/solo_izq/* $S/solo_izq_v1/ 2>/dev/null
sim/pruebas/solo_izq.sh "7 8 9 10 11 12" 7
