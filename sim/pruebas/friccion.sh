#!/usr/bin/env bash
# Sensibilidad al rozamiento (PLA impreso): el ciclo del banco con varias semillas. friccion.sh F SALIDA
R=$(cd "$(dirname "$0")/../.." && pwd); cd "$R"
for sd in 31 32 33 34 35 36 37 38; do timeout 1500 ./pc.sh sim/pruebas/banco_ciclo.py $sd --friccion $1 2>&1 | grep "^semilla"; done > $2
echo FIN >> $2
