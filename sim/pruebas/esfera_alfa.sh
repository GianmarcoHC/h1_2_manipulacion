#!/usr/bin/env bash
# Confirmacion de la esfera (mano izquierda): alfa 40/45/50 (+ pulgar primero) x semillas 1-8 x rozamiento 0.5/1.0.
set -u
R=$(cd "$(dirname "$0")/../.." && pwd); cd "$R"
O=$R/sim/pruebas/salida/esfera_alfa; mkdir -p "$O"; rm -f "$O/FIN" "$O/resultados.txt"
declare -A V=(
  [alfa40]="esfera.alfa=40"
  [alfa45]="esfera.alfa=45"
  [alfa50]="esfera.alfa=50"
  [alfa45_pulgar]="esfera.alfa=45,esfera.fases_cierre=1000:1000:1000:1000:0:0"
)
corre() { local n=$1 s=$2 f=$3
  local r; r=$(timeout 900 ./pc.sh sim/pruebas/banco_ciclo.py "$s" --lados izquierda --objetos esfera --friccion "$f" \
      --agarre "${V[$n]}" 2>&1 | grep "semilla" | tail -1)
  echo "$n | f $f | $r" >> "$O/resultados.txt"; }
for n in alfa45 alfa40 alfa50 alfa45_pulgar; do
  for f in 0.5 1.0; do
    for s in 1 2 3 4; do corre "$n" "$s" "$f" & done; wait
    for s in 5 6 7 8; do corre "$n" "$s" "$f" & done; wait
  done
done
echo FIN > "$O/FIN"
