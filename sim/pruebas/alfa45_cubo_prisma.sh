#!/usr/bin/env bash
set -u
R=$(cd "$(dirname "$0")/../.." && pwd); cd "$R"
O=$R/sim/pruebas/salida/alfa45_cubo_prisma; mkdir -p "$O"; rm -f "$O/FIN" "$O/resultados.txt"
corre() { local n=$1 s=$2 obj=$3 ag=$4
  local r; r=$(BANCO_TRAZA=1 timeout 900 ./pc.sh sim/pruebas/banco_ciclo.py "$s" --lados izquierda --objetos "$obj" --friccion 0.5 \
      --agarre "$ag" 2>&1 | grep -E "semilla|\[transporte\]" | tr '\n' ' '); echo "$n | $r" >> "$O/resultados.txt"; }
for v in "cubo_alfa45|cubo|cubo.alfa=45" "prisma_alfa45|prisma|prisma.pie.alfa=45" "cubo_alfa30|cubo|cubo.alfa=30" "prisma_alfa30|prisma|prisma.pie.alfa=30"; do
  n=${v%%|*}; rest=${v#*|}; obj=${rest%%|*}; ag=${rest#*|}
  for par in "1 2" "3 4" "5 6" "7 8"; do for s in $par; do corre "$n" "$s" "$obj" "$ag" & done; wait; done
done
echo FIN > "$O/FIN"
