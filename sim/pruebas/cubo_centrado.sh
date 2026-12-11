#!/usr/bin/env bash
set -u
R=$(cd "$(dirname "$0")/../.." && pwd); cd "$R"
O=$R/sim/pruebas/salida/cubo_centrado; mkdir -p "$O"; rm -f "$O/FIN" "$O/resultados.txt"
corre() { local n=$1 s=$2 ag=$3
  local r; r=$(timeout 900 ./pc.sh sim/pruebas/banco_ciclo.py "$s" --lados izquierda --objetos cubo --friccion 0.5 \
      --agarre "$ag" 2>&1 | grep "semilla" | tail -1); echo "$n | $r" >> "$O/resultados.txt"; }
for v in "sin_corr_pulgar|cubo.corr_suelta=0:0,cubo.abrir=1000:1000:1000:1000:1000:1000" "sin_corr|cubo.corr_suelta=0:0"; do
  n=${v%%|*}; ag=${v#*|}
  for par in "1 2" "3 4" "5 6" "7 8"; do for s in $par; do corre "$n" "$s" "$ag" & done; wait; done
done
echo FIN > "$O/FIN"
