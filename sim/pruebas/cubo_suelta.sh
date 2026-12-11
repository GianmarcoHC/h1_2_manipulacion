#!/usr/bin/env bash
set -u
R=$(cd "$(dirname "$0")/../.." && pwd); cd "$R"
O=$R/sim/pruebas/salida/cubo_suelta; mkdir -p "$O"; rm -f "$O/FIN" "$O/resultados.txt"
corre() { local n=$1 s=$2 nv=$3 ag=$4
  local r; r=$(timeout 900 ./pc.sh sim/pruebas/banco_ciclo.py "$s" --lados izquierda --objetos cubo --friccion 0.5 \
      ${nv:+--nivel2 "$nv"} ${ag:+--agarre "$ag"} 2>&1 | grep "semilla" | tail -1); echo "$n | $r" >> "$O/resultados.txt"; }
for v in "contacto120|contacto_suelta_gf=120|" "holgura1cm||cubo.holgura_suelta=0.01,cubo.bajar_extra_m=0.0"; do
  n=${v%%|*}; rest=${v#*|}; nv=${rest%%|*}; ag=${rest#*|}
  for par in "1 2" "3 4"; do for s in $par; do corre "$n" "$s" "$nv" "$ag" & done; wait; done
done
echo FIN > "$O/FIN"
