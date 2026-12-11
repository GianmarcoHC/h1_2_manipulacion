#!/usr/bin/env bash
set -u
R=$(cd "$(dirname "$0")/../.." && pwd); cd "$R"
O=$R/sim/pruebas/salida/cilindro_pulgar; mkdir -p "$O"; rm -f "$O/FIN" "$O/resultados.txt"
corre() { local n=$1 s=$2 ag=$3
  local r; r=$(timeout 900 ./pc.sh sim/pruebas/banco_ciclo.py "$s" --lados izquierda --objetos cilindro --friccion 0.5 \
      --agarre "$ag" 2>&1 | grep "semilla" | tail -1); echo "$n | $r" >> "$O/resultados.txt"; }
for v in "rot400|cilindro.preforma=1000:1000:1000:1000:1000:400,cilindro.cerrar=0:0:0:0:0:400,cilindro.abrir=1000:1000:1000:1000:1000:1000,cilindro.fuerza_gf=200:200:200:200:300:300" \
         "rot400_alfa45|cilindro.alfa=45,cilindro.preforma=1000:1000:1000:1000:1000:400,cilindro.cerrar=0:0:0:0:0:400,cilindro.abrir=1000:1000:1000:1000:1000:1000,cilindro.fuerza_gf=200:200:200:200:300:300"; do
  n=${v%%|*}; ag=${v#*|}
  for par in "1 2" "3 4"; do for s in $par; do corre "$n" "$s" "$ag" & done; wait; done
done
echo FIN > "$O/FIN"
