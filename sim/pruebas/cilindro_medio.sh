#!/usr/bin/env bash
# Cilindro (se gira en la mano) y cubo con la suelta nueva del banco; 2 a la vez (el gemelo corre en paralelo).
set -u
R=$(cd "$(dirname "$0")/../.." && pwd); cd "$R"
O=$R/sim/pruebas/salida/cilindro_medio; mkdir -p "$O"; rm -f "$O/FIN" "$O/resultados.txt"
declare -A V=(
  [cil_actual]="cilindro|"
  [cil_fuerza]="cilindro|cilindro.fuerza_gf=250:250:250:250:400:400"
  [cil_bajo_fuerza]="cilindro|cilindro.dz=-0.01,cilindro.fuerza_gf=250:250:250:250:400:400"
  [cil_alfa45_fuerza]="cilindro|cilindro.alfa=45,cilindro.fuerza_gf=250:250:250:250:400:400"
  [cil_medio]="cilindro|cilindro.dz=0.01,cilindro.fuerza_gf=250:250:250:250:400:400"
  [cil_medio_dh1]="cilindro|cilindro.dz=0.01,cilindro.dh=0.01,cilindro.fuerza_gf=250:250:250:250:400:400"
)
corre() { local n=$1 s=$2; local obj=${V[$n]%%|*} ag=${V[$n]#*|}
  local r; r=$(timeout 900 ./pc.sh sim/pruebas/banco_ciclo.py "$s" --lados izquierda --objetos "$obj" --friccion 0.5 \
      ${ag:+--agarre "$ag"} 2>&1 | grep "semilla" | tail -1)
  echo "$n | $r" >> "$O/resultados.txt"; }
for n in cil_medio cil_medio_dh1; do
  for par in "1 2" "3 4"; do for s in $par; do corre "$n" "$s" & done; wait; done
done
echo FIN > "$O/FIN"
