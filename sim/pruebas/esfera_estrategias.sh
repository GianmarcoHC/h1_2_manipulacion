#!/usr/bin/env bash
# Estrategias de agarre de la esfera (mano izquierda) en el banco: variantes x semillas. FIN al terminar.
set -u
R=$(cd "$(dirname "$0")/../.." && pwd); cd "$R"
O=$R/sim/pruebas/salida/esfera; mkdir -p "$O"; rm -f "$O/FIN" "$O/resultados.txt"
declare -A V=(
  [base]=""
  [dz0]="esfera.dz=0.0"
  [dz-1]="esfera.dz=-0.01"
  [pulgar_primero]="esfera.fases_cierre=1000:1000:1000:1000:0:0"
  [dedos_primero]="esfera.fases_cierre=0:0:0:0:1000:0"
  [pulgar_primero_dz-1]="esfera.fases_cierre=1000:1000:1000:1000:0:0,esfera.dz=-0.01"
  [alfa45]="esfera.alfa=45"
)
corre() {   # nombre semilla
  local n=$1 s=$2
  local r; r=$(timeout 900 ./pc.sh sim/pruebas/banco_ciclo.py "$s" --lados izquierda --objetos esfera --friccion 0.5 \
      ${V[$n]:+--agarre "${V[$n]}"} 2>&1 | grep "semilla" | tail -1)
  echo "$n | $r" >> "$O/resultados.txt"
}
for n in "${!V[@]}"; do
  for s in 1 2; do corre "$n" "$s" & done; wait
  for s in 3 4; do corre "$n" "$s" & done; wait
done
echo FIN > "$O/FIN"
