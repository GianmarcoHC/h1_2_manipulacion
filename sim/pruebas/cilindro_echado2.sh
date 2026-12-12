#!/usr/bin/env bash
# Cilindro solo (mano izquierda, rozamiento 0.5, torso inclinado 5.7): de pie frente a ECHADO, varias variantes de agarre.
#   setsid nohup sim/pruebas/cilindro_echado.sh "1 2 3 4 5 6 7 8" &
# Resultados en sim/pruebas/salida/cilindro_echado2/resultados.txt (una linea por variante y semilla); FIN al terminar.
set -u
SEMILLAS=${1:-"1 2 3 4 5 6 7 8"}; PAR=${PAR:-3}
R=$(cd "$(dirname "$0")/../.." && pwd); cd "$R"
O=$R/sim/pruebas/salida/cilindro_echado2; mkdir -p "$O"; rm -f "$O/FIN" "$O/resultados.txt"
declare -A V=(
  [echado_suave_amplio]="--echado|cilindro.pie.fuerza_gf=200:200:200:200:400:400,cilindro.pie.psi_desvios=10:20:30:40"
  [echado_150_amplio]="--echado|cilindro.pie.fuerza_gf=150:150:150:150:300:300,cilindro.pie.psi_desvios=10:20:30:40"
)
corre() { local n=$1 s=$2; local fl=${V[$n]%%|*} ag=${V[$n]#*|}
  local r; r=$(timeout 900 ./pc.sh sim/pruebas/banco_ciclo.py "$s" --lados izquierda --objetos cilindro --friccion 0.5 \
      $fl ${ag:+--agarre "$ag"} 2>&1 | grep "semilla" | tail -1)
  echo "$n | ${r:-semilla $s cilindro: ERROR/tiempo}" >> "$O/resultados.txt"; }
for n in echado_suave_amplio echado_150_amplio; do
  k=0
  for s in $SEMILLAS; do corre "$n" "$s" & k=$((k+1)); if [ $k -ge "$PAR" ]; then wait; k=0; fi; done
  wait
done
echo FIN > "$O/FIN"
