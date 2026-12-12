#!/usr/bin/env bash
# Cilindro solo (mano izquierda, rozamiento 0.5, torso inclinado 5.7): de pie frente a ECHADO, varias variantes de agarre.
#   setsid nohup sim/pruebas/cilindro_echado.sh "1 2 3 4 5 6 7 8" &
# Resultados en sim/pruebas/salida/cilindro_echado/resultados.txt (una linea por variante y semilla); FIN al terminar.
set -u
SEMILLAS=${1:-"1 2 3 4 5 6 7 8"}; PAR=${PAR:-3}
R=$(cd "$(dirname "$0")/../.." && pwd); cd "$R"
O=$R/sim/pruebas/salida/cilindro_echado; mkdir -p "$O"; rm -f "$O/FIN" "$O/resultados.txt"
declare -A V=(
  [pie_actual]="|"
  [pie_alfa45]="|cilindro.alfa=45"
  [pie_bajo]="|cilindro.dz=-0.02"
  [pie_fuerte]="|cilindro.fuerza_gf=350:350:350:350:500:500"
  [echado_30]="--echado|"
  [echado_45]="--echado|cilindro.pie.alfa=45"
  [echado_bajo]="--echado|cilindro.pie.dz=-0.01"
  [echado_suave]="--echado|cilindro.pie.fuerza_gf=200:200:200:200:400:400"
)
corre() { local n=$1 s=$2; local fl=${V[$n]%%|*} ag=${V[$n]#*|}
  local r; r=$(timeout 900 ./pc.sh sim/pruebas/banco_ciclo.py "$s" --lados izquierda --objetos cilindro --friccion 0.5 \
      $fl ${ag:+--agarre "$ag"} 2>&1 | grep "semilla" | tail -1)
  echo "$n | ${r:-semilla $s cilindro: ERROR/tiempo}" >> "$O/resultados.txt"; }
for n in pie_actual echado_30 pie_alfa45 echado_45 pie_bajo echado_bajo pie_fuerte echado_suave; do
  k=0
  for s in $SEMILLAS; do corre "$n" "$s" & k=$((k+1)); if [ $k -ge "$PAR" ]; then wait; k=0; fi; done
  wait
done
echo FIN > "$O/FIN"
