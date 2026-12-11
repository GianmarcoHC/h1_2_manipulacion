#!/usr/bin/env bash
# Agarres de los companeros frente a los nuestros (mano izquierda, banco, rozamiento 0.5, semillas 1-8), con la suelta
# por contacto (holgura_suelta 0). FIN al terminar.
set -u
R=$(cd "$(dirname "$0")/../.." && pwd); cd "$R"
O=$R/sim/pruebas/salida/companeros; mkdir -p "$O"; rm -f "$O/FIN" "$O/resultados.txt"
declare -A V=(
  [esfera_actual]="esfera|"
  [esfera_envolver_menique]="esfera|esfera.preforma=800:800:800:800:1000:0,esfera.fases_cierre=0:800:800:800:1000:0"
  [cubo_actual]="cubo|"
  [cubo_pinza]="cubo|cubo.cerrar=1000:1000:0:0:0:0"
  [prisma_actual]="prisma|"
  [prisma_pinza]="prisma|prisma.pie.cerrar=1000:1000:0:0:0:0"
  [cilindro_actual]="cilindro|"
  [cilindro_pinza]="cilindro|cilindro.cerrar=1000:1000:0:0:0:0"
)
corre() { local n=$1 s=$2; local obj=${V[$n]%%|*} ag=${V[$n]#*|}
  local r; r=$(timeout 900 ./pc.sh sim/pruebas/banco_ciclo.py "$s" --lados izquierda --objetos "$obj" --friccion 0.5 \
      ${ag:+--agarre "$ag"} 2>&1 | grep "semilla" | tail -1)
  echo "$n | $r" >> "$O/resultados.txt"; }
for n in esfera_actual esfera_envolver_menique cubo_actual cubo_pinza prisma_actual prisma_pinza cilindro_actual cilindro_pinza; do
  for s in 1 2 3 4; do corre "$n" "$s" & done; wait
  for s in 5 6 7 8; do corre "$n" "$s" & done; wait
done
echo FIN > "$O/FIN"
