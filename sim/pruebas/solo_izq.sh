#!/usr/bin/env bash
# Nivel 2 SOLO MANO IZQUIERDA (dos rondas con cambio de bandejas) en el gemelo, varias semillas, imperfecciones del robot
# real (11 dic). Resumen por tirada en sim/pruebas/salida/solo_izq/resumen.txt; FIN al terminar.
#   setsid nohup sim/pruebas/solo_izq.sh "1 2 3 4 5 6" 7 &
set -u
SEMILLAS=${1:-"1 2 3 4 5 6"}; DOM=${2:-7}
R=$(cd "$(dirname "$0")/../.." && pwd); cd "$R"
O=$R/sim/pruebas/salida/solo_izq; mkdir -p "$O"; rm -f "$O/FIN"
for s in $SEMILLAS; do
  MESA=${MESA:-"0 0 0"} IMP=${IMP:-robot_real_11dic} sim/pruebas/tirada.sh 2 "$s" "$DOM" > "$O/tirada_$s.log" 2>&1
  cp sim/pruebas/salida/d$DOM/programa.log "$O/programa_$s.log"
  { echo "== semilla $s"; grep -E "RONDA|plan |SIN PLAN|AGARRADO|resultado|dejado|gemelo: |SUPERVISOR|PARADA|FALLO|retraso" "$O/programa_$s.log" | cut -c1-200; } >> "$O/resumen.txt"
done
echo FIN > "$O/FIN"
