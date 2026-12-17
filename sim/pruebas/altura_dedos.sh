#!/usr/bin/env bash
# Robot 12 dic: agarre por la parte de ARRIBA (altura_dedos 0.55) y mano medio cerrada al bajar (cubo 800, cilindro y
# prisma de pie 750). Banco, mano izquierda, rozamiento 0.5. Resultados en sim/pruebas/salida/altura_dedos/.
set -u
SEMILLAS=${1:-"1 2 3 4 5 6 7 8"}; PAR=${PAR:-3}
R=$(cd "$(dirname "$0")/../.." && pwd); cd "$R"
O=$R/sim/pruebas/salida/altura_dedos; mkdir -p "$O"; rm -f "$O/FIN" "$O/resultados.txt"
corre() { local obj=$1 s=$2
  local r; r=$(timeout 900 ./pc.sh sim/pruebas/banco_ciclo.py "$s" --lados izquierda --objetos "$obj" --friccion 0.5 2>&1 \
      | grep "semilla" | tail -1)
  echo "$obj | ${r:-semilla $s $obj: ERROR/tiempo}" >> "$O/resultados.txt"; }
for obj in cubo prisma cilindro; do
  k=0
  for s in $SEMILLAS; do corre "$obj" "$s" & k=$((k+1)); if [ $k -ge "$PAR" ]; then wait; k=0; fi; done
  wait
done
echo FIN > "$O/FIN"
