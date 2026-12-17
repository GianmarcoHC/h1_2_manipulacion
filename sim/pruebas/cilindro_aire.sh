#!/usr/bin/env bash
# nivel2.py --probar-agarre cilindro --en-el-aire en el gemelo (dominio 7): de pie y ECHADO (eje a 0 y a 90 grados).
# Comprueba que el brazo llega a la pose de agarre (palma abajo) en el aire, como la prueba que se hara en el robot.
cd "$(dirname "$0")/../.."; S=sim/pruebas/salida/aire; mkdir -p $S; rm -f $S/FIN; : > $S/resultados.txt
printf '\n\n\n\n\n\n\n\n\n\n' > $S/enters.txt
for v in "pie|" "echado_0|--echado --giro 0" "echado_90|--echado --giro 90"; do
  n=${v%%|*}; g=${v#*|}
  ENTRADA=$S/enters.txt OBJ=cilindro AGARGS="--en-el-aire --mano izquierda $g" sim/pruebas/tirada.sh agarre 1 7 > $S/$n.txt 2>&1
  cp sim/pruebas/salida/d7/programa.log $S/${n}_programa.log
  echo "$n: $(grep -E 'EN EL AIRE|sin plan|FALLO|plan ' $S/${n}_programa.log | head -6 | tr '\n' ' ')" >> $S/resultados.txt
done
echo FIN > $S/FIN
