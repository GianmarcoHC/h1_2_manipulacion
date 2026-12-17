#!/usr/bin/env bash
# Prueba en el aire (gemelo, dominio 7) tras los cambios del 13 dic: prisma DE PIE y cubo (subida sin girar la muneca).
cd "$(dirname "$0")/../.."; S=sim/pruebas/salida/aire13; mkdir -p $S; rm -f $S/FIN; : > $S/resultados.txt
printf '\n\n\n\n\n\n\n\n\n\n' > $S/enters.txt
for n in prisma cubo; do
  ENTRADA=$S/enters.txt OBJ=$n AGARGS="--en-el-aire --mano izquierda" sim/pruebas/tirada.sh agarre 1 7 > $S/$n.txt 2>&1
  cp sim/pruebas/salida/d7/programa.log $S/${n}_programa.log
  echo "$n: $(grep -E 'EN EL AIRE|plan |FALLO|PREFORMA' $S/${n}_programa.log | head -5 | tr '\n' ' ')" >> $S/resultados.txt
done
echo FIN > $S/FIN
