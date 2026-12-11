#!/usr/bin/env bash
# Varias tiradas seguidas en un dominio: sim/pruebas/lote.sh NIVEL DOMINIO EXTRA|- SEMILLAS...
# Escribe en sim/pruebas/salida/lote_<nivel>_d<dom>.txt una linea por tirada con su carpeta de registro.
R=$(cd "$(dirname "$0")/../.." && pwd); cd "$R"
NIVEL=$1; DOM=$2; EXTRA=$3; shift 3
L=sim/pruebas/salida/lote_${NIVEL}_d${DOM}.txt; mkdir -p sim/pruebas/salida; : > $L
for sd in "$@"; do
  [ "$EXTRA" = "-" ] && X="" || X=$EXTRA
  out=$(sim/pruebas/tirada.sh $NIVEL $sd $DOM $X 2>&1 | grep "registro:")
  echo "$NIVEL $sd ${out#registro: }" >> $L
done
echo "FIN" >> $L
