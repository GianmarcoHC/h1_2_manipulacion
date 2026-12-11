#!/usr/bin/env bash
# Banco con los objetos REALES: prisma con tolerancia de giro +-30 y asignacion cruzada (cada objeto con la otra mano).
# Durable: setsid nohup sim/pruebas/reales_banco.sh &   -> sim/pruebas/salida/reales/*.txt
cd "$(dirname "$0")/../.."; D=sim/pruebas/salida/reales; mkdir -p $D
X=$PWD/sim/pruebas/asig_cruzada.yaml
{
for s in 1 2 3 4 5 6 7 8; do echo "prisma_psi $s"; echo "cruzada $s"; done
} | xargs -P 8 -L 1 bash -c '
  if [ "$0" = prisma_psi ]; then timeout 1800 ./pc.sh sim/pruebas/banco_ciclo.py $1 --objetos prisma --agarre prisma.psi_desvios=10:20:30 2>&1 | grep semilla > '$D'/prisma_psi_$1.txt
  else RETO_CONFIG_EXTRA='$X' timeout 1800 ./pc.sh sim/pruebas/banco_ciclo.py $1 2>&1 | grep semilla > '$D'/cruzada_$1.txt; fi'
echo FIN > $D/FIN_reales
