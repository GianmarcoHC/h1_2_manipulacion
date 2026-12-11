#!/usr/bin/env bash
# Banco: la asignacion propuesta para los objetos reales (esfera A, prisma B izquierda; cilindro C, cubo D derecha)
cd "$(dirname "$0")/../.."; D=sim/pruebas/salida/reales; X=$PWD/sim/pruebas/asig_reales.yaml
seq 1 8 | xargs -P 4 -I{} bash -c "RETO_CONFIG_EXTRA=$X timeout 3600 ./pc.sh sim/pruebas/banco_ciclo.py {} --agarre prisma.psi_desvios=10:20:30 2>&1 | grep semilla > $D/asig_{}.txt"
echo FIN > $D/FIN_asig
