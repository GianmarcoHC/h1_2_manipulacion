#!/usr/bin/env bash
# Barrido en el BANCO con los objetos reales y la asignacion por defecto (esfera A, prisma B izq.; cilindro C, cubo D der.)
#  1) rozamiento 0.5 / 0.7 / 1.0, los 4 objetos, 8 semillas
#  2) variantes de agarre por objeto con rozamiento 0.5 (PLA contra la goma: el caso dificil), 6 semillas
# Durable: setsid nohup sim/pruebas/reales_barrido.sh &  -> sim/pruebas/salida/barrido/
cd "$(dirname "$0")/../.."; D=sim/pruebas/salida/barrido; mkdir -p $D; rm -f $D/*
until [ -f sim/pruebas/salida/reales/FIN_ronda2 ]; do sleep 30; done
{
for f in 0.5 0.7 1.0; do for s in 1 2 3 4 5 6 7 8; do echo "roz$f $s --friccion $f"; done; done
V=(
 "esf_base       esfera   "
 "esf_alfa40     esfera   esfera.alfa=40"
 "esf_dz-0.01    esfera   esfera.dz=-0.01"
 "esf_fuerte     esfera   esfera.fuerza_gf=250:250:250:250:400:400"
 "pri_base       prisma   "
 "pri_dz0.02     prisma   prisma.dz=0.02"
 "pri_dz0.02_a40 prisma   prisma.dz=0.02,prisma.alfa=40"
 "pri_fuerte     prisma   prisma.dz=0.02,prisma.fuerza_gf=250:250:250:250:400:400"
 "cub_base       cubo     "
 "cub_dl0.02     cubo     cubo.der.dl=0.02"
 "cub_dl0.04     cubo     cubo.der.dl=0.04"
 "cub_fuerte     cubo     cubo.der.fuerza_gf=250:250:250:250:400:400"
 "cil_base       cilindro "
 "cil_dl0.02     cilindro cilindro.der.dl=0.02"
 "cil_dz0.01     cilindro cilindro.der.dz=0.01"
 "cil_fuerte     cilindro cilindro.der.fuerza_gf=250:250:250:250:400:400"
)
for v in "${V[@]}"; do set -- $v; for s in 1 2 3 4 5 6; do echo "$1 $s --friccion 0.5 --objetos $2 ${3:+--agarre $3}"; done; done
} | xargs -P 7 -L 1 bash -c 'n=$0; s=$1; shift 1; timeout 3600 ./pc.sh sim/pruebas/banco_ciclo.py $s "$@" 2>&1 | grep semilla | sed "s/^/$n /" > '$D'/${n}_$s.txt'
echo FIN > $D/FIN
