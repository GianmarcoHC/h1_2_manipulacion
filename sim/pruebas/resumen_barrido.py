"""Tabla del barrido del banco: por variante y objeto, colocados / con plan / probados.
    ./pc.sh sim/pruebas/resumen_barrido.py [sim/pruebas/salida/barrido]"""
import collections
import glob
import os
import re
import sys

d = sys.argv[1] if len(sys.argv) > 1 else "sim/pruebas/salida/barrido"
t = collections.defaultdict(lambda: [0, 0, 0])          # (variante, objeto) -> [colocados, sin plan, total]
for f in sorted(glob.glob(os.path.join(d, "*.txt"))):
    for ln in open(f):
        m = re.match(r"(\S+) semilla \d+ (\w+): (COLOCADO|NO|SIN PLAN)", ln)
        if not m:
            continue
        k = t[(m[1], m[2])]
        k[0] += m[3] == "COLOCADO"
        k[1] += m[3] == "SIN PLAN"
        k[2] += 1
var = sorted({v for v, _ in t})
for v in var:
    fila = [f"{o} {t[(v, o)][0]}/{t[(v, o)][2]}" + (f" ({t[(v, o)][1]} sin plan)" if t[(v, o)][1] else "")
            for o in ("cubo", "esfera", "cilindro", "prisma") if (v, o) in t]
    tot = sum(t[(v, o)][0] for o in ("cubo", "esfera", "cilindro", "prisma")), sum(t[(v, o)][2] for o in ("cubo", "esfera", "cilindro", "prisma"))
    print(f"{v:16s} {tot[0]:3d}/{tot[1]:<3d}  " + "; ".join(fila))
