"""Resumen de los lotes del gemelo (sim/pruebas/lote.sh): una fila por tirada y totales.
    ./pc.sh sim/pruebas/resumen.py sim/pruebas/salida/lote_2_d8.txt [...]"""
import collections
import json
import os
import sys

RAIZ = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def fila(nivel, sem, carpeta):
    try:
        r = json.load(open(os.path.join(RAIZ, carpeta, "resumen.json")))
    except Exception as e:  # noqa: BLE001
        return {"txt": f"{nivel} {sem}: sin resumen ({e})"}
    v = r.get("verdad_gemelo") or {}
    arb = v.get("arbitro") or {}
    paso = arb.get("paso_max_cm", float("nan"))
    err = (r.get("error") or "")[:70]
    if nivel in ("1", "tapar", "giro"):
        toques = v.get("toques") or []
        errs = [t.get("error_cm", 99) for t in toques]
        ok = sum(1 for x in (r.get("resultados") or []) if x.get("contacto"))
        sup = (r.get("supervisor") or {}).get("motivo_salida_segura") or ""
        return {"nivel": nivel, "dianas": len(r.get("resultados") or []), "contactos": ok,
                "err_max": max(errs) if errs else float("nan"), "paso": paso, "salida": sup,
                "txt": f"N{nivel} sem {sem}: {ok} contactos, error max {max(errs) if errs else float('nan'):.2f} cm, "
                       f"pie {paso:.1f} cm{', SALIDA SEGURA: ' + sup[:50] if sup else ''}{', ERROR: ' + err if err and not sup else ''}"}
    col = {k: x["colocado"] for k, x in (v.get("colocados") or {}).items()}
    return {"nivel": nivel, "col": col, "paso": paso, "corte": "SUPERVISOR" in err or "fuerza" in err, "error": err,
            "txt": f"N{nivel} sem {sem}: {sum(col.values())}/4 colocados "
                   f"{[k for k, b in col.items() if b]}, pie {paso:.1f} cm{', ' + err if err else ''}"}


def main():
    for f in sys.argv[1:]:
        filas = []
        for ln in open(f):
            p = ln.split()
            if len(p) >= 3:
                filas.append(fila(p[0], p[1], p[2]))
        print(f"== {os.path.basename(f)} ({len(filas)} tiradas)")
        for x in filas:
            print("  ", x["txt"])
        if filas and "col" in filas[0]:
            por = collections.Counter()
            for x in filas:
                for k, b in x.get("col", {}).items():
                    por[k] += b
            n = len(filas)
            print(f"   TOTAL: {sum(por.values())}/{4 * n} colocados; " + ", ".join(f"{k} {por[k]}/{n}" for k in
                  ("cubo", "esfera", "cilindro", "prisma")) + f"; los 4 en {sum(sum(x.get('col', {}).values()) == 4 for x in filas)} tiradas; "
                  f"cortes {sum(x.get('corte', False) for x in filas)}; pie max {max(x['paso'] for x in filas):.1f} cm")
        elif filas:
            print(f"   TOTAL: {sum(x.get('contactos', 0) for x in filas)}/{sum(x.get('dianas', 0) for x in filas)} dianas con "
                  f"contacto; error max {max(x.get('err_max', 0) for x in filas):.2f} cm; pie max {max(x['paso'] for x in filas):.1f} cm")


if __name__ == "__main__":
    main()
