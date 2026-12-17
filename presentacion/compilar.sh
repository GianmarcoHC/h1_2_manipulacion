#!/bin/bash
# Compila la presentación (pdflatex, dos pasadas). Las gráficas leen ../informe/figuras/datos/*.csv
# (python3 informe/graficas/datos_niveles.py) y la portada usa figuras/gemelo_*.png (./pc.sh presentacion/render_gemelo.py).
cd "$(dirname "$0")"
pdflatex -interaction=nonstopmode -halt-on-error main.tex >/dev/null && pdflatex -interaction=nonstopmode main.tex | tail -2
