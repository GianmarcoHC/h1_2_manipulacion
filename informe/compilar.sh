#!/usr/bin/env bash
# Compila el informe (pdflatex dos pasadas, o latexmk si está). Sin LaTeX en la máquina: subir la carpeta informe/ a
# Overleaf (compilador pdfLaTeX) o instalar texlive (sudo apt install texlive-latex-extra texlive-lang-spanish).
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
if command -v latexmk >/dev/null 2>&1; then
  latexmk -pdf -interaction=nonstopmode -halt-on-error main.tex
elif command -v pdflatex >/dev/null 2>&1; then
  pdflatex -interaction=nonstopmode -halt-on-error main.tex
  pdflatex -interaction=nonstopmode -halt-on-error main.tex
elif command -v tectonic >/dev/null 2>&1; then
  tectonic main.tex
else
  echo "No hay LaTeX: instalar texlive o compilar en Overleaf (pdfLaTeX)" >&2; exit 1
fi
