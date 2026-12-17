# Informe del reto R40-RT-H1_2-0002 (Gianmarco Humpiri y Franco Pastor Alatrista)

Informe en LaTeX (`informereto.cls`). Contiene:
- objetivos, reto y estación, equipo;
- arquitectura, con la decisión del cuerpo por `rt/lowcmd` en el arnés;
- plan por hitos;
- **respuestas a las preguntas 6.1–6.4**;
- resultados en el robot real:
  - **nivel 1 superado** (11 dic 2026);
  - **nivel 2 superado** con la mano izquierda en dos rondas (17 dic);
  - **nivel 3 parcial** (17 dic);
  - **nivel 4**: intentos sin colocar el objeto;
- métricas de la sección 9, seguridad (sección 10), conclusiones y cómo repetir las tiradas.

Las fechas de las tiradas son las del reloj del robot, que da nombre a las carpetas de `datos/`. Va unas 13 h por
delante de la hora de Lima.

## Compilar
```bash
./pc.sh informe/graficas/generar_graficas.py   # (desde la raíz) gráficas del nivel 1: figuras/fig_*.pdf
python3 informe/graficas/datos_niveles.py      # datos (figuras/datos/*.csv) y fotos (figuras/n2_*, n3_*) de los niveles 2-4
informe/compilar.sh                            # pdflatex; las gráficas de los niveles 2-4 las dibuja pgfplots
```
Sin LaTeX en la laptop: subir la carpeta `informe/` a Overleaf (compilador pdfLaTeX).

## Archivos
| Archivo | Contenido |
|---|---|
| `main.tex` | Documento y orden de las secciones |
| `informereto.cls` | Página, portada, cabecera y pie, recuadros de pregunta y respuesta, estilos |
| `secciones/` | Una sección por archivo. Las respuestas a la sección 6, en `06_1` a `06_4`; los niveles 2–4, en `07_niveles234.tex` |
| `graficas/generar_graficas.py` | Gráficas de la tirada del nivel 1 (reportlab, PDF vectorial) |
| `graficas/datos_niveles.py` | Tablas CSV y fotos recortadas de las tiradas de los niveles 2–4 |
| `figuras/` | Gráficas, fotos de la cámara, mapas de alcance |
| `imagenes/` | Logos de UTEC |

Las cifras salen de las tiradas guardadas en `../datos/informe/`:
- `nivel1_final_robot_20261211_035709`;
- `nivel2_final_robot_20261217_090432`;
- `nivel3_parcial_robot_20261217_093536`;
- `nivel4_intentos_robot_20261217`.

Cada una trae `LEEME.md` y `metricas.json`. El resto sale de `../docs/BITACORA.md`.

El PDF compilado es `main.pdf`. La presentación está en `../presentacion/`.
