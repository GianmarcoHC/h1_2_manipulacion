# Informe del reto R40-RT-H1_2-0002 (equipo Franco Pastor y Gianmarco Humpiri)

Informe en LaTeX con el mismo estilo que el del seguidor de línea (`informereto.cls`, github.com/fpastor-collab/h1_2_seguidor_linea): objetivos, reto y estación,
equipo, arquitectura (con la decisión del cuerpo por `rt/lowcmd` en el arnés), plan por hitos, **respuestas a las
preguntas 6.1–6.4**, resultados (**nivel 1 superado en el robot el 11 dic 2026**; nivel 2: **avance preliminar, no definitivo**), métricas de la
sección 9, seguridad (sección 10), conclusiones y cómo repetir la tirada.

## Compilar
```bash
./pc.sh informe/graficas/generar_graficas.py   # (desde la raíz del repo) gráficas figuras/fig_*.pdf desde los registros
informe/compilar.sh                            # pdflatex dos pasadas
```
Sin LaTeX en la laptop: subir la carpeta `informe/` a Overleaf (compilador pdfLaTeX).

## Archivos
| Archivo | Contenido |
|---|---|
| `main.tex` | Documento y orden de las secciones |
| `informereto.cls` | Página, portada, cabecera y pie, recuadros de pregunta y respuesta, estilos |
| `secciones/` | Una sección por archivo; las respuestas a la sección 6 en `06_1` a `06_4` |
| `graficas/generar_graficas.py` | Gráficas de la tirada del nivel 1 (reportlab, PDF vectorial) |
| `figuras/` | Gráficas, la imagen de las dianas, mapas de alcance |
| `imagenes/utec_logo.png` | Logo de UTEC |

Las cifras salen de `../datos/informe/nivel1_final_robot_20261211_035709/` (registros de la tirada), de
`../docs/BITACORA.md` y de los documentos de `../docs/`.

El PDF compilado es `main.pdf`. **Versión definitiva hasta el nivel 1**; la sección del nivel 2 (7.3) es un avance.
