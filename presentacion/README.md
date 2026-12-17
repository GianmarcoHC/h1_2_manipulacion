# Presentación del reto de manipulación (R40-RT-H1_2-0002)

Beamer 16:9 de 21 diapositivas, del mismo estilo que la del seguidor de línea. Sus datos son los mismos del informe
(`../informe`).

## Compilar

```bash
python3 informe/graficas/datos_niveles.py   # desde la raíz del repo: CSV y recortes de las fotos
presentacion/compilar.sh                     # pdflatex, dos pasadas -> presentacion/main.pdf
```

Las imágenes del gemelo de la portada y de la estación salen de
`MUJOCO_GL=egl ./pc.sh presentacion/render_gemelo.py` (ya están en `figuras/`).

## Diapositivas

1. Portada · 2. Equipo · 3. Reto · 4. Estación · 5. Arquitectura · 6. Supervisor y salida segura · 7. Metodología ·
8. Espacio de trabajo y calibración · 9. Percepción · 10. Brazo · 11. Mano · 12–13. Respuestas 6.1–6.4 ·
14. Resultados · 15. Nivel 1 · 16–17. Nivel 2 · 18. Nivel 3 (parcial) · 19. Nivel 4 · 20. Problemas · 21. Conclusiones

Las fechas de las carpetas de datos son las del reloj del robot, 13 h por delante de Lima.
