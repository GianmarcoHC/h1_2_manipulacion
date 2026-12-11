"""Genera docs/Nivel2.pdf: el nivel 2 (coger y colocar), como ejecutarlo en el gemelo y en el robot, y su estado.

    ./pc.sh herramientas/pdf/generar_nivel2_pdf.py
"""
import os
import sys

from reportlab.lib.pagesizes import A4
from reportlab.lib.units import mm
from reportlab.platypus import PageBreak, SimpleDocTemplate, Spacer

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from generar_procedimiento_pdf import (AMARILLO_CLARO, AZUL, AZUL_CLARO, ROJO, ROJO_CLARO, VERDE_CLARO,  # noqa: E402,F401
                                       P, Paragraph, recuadro, st, tabla, colors)

RAIZ = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SALIDA = os.path.join(RAIZ, "docs", "Nivel2.pdf")
AMBAR = colors.HexColor("#b28704")


def M(t):
    return Paragraph(t, st["cmd"])


def m(t):
    return f"<font name='DVM'>{t}</font>"


def contenido():
    s = [P("Nivel 2 — Coger y colocar", "titulo"),
         P("Reto de manipulación del H1-2 · cómo ejecutarlo en el gemelo y en el robot · 8 de diciembre de 2026. "
           "Generado desde " + m("herramientas/pdf/generar_nivel2_pdf.py") + "; historial en " + m("docs/NIVEL2.md") +
           " y " + m("docs/BITACORA.md") + ".", "sub"),
         Spacer(1, 6),
         recuadro("<b>Estado:</b> funciona en el gemelo con la mano izquierda (bandejas A y B): cubo y esfera 7 de 8 "
                  "colocados con la izquierda; con las DOS manos (la derecha con el pulgar averiado: el índice aprieta contra el pulgar fijo) 12 de 16 y una escena con los cuatro; sin pasos; percepción 80/80 "
                  "(≤ 0.43 cm). <b>En el robot NO está probado</b> (antes: Hitos 2 y 3 y la tabla de los objetos reales; "
                  "la mano real puede necesitar otros parámetros).", AMARILLO_CLARO, AMBAR),
         Spacer(1, 4),
         recuadro("<b>Con solo la mano izquierda:</b> la izquierda no llega a las bandejas C ni D. Solo se pueden hacer "
                  "los objetos de A y B; el programa anota los de C y D como «sin mano». El nivel 2 completo necesita "
                  "la mano derecha (config " + m("red.manos.conectadas") + ").", ROJO_CLARO, ROJO)]

    s += [P("1. Qué pide el reto", "h1"),
          P("Los cuatro objetos, uno a uno, cada uno colocado por el instructor en el lado de su bandeja. El robot "
            "reconoce cuál es y lo lleva con la mano de ese lado. Se evalúa: un agarre por objeto con un solo programa "
            "(tabla de parámetros por objeto), comprobación del agarre antes de levantar, y suelta sin tumbar: el objeto "
            "queda quieto dentro de su bandeja (sin pasos del robot).")]

    s += [P("2. Cómo funciona", "h1"),
          tabla([["Paso", "Qué hace", "Archivo"],
                 ["Mirar", "Plano de la mesa con la profundidad; lo que sobresale 1.2–20 cm dentro de la zona; grupos por "
                  "conexión y por color; centro de la cara de arriba, giro y tamaño; identidad por color y tamaño.",
                  m("reto/objetos.py")],
                 ["Planificar", "Mano del lado de su bandeja. Palma abajo, dedos inclinados, pinza perpendicular a las "
                  "caras. Puntos de paso por IK; descensos en recta; holguras con la mesa.", m("reto/agarre.py")],
                 ["Coger", "Preforma (FORCE_SET primero), sobre el objeto (8 s), bajar (8 s), cerrar, <b>comprobar</b>: "
                  "pulgar y ≥ 2 dedos parados lejos de cerrado con fuerza. Si no: abrir, subir y otro intento.",
                  m("herramientas/nivel2.py")],
                 ["Llevar y soltar", "Levantar y comprobar otra vez; a su bandeja; bajar vigilando la mano y <b>parar al "
                  "apoyar</b> (+250 gf); subir 3 cm; abrir del todo; subir. Mira otra vez antes de cada objeto.",
                  m("herramientas/nivel2.py")],
                 ["Tabla por objeto", "Color, medidas, bandeja y agarre de cada objeto (alfa, psi, dz, dh, preforma, "
                  "FORCE_SET <b>por dedo</b>: dedos 100–150, pulgar 200–300; los dedos empujan contra el pulgar y el "
                  "pulgar suma).", m("config/reto.yaml: nivel2.objetos")]],
                [26 * mm, 108 * mm, 40 * mm])]

    s += [P("3. En el gemelo", "h1"),
          P("Cinco terminales en " + m("~/unitree_scripts/reto_manipulacion") + ". Antes: " + m("./camara.sh parar") +
            " y cerrar gemelos viejos. Las terminales 1 y 2 con la MISMA " + m("--semilla") + " (con semilla > 0 los "
            "objetos van al azar, cada uno en el lado de su bandeja)."),
          tabla([["#", "Comando", "Qué es"],
                 ["1", M("./sim/gemelo.sh --escena objetos --semilla 3 --imperfecciones robot_real --mesa -7.5 0 0 "
                         "--hz-lowstate 100 --sincrono 100"), "El robot simulado con los cuatro objetos"],
                 ["2", M("./camara.sh sim --gemelo --escena objetos --semilla 3 --imperfecciones robot_real --mesa "
                         "-7.5 0 0 --fps-sim 3"), "La cámara virtual (segundo plano)"],
                 ["3", M("./pc.sh herramientas/arnes.py --sim --sincrono --hz 100 --operador-auto --auto-prestar 3000"),
                  "El cuerpo: de pie y brazos prestados solos (o a mano: [t], 8, [n], [e], [v], [p])"],
                 ["4", M("./pc.sh herramientas/nivel2.py --sim --camara calibracion"), "El nivel 2, cuando diga «Brazos "
                  "PRESTADOS»"],
                 ["5", M("./pc.sh herramientas/ver_camara.py --camara calibracion"), "Opcional: la cámara en "
                  "http://localhost:5002"]],
                [7 * mm, 100 * mm, 67 * mm]),
          Spacer(1, 4),
          tabla([["Variante (terminal 4)", "Para qué"],
                 [M("./pc.sh herramientas/nivel2.py --sim --camara calibracion --solo-plan"), "Solo mirar y planificar"],
                 [M("./pc.sh herramientas/nivel2.py --sim --camara calibracion --simular-giro 40"), "Hito 3: salida segura"],
                 ["En la config, " + m("red.manos.conectadas: [izquierda, derecha]"), "Las dos manos (los cuatro objetos)"],
                 [M("./pc.sh herramientas/nivel2.py --sim --camara calibracion --bandejas cilindro=C,esfera=D,cubo=A,prisma=B"),
                  "Otra asignación de bandejas solo para esa tirada (A, B: izquierda; C, D: derecha). La de siempre: "
                  + m("nivel2.bandejas") + " en la config (en el gemelo, los objetos se colocan según esa línea)"]],
                [110 * mm, 64 * mm]),
          P("Al final, en la terminal 4, el gemelo dice de cada objeto si quedó COLOCADO (dentro de su bandeja, quieto y "
            "de pie). Registro en " + m("datos/nivel2_&lt;fecha&gt;_sim/") + ": imágenes antes de cada objeto y de la mesa "
            "al final, " + m("registro.csv") + " (estado, ángulos y fuerzas de la mano), " + m("plan.json") + " y " +
            m("resumen.json") + " (estados, resultados y la verdad del gemelo).")]

    s += [PageBreak(), P("4. En el robot (cuando el agarre funcione en el gemelo)", "h1"),
          recuadro("<b>Solo después de los Hitos 2 y 3 y del nivel 1, con el instructor.</b> Operador con el mando "
                   "(L2+B). La primera vez, los tiempos al doble (" + m("nivel2.t_mover_s, t_bajar_s, t_subir_s") +
                   " a 16 s).", ROJO_CLARO, ROJO),
          tabla([["#", "Comando / acción", "¿Mueve?"],
                 ["1", "Medir los objetos del instructor: medidas con regla, masa con la báscula. Escribir la tabla "
                  + m("nivel2.objetos") + " y la bandeja de cada uno. " + m("./desplegar.sh"), "No"],
                 ["2", m("./camara.sh") + " y " + m("./ejecutar.sh herramientas/comprobar.py") + " (LISTO)", "No"],
                 ["3", m("./ejecutar.sh herramientas/arnes.py --robot") + ": de pie ([e]) y pose de espera ([v])", "Sí"],
                 ["4", m("./ejecutar.sh herramientas/nivel2.py --robot --camara calibracion --solo-plan") + ": ¿los "
                  "reconoce? Ajustar el " + m("tono") + " de la tabla con lo que diga", "No"],
                 ["5", "Probar cada agarre EN EL AIRE (la mano abre y cierra sin objeto) y con la báscula: FORCE_SET "
                  "real (" + m("fuerza_mano.py") + ")", "Mano"],
                 ["6", "[p] en arnes; " + m("./ejecutar.sh herramientas/nivel2.py --robot --camara calibracion") +
                  ": pide MOVER", "<b>Sí</b>"],
                 ["7", "Al acabar: [c], subir el polipasto, <b>retirar la mesa</b>, [q] y SI", "Sí"],
                 ["8", m("./desplegar.sh --traer") + " y analizar el registro antes de repetir", "No"]],
                [7 * mm, 145 * mm, 22 * mm]),
          P("Parar: Ctrl+C en nivel2 (salida segura: congelar, subir, abrir, espera, devolver), espacio en arnes "
            "(congela), L1 (congela), L2+B (amortigua).")]

    s += [P("5. Resultados en el gemelo (8 dic)", "h1"),
          tabla([["Prueba", "Resultado"],
                 ["Percepción, 20 escenas al azar", "80/80 reconocidos; error 0.13 cm medio, 0.43 cm máximo"],
                 ["Alcance para coger, mano izquierda", "Hasta x = 0.52–0.53 m del torso (73 % de su mitad de la zona); no "
                  "llega a C ni D"],
                 ["Agarre en el banco (pinza desde arriba)", "Los 4 objetos: inclinación 1–3° al cerrar, levantar y "
                  "transportar; 340–860 gf"],
                 ["Gemelo completo, cubo→A y esfera→B (4 escenas)", "7/8 colocados (a 0.5–1.6 cm del centro); 0 cortes del "
                  "supervisor; 0 pasos; giro ≤ 0.7°"],
                 ["Definitiva, solo izquierda (8 tiradas)", "cubo 4/4, esfera 4/4, cilindro 3/4, prisma 1/4 (2 fuera de alcance)"],
                 ["Definitiva, DOS MANOS (derecha con el pulgar averiado, 4 tiradas)", "12/16; una escena con los 4 "
                  "colocados (nivel 2 completo); 0 pasos; 3 cortes del supervisor en 12 tiradas"]],
                [62 * mm, 112 * mm]),
          P("<b>Causas raíz encontradas (8 dic):</b> (1) el contacto del simulador no sostenía una pinza (cono piramidal): "
            "cono elíptico e impratio 10; (2) el pulgar recibía la suma de los dedos: FORCE_SET por dedo; (3) la mano "
            "baja y atrás encajaba la base del pulgar: 2 cm más alta y adelante; (4) abrir dentro de la bandeja barría "
            "el fondo: parar al apoyar, subir 3 cm y abrir. Detalle en " + m("docs/NIVEL2.md") + ".")]
    return s


def pie(canvas, doc):
    canvas.saveState()
    canvas.setFont("DV", 7.5)
    canvas.setFillColor(colors.HexColor("#777777"))
    canvas.drawString(18 * mm, 10 * mm, "Reto de manipulación H1-2 · Nivel 2: coger y colocar")
    canvas.drawRightString(192 * mm, 10 * mm, f"página {doc.page}")
    canvas.restoreState()


def main():
    doc = SimpleDocTemplate(SALIDA, pagesize=A4, leftMargin=18 * mm, rightMargin=18 * mm, topMargin=15 * mm,
                            bottomMargin=17 * mm, title="Nivel 2: coger y colocar", author="Reto de manipulación H1-2")
    doc.build(contenido(), onFirstPage=pie, onLaterPages=pie)
    print(f"PDF en {SALIDA}")


if __name__ == "__main__":
    main()
