"""Genera docs/Nivel1.pdf: el nivel 1 (tocar dianas), como probarlo en el gemelo y como probarlo en el robot.

    ./pc.sh herramientas/pdf/generar_nivel1_pdf.py
"""
import os
import sys

from reportlab.lib.pagesizes import A4
from reportlab.lib.units import mm
from reportlab.platypus import KeepTogether, PageBreak, SimpleDocTemplate, Spacer

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from generar_procedimiento_pdf import (AMARILLO_CLARO, AZUL, AZUL_CLARO, ROJO, ROJO_CLARO, VERDE_CLARO,  # noqa: E402
                                       P, Paragraph, recuadro, st, tabla, colors)

RAIZ = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SALIDA = os.path.join(RAIZ, "docs", "Nivel1.pdf")
VERDE = colors.HexColor("#2e7d32")
AMBAR = colors.HexColor("#b28704")


def M(t):
    """Comando en monoespaciada, que puede partirse en varias lineas dentro de una celda."""
    return Paragraph(t, st["cmd"])


def m(t):
    return f"<font name='DVM'>{t}</font>"


def contenido():
    s = []
    s += [P("Nivel 1 — Tocar las dianas", "titulo"),
          P("Reto de manipulación del H1-2 · cómo probarlo en el gemelo y en el robot · versión del 7 de diciembre de "
            "2026. Generado desde " + m("herramientas/pdf/generar_nivel1_pdf.py") + "; detalle en " + m("docs/NIVEL1.md") + ".",
            "sub"),
          Spacer(1, 6),
          recuadro("<b>Estado:</b> funciona en el gemelo (4 de 4 dianas, error 0.2–0.7 cm, fuerza 22–55 gf). "
                   "<b>En el robot NO está probado.</b> El PDF del reto (§8) pide antes el Hito 2 (calibración "
                   "cámara–brazo) y el Hito 3 (simulacro): ningún brazo se mueve con la cámara en el lazo antes del "
                   "Hito 3. Hacerlo siempre con el instructor.", AMARILLO_CLARO, AMBAR)]

    s += [P("1. Qué pide el reto", "h1"),
          P("Cuatro pegatinas con una cruz (cinta masking), al azar en la zona de recogida. El robot toca el centro de "
            "cada una con la <b>yema del índice</b>, <b>detecta él mismo el contacto</b>, se retira y pasa a la "
            "siguiente. Se mide: error de la yema al centro de la cruz <b>≤ 2 cm</b>, fuerza de contacto <b>≤ 300 gf</b>, "
            "y ningún paso (pies dentro de su huella)."),
          P("Hitos y niveles son cosas distintas: los <b>hitos</b> (1, 2, 3) los revisa el instructor antes de pasar "
            "al siguiente; los <b>niveles</b> (1 a 4) son las pruebas que puntúan, después de los hitos.")]

    s += [P("2. Cómo funciona", "h1"),
          tabla([["Pieza", "Qué hace", "Archivo"],
                 ["Brazos prestados", "arnes.py sigue sosteniendo las piernas y es el único que manda a los motores. "
                  "Con la tecla <b>[p]</b> presta los brazos al programa del nivel 1, que le pide movimientos por la "
                  "red local. Si el programa calla 2 s, los brazos se quedan quietos y vuelven al operador.",
                  m("reto/brazos.py")],
                 ["Ver", "Plano de la mesa con la profundidad; la cinta clara sobre la mesa negra; se queda con lo que "
                  "tiene forma de cruz dentro de la zona de recogida; su centro se proyecta sobre el plano → posición en "
                  "el torso.", m("reto/dianas.py")],
                 ["Planificar", "Cinemática inversa para la yema del índice, con el dedo 35–75° hacia abajo y el resto de "
                  "la mano a ≥ 1.5 cm de la mesa. Bajada en línea recta (puntos de paso). Mano de su lado, o la otra si "
                  "no llega. Comprobado contra el modelo y la mesa medida.", m("reto/tocar.py") + ", " + m("reto/choques.py")],
                 ["Tocar", "Mano en «señalar» (FORCE_SET primero). Va 6 cm encima de la cruz (8 s), toma el reposo del "
                  "táctil, baja despacio (8 s) leyendo el táctil y la fuerza del índice; al notar contacto, DETIENE el "
                  "brazo; sube (8 s). Al final: brazos a la espera, manos abiertas, brazos devueltos.",
                  m("herramientas/nivel1.py")],
                 ["Contacto", "Cualquiera de tres: un taxel del índice +15 sobre el reposo, la suma de todos +75, o "
                  "FORCE_ACT del índice +80 gf (config " + m("nivel1") + "). <b>Sin calibrar en la mano real.</b>",
                  m("config/reto.yaml")]],
                [27 * mm, 110 * mm, 37 * mm])]

    s += [P("3. Probarlo en el gemelo", "h1"),
          recuadro("Gemelo y arnes van <b>sincronizados</b> (" + m("--sincrono") + "): si la laptop se atasca, la "
                   "simulación espera al control en vez de dejarlo atrasado, así que el robot de pie no vibra por los "
                   "atascos. Puede ir algo más lenta que el tiempo real (la terminal del gemelo dirá x0.8, por ejemplo): "
                   "es normal. Nunca va más rápida que el tiempo real.", AZUL_CLARO, AZUL),
          Spacer(1, 4),
          P("Cinco terminales, todas en " + m("~/unitree_scripts/reto_manipulacion") + ". Antes, cerrar lo que haya "
            "quedado abierto (" + m("./camara.sh parar") + ", Ctrl+C en un gemelo viejo): un servidor de cámara viejo "
            "con otra mesa o semilla engaña a nivel1."),
          tabla([["#", "Comando", "Qué es"],
                 ["1", M("./sim/gemelo.sh --escena dianas --semilla 5 --imperfecciones robot_real --mesa -7.5 0 0 --hz-lowstate 100 --sincrono 100"),
                  "El robot simulado con las dianas. " + m("--mesa -7.5 0 0") + ": la mesa como en todas las pruebas "
                  "del 8 dic (config real: d = 0.17). " + m("--sin-visor") + " si la laptop va lenta. " + m("--sincrono 100") + ": la física espera al control si la laptop "
                  "se atasca (sin vibración); el mismo número que " + m("--hz") + " de arnes"],
                 ["2", M("./camara.sh sim --gemelo --escena dianas --semilla 5 --imperfecciones robot_real --mesa -7.5 0 0 --fps-sim 3"),
                  "La cámara virtual de la cabeza (misma escena, semilla y mesa que el gemelo; " + m("--gemelo") +
                  " es obligatorio: sin él, la cámara no sigue al robot). Queda en segundo plano"],
                 ["3", M("./pc.sh herramientas/arnes.py --sim --sincrono --hz 100"), "El cuerpo (Hito 0), con el reloj de la "
                  "simulación: los atascos de la laptop no lo desestabilizan. " + m("--hz") + " = el número de " + m("--sincrono") + " del gemelo"],
                 ["4", M("./pc.sh herramientas/nivel1.py --sim --camara calibracion"), "El nivel 1 (después del paso 5 de abajo)"],
                 ["5", M("./pc.sh herramientas/ver_camara.py --dianas --aruco --camara calibracion"),
                  "Opcional: lo que ve el robot, en http://localhost:5002. Verde los ArUco de la mesa (4 y 2), celeste "
                  "los de las manos (0 y 1)"]],
                [7 * mm, 95 * mm, 72 * mm]),
          Spacer(1, 4),
          P("Pasos", "h2"),
          tabla([["#", "Dónde", "Qué"],
                 ["1", "Terminal 3", "<b>[t]</b> controlar: va a la postura de pie colgado y tara"],
                 ["2", "Ventana del gemelo", "Tecla <b>8</b> (o [-] en la terminal 3) hasta que los pies lleven 40–90 %"],
                 ["3", "Terminal 3", "<b>[n]</b> nivelar (2 s quieto) y <b>[e]</b> de pie. Bajar un poco más el polipasto "
                  "(pies 85–100 %)"],
                 ["4", "Terminal 3", "<b>[v]</b> pose de espera (8 s)"],
                 ["5", "Terminal 3", "<b>[p]</b> prestar los brazos: dice «Brazos PRESTADOS»"],
                 ["6", "Terminal 4", "Lanzar nivel1.py. Mira, planifica y toca las 4 dianas (~2 min). En la terminal del "
                  "gemelo sale cada toque: «TOQUE derecha: fuerza max 45 gf, diana_2 a 0.6 cm»"],
                 ["7", "Terminal 3", "Al acabar, «el programa devolvió los brazos». <b>[c]</b> colgar, subir el polipasto "
                  "(tecla 7) y <b>q</b> para salir"],
                 ["—", "Atajo", "Pasos 1–5 solos: " + m("./pc.sh herramientas/arnes.py --sim --sincrono --hz 100 "
                  "--operador-auto --auto-prestar 900") + " en la terminal 3 (al final hace [q] solo)"]],
                [7 * mm, 30 * mm, 137 * mm]),
          Spacer(1, 4),
          P("Variantes", "h2"),
          tabla([["Comando (terminal 4)", "Para qué"],
                 [M("./pc.sh herramientas/nivel1.py --sim --solo-plan --camara calibracion"),
                  "Solo mira y planifica; no mueve nada (no hace falta [p])"],
                 [M("./pc.sh herramientas/nivel1.py --sim --camara calibracion --simular-giro 40"),
                  "Hito 3: a los 40 s el supervisor ve un giro de 6° y hace la salida segura"],
                 [M("./pc.sh herramientas/nivel1.py --sim --probar-mano derecha"),
                  "Solo la mano: «señalar» y el táctil y la fuerza del índice en vivo"],
                 ["Otra " + m("--semilla N") + " en las terminales 1 y 2", "Otras dianas (la misma en las dos)"],
                 ["Sin " + m("--imperfecciones") + " y " + m("--camara nominal"), "El gemelo perfecto"],
                 [m("--imperfecciones estres_fuerte") + " en las terminales 1 y 2", "Motores de las piernas al 115 % "
                  "(prueba de estrés del par)"]],
                [95 * mm, 79 * mm]),
          Spacer(1, 4),
          P("Qué mirar después", "h2"),
          P(m("datos/nivel1_&lt;fecha&gt;_sim/") + ": " + m("dianas.png") + " (lo que vio), " + m("plan.json") + ", "
            + m("registro.csv") + " (táctil y fuerza durante cada bajada) y " + m("resumen.json") + " (contactos y, en "
            "el gemelo, la verdad: dónde tocó la yema y a qué distancia de cada diana).")]

    s += [KeepTogether([P("Si algo no va (gemelo)", "h2"),
          tabla([["Síntoma", "Causa y qué hacer"],
                 ["El robot de pie vibra y crece", "¿Falta " + m("--sincrono") + " en el gemelo o en arnes? Los dos lo llevan, con el "
                  "mismo número (gemelo " + m("--sincrono 100") + ", arnes " + m("--sincrono --hz 100") + ")"],
                 ["«hace falta el robot DE PIE con los brazos PRESTADOS»", "Falta [e] o [p] en arnes.py"],
                 ["«brazos no prestados» a mitad", "El operador los recuperó ([p], [v], [c]) o el programa calló 2 s"],
                 ["«diana N: SIN PLAN»", "Fuera del alcance del brazo (las del fondo, x ≳ 0.60 m del torso): se salta"],
                 ["«SIN CONTACTO al final de la bajada»", "Llegó al fondo sin notar el toque: umbrales del táctil o diana "
                  "al límite del alcance"],
                 ["Las 4 dicen «SIN CONTACTO (tiempo)»", "Código anterior al 8 dic con la simulación muy lenta (ventana + "
                  "cámara + visor: 17 % del tiempo real). Ahora la espera usa el reloj simulado. Si pasa: " + m("--sin-visor")],
                 ["Detecta 3 dianas, no 4", "Una quedó en el borde de abajo de la imagen (la cámara ve la mesa desde ~35 cm "
                  "del torso): otra semilla. En la mesa real, cruces más al fondo"],
                 ["Toca a varios cm de la cruz", "Pose de la cámara: con " + m("robot_real") + " usar " + m("--camara calibracion") +
                  " o " + m("referencia") + " (la nominal está ~5 cm mal)"],
                 ["Puerto ocupado al arrancar", "Quedó un gemelo o una cámara abiertos: cerrarlos ("
                  + m("./camara.sh parar") + ")"]],
                [62 * mm, 112 * mm])])]

    s += [PageBreak(), P("4. Probarlo en el robot", "h1"),
          recuadro("<b>Solo después del Hito 2 y del Hito 3, con el instructor.</b> Cuerda puesta, una persona con el "
                   "mando (L1 congela, L2+B amortigua) y otra en el teclado. La primera vez, con los movimientos al "
                   "<b>doble de duración</b> (PDF §8).", ROJO_CLARO, ROJO),
          Spacer(1, 4),
          P("4.1 Antes (una vez)", "h2"),
          tabla([["☐", "Qué", "Cómo"],
                 ["☐", "Mesa fijada (Hito 1)", "PROCEDIMIENTO_ROBOT.md, «El Hito 1 en el robot»: " + m("medir_mesa.py") +
                  " con plano + regla, mesa en d, huellas de los pies con cinta"],
                 ["☐", "Pose de la cámara", "Hasta el Hito 2: " + m("datos/camara_provisional.json") + " (plano + regla) → "
                  + m("--camara provisional") + ". Después, la calibración del Hito 2"],
                 ["☐", "Dianas", "Cuatro cruces de cinta (tiras de 5 cm × 2 cm) dentro de la zona de recogida, <b>hacia el fondo</b>: "
                  "la cámara ve el tablero desde ~35 cm del torso"],
                 ["☐", "Calibrar el táctil con la báscula", m("./ejecutar.sh herramientas/nivel1.py --robot --probar-mano derecha") +
                  " (y izquierda): apretar la yema contra la báscula a 50, 100, 300 gf y anotar «suma» y «FORCE_ACT». "
                  "Ajustar " + m("nivel1.umbral_*") + " en " + m("config/reto.yaml") + " (que salte con ~30–50 gf) y "
                  + m("./desplegar.sh")],
                 ["☐", "Duración doble", "En " + m("config/reto.yaml") + ": " + m("nivel1.t_ir_s, t_bajar_s, t_subir_s") +
                  " a 16 s; " + m("./desplegar.sh")]],
                [7 * mm, 40 * mm, 127 * mm]),
          Spacer(1, 4),
          P("4.2 La tirada", "h2"),
          tabla([["#", "Term.", "Comando / acción (en la laptop)", "¿Mueve?"],
                 ["1", "A", m("./desplegar.sh"), "No"],
                 ["2", "A", m("./camara.sh") + " (servidor de la D435i en el PC4, pide sudo)", "No"],
                 ["3", "A", m("./ejecutar.sh herramientas/comprobar.py") + ": tiene que decir LISTO", "No"],
                 ["4", "B", m("./ejecutar.sh herramientas/arnes.py --robot") + ": Hito 0 hasta <b>[e]</b> de pie, cuerda casi "
                  "floja, y <b>[v]</b> pose de espera", "Sí (Hito 0)"],
                 ["4b", "C", m("./ejecutar.sh herramientas/ver_camara.py --dianas --aruco --camara provisional") + ": ver en vivo "
                  "lo que ve el robot en el navegador de la laptop, " + m("http://192.168.0.143:5002") + " (se deja abierto)", "No"],
                 ["5", "A", m("./ejecutar.sh herramientas/nivel1.py --robot --camara provisional --solo-plan") +
                  ": ¿ve las 4 dianas? ¿todas con plan? " + m("./desplegar.sh --traer") + " y mirar " + m("dianas.png") +
                  "; comparar las posiciones con la regla", "No"],
                 ["6", "B", "<b>[p]</b> prestar los brazos", "No"],
                 ["7", "A", m("./ejecutar.sh herramientas/nivel1.py --robot --camara provisional") + ": pide escribir "
                  "<b>MOVER</b>. Toca las dianas una a una", "<b>Sí</b>"],
                 ["8", "B", "Al acabar: «devolvió los brazos». <b>[c]</b>, subir el polipasto, <b>q</b> (SI: mesa retirada)", "Sí"],
                 ["9", "A", m("./desplegar.sh --traer") + " y medir con regla dónde tocó cada vez", "No"]],
                [7 * mm, 17 * mm, 128 * mm, 22 * mm]),
          Spacer(1, 4),
          P("4.3 Parar", "h2"),
          tabla([["Cómo", "Qué pasa"],
                 ["Ctrl+C en la terminal A (nivel1)", "Los brazos se detienen donde están y vuelven al operador; manos abiertas"],
                 ["Espacio en la terminal B (arnes)", "Congela todo (recuperable: [c], polipasto, [n], [e])"],
                 ["L1 en el mando", "Congela"],
                 ["L2+B en el mando / [a]", "Amortigua: fin (cae en la cuerda)"],
                 ["El programa se cuelga o se corta el SSH", "A los 2 s sin latido, los brazos se detienen solos"]],
                [62 * mm, 112 * mm]),
          Spacer(1, 4),
          KeepTogether([P("4.4 Qué anotar", "h2"),
          P("Por cada diana: error medido con regla (cm), fuerza máxima del registro, si detectó el contacto, y el "
            "tiempo. Pasos: mirar las huellas de los pies. Giro del cuerpo: yaw de la IMU en el registro de arnes. "
            "Si una tirada falla, analizar el registro antes de repetir (PDF §8).")])]

    s += [P("5. Lo que se sabe del gemelo", "h1"),
          tabla([["Prueba", "Tocadas", "Error", "Fuerza"],
                 ["Semilla 3, sin imperfecciones", "4 de 4", "0.2–0.4 cm", "46–54 gf"],
                 ["Semilla 3, robot_real (cámara de referencia)", "4 de 4", "0.6–0.7 cm", "44–55 gf"],
                 ["Semilla 0, robot_real (una diana al límite)", "4 de 4", "0.5–0.6 cm", "22–37 gf"]],
                [80 * mm, 25 * mm, 35 * mm, 34 * mm], fondo_filas={1: VERDE_CLARO, 2: VERDE_CLARO, 3: VERDE_CLARO}),
          Spacer(1, 4),
          P("<b>Alcance:</b> el índice llega a la mesa hasta x ≈ 0.58–0.61 m del torso; con d = 0.20 la zona de "
            "recogida llega a ≈ 0.60: las dianas del fondo están al límite. Si en el robot no llegan, bajar d a 0.17 "
            "(mínimo por el muslo) acerca la zona 3 cm."),
          P("<b>Cámara:</b> con la pose nominal (≈ 5 cm de error) el nivel 1 falla; hace falta la provisional o la del "
            "Hito 2."),
          P("<b>Táctil:</b> las unidades del gemelo son inventadas (1 por gf); en el robot, calibrar con la báscula.")]
    return s


def pie(canvas, doc):
    canvas.saveState()
    canvas.setFont("DV", 7.5)
    canvas.setFillColor(colors.HexColor("#777777"))
    canvas.drawString(18 * mm, 10 * mm, "Reto de manipulación H1-2 · Nivel 1: tocar dianas")
    canvas.drawRightString(192 * mm, 10 * mm, f"página {doc.page}")
    canvas.restoreState()


def main():
    doc = SimpleDocTemplate(SALIDA, pagesize=A4, leftMargin=18 * mm, rightMargin=18 * mm, topMargin=15 * mm,
                            bottomMargin=17 * mm, title="Nivel 1: tocar dianas", author="Reto de manipulación H1-2")
    doc.build(contenido(), onFirstPage=pie, onLaterPages=pie)
    print(f"PDF en {SALIDA}")


if __name__ == "__main__":
    main()
