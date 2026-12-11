"""Genera docs/Procedimiento_robot.pdf: el procedimiento en el robot real (y su practica en el gemelo), para
imprimir o leer en el movil. Si cambia el procedimiento, se edita aqui y se vuelve a generar:

    ./pc.sh herramientas/pdf/generar_procedimiento_pdf.py      (o python3, con reportlab)
"""
import os

from reportlab.graphics.shapes import Circle, Drawing, Line, Polygon, Rect, String
from reportlab.lib import colors
from reportlab.lib.enums import TA_LEFT
from reportlab.lib.pagesizes import A4
from reportlab.lib.styles import ParagraphStyle
from reportlab.lib.units import mm
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.platypus import (KeepTogether, PageBreak, Paragraph, SimpleDocTemplate, Spacer, Table,
                                TableStyle)

RAIZ = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SALIDA = os.path.join(RAIZ, "docs", "Procedimiento_robot.pdf")

F = "/usr/share/fonts/truetype/dejavu/"
pdfmetrics.registerFont(TTFont("DV", F + "DejaVuSans.ttf"))
pdfmetrics.registerFont(TTFont("DVB", F + "DejaVuSans-Bold.ttf"))
pdfmetrics.registerFont(TTFont("DVM", F + "DejaVuSansMono.ttf"))
from reportlab.pdfbase.pdfmetrics import registerFontFamily  # noqa: E402
registerFontFamily("DV", normal="DV", bold="DVB", italic="DV", boldItalic="DVB")

AZUL = colors.HexColor("#1f4e79")
AZUL_CLARO = colors.HexColor("#dbe8f5")
GRIS = colors.HexColor("#f2f2f2")
ROJO = colors.HexColor("#b3261e")
ROJO_CLARO = colors.HexColor("#fbe3e1")
VERDE_CLARO = colors.HexColor("#e3f2e1")
AMARILLO_CLARO = colors.HexColor("#fff4cc")

st = {
    "titulo": ParagraphStyle("t", fontName="DVB", fontSize=20, leading=24, textColor=AZUL, spaceAfter=4),
    "sub": ParagraphStyle("s", fontName="DV", fontSize=10.5, leading=14, textColor=colors.HexColor("#555555")),
    "h1": ParagraphStyle("h1", fontName="DVB", fontSize=14, leading=18, textColor=AZUL, spaceBefore=10, spaceAfter=5),
    "h2": ParagraphStyle("h2", fontName="DVB", fontSize=11.5, leading=15, textColor=AZUL, spaceBefore=6, spaceAfter=3),
    "p": ParagraphStyle("p", fontName="DV", fontSize=9.5, leading=13, alignment=TA_LEFT, spaceAfter=4),
    "celda": ParagraphStyle("c", fontName="DV", fontSize=8.8, leading=11.5),
    "celdab": ParagraphStyle("cb", fontName="DVB", fontSize=8.8, leading=11.5, textColor=colors.white),
    "cmd": ParagraphStyle("cmd", fontName="DVM", fontSize=8.6, leading=11.5),
    "aviso": ParagraphStyle("a", fontName="DV", fontSize=9.5, leading=13),
}


def P(t, s="p"):
    return Paragraph(t, st[s])


def C(t):
    return Paragraph(t, st["celda"])


def M(t):
    return Paragraph(t.replace(" ", "&nbsp;"), st["cmd"])


def tabla(filas, anchos, cabecera=True, fondo_filas=None):
    datos = [[C(x) if isinstance(x, str) else x for x in f] for f in filas]
    if cabecera:
        datos[0] = [Paragraph(x, st["celdab"]) if isinstance(x, str) else x for x in filas[0]]
    t = Table(datos, colWidths=anchos, repeatRows=1 if cabecera else 0)
    estilo = [("VALIGN", (0, 0), (-1, -1), "TOP"), ("GRID", (0, 0), (-1, -1), 0.4, colors.HexColor("#bbbbbb")),
              ("LEFTPADDING", (0, 0), (-1, -1), 4), ("RIGHTPADDING", (0, 0), (-1, -1), 4),
              ("TOPPADDING", (0, 0), (-1, -1), 3), ("BOTTOMPADDING", (0, 0), (-1, -1), 3)]
    if cabecera:
        estilo += [("BACKGROUND", (0, 0), (-1, 0), AZUL)]
    for i in range(1 if cabecera else 0, len(filas)):
        if i % 2 == 0:
            estilo.append(("BACKGROUND", (0, i), (-1, i), GRIS))
    for i, c in (fondo_filas or {}).items():
        estilo.append(("BACKGROUND", (0, i), (-1, i), c))
    t.setStyle(TableStyle(estilo))
    return t


def recuadro(texto, fondo, borde):
    t = Table([[P(texto, "aviso")]], colWidths=[174 * mm])
    t.setStyle(TableStyle([("BACKGROUND", (0, 0), (-1, -1), fondo), ("BOX", (0, 0), (-1, -1), 1, borde),
                           ("LEFTPADDING", (0, 0), (-1, -1), 7), ("RIGHTPADDING", (0, 0), (-1, -1), 7),
                           ("TOPPADDING", (0, 0), (-1, -1), 5), ("BOTTOMPADDING", (0, 0), (-1, -1), 5)]))
    return t


# --- diagramas ---------------------------------------------------------------------------------------------------
def flecha(d, x0, y0, x1, y1, col=AZUL):
    d.add(Line(x0, y0, x1, y1, strokeColor=col, strokeWidth=1.5))
    d.add(Polygon([x1, y1, x1 - 6, y1 + 3.5, x1 - 6, y1 - 3.5], fillColor=col, strokeColor=col))


def diagrama_flujo():
    d = Drawing(174 * mm, 52 * mm)
    cajas = [("1  ./desplegar.sh", "sube el código"), ("2  ./camara.sh", "servidor de cámara"),
             ("3  comprobar.py", "¿todo listo?"), ("4  arnes.py --robot", "mueve el robot"),
             ("5  desplegar --traer", "trae los datos")]
    w, h, x, y = 30 * mm, 16 * mm, 2 * mm, 30 * mm
    for i, (a, b) in enumerate(cajas):
        xi = x + i * (w + 4.5 * mm)
        fondo = ROJO_CLARO if i == 3 else AZUL_CLARO
        d.add(Rect(xi, y, w, h, fillColor=fondo, strokeColor=AZUL, rx=3, ry=3))
        d.add(String(xi + w / 2, y + h - 6 * mm, a, fontName="DVB", fontSize=7.2, textAnchor="middle"))
        d.add(String(xi + w / 2, y + 4 * mm, b, fontName="DV", fontSize=7, textAnchor="middle"))
        if i < len(cajas) - 1:
            flecha(d, xi + w + 0.5 * mm, y + h / 2, xi + w + 4 * mm, y + h / 2)
    d.add(Rect(2 * mm, 2 * mm, 170 * mm, 20 * mm, fillColor=GRIS, strokeColor=colors.HexColor("#999999"), rx=3, ry=3))
    d.add(String(87 * mm, 15 * mm, "Todo se escribe en la LAPTOP, en ~/unitree_scripts/reto_manipulacion/",
                 fontName="DVB", fontSize=8, textAnchor="middle"))
    d.add(String(87 * mm, 8 * mm, "Los .sh se reenvían solos por SSH y ejecutan la copia del robot (~/retos_Pastor_Humpiri/manipulacion/)",
                 fontName="DV", fontSize=7.5, textAnchor="middle"))
    return d


def robot(d, cx, suelo, colgado, cuerda_tensa, etiqueta, pies_txt, col_etq):
    techo = suelo + 62 * mm
    z = suelo + (6 * mm if colgado else 0)
    cuello = z + 40 * mm
    d.add(Line(cx - 12 * mm, techo, cx + 12 * mm, techo, strokeColor=colors.black, strokeWidth=2))
    d.add(Line(cx, techo, cx, cuello + 6 * mm, strokeColor=colors.black if cuerda_tensa else colors.HexColor("#999999"),
               strokeWidth=1.6 if cuerda_tensa else 1, strokeDashArray=None if cuerda_tensa else [2, 2]))
    d.add(Circle(cx, cuello + 3 * mm, 3 * mm, fillColor=colors.HexColor("#444444"), strokeColor=None))
    d.add(Rect(cx - 4 * mm, z + 22 * mm, 8 * mm, 18 * mm, fillColor=colors.HexColor("#444444"), strokeColor=None))
    for s in (-1, 1):
        d.add(Line(cx + s * 2 * mm, z + 22 * mm, cx + s * 3 * mm, z + 11 * mm, strokeWidth=2.2))
        d.add(Line(cx + s * 3 * mm, z + 11 * mm, cx + s * 2 * mm, z, strokeWidth=2.2))
        d.add(Line(cx + s * 4 * mm, z + 38 * mm, cx + s * 7 * mm, z + 27 * mm, strokeWidth=2))
    d.add(Line(cx - 13 * mm, suelo, cx + 13 * mm, suelo, strokeColor=colors.HexColor("#777777"), strokeWidth=1.5))
    d.add(String(cx, suelo - 5 * mm, etiqueta, fontName="DVB", fontSize=8, textAnchor="middle", fillColor=col_etq))
    d.add(String(cx, suelo - 9.5 * mm, pies_txt, fontName="DV", fontSize=7, textAnchor="middle"))


def diagrama_fases():
    d = Drawing(174 * mm, 82 * mm)
    suelo = 14 * mm
    fases = [(True, True, "1. COLGADO", "pies en el aire", AZUL), (False, True, "2. APOYO", "pies 40–90 %", AZUL),
             (False, False, "3. DE PIE", "cuerda floja (seguro)", colors.HexColor("#2e7d32")),
             (True, True, "4. COLGAR", "subir el polipasto", AZUL)]
    for i, (colg, tensa, a, b, col) in enumerate(fases):
        robot(d, 22 * mm + i * 43 * mm, suelo, colg, tensa, a, b, col)
        if i < 3:
            flecha(d, 22 * mm + i * 43 * mm + 15 * mm, suelo + 35 * mm, 22 * mm + i * 43 * mm + 28 * mm, suelo + 35 * mm)
    return d


# --- contenido ----------------------------------------------------------------------------------------------------
def contenido():
    s = []
    s += [P("Procedimiento en el robot real", "titulo"),
          P("Reto de manipulación del H1-2 · Hito 0 (de pie en el arnés por rt/lowcmd) · versión del 6 de diciembre "
            "de 2026. Generado desde <font name='DVM'>herramientas/pdf/generar_procedimiento_pdf.py</font>.", "sub"),
          Spacer(1, 6),
          recuadro("<b>Regla de oro:</b> primero en el simulador; en el robot, siempre con la <b>cuerda puesta</b>, "
                   "<b>una persona con el mando</b> (L2+B listo, sin otra tarea) y <b>el instructor</b>. La primera vez, "
                   "<b>solo colgado</b>.", ROJO_CLARO, ROJO),
          P("1. Cómo va el código de la laptop al robot", "h1"),
          P("Es el mismo patrón que el código del curso y que el del equipo anterior: <b>desplegar → (cámara) → "
            "comprobar → ejecutar → traer datos</b>."),
          diagrama_flujo()]

    s += [P("2. Una sola vez (la primera sesión)", "h1"),
          tabla([["", "Qué", "Cómo"],
                 ["☐", "Laptop en la red del robot", "Wi-Fi <b>UTEC_H1_2</b>. Probar: " + "<font name='DVM'>ssh unitree@192.168.0.143</font>"],
                 ["☐", "Entrar sin contraseña cada vez", "<font name='DVM'>ssh-copy-id unitree@192.168.0.143</font>"],
                 ["☐", "Primera copia del código", "<font name='DVM'>./desplegar.sh</font>"],
                 ["☐", "¿Qué librerías hay en el robot?", "<font name='DVM'>./ejecutar.sh herramientas/comprobar_entorno.py</font>"],
                 ["☐", "Si falta pinocchio (lo necesita el cuerpo)", "<font name='DVM'>./instalar_entorno.sh</font> — sin probar: hacerlo con un compañero"]],
                [8 * mm, 62 * mm, 104 * mm])]

    s += [P("3. Cada sesión, en orden", "h1"),
          P("Desde la laptop, en <font name='DVM'>~/unitree_scripts/reto_manipulacion</font>:"),
          tabla([["#", "Comando", "Qué hace", "¿Mueve?"],
                 ["1", M("./desplegar.sh"), "Sube lo que cambiaste (y la configuración)", "No"],
                 ["2", M("~/unitree_scripts/camara.sh parar"), "Cierra la cámara del curso si estaba abierta", "No"],
                 ["3", M("./camara.sh usb"), "Debe decir 5000 Mbps", "No"],
                 ["4", M("./camara.sh"), "Servidor de cámara (pide la contraseña de sudo del robot). Opcional si no usas la cámara", "No"],
                 ["5", M("./ejecutar.sh herramientas/comprobar.py"), "Debe decir <b>LISTO</b>. Si dice NO LISTO, ver la sección 7", "No"],
                 ["6", M("./ejecutar.sh herramientas/arnes.py --robot"), "El Hito 0 (sección 4)", "<b>SÍ</b>"],
                 ["7", M("./desplegar.sh --traer"), "Trae datos/ a la laptop (registro.csv y eventos.csv)", "No"]],
                [8 * mm, 70 * mm, 77 * mm, 19 * mm], fondo_filas={6: ROJO_CLARO}),
          P("Solo lectura, cuando hagan falta: <font name='DVM'>grabar_estado.py --robot --nombre X</font> (rt/lowstate a "
            "CSV) y <font name='DVM'>grabar_dataset.py --nombre X --n 20</font> (fotos de la cámara).")]

    s += [PageBreak(), P("4. El Hito 0: de colgado a de pie", "h1"), diagrama_fases(),
          P("<b>Personas:</b> una con el <b>mando</b> (L2+B listo, sin otra tarea), una en la <b>manivela</b> del polipasto, "
            "una en el <b>teclado</b>. El instructor presente."),
          P("<b>ENTER</b> hace el siguiente paso y la pantalla dice qué hacer antes. Las teclas sueltas también valen."),
          tabla([["#", "Antes (manivela / robot)", "ENTER o tecla", "Qué hace el programa", "Qué mirar"],
                 ["1", "Robot COLGADO, pies en el aire. comprobar.py: LISTO", "ENTER (t)",
                  "Pide escribir <b>MOVER</b>. Si el control de Unitree sigue activo, pide <b>SOLTAR</b> y hace ReleaseMode "
                  "(suelta las piernas: cae en la cuerda). Controla los motores (kp 0→1 en 3 s) y va a la postura de pie "
                  "con los brazos en la <b>pose de espera</b> (L, 10 s)",
                  "Que no haya saltos. Tara de la carga al terminar"],
                 ["2", "<b>Bajar el polipasto</b> hasta que los pies lleven 40–90 %. Nadie toca el robot", "ENTER (n)",
                  "<b>Nivelar</b>: 2 s quieto, mide el desfase de la IMU y lo pone en la referencia del estabilizador",
                  "Desfase razonable (gemelo −5.4°); si lo rechaza, repetir"],
                 ["3", "—", "ENTER (e)",
                  "Enciende el estabilizador y pasa el sostén a «de pie» en 5 s", "Pitch estable; la cuerda se afloja"],
                 ["4", "—", "ENTER (b)", "Brazo izquierdo adelante (8 s)", "Pitch casi quieto"],
                 ["5", "—", "ENTER (v)", "Brazos a la <b>pose de espera</b> (L, sobre la mesa, 8 s)", "Ídem"],
                 ["6", "—", "ENTER (c)", "Sostén a «colgado», estabilizador fuera", "—"],
                 ["7", "<b>Subir el polipasto</b> hasta que cuelgue (pies &lt; 15 %). <b>Retirar la mesa</b>", "q",
                  "Pide escribir SI (mesa retirada). <b>Salida segura</b>: brazos a la <b>pose de soltar</b> (abajo, codos "
                  "60°, 10 s), después amortigua (0.5 s) y sale. Las piernas no se mueven", "Que las manos no toquen nada"]],
                [8 * mm, 38 * mm, 20 * mm, 68 * mm, 40 * mm]),
          Spacer(1, 4),
          recuadro("<b>Primera vez en el robot: SOLO el paso 1</b> (sin bajar el polipasto). Probar ahí las paradas: "
                   "espacio, L1, Ctrl+C una vez (congela), L2+B (amortigua). Salir con q.", AMARILLO_CLARO,
                   colors.HexColor("#c9a227")),
          P("La línea de estado (cada 0.5 s) muestra: fase, Hz del lazo, pitch y roll, carga mandada / estimada y el par "
            "del estabilizador.")]

    s += [KeepTogether([P("5. Paradas", "h1"),
          tabla([["Cómo", "Efecto"],
                 ["<b>Espacio</b>, <b>L1</b> en el mando, <b>primer Ctrl+C</b>", "<b>Congela</b>: sostiene donde está"],
                 ["<b>a</b>, <b>L2+B</b> en el mando, <b>segundo Ctrl+C</b>",
                  "<b>Amortigua</b>: kp y par a 0 en 0.5 s, queda el kd (frena): cae despacio en la cuerda"],
                 ["Automáticas: rt/lowstate callado o de dos fuentes, motor en fallo, temperatura, error interno", "Amortigua"],
                 ["Automáticas: una junta muy lejos de su consigna (choque)", "Congela"],
                 ["Automática: de pie, inclinación > 10°", "Apaga el estabilizador y sostiene la postura (la cuerda lo recoge)"],
                 ["Se corta el SSH", "El programa sigue: congela, y cuando el robot cuelga termina solo"],
                 ["El programa muere", "El robot no recibe órdenes: el firmware deja los motores sin par a los ~0.2 s → cae en la cuerda"]],
                [80 * mm, 94 * mm]),
          recuadro("En Debug el robot <b>no</b> atiende L2+B por sí mismo: lo hace este programa leyendo el mando. "
                   "Si el programa no corre, el mando no para nada. <b>La cuerda es la última red de todas.</b>",
                   ROJO_CLARO, ROJO)])]

    s += [P("6. Practicarlo antes en el simulador (gemelo)", "h1"),
          tabla([["Terminal", "Comando"],
                 ["1 (ventana del gemelo)", M("./sim/gemelo.sh --hz-lowstate 100 --sin-mesa")],
                 ["1, con los defectos del robot real", M("./sim/gemelo.sh --hz-lowstate 100 --imperfecciones robot_real")],
                 ["2 (el programa)", M("./pc.sh herramientas/arnes.py --sim --hz 100")]],
                [55 * mm, 119 * mm]),
          P("En la <b>ventana del gemelo</b>: <b>8</b> o flecha abajo baja el polipasto, <b>7</b> o flecha arriba lo sube, "
            "<b>9</b> quita o pone la cuerda, <b>Retroceso</b> reinicia. En la terminal 2, ENTER como en el robot, y "
            "<b>-</b> / <b>+</b> también bajan y suben el polipasto. <b>--sin-mesa</b>: sin la mesa (con ella, al salir "
            "las manos chocan con el tablero: en el robot hay que retirarla). "
            "En el gemelo no hay mando: L1 y L2+B no existen; usa espacio, a y Ctrl+C."),
          P("Cierra antes el simulador de Unitree si está abierto (mismo dominio DDS). Si algo raro pasa, "
            "<font name='DVM'>ps -ef | grep -E \"gemelo|multiprocessing\"</font> y cierra lo que haya quedado.")]

    s += [P("7. Si algo no va", "h1"),
          tabla([["Síntoma", "Qué hacer"],
                 ["comprobar.py: <i>no llega rt/lowstate</i>", "Red (Wi-Fi), robot encendido, interfaz eth0 en el robot (se ejecuta allí con ejecutar.sh)"],
                 ["comprobar.py: <i>llega de DOS fuentes</i>", "Hay otro simulador u otro robot en el mismo dominio: cerrarlo"],
                 ["comprobar.py: <i>alguien publica en rt/lowcmd</i>", "El control de Unitree (FSM 201) u otro programa: el cuerpo no arrancará con eso"],
                 ["CheckMode <i>'ai'</i>", "El control de Unitree sigue activo e ignora rt/lowcmd: arnes.py pedirá SOLTAR (robot colgado)"],
                 ["Cámara a 480 Mbps", "Otro puerto o cable; ./camara.sh usb hasta que diga 5000"],
                 ["El robot se inclina de pie más de lo normal", "Desfase modelo–robot (~5°): pendiente el paso «nivelar» (ver bitácora)"],
                 ["Una parada que no entiendes", "./desplegar.sh --traer y mirar eventos.csv y registro.csv antes de repetir"]],
                [70 * mm, 104 * mm])]

    s += [KeepTogether([P("8. ¿Cómo sabe cuánto peso llevan los pies?", "h1"),
          P("El H1-2 <b>no tiene sensores de fuerza en los pies</b> que lleguen por rt/lowstate (solo motores, IMU y mando). "
            "La carga se <b>estima</b> con el par que miden las rodillas y las caderas: el modelo dice qué par harían "
            "colgado (0 %) y de pie (100 %), y la medida cae entre los dos. Colgado se hace una <b>tara</b> (ese valor es "
            "el cero). La cuerda lleva el resto. No hay balanza en la cuerda: además del número, mirar si la cuerda "
            "está tensa o floja. En el gemelo, la carga «real» sale de la física y se muestra entre paréntesis.")])]
    return s


def pie(canvas, doc):
    canvas.saveState()
    canvas.setFont("DV", 7.5)
    canvas.setFillColor(colors.HexColor("#777777"))
    canvas.drawString(18 * mm, 10 * mm, "Reto de manipulación H1-2 · Procedimiento en el robot")
    canvas.drawRightString(192 * mm, 10 * mm, f"página {doc.page}")
    canvas.restoreState()


def main():
    doc = SimpleDocTemplate(SALIDA, pagesize=A4, leftMargin=18 * mm, rightMargin=18 * mm, topMargin=15 * mm,
                            bottomMargin=17 * mm, title="Procedimiento en el robot real", author="Reto de manipulación H1-2")
    doc.build(contenido(), onFirstPage=pie, onLaterPages=pie)
    print(f"PDF en {SALIDA}")


if __name__ == "__main__":
    main()
