"""Markdown sencillo -> PDF (reportlab), para llevar impresas las guías de docs/.

    ./pc.sh herramientas/pdf/md_a_pdf.py docs/COMANDOS_SESION.md          # -> docs/COMANDOS_SESION.pdf

Entiende lo que usan nuestras guías: títulos (#, ##, ###), párrafos, listas (- y 1.) con sangría, bloques de código
(```), tablas con | y `código`, **negrita** y *cursiva* en línea. Nada más (sin imágenes ni enlaces).
"""
import html
import os
import re
import sys

from reportlab.lib import colors
from reportlab.lib.pagesizes import A4
from reportlab.lib.styles import ParagraphStyle
from reportlab.lib.units import mm
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.pdfmetrics import registerFontFamily
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.platypus import KeepTogether, Paragraph, Preformatted, SimpleDocTemplate, Spacer, Table, TableStyle

F = "/usr/share/fonts/truetype/dejavu/"
pdfmetrics.registerFont(TTFont("DV", F + "DejaVuSans.ttf"))
pdfmetrics.registerFont(TTFont("DVB", F + "DejaVuSans-Bold.ttf"))
pdfmetrics.registerFont(TTFont("DVI", F + "DejaVuSans-Oblique.ttf"))
pdfmetrics.registerFont(TTFont("DVM", F + "DejaVuSansMono.ttf"))
registerFontFamily("DV", normal="DV", bold="DVB", italic="DVI", boldItalic="DVB")

AZUL = colors.HexColor("#1f4e79")
AZUL_CLARO = colors.HexColor("#dbe8f5")
GRIS = colors.HexColor("#f2f2f2")
ST = {
    "h1": ParagraphStyle("h1", fontName="DVB", fontSize=17, leading=21, textColor=AZUL, spaceAfter=6),
    "h2": ParagraphStyle("h2", fontName="DVB", fontSize=12.5, leading=16, textColor=AZUL, spaceBefore=9, spaceAfter=4),
    "h3": ParagraphStyle("h3", fontName="DVB", fontSize=10.5, leading=14, textColor=AZUL, spaceBefore=5, spaceAfter=2),
    "p": ParagraphStyle("p", fontName="DV", fontSize=9.2, leading=12.6, spaceAfter=3),
    "li": ParagraphStyle("li", fontName="DV", fontSize=9.2, leading=12.4, spaceAfter=1.5),
    "celda": ParagraphStyle("c", fontName="DV", fontSize=8.4, leading=10.8),
    "cab": ParagraphStyle("cb", fontName="DVB", fontSize=8.4, leading=10.8, textColor=colors.white),
    "code": ParagraphStyle("code", fontName="DVM", fontSize=7.9, leading=10.2),
}


def en_linea(t):
    """**negrita**, *cursiva* y `codigo` -> marcas de reportlab (escapando lo demas). El codigo se aparta antes para que
    la negrita pueda contenerlo (**`[p]` otra vez**)."""
    codigos = []

    def guardar(m):
        codigos.append(m.group(1))
        return f"\x00{len(codigos) - 1}\x00"
    t = re.sub(r"`([^`]+)`", guardar, t)
    t = html.escape(t)
    t = re.sub(r"\*\*(.+?)\*\*", r"<b>\1</b>", t)
    t = re.sub(r"(?<![\w*])\*(?!\s)(.+?)(?<!\s)\*(?!\w)", r"<i>\1</i>", t)
    return re.sub(r"\x00(\d+)\x00", lambda m: f"<font name='DVM' backColor='#eeeeee'>{html.escape(codigos[int(m.group(1))])}"
                  "</font>", t)


ANCHO_CODIGO = 100       # caracteres por linea de codigo en A4 con DejaVu Sans Mono 7.9 (caben ~101)


def partir_codigo(linea):
    """Una linea de codigo demasiado larga: el comentario (# ...) pasa a la linea siguiente, alineado debajo."""
    if len(linea) <= ANCHO_CODIGO:
        return [linea]
    m = re.match(r"^(.*?\S)\s{2,}(#.*)$", linea)
    if m and len(m.group(1)) <= ANCHO_CODIGO:
        com, out = m.group(2), [m.group(1)]
        sangria = "    "
        while com:
            out.append(sangria + com[:ANCHO_CODIGO - len(sangria)])
            com = com[ANCHO_CODIGO - len(sangria):]
        return out
    return [linea[k:k + ANCHO_CODIGO] for k in range(0, len(linea), ANCHO_CODIGO)]


def tabla(filas, ancho):
    filas = [f for f in filas if not re.match(r"^\s*\|?\s*:?-{2,}", f)]
    celdas = [[c.strip() for c in f.strip().strip("|").split("|")] for f in filas]
    n = max(len(c) for c in celdas)
    datos = []
    for k, fila in enumerate(celdas):
        fila += [""] * (n - len(fila))
        datos.append([Paragraph(en_linea(c), ST["cab"] if k == 0 else ST["celda"]) for c in fila])
    largos = [max(len(re.sub(r"[`*]", "", celdas[k][j] if j < len(celdas[k]) else "")) for k in range(len(celdas)))
              for j in range(n)]
    tot = sum(max(11, v) for v in largos)
    anchos = [ancho * max(11, v) / tot for v in largos]
    t = Table(datos, colWidths=anchos, repeatRows=1)
    t.setStyle(TableStyle([("BACKGROUND", (0, 0), (-1, 0), AZUL), ("GRID", (0, 0), (-1, -1), 0.4, colors.grey),
                           ("VALIGN", (0, 0), (-1, -1), "TOP"), ("ROWBACKGROUNDS", (0, 1), (-1, -1), [colors.white, GRIS]),
                           ("LEFTPADDING", (0, 0), (-1, -1), 3), ("RIGHTPADDING", (0, 0), (-1, -1), 3)]))
    return t


def convertir(md, ancho):
    lineas, flujo, i = md.split("\n"), [], 0
    while i < len(lineas):
        l = lineas[i]
        s = l.strip()
        if s.startswith("```"):
            ind = len(l) - len(l.lstrip())
            j, bloque = i + 1, []
            while j < len(lineas) and not lineas[j].strip().startswith("```"):
                bloque.append(lineas[j][ind:] if lineas[j][:ind].strip() == "" else lineas[j])
                j += 1
            pre = Preformatted("\n".join(x for b_ in bloque for x in partir_codigo(b_)), ST["code"])
            t = Table([[pre]], colWidths=[ancho - ind * 2.2 * mm])
            t.setStyle(TableStyle([("BACKGROUND", (0, 0), (-1, -1), GRIS), ("BOX", (0, 0), (-1, -1), 0.4, colors.grey),
                                   ("LEFTPADDING", (0, 0), (-1, -1), 5), ("TOPPADDING", (0, 0), (-1, -1), 3),
                                   ("BOTTOMPADDING", (0, 0), (-1, -1), 3)]))
            t.hAlign = "RIGHT" if ind else "LEFT"
            flujo += [t, Spacer(1, 3)]
            i = j + 1
            continue
        if s.startswith("|"):
            j = i
            while j < len(lineas) and lineas[j].strip().startswith("|"):
                j += 1
            flujo += [tabla(lineas[i:j], ancho), Spacer(1, 4)]
            i = j
            continue
        m = re.match(r"^(#{1,3})\s+(.*)", s)
        if m:
            p = Paragraph(en_linea(m.group(2)), ST["h" + str(len(m.group(1)))])
            flujo.append(KeepTogether([p]))
            i += 1
            continue
        m = re.match(r"^(\s*)([-*]|\d+\.)\s+(.*)", l)
        if m:
            nivel = len(m.group(1)) // 3
            vineta = "•" if m.group(2) in "-*" else m.group(2)
            texto = m.group(3)
            j = i + 1
            while j < len(lineas) and lineas[j].strip() and not re.match(r"^\s*([-*]|\d+\.)\s+", lineas[j]) \
                    and not lineas[j].strip().startswith(("```", "|", "#")):
                texto += " " + lineas[j].strip()
                j += 1
            est = ParagraphStyle("lin", parent=ST["li"], leftIndent=6 * mm * (nivel + 1), bulletIndent=6 * mm * nivel + 1)
            flujo.append(Paragraph(en_linea(texto), est, bulletText=vineta))
            i = j
            continue
        if not s:
            i += 1
            continue
        texto, j = s, i + 1
        while j < len(lineas) and lineas[j].strip() and not lineas[j].strip().startswith(("```", "|", "#", "- ")) \
                and not re.match(r"^\s*\d+\.\s", lineas[j]):
            texto += " " + lineas[j].strip()
            j += 1
        flujo.append(Paragraph(en_linea(texto), ST["p"]))
        i = j
    return flujo


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    ent = sys.argv[1]
    sal = sys.argv[2] if len(sys.argv) > 2 else os.path.splitext(ent)[0] + ".pdf"
    md = open(ent, encoding="utf-8").read()
    titulo = next((l[2:] for l in md.split("\n") if l.startswith("# ")), os.path.basename(ent))

    def pie(c, d):
        c.saveState()
        c.setFont("DV", 7.5)
        c.setFillColor(colors.grey)
        c.drawString(15 * mm, 9 * mm, titulo)
        c.drawRightString(A4[0] - 15 * mm, 9 * mm, f"Página {d.page}")
        c.restoreState()
    doc = SimpleDocTemplate(sal, pagesize=A4, leftMargin=15 * mm, rightMargin=15 * mm, topMargin=14 * mm,
                            bottomMargin=16 * mm, title=titulo)
    doc.build(convertir(md, A4[0] - 30 * mm), onFirstPage=pie, onLaterPages=pie)
    print(f"PDF: {sal}")


if __name__ == "__main__":
    main()
