"""Genera docs/Sesion_robot_hasta_nivel1.pdf: todo lo que hay que hacer en el robot real, en orden, desde encenderlo
hasta el nivel 1 (lectura de sensores, Hito 0, mesa, calibracion, mano, nivel 1).

    ./pc.sh herramientas/pdf/generar_sesion_pdf.py
"""
import os
import sys

from reportlab.lib.pagesizes import A4
from reportlab.lib.units import mm
from reportlab.platypus import KeepTogether, SimpleDocTemplate, Spacer

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from generar_procedimiento_pdf import (AMARILLO_CLARO, AZUL, AZUL_CLARO, ROJO, ROJO_CLARO, VERDE_CLARO,  # noqa: E402
                                       P, Paragraph, recuadro, st, tabla, colors)

RAIZ = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SALIDA = os.path.join(RAIZ, "docs", "Sesion_robot_hasta_nivel1.pdf")
AMBAR = colors.HexColor("#b28704")
VERDE = colors.HexColor("#2e7d32")


def m(t):
    return f"<font name='DVM'>{t}</font>"


def M(t):
    return Paragraph(t, st["cmd"])


def pasos(filas, anchos=(9 * mm, 72 * mm, 75 * mm, 18 * mm)):
    return tabla([["#", "Comando (en la laptop)", "Qué mirar / qué hacer", "¿Mueve?"]] + filas, list(anchos))


def contenido():
    s = []
    s += [P("Sesión en el robot: de encenderlo al Nivel 1", "titulo"),
          P("Reto de manipulación del H1-2 · todo en orden, con lo que hay que comprobar en cada paso · versión del 7 "
            "de diciembre de 2026. Generado desde " + m("herramientas/pdf/generar_sesion_pdf.py") + ".", "sub"),
          Spacer(1, 6),
          recuadro("<b>Reglas:</b> la <b>cuerda</b> del arnés siempre puesta; <b>una persona con el mando</b> (L2+B "
                   "amortigua, L1 congela) sin otra tarea; otra en la <b>manivela</b> del polipasto; otra en el "
                   "<b>teclado</b>; el <b>instructor</b> presente. Nadie dentro del alcance de los brazos cuando "
                   "se mueven. Todo lo que mueve pide una palabra (MOVER / SOLTAR / SI).", ROJO_CLARO, ROJO),
          Spacer(1, 4),
          recuadro("<b>Nada de esto está probado todavía en el robot.</b> Todo funciona en el gemelo con las "
                   "imperfecciones del robot real (pulgar derecho incluido). La primera vez, cada paso despacio y "
                   "mirando. Si algo no cuadra: parar, " + m("./desplegar.sh --traer") + " y mirar el registro antes "
                   "de repetir.", AMARILLO_CLARO, AMBAR),
          P("Terminales: todas en " + m("~/unitree_scripts/reto_manipulacion") + ". <b>A</b> = comandos sueltos; "
            "<b>B</b> = arnes.py (el cuerpo; se queda abierta toda la sesión); <b>C</b> = visor de la cámara "
            "(opcional). Navegador: " + m("http://192.168.0.143:5001") + " (medir_mesa) y " +
            m("http://192.168.0.143:5002") + " (ver_camara).")]

    s += [P("0. Antes de ir (en la laptop)", "h1"),
          tabla([["☐", "Qué", "Cómo"],
                 ["☐", "Las pruebas automáticas pasan", m("./pc.sh -m pytest -q tests")],
                 ["☐", "Distancia d de la mesa", "En " + m("config/reto.yaml") + ", " + m("escena.d_borde_mesa") +
                  ". Con 0.20 la diana del fondo-centro queda al límite (falló 5 de 10 en el gemelo); con 0.18 y "
                  "0.17, todas. <b>Recomendado 0.18</b> (el muslo toca a menos de 0.17: medido por el equipo anterior)"],
                 ["☐", "Primera tirada a doble duración (PDF §8)", m("nivel1: t_ir_s, t_bajar_s, t_subir_s") +
                  " a 16 s; " + m("calibracion: t_mover_s") + " puede quedarse en 8"],
                 ["☐", "Material", "4 cruces de cinta masking (tiras de 10 × 2.4 cm), wincha/regla, báscula de "
                  "cocina, cinta para marcar las huellas de los pies, este PDF"],
                 ["☐", "Marcadores", "ArUco de la mesa (IDs 2, 3 al fondo; 4, 5 delante) y del dorso de las manos "
                  "(ID 0 izquierda, 1 derecha, 5 cm): ¿siguen pegados? Si no, reimprimir (DICT_4X4_50)"]],
                [8 * mm, 52 * mm, 114 * mm])]

    s += [P("1. Conexión y código (robot colgado, sin mover)", "h1"),
          pasos([["1", m("ssh unitree@192.168.0.143"), "Wi-Fi " + m("UTEC_H1_2") + ". Sale y vuelve: conecta", "No"],
                 ["2", m("./desplegar.sh"), "Copia el código y la configuración al PC4", "No"],
                 ["3", m("./ejecutar.sh herramientas/comprobar_entorno.py"), "Solo la primera vez: SDK, numpy, "
                  "pinocchio, pymodbus, pyrealsense2, mujoco, cv2.aruco: todo OK (si falta algo: "
                  + m("./instalar_entorno.sh") + " con ayuda)", "No"]])]

    s += [P("2. Sensores y cámara (solo lectura)", "h1"),
          pasos([["4", m("~/unitree_scripts/camara.sh parar"), "Cierra la cámara del curso si estaba abierta", "No"],
                 ["5", m("./camara.sh usb"), "Tiene que decir <b>5000 Mbps</b> (si 480: otro puerto/cable)", "No"],
                 ["6", m("./camara.sh"), "Servidor de la D435i en el PC4 (pide la contraseña de sudo)", "No"],
                 ["7", m("./ejecutar.sh herramientas/comprobar.py"), "Tiene que decir <b>LISTO</b>: rt/lowstate llega "
                  "de una sola fuente, nadie publica en rt/lowcmd, batería, motores sin fallo, manos responden, "
                  "cámara con fotogramas", "No"],
                 ["8", "Terminal C: " + m("./ejecutar.sh herramientas/ver_camara.py") + " → navegador :5002",
                  "Se ve la mesa, nítida, sin reflejos fuertes (luz: ni sol directo ni focos sobre el tablero); "
                  "profundidad válida > 90 % sobre el tablero. Se deja abierto", "No"],
                 ["9", "Lo que dice comprobar.py de las manos", "<b>Pulgar derecho:</b> anotar su ángulo (DOF 4 y 5) y "
                  "si tiene error. Con error 5 / status 7, probar a borrarlo con la herramienta del curso ("
                  + m("manos.sh borrar-error der") + "). nivel1.py usa los ángulos medidos para planificar", "No"]])]

    s += [P("3. Hito 0: de pie en el arnés (terminal B)", "h1"),
          P("Detalle en " + m("docs/Procedimiento_robot.pdf") + ". Resumen:"),
          pasos([["10", m("./ejecutar.sh herramientas/arnes.py --robot"), "Se queda abierto toda la sesión. Línea "
                  "de estado: fase, <b>Hz (500)</b>, pitch, roll, carga de los pies", "—"],
                 ["11", "<b>[t]</b> → MOVER (y SOLTAR si el control de Unitree estaba activo)", "Robot COLGADO. Toma "
                  "los motores (kp de 0 a 1) y va a la postura de pie colgado; tara la carga (debe decir «carga tarada»; "
                  "colgado el robot real marca ~−18 %: es desfase del par y se acepta). MOVER en MAYÚSCULAS", "Sí"],
                 ["12", "Manivela: bajar", "Hasta que los pies lleven 40–90 %", "—"],
                 ["13", "<b>[n]</b> nivelar, luego <b>[e]</b> de pie", "Quieto 2 s; luego estabilizador. Bajar un poco "
                  "más (pies 85–100 %, cuerda casi floja). Pitch y roll quietos (±0.5°)", "Sí"],
                 ["14", "<b>[v]</b> pose de espera", "Brazos en L, por encima de la mesa (8 s)", "Sí"],
                 ["15", "Mirar 30 s", "Hz fijo en 500 con el visor abierto (si baja: cerrar el visor o "
                  + m("--fps 5 --sin-profundidad") + "). Sin vibración", "—"],
                 ["15b", m("./ejecutar.sh herramientas/grabar_estado.py --robot --nombre de_pie") + " (10 s) → "
                  "laptop: " + m("./pc.sh herramientas/altura_pelvis.py datos/estado_*_de_pie.csv"), "<b>DATO</b>: altura "
                  "de la pelvis de pie → " + m("cinematica.altura_pelvis") + " en la config", "No"]])]

    s += [P("4. Hito 1: la mesa en su sitio (terminal A)", "h1"),
          pasos([["16", m("./ejecutar.sh herramientas/medir_mesa.py --vivo") + " → navegador :5001", "Acercar la "
                  "mesa a lo que dice (con la cámara nominal puede errar unos cm). Mesa sin bandejas ni objetos", "No"],
                 ["17", "Comprobar el <b>muslo</b>", "Con la mesa a la d elegida, el muslo y la base del pórtico NO "
                  "tocan el carrito (mirar de lado). Si tocan: alejar y subir d en la config", "No"],
                 ["18", "Regla: d, lateral, giro", "d = frente del pecho → borde cercano; lateral = (izq − der)/2 "
                  "desde la línea media (cinta entre los pies); giro de la mesa (ver PROCEDIMIENTO_ROBOT.md)", "No"],
                 ["19", m("./ejecutar.sh herramientas/medir_mesa.py --imu robot --ajustar-plano --regla D LAT GIRO"),
                  "Corrige la cámara con la mesa → " + m("datos/camara_provisional.json") + ". Anotar el antes y "
                  "el después", "No"],
                 ["20", m("./ejecutar.sh herramientas/medir_mesa.py --camara provisional --vivo"), "Mover la mesa "
                  "hasta <b>MESA EN SU SITIO</b>. Frenos. Comprobar con la regla. Marcar las huellas de los pies con "
                  "cinta (para contar pasos)", "No"],
                 ["20b", m("./ejecutar.sh herramientas/medir_mesa.py --camara provisional") + " y "
                  + m("./ejecutar.sh herramientas/grabar_dataset.py --nombre mesa_vacia --n 20"), "<b>DATO</b>: la "
                  "mesa fijada (d, lateral, giro) y la mesa vacía grabada (pruebas de percepción, ruido §6.1.2)", "No"]])]

    s += [P("5. Hito 2: calibrar la cámara con las manos", "h1"),
          pasos([["21", "Terminal B: <b>[p]</b> prestar los brazos", "Robot de pie ([e] hecho) y en la pose de espera "
                  "([v]). Dice «Brazos PRESTADOS». Sin prisa: esperan quietos", "No"],
                 ["22", m("./ejecutar.sh herramientas/calibrar_camara.py --robot --solo-poses"), "Genera las poses "
                  "(~15 por mano) sin mover: deben salir 15 y 15", "No"],
                 ["23", m("./ejecutar.sh herramientas/calibrar_camara.py --robot"), "Pide MOVER. Cada mano a ~15 "
                  "poses con el dorso hacia la cámara (8 s cada una, ~5 min). En el visor se ven los marcadores. "
                  "Al final: residuo (bueno: &lt; 2 px y &lt; 5 mm) y " + m("datos/calibracion.json"), "<b>Sí</b>"],
                 ["24", "Si muchas poses dicen «NO se ve el marcador»", "Marcador despegado, tapado o con reflejos; "
                  "luz. Con &lt; 8 muestras no calibra", "—"],
                 ["25", m("./ejecutar.sh herramientas/ver_camara.py --dianas --camara calibracion") + " (terminal C, "
                  "reiniciar el visor)", "Poner una cruz en un punto medido con la regla: la posición que escribe "
                  "en la imagen tiene que coincidir (± 1 cm)", "No"],
                 ["25b", m("./ejecutar.sh herramientas/medir_quieto.py --camara calibracion"), "<b>DATO</b> (60 s, "
                  "robot de pie QUIETO, nadie delante, brazos en espera): vibración de la cámara §6.1.5, ruido de la "
                  "profundidad §6.1.2 y deriva del yaw de la IMU", "No"],
                 ["25c", "B: [p]; " + m("./ejecutar.sh herramientas/curva_pasos.py --robot --lado izquierda"),
                  "<b>DATO</b> §6.3.1: el mismo movimiento en 8, 10, 20 y 30 s; giro, inclinación y piernas (~3 min). "
                  "Pide MOVER", "<b>Sí</b>"]]),
          Spacer(1, 4),
          P("La mano: calibrar el contacto con la báscula", "h2"),
          pasos([["26", m("./ejecutar.sh herramientas/nivel1.py --robot --probar-mano izquierda"), "La mano en "
                  "«señalar» y el táctil y FORCE_ACT del índice en vivo. Apretar la yema contra la báscula a ~50, "
                  "100 y 300 gf y anotar la «suma» y la «FORCE_ACT». Ctrl+C abre la mano", "Mano"],
                 ["27", "Lo mismo con " + m("--probar-mano derecha"), "(el pulgar averiado no importa aquí)", "Mano"],
                 ["27b", m("./ejecutar.sh herramientas/fuerza_mano.py --robot --lado izquierda") + " (y derecha)",
                  "<b>DATO</b> §6.4.2: el dedo cierra contra la báscula con FORCE_SET 100–800 gf; escribir lo que marca "
                  "la báscula en cada uno. Da también el táctil por gramo", "Dedo"],
                 ["28", "Ajustar umbrales y " + m("./desplegar.sh"), "En " + m("config/reto.yaml, nivel1: umbral_tactil, "
                  "umbral_tactil_suma, umbral_fuerza_gf") + " para que salte con ~30–50 gf y no en reposo", "No"]])]

    s += [P("6. Hito 3: comprobar la salida segura (con el instructor)", "h1"),
          P("El supervisor (" + m("reto/supervisor.py") + ") va dentro de nivel1 y calibrar_camara: vigila giro > 5°, "
            "roll/pitch > 10°, posible paso (una junta de la pierna se mueve > 5°), choque (error de seguimiento), "
            "fuerza > 1200 gf, cámara sin imagen o tapada, mano sin respuesta, error o Ctrl+C. Salida segura: congelar "
            "el brazo, subir las manos 10 cm, abrirlas, pose de espera y devolver los brazos. Registro a 50 Hz en "
            + m("supervisor.csv") + ". El entregable del Hito 3 es ver que aborta al tapar la cámara y al girar:"),
          pasos([["29", "Pegar 4 cruces; [p] en B; " + m("./ejecutar.sh herramientas/nivel1.py --robot --camara "
                  "calibracion"), "Cuando la primera mano BAJE, alguien <b>tapa la cámara</b> con un cartón. Tiene "
                  "que salir «SALIDA SEGURA: cámara tapada» y los 5 pasos (mano arriba, espera, brazos devueltos)", "Sí"],
                 ["30", "[p] en B; " + m("./ejecutar.sh herramientas/nivel1.py --robot --camara calibracion "
                  "--simular-giro 40"), "A los 40 s el supervisor ve un giro de 6° (simulado: el robot no gira) → "
                  "salida segura", "Sí"],
                 ["31", m("./desplegar.sh --traer"), "Registros de las dos pruebas: " + m("supervisor_eventos.csv") +
                  " y " + m("supervisor.csv") + " (entregable del Hito 3)", "No"]]),
          Spacer(1, 4)]

    s += [P("7. Nivel 1: tocar las dianas", "h1"),
          Spacer(1, 4),
          pasos([["32", "Pegar las 4 cruces", "Dentro de la zona de recogida (40 × 25 cm centrada en el tablero), "
                  "separadas ≥ 12 cm. En el visor (" + m("--dianas") + "): las 4 marcadas en rojo", "No"],
                 ["33", m("./ejecutar.sh herramientas/nivel1.py --robot --camara calibracion --solo-plan"), "Las 4 "
                  "vistas y las 4 con plan (si una dice SIN PLAN: fuera de alcance, acercarla). "
                  + m("./desplegar.sh --traer") + " y mirar " + m("datos/nivel1_*/dianas.png"), "No"],
                 ["34", "Terminal B: <b>[p]</b>", "(nivel1 devuelve los brazos al acabar: [p] antes de cada tirada)", "No"],
                 ["35", m("./ejecutar.sh herramientas/nivel1.py --robot --camara calibracion"), "Pide MOVER. Manos en "
                  "«señalar» (avisa si el pulgar derecho no llega: OK, el plan lo tiene en cuenta). Cada diana: va "
                  "encima, baja, CONTACTO, sube. ~2 min (~4 a doble duración)", "<b>Sí</b>"],
                 ["36", "Tras cada toque: regla", "Distancia de la yema al centro de la cruz (≤ 2 cm). Pies en sus "
                  "huellas (un pie movido 5 cm = un paso)", "—"],
                 ["37", "Al acabar", "«brazos devueltos». " + m("./desplegar.sh --traer") + ": " +
                  m("datos/nivel1_*/resumen.json") + " (contactos, fuerzas) y " + m("registro.csv"), "No"],
                 ["38", m("./pc.sh herramientas/metricas.py datos/nivel1_&lt;fecha&gt; --regla E1 E2 E3 E4 --pasos 0"),
                  "Métricas del PDF §9 (para el informe): error con regla (cm, por diana), fuerza, pasos, yaw máximo, "
                  "fuerza por dedo, tiempo por diana", "No"],
                 ["38b", m("./pc.sh herramientas/analizar_contacto.py datos/nivel1_*"), "§6.4.4: qué señal detecta "
                  "antes el contacto (táctil, fuerza del dedo, error del brazo)", "No"]])]

    s += [P("8. Cerrar", "h1"),
          pasos([["39", "Terminal B: <b>[c]</b>, manivela: subir hasta pies &lt; 15 %", "El robot vuelve a colgar", "Sí"],
                 ["40", "<b>RETIRAR LA MESA</b>, luego <b>q</b> → SI", "Salida segura: los brazos bajan a la altura "
                  "de la mesa y luego amortigua", "Sí"],
                 ["41", m("./camara.sh parar") + " y " + m("./desplegar.sh --traer"), "Datos a la laptop", "No"]])]

    s += [P("9. Mapa de datos (para los hitos, el nivel 1 y el informe)", "h1"),
          P("Lo que falta en cada momento: " + m("./pc.sh herramientas/datos_pendientes.py") + " (después de "
            + m("./desplegar.sh --traer") + "). <b>Solo lectura</b> = no mueve nada ni toca el control: esos los "
            "puede lanzar Claude si se lo pides; los que mueven, siempre tú."),
          tabla([["Dato", "PDF", "Paso", "Programa", "Mueve"],
                 ["Altura de la pelvis de pie", "§6.1.1", "15b", m("grabar_estado.py") + " + " + m("altura_pelvis.py"), "Solo lectura"],
                 ["Mesa fijada (d, lateral, giro)", "Hito 1", "20b", m("medir_mesa.py"), "Solo lectura"],
                 ["Mesa vacía grabada", "§6.1.2", "20b", m("grabar_dataset.py"), "Solo lectura"],
                 ["Calibración cámara–torso + error; consignas vs medidas", "§6.1.3–4", "23", m("calibrar_camara.py"), "Brazos"],
                 ["Vibración de la cámara, ruido, deriva del yaw", "§6.1.2, 6.1.5", "25b", m("medir_quieto.py"), "Solo lectura"],
                 ["Curva de pasos y giro frente a la duración", "§6.3.1–2", "25c", m("curva_pasos.py"), "Brazo"],
                 ["Fuerza real frente a FORCE_SET; táctil por gramo", "§6.4.2", "27b", m("fuerza_mano.py"), "Un dedo"],
                 ["Umbrales de contacto", "§6.4.4", "26–28", m("nivel1.py --probar-mano"), "Mano"],
                 ["Mapa de alcance definitivo", "§6.1.1", "laptop", m("mapa_alcance.py --camara calibracion --altura-pelvis H"), "No (laptop)"],
                 ["Salida segura: tapar la cámara / giro", "Hito 3", "29–30", m("nivel1.py") + " (+ " + m("--simular-giro") + ")", "Brazos"],
                 ["Tiradas del nivel 1 + error con regla + huellas", "§9", "35–38", m("nivel1.py") + ", " + m("metricas.py"), "Brazos"],
                 ["Qué señal detecta antes el contacto", "§6.4.4", "38b", m("analizar_contacto.py"), "No (laptop)"],
                 ["Dónde quedó el pulgar derecho", "nota", "9", m("comprobar.py"), "Solo lectura"]],
                [56 * mm, 20 * mm, 13 * mm, 63 * mm, 22 * mm])]

    s += [KeepTogether([P("Paradas", "h2"),
          tabla([["Cómo", "Qué pasa"],
                 ["Ctrl+C en el programa de la terminal A (calibrar, nivel1)", "Brazos detenidos donde están y "
                  "devueltos; manos abiertas. El robot sigue de pie"],
                 ["Espacio en B, L1, primer Ctrl+C en B", "Congela todo (recuperable: [c], polipasto, [n], [e])"],
                 ["L2+B, [a], segundo Ctrl+C en B", "Amortigua: cae despacio en la cuerda. Fin: volver a lanzar"],
                 ["El programa de A se cuelga / se corta el SSH", "A los 2 s sin latido, brazos detenidos"],
                 ["Automáticas (B)", "Inclinación > 10°, lazo lento, error de seguimiento (choque), rt/lowstate "
                  "callado, motor en fallo, temperatura"]],
                [70 * mm, 104 * mm])])]

    s += [KeepTogether([P("Si algo no va", "h2"),
          tabla([["Síntoma", "Qué hacer"],
                 ["comprobar.py no dice LISTO", "Ver qué falla: red, otro programa en rt/lowcmd, cámara, manos"],
                 ["Vibra de pie", "Hz de arnes: ¿baja de 500? Cerrar el visor. ¿Cuerda con peso? ¿Nivelado?"],
                 ["medir_mesa no encuentra la mesa", "Luz, ArUco tapados; la mesa demasiado lejos o girada > 3°"],
                 ["calibrar: residuo grande (> 3 px)", "Algún marcador mal pegado o detectado al revés: repetir; "
                  + m("--resolver datos/calibracion_<fecha>") + " recalcula sin mover"],
                 ["nivel1: no ve las 4 dianas", "Luz, cinta arrugada o fuera de la zona; ver_camara --dianas"],
                 ["nivel1: SIN CONTACTO", "Umbrales del táctil (paso 28) o diana al límite del alcance (acercar)"],
                 ["Toca lejos de la cruz", "Calibración: repetir el paso 23; comprobar con el paso 25"]],
                [62 * mm, 112 * mm])])]
    return s


def pie(canvas, doc):
    canvas.saveState()
    canvas.setFont("DV", 7.5)
    canvas.setFillColor(colors.HexColor("#777777"))
    canvas.drawString(18 * mm, 10 * mm, "Reto de manipulación H1-2 · Sesión en el robot hasta el Nivel 1")
    canvas.drawRightString(192 * mm, 10 * mm, f"página {doc.page}")
    canvas.restoreState()


def main():
    doc = SimpleDocTemplate(SALIDA, pagesize=A4, leftMargin=18 * mm, rightMargin=18 * mm, topMargin=15 * mm,
                            bottomMargin=17 * mm, title="Sesión en el robot hasta el Nivel 1",
                            author="Reto de manipulación H1-2")
    doc.build(contenido(), onFirstPage=pie, onLaterPages=pie)
    print(f"PDF en {SALIDA}")


if __name__ == "__main__":
    main()
