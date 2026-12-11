import pyrealsense2 as rs
import numpy as np
import cv2
from flask import Flask, Response

app = Flask(__name__)

def generar_frames():
    # 1. Configurar los transductores de la RealSense
    pipeline = rs.pipeline()
    config = rs.config()
    
    # Habilitar Color y Profundidad
    config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
    config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
    
    # Habilitar las cámaras Infrarrojas (Izquierda = 1, Derecha = 2)
    config.enable_stream(rs.stream.infrared, 1, 640, 480, rs.format.y8, 30)
    config.enable_stream(rs.stream.infrared, 2, 640, 480, rs.format.y8, 30)

    print("Iniciando la matriz de transductores...")
    pipeline.start(config)

    try:
        while True:
            # Esperar a que el hardware sincronice todos los cuadros
            frames = pipeline.wait_for_frames()
            color_frame = frames.get_color_frame()
            depth_frame = frames.get_depth_frame()
            ir1_frame = frames.get_infrared_frame(1)
            ir2_frame = frames.get_infrared_frame(2)

            if not depth_frame or not color_frame or not ir1_frame or not ir2_frame:
                continue

            # 2. Convertir a matrices de NumPy
            color_image = np.asanyarray(color_frame.get_data())
            depth_image = np.asanyarray(depth_frame.get_data())
            ir1_image = np.asanyarray(ir1_frame.get_data())
            ir2_image = np.asanyarray(ir2_frame.get_data())

            # 3. Procesamiento de formatos
            # Aplicar mapa de calor a la profundidad
            depth_colormap = cv2.applyColorMap(
                cv2.convertScaleAbs(depth_image, alpha=0.03), 
                cv2.COLORMAP_JET
            )

            # Las cámaras infrarrojas son en escala de grises (1 canal). 
            # Se convierten a BGR (3 canales) para poder ensamblarlas con las de color.
            ir1_rgb = cv2.cvtColor(ir1_image, cv2.COLOR_GRAY2BGR)
            ir2_rgb = cv2.cvtColor(ir2_image, cv2.COLOR_GRAY2BGR)

            # 4. Crear la GUI General (Cuadrícula 2x2)
            # Fila Superior: RGB y Profundidad
            top_row = np.hstack((color_image, depth_colormap))
            # Fila Inferior: Infrarrojo Izquierdo e Infrarrojo Derecho
            bottom_row = np.hstack((ir1_rgb, ir2_rgb))
            
            # Ensamblar matriz completa
            grid = np.vstack((top_row, bottom_row))

            # Reducir la resolución a la mitad para evitar latencia de red a través del SSH
            grid_resized = cv2.resize(grid, (grid.shape[1] // 2, grid.shape[0] // 2))

            # Codificar en JPEG para streaming
            ret, buffer = cv2.imencode('.jpg', grid_resized)
            frame = buffer.tobytes()

            yield (b'--frame\r\n'
                   b'Content-Type: image/jpeg\r\n\r\n' + frame + b'\r\n')
    finally:
        pipeline.stop()

@app.route('/')
def video_feed():
    return Response(generar_frames(), mimetype='multipart/x-mixed-replace; boundary=frame')

if __name__ == '__main__':
    print("Servidor de telemetría óptica iniciado.")
    print("Abre http://<IP_DEL_ROBOT>:5000 en tu navegador local.")
    app.run(host='0.0.0.0', port=5000, debug=False, threaded=True)