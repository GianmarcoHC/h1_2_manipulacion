# camara.py — la D435i en el navegador

Servidor Flask con un mosaico 2 × 2 de la RealSense D435i: color, profundidad coloreada, IR izquierda e IR
derecha, 640 × 480.

## Cómo se lanza

```bash
~/robotics40/camara.sh usb        # ¿a qué velocidad ha enumerado? tiene que decir 5000 Mbps
~/robotics40/camara.sh            # 30 fps -> http://192.168.0.143:5000
~/robotics40/camara.sh usb2       # camara_usb2.py a 6 fps, si enumeró a 480 Mbps
~/robotics40/camara.sh usb2 15    # otra tasa
~/robotics40/camara.sh reset      # si da "xioctl(VIDIOC_S_FMT) failed, errno=5" (pasa tras reiniciar)
~/robotics40/camara.sh parar
```

Pide `sudo` (pyrealsense2 no ve la cámara como usuario). Queda en segundo plano; log en `/tmp/camara.log`.

## Lo que hay que saber

- **A 30 fps solo funciona si la cámara está a 5000 Mbps** (USB 3). Con 480 Mbps no llegan los fotogramas:
  usar `usb2`. Ningún hub USB 2.0 sirve.
- Por la WiFi da ~28 mosaicos/s.
- **El teleop XR usa la misma cámara**: `meta/arrancar.sh` para `camara.py` antes de arrancar el suyo.
- `lectores_h1_2/stream_d435.py` es otra versión (puerto 8080, con `hardware_reset` automático).
