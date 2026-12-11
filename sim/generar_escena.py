"""Genera sim/escena/escena_reto.xml: el H1-2 de unitree_mujoco (sin manos) + la estacion del reto.

Es la escena para el simulador C++ de Unitree (./sim/simulador.sh). El gemelo propio (sim/gemelo/) no la
necesita: construye su modelo en memoria con la misma estacion (sim/mundo.py).

Si cambias config/reto.yaml (por ejemplo la distancia d de la mesa), vuelve a generar:
    ./pc.sh sim/generar_escena.py
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import mundo  # noqa: E402

SALIDA = os.path.join(os.path.dirname(os.path.abspath(__file__)), "escena", "escena_reto.xml")


def main():
    xml = f"""<!-- GENERADO por sim/generar_escena.py desde config/reto.yaml. No editar a mano. -->
<mujoco model="H1-2 reto de manipulacion">
  <!-- El robot primero: su articulacion libre tiene que ser la primera (la banda elastica y el
       puente DDS de unitree_mujoco leen qpos[0..6] como la base del robot). -->
  <include file="../../modelo/h1_2_unitree_mujoco/h1_2_handless.xml" />
{mundo.VISUAL}  <asset>
{mundo.ASSETS_SUELO}{mundo.assets()}  </asset>
  <worldbody>
{mundo.SUELO_Y_LUZ}{mundo.worldbody()}  </worldbody>
</mujoco>
"""
    os.makedirs(os.path.dirname(SALIDA), exist_ok=True)
    with open(SALIDA, "w", encoding="utf-8") as f:
        f.write(xml)
    g = mundo.geometria()
    print(f"Escena escrita en {SALIDA}")
    print(f"  borde de la mesa en x = {g['x_borde']:.3f} m, tablero a {g['z_mesa']:.2f} m")


if __name__ == "__main__":
    main()
