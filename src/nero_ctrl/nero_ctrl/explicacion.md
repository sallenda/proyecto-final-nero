# Real:
cd /home/ubuntu/Projects/proyecto-final-nero
ros2 launch nero_ctrl piramide.launch.py 'rviz:=false'

# Probar cambios:
cd ~/Projects/proyecto-final-nero
colcon build --packages-select nero_ctrl --symlink-install
source install/setup.bash
ros2 launch nero_ctrl piramide.launch.py 'rviz:=false'

# Pirámide:
DESTINOS = [
    [-0.165, 0.345, 0.025],  # 1: nivel 1
    [-0.165, 0.400, 0.025],  # 2: nivel 1
    [-0.165, 0.455, 0.025],  # 3: nivel 1
    [-0.165, 0.4225, 0.075],  # 4: nivel 2
    [-0.165, 0.3775, 0.075],  # 5: nivel 2
    [-0.165, 0.400, 0.125],  # 6: nivel 3
]
ORDEN = [3, 2, 1, 4, 5, 6]   # de lejos a cerca (1-based, como DESTINOS)

# Torre:
DESTINOS = [
    [-0.165, 0.400, 0.135],  # 1: nivel 1
    [-0.165, 0.400, 0.080],   # 2: nivel 1
    [-0.165, 0.400, 0.025],  # 3: nivel 1
    [-0.165, 0.400, 0.190],  # 4: nivel 2
    [-0.165, 0.390, 0.245],  # 5: nivel 2
    [-0.165, 0.360, 0.300],  # 6: nivel 3
]
ORDEN = [3, 2, 1, 4, 5, 6]






La pirámide ya se arma completa en simulación: 6 de 6 cubos agarrados en movimiento al primer intento, con un error final de 2.9 mm de media (4.5 mm de máximo) respecto a los destinos. En el robot real todavía no está probado.

## Ramas
Creé `feat/piramide` desde `piramide_V1` e hice ahí el merge de `feat/T2-control-cbf` (commit `41faedb`, sin conflictos). Las dos ramas originales no se tocaron. El código nuevo está **sin commitear**.

## Cómo correrlo
Un solo launch reemplaza las 3 terminales:
```
ros2 launch nero_ctrl piramide.launch.py                 # simulación
python3 src/nero_ctrl/scripts/eval_piramide.py           # mide cada cubo contra su destino
ros2 launch nero_ctrl piramide.launch.py real:=true      # robot + sensor
```
Está documentado en [UseREADME.md](src/nero_ctrl/UseREADME.md).

## Qué hice
- **[piramide_node.py](src/nero_ctrl/nero_ctrl/piramide_node.py):** misma estructura que el nodo de T2 (TrackingIK a 50 Hz → `control/move_j`), sin control de barrera. El robot espera quieto en la cinta. A 15 cm se congela la velocidad estimada del cubo y se cierra la pinza 0.1 s antes de que llegue. En sim la estimación fue 4.92–5.02 cm/s con la cinta a 5.0. El agarre se confirma con el ancho medido de la pinza.
- **Orientación:** una sola para recibir y depositar. El error medido fue de 0.05–0.7°. Usé `tool_yaw = −90°`: con la orientación vertical anterior las mordazas cerraban a lo largo de la cinta, el cubo habría chocado con un dedo y varios destinos no eran alcanzables.
- **Destinos sin cambios, pero con otra forma de llegar:** sobre D3, D4 y D6 el brazo solo puede subir unos 3 cm con la pinza vertical, así que no se puede bajar desde arriba. Llega en horizontal desde −y y arma en el orden 3, 2, 1, 4, 5, 6, para que la ruta nunca pase por un cubo ya puesto.
- **[mujoco_piramide_bridge.py](src/agx_arm_description/scripts/mujoco_piramide_bridge.py):** simulador con 6 cubos que se mandan de a uno, con la geometría de la cinta del laboratorio. También le subí la rigidez a la muñeca simulada solo en este simulador, porque con la original quedaba 2–3 cm corrida.

## ⚠️ No uses el nodo viejo con el robot real
El driver real pone en 0 las articulaciones que faltan en `control/move_j`. `piramide_fsm_node.py` manda mensajes a `move_j` con solo `gripper`, así que en el robot real llevaría todo el brazo a q = 0. La sección "To move the gripper manually" del README tiene el mismo problema. El nodo nuevo manda la pinza por `control/joint_states` y siempre los 7 joints en `move_j`. No toqué los archivos viejos.

## Para el robot real
1. **Prueba en seco primero:** `real:=true prueba_seco:=true z_offset:=0.03`. Sin cubos, el brazo recorre el agarre y los 6 destinos con pausas para medir con regla. En T2 la altura real de la punta difería en unos 2 cm del modelo: aquí eso significa dedos contra la mesa o cubos que caen. Con lo que midas se fija `z_offset`.
2. Los destinos lejanos dejan solo 0.01–0.04 rad de margen a los límites articulares en la simulación. Si los límites del robot real son más estrechos, ahí es donde fallará.
3. `close_lead` (0.15 s en real) habrá que ajustarlo según lo rápido que cierre la pinza real.
4. `sensor_max_cm` queda en 51.5 cm para que el sensor no confunda al brazo que espera con un cubo.

## Pendientes
- El estimador del sensor real (`estimator:=robust`) no lo probé en simulación.
- Durante el acompañamiento del cierre el brazo avanza unos 4 cm con el cubo, sin usar el sensor. Si lo quieres totalmente quieto, usa `follow_close:=false`; esa variante no la probé.
- En dos de las primeras corridas el simulador se cerró justo al poner un cubo (una vez con segfault). En las 3 corridas siguientes, con y sin ventana, no se repitió y no encontré la causa. Si alguna ventana de MuJoCo se cerró a mano en ese momento, eso lo explicaría.

¿Hago commit de esto en `feat/piramide`?



[Simulación: mujoco_piramide_bridge.py] ──► /cube/pose + /feedback/joint_states
[Real: arduino -> depth_sensor -> cube_from_distance + agx_arm_ctrl] ──┘
                                                       │
                                                       ▼
                                    [piramide_node.py (FSM + TrackingIK 50 Hz)]
                                           ├──► /control/move_j (siempre 7 joints)
                                           └──► /control/joint_states (gripper)