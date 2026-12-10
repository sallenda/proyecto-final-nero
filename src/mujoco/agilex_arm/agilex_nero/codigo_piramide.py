import os
from pathlib import Path
import numpy as np
import mujoco
import mujoco.viewer
import time

# --- NUEVO: Importaciones de ROS 2 ---
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

if '__file__' in globals():
    BASE_DIR = Path(__file__).resolve().parent
else:
    BASE_DIR = Path.cwd().resolve()

os.chdir(BASE_DIR)

# 1. Cargar especificaciones XML en memoria
spec_escena = mujoco.MjSpec.from_file("scene_nero_arm.xml")
spec_cinta = mujoco.MjSpec.from_file("cinta.xml")
spec_base = mujoco.MjSpec.from_file("base_nero.xml")
spec_rojo = mujoco.MjSpec.from_file("zz_rojo.xml")
spec_verde = mujoco.MjSpec.from_file("zz_verde.xml")
spec_azul = mujoco.MjSpec.from_file("zz_azul.xml")
spec_negro = mujoco.MjSpec.from_file("zz_negro.xml")
spec_blanco = mujoco.MjSpec.from_file("zz_blanco.xml")
spec_amarillo = mujoco.MjSpec.from_file("zz_amarillo.xml")

# 2. Crear frames y adjuntar elementos
POSICION_CINTA = [-0.235, -0.525, 0.0]
ROTACION_CINTA = [0.0, 0.0, np.pi * 1.5]
ROTACION_CUBOS = [0.0, 0.0, 0.0]

elementos = [
    (spec_cinta, "cinta_", POSICION_CINTA, ROTACION_CINTA),
    (spec_base, "base_", [0.0, 0.0, 0.0], ROTACION_CUBOS),
    (spec_rojo, "rojo_", [-0.235, -1.525, 0.0], ROTACION_CUBOS),
    (spec_verde, "verde_", [-0.235, -1.3, 0.0], ROTACION_CUBOS),
    (spec_azul, "azul_", [-0.235, -1.8, 0.0], ROTACION_CUBOS),
    (spec_blanco, "blanco_", [-0.5, -0.8, 0.0], ROTACION_CUBOS),
    (spec_negro, "negro_", [-0.5, -1.0, 0.0], ROTACION_CUBOS),
    (spec_amarillo, "amarillo_", [-0.5, -0.6, 0.0], ROTACION_CUBOS),
]

for spec, prefijo, pos, euler in elementos:
    frame = spec_escena.worldbody.add_frame(pos=pos, euler=euler)
    spec_escena.attach(spec, prefix=prefijo, frame=frame)

# 3. Compilar la escena unificada
model = spec_escena.compile()
data = mujoco.MjData(model)

init_q = [0.0, 0.94, 0.0, 2.06, 0.0, 0.0, -1.5, 0.0]
data.qpos[:8] = init_q
data.qvel[:8] = [0.0] * 8
data.ctrl[:8] = init_q
mujoco.mj_step(model, data)

# --- NUEVO: Nodo puente entre MuJoCo y ROS 2 ---
class MujocoSimBridge(Node):
    def __init__(self, mj_model, mj_data):
        super().__init__('mujoco_custom_sim')
        self.model = mj_model
        self.data = mj_data
        self.joint_names = [
            'joint1', 'joint2', 'joint3', 'joint4',
            'joint5', 'joint6', 'joint7', 'gripper'
        ]
        self.name_to_idx = {name: i for i, name in enumerate(self.joint_names)}

        # Recibir comandos de articulaciones desde can_module / move_j
        self.sub_cmd = self.create_subscription(
            JointState,
            '/control/move_j',
            self.cmd_callback,
            10
        )

        # Publicar estado actual hacia ik_node y can_module
        self.pub_state = self.create_publisher(
            JointState,
            '/feedback/joint_states',
            10
        )

    def cmd_callback(self, msg: JointState):
        # Mapea por nombre para soportar comandos completos (8) o solo gripper (1)
        if msg.name:
            for name, pos in zip(msg.name, msg.position):
                if name in self.name_to_idx:
                    self.data.ctrl[self.name_to_idx[name]] = float(pos)
        else:
            n = min(len(msg.position), 8)
            self.data.ctrl[:n] = msg.position[:n]

    def publish_feedback(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.joint_names
        msg.position = [float(x) for x in self.data.qpos[:8]]
        msg.velocity = [float(x) for x in self.data.qvel[:8]]
        self.pub_state.publish(msg)

# Inicializar ROS 2
rclpy.init()
ros_bridge = MujocoSimBridge(model, data)

with mujoco.viewer.launch_passive(model, data) as viewer:
    viewer.cam.lookat[:] = [-0.3, -0.1, 0.2]
    viewer.cam.distance = 1.0
    viewer.cam.azimuth = -70
    viewer.cam.elevation = -20

    with viewer.lock():
        viewer.user_scn.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = 0
        viewer.user_scn.flags[mujoco.mjtRndFlag.mjRND_REFLECTION] = 0
        viewer.user_scn.flags[mujoco.mjtRndFlag.mjRND_HAZE] = 1
        viewer.user_scn.flags[mujoco.mjtRndFlag.mjRND_CULL_FACE] = 1
        viewer.user_scn.flags[mujoco.mjtRndFlag.mjRND_SKYBOX] = 1

    paso_contador = 0
    while viewer.is_running() and rclpy.ok():
        step_start = time.time()

        # Procesar mensajes entrantes de ROS 2 sin bloquear MuJoCo
        rclpy.spin_once(ros_bridge, timeout_sec=0.0)

        mujoco.mj_step(model, data)
        viewer.sync()

        # Publicar feedback cada 5 pasos de física
        paso_contador += 1
        if paso_contador % 5 == 0:
            ros_bridge.publish_feedback()

        time_until_next = model.opt.timestep - (time.time() - step_start)
        if time_until_next > 0:
            time.sleep(time_until_next)

ros_bridge.destroy_node()
rclpy.shutdown()