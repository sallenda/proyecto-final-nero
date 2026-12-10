import os
from pathlib import Path
import time
import numpy as np
import mujoco
import mujoco.viewer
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

# 2. Adjuntar cinta, base y cubos al mundo
POSICION_CINTA = [-0.330, 0.020, 0.0]
ROTACION_CINTA = [0.0, 0.0, np.pi * 1.5]
ROTACION_CUBOS = [0.0, 0.0, 0.0]

elementos = [
    (spec_cinta, "cinta_", POSICION_CINTA, ROTACION_CINTA),
    (spec_base, "base_", [0.0, 0.0, 0.0], ROTACION_CUBOS),
    (spec_rojo, "rojo_", [-0.330, 0.1, 0.065], ROTACION_CUBOS),
    (spec_verde, "verde_", [-0.235, -1.3, 0.0], ROTACION_CUBOS),
    (spec_azul, "azul_", [-0.235, -1.8, 0.0], ROTACION_CUBOS),
    (spec_blanco, "blanco_", [-0.5, -0.8, 0.0], ROTACION_CUBOS),
    (spec_negro, "negro_", [-0.5, -1.0, 0.0], ROTACION_CUBOS),
    (spec_amarillo, "amarillo_", [-0.5, -0.6, 0.0], ROTACION_CUBOS),
]

for spec, prefijo, pos, euler in elementos:
    frame = spec_escena.worldbody.add_frame(pos=pos, euler=euler)
    spec_escena.attach(spec, prefix=prefijo, frame=frame)

# 3. Compilar modelo e inicializar postura
model = spec_escena.compile()
data = mujoco.MjData(model)

init_q = [0.0, 0.383, 0.0, 1.8, np.pi * 0.5, 0.807, 0.0, 0.04]
data.qpos[:8] = init_q
data.qvel[:8] = [0.0] * 8
data.ctrl[:8] = init_q
mujoco.mj_step(model, data)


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

        self.sub_cmd = self.create_subscription(
            JointState,
            '/control/move_j',
            self.cmd_callback,
            10
        )
        self.pub_state = self.create_publisher(
            JointState,
            '/feedback/joint_states',
            10
        )
        self.get_logger().info('Puente MuJoCo-ROS 2 conectado a /control/move_j y /feedback/joint_states.')

    def cmd_callback(self, msg: JointState):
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


def main():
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

        paso = 0
        while viewer.is_running() and rclpy.ok():
            step_start = time.time()

            # Leer mensajes entrantes de ROS 2 sin congelar el visor
            rclpy.spin_once(ros_bridge, timeout_sec=0.0)

            mujoco.mj_step(model, data)
            viewer.sync()

            paso += 1
            if paso % 5 == 0:
                ros_bridge.publish_feedback()

            time_until_next = model.opt.timestep - (time.time() - step_start)
            if time_until_next > 0:
                time.sleep(time_until_next)

    ros_bridge.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()