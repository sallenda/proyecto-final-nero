import os
import time
from pathlib import Path
import numpy as np
import mujoco
import mujoco.viewer

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped

if '__file__' in globals():
    BASE_DIR = Path(__file__).resolve().parent
else:
    BASE_DIR = Path.cwd().resolve()
os.chdir(BASE_DIR)

# --- ARCHIVOS XML ---
xml_nero_filename = "scene_nero_arm.xml"
xml_cinta_filename = "cinta.xml"
xml_base_filename = "base_nero.xml"
xml_rojo_filename = "zz_rojo.xml"
xml_verde_filename = "zz_verde.xml"
xml_azul_filename = "zz_azul.xml"
xml_negro_filename = "zz_negro.xml"
xml_blanco_filename = "zz_blanco.xml"
xml_amarillo_filename = "zz_amarillo.xml"

# --- POSICIONES DE LOS ELEMENTOS ---
POSICION_CINTA = [-0.235, -0.525, 0.0]
ROTACION_CINTA = [0.0, 0.0, np.pi * 1.5]
POSICION_ROJO = [-0.235, -1.525, 0.0]
POSICION_VERDE = [-0.235, -1.3, 0.0]
POSICION_AZUL = [-0.235, -1.8, 0.0]
POSICION_NEGRO = [-0.5, -1.0, 0.0]
POSICION_BLANCO = [-0.5, -0.8, 0.0]
POSICION_AMARILLO = [-0.5, -0.6, 0.0]
ROTACION_CUBOS = [0.0, 0.0, 0.0]
POSICION_BASE = [0.0, 0.0, 0.0]

# --- PARÁMETROS DEL GENERADOR DE CUBOS ---
CUBOS_POR_MINUTO = 8
PERIODO_S = 150.0 / CUBOS_POR_MINUTO
T_PRIMER_CUBO_S = 10.0 * 6 / 16
VEL_CINTA = 0.25
HACIA_ROBOT = True
PARAR_EN_ZONA = False
PARADA_DESDE_EXTREMO = 0.0
MARGEN_SPAWN = 0.05
CUBO_MITAD = 0.025
JITTER_LATERAL = 0.0
JITTER_YAW = 0.0
ALTURA_LIBERAR = 0.03
Z_PARK = -1.0
NOMBRE_BANDA = "cinta_banda_superior"
POOL = ["rojo_", "verde_", "azul_", "blanco_", "negro_", "amarillo_"]

# --- POSTURA INICIAL ---
recepcion_q = np.array([1.04, 0.493, -0.192, 1.56, -0.357, -0.6, 0.76, 0.04])
init_q = np.array([1.04, 0.493, -0.192, 1.56, -0.357, -0.6, 0.76, 0.04])
JOINT_NAMES = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6', 'joint7', 'gripper']


def rotmat_to_euler_xyz_deg(R: np.ndarray):
    """Convierte matriz de rotación 3x3 a ángulos Euler extrínsecos XYZ en grados."""
    sy = np.sqrt(R[0, 0] ** 2 + R[1, 0] ** 2)
    if sy > 1e-6:
        rx = np.arctan2(R[2, 1], R[2, 2])
        ry = np.arctan2(-R[2, 0], sy)
        rz = np.arctan2(R[1, 0], R[0, 0])
    else:
        rx = np.arctan2(-R[1, 2], R[1, 1])
        ry = np.arctan2(-R[2, 0], sy)
        rz = 0.0
    return float(np.rad2deg(rx)), float(np.rad2deg(ry)), float(np.rad2deg(rz))


class GeneradorCubos:
    """Suelta los cubos uno a uno sobre la cinta y los hace avanzar a VEL_CINTA."""

    def __init__(self, model, data, prefijos, periodo, t_primero):
        self.periodo, self.t_primero = periodo, t_primero
        self.t_proximo, self.siguiente = t_primero, 0

        mujoco.mj_forward(model, data)
        gid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, NOMBRE_BANDA)
        if gid < 0:
            raise RuntimeError(f"No encontré el geom '{NOMBRE_BANDA}' en el modelo.")
        R = data.geom_xmat[gid].reshape(3, 3)
        self.centro = data.geom_xpos[gid].copy()
        self.u = R[:, 0].copy(); self.u[2] = 0.0; self.u /= np.linalg.norm(self.u)
        self.v = R[:, 1].copy(); self.v[2] = 0.0; self.v /= np.linalg.norm(self.v)
        self.L, self.W, hz = model.geom_size[gid]
        self.z_apoyo = self.centro[2] + hz + CUBO_MITAD
        hacia = np.dot(self.u[:2], -self.centro[:2])
        self.s = 1.0 if (hacia > 0) == HACIA_ROBOT else -1.0
        self.dir = self.s * self.u
        self.yaw = np.arctan2(self.u[1], self.u[0])

        self.cubos = []
        for i, pref in enumerate(prefijos):
            for j in range(model.njnt):
                if model.jnt_type[j] != mujoco.mjtJoint.mjJNT_FREE:
                    continue
                body = model.jnt_bodyid[j]
                nombre = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, body) or ""
                if nombre.startswith(pref):
                    self.cubos.append(dict(
                        nombre=nombre,
                        qadr=model.jnt_qposadr[j], dadr=model.jnt_dofadr[j],
                        park=np.array([2.0, 0.4 * i, Z_PARK]),
                        estado="espera"))
                    break
            else:
                raise RuntimeError(f"No encontré freejoint para '{pref}'.")

    def _poner(self, data, c, pos, yaw=0.0):
        a, d = c["qadr"], c["dadr"]
        data.qpos[a:a+3] = pos
        data.qpos[a+3:a+7] = [np.cos(yaw/2), 0, 0, np.sin(yaw/2)]
        data.qvel[d:d+6] = 0.0

    def reset(self, model, data):
        self.siguiente = 0
        self.t_proximo = data.time + self.t_primero
        for c in self.cubos:
            c["estado"] = "espera"
            self._poner(data, c, c["park"])
        mujoco.mj_forward(model, data)

    def actualizar(self, data):
        for c in self.cubos:
            if c["estado"] == "espera":
                self._poner(data, c, c["park"])
        if self.siguiente < len(self.cubos) and data.time >= self.t_proximo:
            c = self.cubos[self.siguiente]
            pos = self.centro - self.dir * (self.L - MARGEN_SPAWN)
            pos = pos + self.v * np.random.uniform(-JITTER_LATERAL, JITTER_LATERAL)
            pos[2] = self.z_apoyo + 0.005
            self._poner(data, c, pos, self.yaw + np.random.uniform(-JITTER_YAW, JITTER_YAW))
            c["estado"] = "cinta"
            self.siguiente += 1
            self.t_proximo += self.periodo
        for c in self.cubos:
            if c["estado"] not in ("cinta", "parado"):
                continue
            a, d = c["qadr"], c["dadr"]
            rel = data.qpos[a:a+3] - self.centro
            lx, ly, z = np.dot(rel, self.u), np.dot(rel, self.v), data.qpos[a+2]
            if (abs(lx) > self.L or abs(ly) > self.W + 0.01
                    or z > self.z_apoyo + ALTURA_LIBERAR or z < self.z_apoyo - 0.1):
                c["estado"] = "liberado"
                continue
            if c["estado"] == "cinta":
                if PARAR_EN_ZONA and self.s * lx >= self.L - PARADA_DESDE_EXTREMO:
                    data.qvel[d:d+6] = 0.0
                    c["estado"] = "parado"
                else:
                    data.qvel[d:d+2] = VEL_CINTA * self.dir[:2]
                    data.qvel[d+3:d+6] = 0.0

    def obtener_cubo_activo(self, data):
        """Devuelve (nombre, pos_xyz, quat_wxyz) del cubo más avanzado en la cinta (mayor Y)."""
        candidatos = []
        for c in self.cubos:
            if c["estado"] in ("cinta", "parado"):
                a = c["qadr"]
                pos = data.qpos[a:a+3].copy()
                quat = data.qpos[a+3:a+7].copy()
                candidatos.append((pos[1], c["nombre"], pos, quat))
        if not candidatos:
            return None
        candidatos.sort(key=lambda item: item[0], reverse=True)
        _, nombre, pos, quat = candidatos[0]
        return nombre, pos, quat


class SimCintaMujocoNode(Node):
    def __init__(self, model, data, gen):
        super().__init__('sim_cinta_mujoco_node')
        self.model = model
        self.data = data
        self.gen = gen
        self.joint_map = {name: idx for idx, name in enumerate(JOINT_NAMES)}

        # Mantener postura inicial con pinza abierta al máximo permitido
        self.gripper_max = float(model.jnt_range[7, 1]) if model.jnt_range[7, 1] > 0 else 0.04
        self.target_ctrl = init_q.copy()
        self.target_ctrl[7] = self.gripper_max

        # Identificar cuerpo de la muñeca (joint7) y site del TCP si existe
        self.wrist_body_id = int(model.jnt_bodyid[6])
        self.tcp_site_id = -1
        for sid in range(model.nsite):
            sname = (mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_SITE, sid) or "").lower()
            if any(k in sname for k in ('tcp', 'pinch', 'grip', 'ee')):
                self.tcp_site_id = sid
                break

        # Calcular orientación Euler exacta de init_q
        mujoco.mj_forward(self.model, self.data)
        R_init = self._get_ee_rotmat()
        self.init_rpy_deg = rotmat_to_euler_xyz_deg(R_init)

        self.sub_cmd = self.create_subscription(
            JointState, '/control/move_j', self.cmd_callback, 10
        )
        self.pub_joints = self.create_publisher(JointState, '/feedback/joint_states', 10)
        self.pub_cube = self.create_publisher(PoseStamped, '/cube/pose', 10)
        self.pub_tcp = self.create_publisher(PoseStamped, '/tcp/pose', 10)

        self.timer_pub = self.create_timer(0.02, self.publish_ros_state)
        self.get_logger().info(
            f'Simulador listo | Orientación init_q RPY(deg) = '
            f'[{self.init_rpy_deg[0]:.2f}, {self.init_rpy_deg[1]:.2f}, {self.init_rpy_deg[2]:.2f}] | '
            f'gripper_max = {self.gripper_max:.3f}'
        )

    def _get_ee_rotmat(self):
        if self.tcp_site_id >= 0:
            return self.data.site_xmat[self.tcp_site_id].reshape(3, 3).copy()
        return self.data.xmat[self.wrist_body_id].reshape(3, 3).copy()

    def _get_ee_pos(self):
        if self.tcp_site_id >= 0:
            return self.data.site_xpos[self.tcp_site_id].copy()
        # Si no hay site TCP, proyectar ~13.5 cm a lo largo del eje Z de la muñeca
        R = self._get_ee_rotmat()
        return self.data.xpos[self.wrist_body_id] + R[:, 2] * 0.135

    def cmd_callback(self, msg: JointState):
        if msg.name:
            for i, name in enumerate(msg.name):
                if name in self.joint_map and i < len(msg.position):
                    val = float(msg.position[i])
                    if name == 'gripper' and val > self.gripper_max:
                        val = self.gripper_max
                    self.target_ctrl[self.joint_map[name]] = val
        elif msg.position:
            n = min(8, len(msg.position))
            self.target_ctrl[:n] = msg.position[:n]

    def publish_ros_state(self):
        now = self.get_clock().now().to_msg()

        # 1. Estado articular
        js = JointState()
        js.header.stamp = now
        js.name = JOINT_NAMES
        js.position = [float(x) for x in self.data.qpos[:8]]
        js.velocity = [float(x) for x in self.data.qvel[:8]]
        self.pub_joints.publish(js)

        # 2. Pose real del TCP + orientación fija de init_q en el frame_id
        tcp_pos = self._get_ee_pos()
        tcp_msg = PoseStamped()
        tcp_msg.header.stamp = now
        tcp_msg.header.frame_id = (
            f'{self.init_rpy_deg[0]:.4f},{self.init_rpy_deg[1]:.4f},{self.init_rpy_deg[2]:.4f}'
        )
        tcp_msg.pose.position.x = float(tcp_pos[0])
        tcp_msg.pose.position.y = float(tcp_pos[1])
        tcp_msg.pose.position.z = float(tcp_pos[2])
        self.pub_tcp.publish(tcp_msg)

        # 3. Pose del cubo activo en la cinta (frame_id = nombre del cubo)
        activo = self.gen.obtener_cubo_activo(self.data)
        if activo is not None:
            nombre, pos, quat = activo
            pose_msg = PoseStamped()
            pose_msg.header.stamp = now
            pose_msg.header.frame_id = nombre
            pose_msg.pose.position.x = float(pos[0])
            pose_msg.pose.position.y = float(pos[1])
            pose_msg.pose.position.z = float(pos[2])
            pose_msg.pose.orientation.w = float(quat[0])
            pose_msg.pose.orientation.x = float(quat[1])
            pose_msg.pose.orientation.y = float(quat[2])
            pose_msg.pose.orientation.z = float(quat[3])
            self.pub_cube.publish(pose_msg)


def construir_escena():
    spec_escena = mujoco.MjSpec.from_file(xml_nero_filename)
    spec_cinta = mujoco.MjSpec.from_file(xml_cinta_filename)
    spec_base = mujoco.MjSpec.from_file(xml_base_filename)
    spec_rojo = mujoco.MjSpec.from_file(xml_rojo_filename)
    spec_verde = mujoco.MjSpec.from_file(xml_verde_filename)
    spec_azul = mujoco.MjSpec.from_file(xml_azul_filename)
    spec_negro = mujoco.MjSpec.from_file(xml_negro_filename)
    spec_blanco = mujoco.MjSpec.from_file(xml_blanco_filename)
    spec_amarillo = mujoco.MjSpec.from_file(xml_amarillo_filename)

    frame_cinta = spec_escena.worldbody.add_frame(pos=POSICION_CINTA, euler=ROTACION_CINTA)
    frame_base = spec_escena.worldbody.add_frame(pos=POSICION_BASE, euler=ROTACION_CUBOS)
    frame_rojo = spec_escena.worldbody.add_frame(pos=POSICION_ROJO, euler=ROTACION_CUBOS)
    frame_verde = spec_escena.worldbody.add_frame(pos=POSICION_VERDE, euler=ROTACION_CUBOS)
    frame_azul = spec_escena.worldbody.add_frame(pos=POSICION_AZUL, euler=ROTACION_CUBOS)
    frame_blanco = spec_escena.worldbody.add_frame(pos=POSICION_BLANCO, euler=ROTACION_CUBOS)
    frame_negro = spec_escena.worldbody.add_frame(pos=POSICION_NEGRO, euler=ROTACION_CUBOS)
    frame_amarillo = spec_escena.worldbody.add_frame(pos=POSICION_AMARILLO, euler=ROTACION_CUBOS)

    spec_escena.attach(spec_cinta, prefix="cinta_", frame=frame_cinta)
    spec_escena.attach(spec_base, prefix="base_", frame=frame_base)
    spec_escena.attach(spec_rojo, prefix="rojo_", frame=frame_rojo)
    spec_escena.attach(spec_verde, prefix="verde_", frame=frame_verde)
    spec_escena.attach(spec_azul, prefix="azul_", frame=frame_azul)
    spec_escena.attach(spec_blanco, prefix="blanco_", frame=frame_blanco)
    spec_escena.attach(spec_negro, prefix="negro_", frame=frame_negro)
    spec_escena.attach(spec_amarillo, prefix="amarillo_", frame=frame_amarillo)

    model = spec_escena.compile()
    model.geom_solref[:] = [0.004, 1]
    model.geom_solimp[:] = [0.99, 0.999, 0.0005, 0.5, 2]
    data = mujoco.MjData(model)

    data.qpos[:8] = init_q
    data.qvel[:8] = 0.0
    data.ctrl[:8] = init_q
    mujoco.mj_step(model, data)

    gen = GeneradorCubos(model, data, POOL, PERIODO_S, T_PRIMER_CUBO_S)
    gen.reset(model, data)
    return model, data, gen


def main():
    rclpy.init()
    model, data, gen = construir_escena()
    node = SimCintaMujocoNode(model, data, gen)
    dt = model.opt.timestep

    try:
        with mujoco.viewer.launch_passive(model, data) as viewer:
            while viewer.is_running() and rclpy.ok():
                step_start = time.time()
                rclpy.spin_once(node, timeout_sec=0.0)

                data.ctrl[:8] = node.target_ctrl
                gen.actualizar(data)
                mujoco.mj_step(model, data)
                viewer.sync()

                elapsed = time.time() - step_start
                if elapsed < dt:
                    time.sleep(dt - elapsed)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()