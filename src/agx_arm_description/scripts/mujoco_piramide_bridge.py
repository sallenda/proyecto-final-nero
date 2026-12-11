#!/usr/bin/env python3
"""
mujoco_piramide_bridge.py — Nero + cinta + varios cubos (armar la piramide)
===========================================================================
Igual que mujoco_cinta_bridge.py (misma interfaz ROS que el brazo real), pero con
N cubos que se ponen en la cinta DE A UNO, como en el laboratorio:

  * Al partir todos los cubos estan estacionados fuera de la escena.
  * Se pone el siguiente cubo en el extremo de entrada de la cinta cuando:
      - auto (default): la cinta esta vacia (el anterior lo agarraron o se cayo) y pasaron
        --spawn-gap s, o
      - a mano: ros2 topic pub --once /cube/spawn std_msgs/msg/Empty "{}"
  * La cinta mueve el cubo a velocidad constante (cinematico en el plano de la banda);
    deja de moverlo cuando lo agarran los dos dedos o sale de la banda.
  * Si un cubo llega al final de la cinta sin que lo agarren, vuelve al inicio.

Publica:
  cube/pose   PoseStamped  (base_link) SOLO el cubo que va sobre la cinta: es lo que ve
                           el sensor real. Sin cubo en la cinta no se publica nada.
  cube/twist  TwistStamped (base_link) velocidad de ese cubo
  sim/cubes   PoseArray    (base_link) TODOS los cubos (para medir la piramide)
  scene/markers MarkerArray cinta + cubos (RViz)
Escucha:
  cube/spawn      Empty    poner el siguiente cubo en la cinta
  conveyor/speed  Float64  velocidad de la cinta (m/s)
"""

import math
import os
import sys
import threading

import numpy as np

import mujoco

import rclpy
from geometry_msgs.msg import Pose, PoseArray, PoseStamped, TwistStamped
from std_msgs.msg import Empty, Float64
from visualization_msgs.msg import Marker, MarkerArray

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import mujoco_viewer as mv  # noqa: E402

BELT_GEOM = 'cinta_banda_superior'
FINGER_BODIES = ('gripper_link1', 'gripper_link2')
COLORS = [(0.9, 0.15, 0.15), (0.15, 0.7, 0.2), (0.15, 0.3, 0.9),
          (0.95, 0.85, 0.1), (0.95, 0.95, 0.95), (0.1, 0.1, 0.1)]


class PiramideBridge(mv.MujocoBridge):
    def __init__(self, args):
        self._args = args
        super().__init__(args.scene, args.control_topic, args.feedback_topic, args.rate,
                         args.move_j_topic, args.joint_speed, args.lin_speed,
                         False, args.flange_offset, args.flange_zero_identity)
        m = self.model
        self._half = args.cube_size / 2.0
        self._finger_bids = {mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, b)
                             for b in FINGER_BODIES}
        self._cubes = []
        for i in range(args.n_cubes):
            name = f'cubo{i}'
            jid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f'{name}_libre')
            self._joint_info.pop(f'{name}_libre', None)   # no es un joint del robot
            self._cubes.append({
                'name': name,
                'bid': mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, name),
                'qa': int(m.jnt_qposadr[jid]), 'da': int(m.jnt_dofadr[jid]),
                'park': np.array([0.6 + 0.08 * i, 1.0, self._half + 1e-4]),
                'state': 'park',         # park -> cinta -> libre
                's': 0.0,
            })

        mujoco.mj_forward(m, self.data)
        g = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, BELT_GEOM)
        if g < 0:
            raise RuntimeError(f'No se encontro la banda "{BELT_GEOM}" en la escena')
        R = self.data.geom_xmat[g].reshape(3, 3)
        size = m.geom_size[g]
        self._belt_c = self.data.geom_xpos[g].copy()
        self._belt_u = R[:, 0].copy()
        self._belt_w = R[:, 1].copy()
        self._belt_half_len = float(size[0])
        self._belt_half_wid = float(size[1])
        self._belt_top = float(self._belt_c[2] + size[2])
        self._belt_size = size.copy()
        self._belt_R = R.copy()
        self._yaw = math.atan2(self._belt_u[1], self._belt_u[0])

        self._speed = max(0.0, float(args.cube_speed))
        self._dir = 1.0 if args.cube_dir >= 0 else -1.0
        margin = self._half + 0.01
        self._s_start = -self._dir * (self._belt_half_len - margin)
        self._s_end = self._dir * (self._belt_half_len - margin)
        self._lock = threading.Lock()
        self._spawn_request = False
        self._next = 0
        self._active = None                       # indice del cubo en la cinta
        self._t_free = self.data.time + args.first_spawn - args.spawn_gap
        self._wait_until = 0.0
        for c in self._cubes:
            self._place(c, c['park'])

        self.cube_pose_pub = self.create_publisher(PoseStamped, 'cube/pose', 10)
        self.cube_twist_pub = self.create_publisher(TwistStamped, 'cube/twist', 10)
        self.cubes_pub = self.create_publisher(PoseArray, 'sim/cubes', 10)
        self.markers_pub = self.create_publisher(MarkerArray, 'scene/markers', 10)
        self.create_subscription(Float64, 'conveyor/speed', self._on_speed, 10)
        self.create_subscription(Empty, 'cube/spawn', self._on_spawn, 10)
        self.create_timer(0.01, self._publish_cube)
        self.create_timer(0.1, self._publish_all)

        self.get_logger().info(
            f'Cinta: centro(base_link)={np.round(self._to_base(self._belt_c), 3).tolist()} '
            f'eje={np.round(self._belt_u, 3).tolist()} superficie z(base_link)='
            f'{self._to_base(np.array([0, 0, self._belt_top]))[2]:.3f} m. '
            f'{len(self._cubes)} cubos de {args.cube_size * 100:.0f} cm a {self._speed:.3f} m/s '
            f'(sentido {"+" if self._dir > 0 else "-"}), '
            + ('automaticos' if args.auto_spawn else 'a mano con /cube/spawn') + '.')

    # ------------------------------------------------------------ escena
    def _load_model(self, scene_path):
        a = self._args
        spec = mujoco.MjSpec.from_file(scene_path)
        for key in list(spec.keys):
            if hasattr(spec, 'delete'):
                spec.delete(key)
            else:
                key.delete()
        for body in spec.bodies:
            if body.name and body.name != 'world':
                body.gravcomp = 1.0
        # Pinza mas firme (como mujoco_cinta_bridge.py) y muneca mas rigida: con kp=10 y
        # frictionloss=1 del MJCF, joint5..7 quedan hasta ~0.1 rad corridos (2-3 cm en la punta
        # y varios grados de orientacion). El brazo real controla posicion sin ese error.
        gains = {'gripper': (a.gripper_kp, a.gripper_kv)}
        if a.wrist_kp > 0:
            gains.update({j: (a.wrist_kp, a.wrist_kv) for j in ('joint5', 'joint6', 'joint7')})
        for act in spec.actuators:
            kp, kv = gains.get(act.name, (0.0, 0.0))
            if kp > 0:
                act.gainprm[0] = kp
                act.biasprm[1] = -kp
                act.biasprm[2] = -kv
        cinta_path = a.cinta_xml or os.path.join(os.path.dirname(scene_path), 'cinta.xml')
        spec_cinta = mujoco.MjSpec.from_file(cinta_path)
        frame = spec.worldbody.add_frame(pos=list(a.cinta_pos), euler=[0.0, 0.0, a.cinta_yaw])
        spec.attach(spec_cinta, prefix='cinta_', frame=frame)

        half = a.cube_size / 2.0
        for i in range(a.n_cubes):
            name = f'cubo{i}'
            body = spec.worldbody.add_body(name=name, pos=[0.6 + 0.08 * i, 1.0, half])
            body.add_freejoint(name=f'{name}_libre')
            r, g, b = COLORS[i % len(COLORS)]
            body.add_geom(name=f'{name}_geom', type=mujoco.mjtGeom.mjGEOM_BOX,
                          size=[half, half, half], mass=a.cube_mass, rgba=[r, g, b, 1.0],
                          friction=[1.0, 0.005, 0.0001], condim=4)
        return spec.compile()

    # ------------------------------------------------------------ utilidades
    def _to_base(self, p_w):
        return self._base_R.T @ (np.asarray(p_w) - self._base_p)

    def _place(self, c, p, yaw=0.0):
        qa, da = c['qa'], c['da']
        self.data.qpos[qa:qa + 3] = p
        self.data.qpos[qa + 3:qa + 7] = [math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)]
        self.data.qvel[da:da + 6] = 0.0

    def _belt_point(self, s):
        p = self._belt_c + self._belt_u * s
        p[2] = self._belt_top + self._half + 1e-4
        return p

    def _grasped(self, c):
        touched = set()
        for i in range(self.data.ncon):
            con = self.data.contact[i]
            b1 = self.model.geom_bodyid[con.geom1]
            b2 = self.model.geom_bodyid[con.geom2]
            if b1 == c['bid'] and b2 in self._finger_bids:
                touched.add(b2)
            elif b2 == c['bid'] and b1 in self._finger_bids:
                touched.add(b1)
        return len(touched) == 2

    def _on_belt(self, p):
        d = p - self._belt_c
        s = float(d @ self._belt_u)
        lat = float(d @ self._belt_w)
        return (abs(s) <= self._belt_half_len and abs(lat) <= self._belt_half_wid
                and p[2] - self._half < self._belt_top + 0.005)

    # ------------------------------------------------------------ fisica
    def step(self):
        with self._data_lock:
            self._advance_trajectory()
            mujoco.mj_step(self.model, self.data)
            self._update_cubes()

    def _spawn(self):
        if self._next >= len(self._cubes):
            self.get_logger().info('No quedan cubos por poner en la cinta.')
            return
        c = self._cubes[self._next]
        self._next += 1
        c['state'] = 'cinta'
        c['s'] = self._s_start
        self._place(c, self._belt_point(c['s']), self._yaw)
        self._active = self._cubes.index(c)
        self._wait_until = self.data.time + 0.3
        self.get_logger().info(f'Cubo {self._next}/{len(self._cubes)} ({c["name"]}) en la cinta.')

    def _update_cubes(self):
        dt = float(self.model.opt.timestep)
        with self._lock:
            speed = self._speed
            req = self._spawn_request
            self._spawn_request = False

        for c in self._cubes:
            if c['state'] == 'park':
                self._place(c, c['park'])

        if self._active is None:
            auto = (self._args.auto_spawn and self.data.time - self._t_free >= self._args.spawn_gap)
            if req or auto:
                self._spawn()
            return

        c = self._cubes[self._active]
        qa, da = c['qa'], c['da']
        p = self.data.qpos[qa:qa + 3].copy()
        if not self._on_belt(p) or self._grasped(c):
            c['state'] = 'libre'
            self._active = None
            self._t_free = self.data.time
            self.get_logger().info(f'{c["name"]} salio de la cinta (agarrado o caido).')
            return
        v = 0.0 if self.data.time < self._wait_until else speed
        c['s'] += self._dir * v * dt
        if self._dir * (c['s'] - self._s_end) >= 0.0:
            c['s'] = self._s_start
            self._place(c, self._belt_point(c['s']), self._yaw)
            self._wait_until = self.data.time + 1.0
            self.get_logger().warn(f'{c["name"]} llego al final de la cinta sin ser agarrado: '
                                   'vuelve al inicio.')
            return
        target = self._belt_c + self._belt_u * c['s']
        self.data.qpos[qa + 0] = target[0]
        self.data.qpos[qa + 1] = target[1]
        vel = self._belt_u * (self._dir * v)
        self.data.qvel[da + 0] = vel[0]
        self.data.qvel[da + 1] = vel[1]
        self.data.qvel[da + 3:da + 6] = 0.0
        self.data.qpos[qa + 3:qa + 7] = [math.cos(self._yaw / 2), 0.0, 0.0,
                                         math.sin(self._yaw / 2)]

    # ------------------------------------------------------------ ROS
    def _on_speed(self, msg):
        with self._lock:
            self._speed = max(0.0, float(msg.data))
        self.get_logger().info(f'Velocidad de la cinta: {self._speed:.3f} m/s')

    def _on_spawn(self, _msg):
        with self._lock:
            self._spawn_request = True

    def _publish_cube(self):
        with self._data_lock:
            if self._active is None:
                return
            c = self._cubes[self._active]
            p_w = self.data.qpos[c['qa']:c['qa'] + 3].copy()
            q_w = self.data.qpos[c['qa'] + 3:c['qa'] + 7].copy()
            v_w = self.data.qvel[c['da']:c['da'] + 3].copy()
            name = c['name']
        stamp = self.get_clock().now().to_msg()
        p_b = self._to_base(p_w)
        q_b = mv.mat_to_quat(self._base_R.T @ mv.quat_to_mat(q_w))
        ps = PoseStamped()
        ps.header.stamp = stamp
        ps.header.frame_id = mv.BASE_BODY
        ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = map(float, p_b)
        ps.pose.orientation.w, ps.pose.orientation.x = float(q_b[0]), float(q_b[1])
        ps.pose.orientation.y, ps.pose.orientation.z = float(q_b[2]), float(q_b[3])
        self.cube_pose_pub.publish(ps)
        tw = TwistStamped()
        tw.header.stamp = stamp
        tw.header.frame_id = name
        tw.twist.linear.x, tw.twist.linear.y, tw.twist.linear.z = map(float, self._base_R.T @ v_w)
        self.cube_twist_pub.publish(tw)

    def _publish_all(self):
        stamp = self.get_clock().now().to_msg()
        with self._data_lock:
            poses = [(self.data.qpos[c['qa']:c['qa'] + 3].copy(),
                      self.data.qpos[c['qa'] + 3:c['qa'] + 7].copy(), c['state'])
                     for c in self._cubes]
        pa = PoseArray()
        pa.header.stamp = stamp
        pa.header.frame_id = mv.BASE_BODY
        arr = MarkerArray()
        belt = Marker()
        belt.header = pa.header
        belt.ns, belt.id, belt.type, belt.action = 'cinta', 0, Marker.CUBE, Marker.ADD
        belt.pose.position.x, belt.pose.position.y, belt.pose.position.z = map(
            float, self._to_base(self._belt_c))
        qb = mv.mat_to_quat(self._base_R.T @ self._belt_R)
        belt.pose.orientation.w, belt.pose.orientation.x = float(qb[0]), float(qb[1])
        belt.pose.orientation.y, belt.pose.orientation.z = float(qb[2]), float(qb[3])
        belt.scale.x, belt.scale.y, belt.scale.z = map(float, 2.0 * self._belt_size)
        belt.color.r = belt.color.g = belt.color.b = 0.15
        belt.color.a = 1.0
        arr.markers.append(belt)
        for i, (p_w, q_w, state) in enumerate(poses):
            p_b = self._to_base(p_w)
            q_b = mv.mat_to_quat(self._base_R.T @ mv.quat_to_mat(q_w))
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = map(float, p_b)
            pose.orientation.w, pose.orientation.x = float(q_b[0]), float(q_b[1])
            pose.orientation.y, pose.orientation.z = float(q_b[2]), float(q_b[3])
            pa.poses.append(pose)
            mk = Marker()
            mk.header = pa.header
            mk.ns, mk.id, mk.type = 'cubos', i, Marker.CUBE
            mk.action = Marker.DELETE if state == 'park' else Marker.ADD
            mk.pose = pose
            mk.scale.x = mk.scale.y = mk.scale.z = float(2.0 * self._half)
            r, g, b = COLORS[i % len(COLORS)]
            mk.color.r, mk.color.g, mk.color.b, mk.color.a = r, g, b, 1.0
            arr.markers.append(mk)
        self.cubes_pub.publish(pa)
        self.markers_pub.publish(arr)


def main():
    parser = mv.build_arg_parser('Puente ROS2 <-> MuJoCo: Nero + cinta + cubos para la piramide')
    parser.add_argument('--cinta-xml', default='')
    parser.add_argument('--cinta-pos', type=float, nargs=3, default=[-0.34, 0.0, 0.0],
                        metavar=('X', 'Y', 'Z'), help='Posicion de la cinta en el mundo (m)')
    parser.add_argument('--cinta-yaw', type=float, default=1.5708)
    parser.add_argument('--cube-size', type=float, default=0.05)
    parser.add_argument('--cube-mass', type=float, default=0.05)
    parser.add_argument('--cube-speed', type=float, default=0.05)
    parser.add_argument('--cube-dir', type=float, default=1.0,
                        help='+1: con yaw=90 el cubo va de -y a +y (como en el laboratorio)')
    parser.add_argument('--n-cubes', type=int, default=6)
    parser.add_argument('--first-spawn', type=float, default=10.0,
                        help='Segundos (simulados) antes del primer cubo')
    parser.add_argument('--spawn-gap', type=float, default=20.0,
                        help='Segundos entre que la cinta queda vacia y se pone el siguiente cubo')
    parser.add_argument('--manual-spawn', dest='auto_spawn', action='store_false',
                        help='Poner cubos solo con /cube/spawn')
    parser.add_argument('--gripper-kp', type=float, default=300.0)
    parser.add_argument('--gripper-kv', type=float, default=10.0)
    parser.add_argument('--wrist-kp', type=float, default=40.0,
                        help='kp de joint5..7 (MJCF: 10; 0 = no cambiar)')
    parser.add_argument('--wrist-kv', type=float, default=3.0)
    parser.add_argument('--headless', action='store_true',
                        help='Sin ventana de MuJoCo (pruebas automaticas)')
    args, _ros_args = parser.parse_known_args()

    rclpy.init(args=sys.argv)
    bridge = PiramideBridge(args)
    if args.headless:
        run_headless(bridge)
    else:
        mv.run_bridge(bridge)


def run_headless(bridge):
    """Como mv.run_bridge pero sin visor: fisica a ritmo real en el hilo principal."""
    import time
    spin_thread = threading.Thread(target=rclpy.spin, args=(bridge,), daemon=True)
    spin_thread.start()
    sim_ref, wall_ref = bridge.data.time, time.perf_counter()
    try:
        while rclpy.ok():
            bridge.step()
            ahead = (bridge.data.time - sim_ref) - (time.perf_counter() - wall_ref)
            if ahead > 0:
                time.sleep(ahead)
            elif ahead < -0.5:
                sim_ref, wall_ref = bridge.data.time, time.perf_counter()
    except KeyboardInterrupt:
        pass
    finally:
        bridge.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
