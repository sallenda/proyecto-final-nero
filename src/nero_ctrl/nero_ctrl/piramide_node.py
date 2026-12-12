#!/usr/bin/env python3
"""
piramide_node.py — agarrar cubos en movimiento desde la cinta y armar una piramide
===================================================================================
Misma arquitectura que cbf_control_node (Tarea 2), SIN filtro de barrera:

    maquina de estados -> objetivo cartesiano (xyz, R_FIJA)
                       -> TrackingIK (parte desde la ultima solucion, 50 Hz)
                       -> paso limitado a dq_max por joint -> control/move_j
    pinza              -> control/joint_states (el driver real ignora 'gripper' en move_j)

ORIENTACION: una sola R para todo (recibir, transportar y depositar):
    R = Rz(tool_yaw) @ rpy_to_matrix(rpy),  rpy = VERTICAL (pinza hacia abajo).
Con tool_yaw = -90 deg las mordazas cierran en x, perpendicular a la cinta (que va en y):
el cubo pasa ENTRE los dedos abiertos mientras el brazo espera quieto. Con tool_yaw = 0
cerrarian a lo largo de la cinta y el cubo chocaria con un dedo.

AGARRE (el robot NO persigue al cubo):
  1. El brazo espera QUIETO en el punto de intercepcion (sobre la cinta, a la altura de
     agarre, pinza abierta).
  2. Mientras el cubo esta lejos se estima su posicion y velocidad (CubeEstimator en
     simulacion, CubeTracker con el sensor ultrasonico real).
  3. Cuando el cubo esta a menos de freeze_dist del punto de intercepcion se CONGELA la
     estimacion (velocidad fija): de ahi en adelante no se usa el sensor (cerca del brazo
     es poco confiable) y se predice la llegada  t_llegada = t + gap / v.
  4. En t_llegada - close_lead se cierra la pinza. Con follow_close el brazo acompana al
     cubo a la velocidad congelada mientras cierran los dedos (feedforward, sin sensor).
  5. Se levanta y se verifica el agarre con el ancho medido de la pinza.

DEPOSITO: los destinos (`destinos`, centro de cada cubo, z sobre la MESA) no se tocan; z de
la mesa en base_link = z_mesa. Los destinos lejanos estan al borde del alcance con la pinza
vertical (sobre D3/D4/D6 solo se puede subir ~3 cm), asi que no se baja desde arriba: se
llega en HORIZONTAL desde el lado del robot (approach_offset), a place_clear sobre la
posicion final, se baja, se suelta y se retira por el mismo camino. El orden (`orden`) va de
lejos a cerca para que el camino de llegada nunca pase por un cubo ya puesto.

VUELTA A LA CINTA (despues de soltar): nunca en diagonal. Sube en vertical hasta z_transport
sobre el inicio de la aproximacion, cruza a esa altura hasta quedar sobre el punto de espera,
y baja en vertical y lento a p_wait_hi y luego al agarre (no pasa a llevar la cinta).

Estados: INICIO -> A_ESPERA -> ESPERA -> LLEGANDO -> CERRANDO -> LEVANTANDO
         -> A_APROX -> APROXIMANDO -> BAJANDO -> SOLTANDO -> SUBIENDO -> RETIRANDO
         -> A_ESPERA (siguiente cubo) ... -> FIN
"""

import math

import mujoco
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from nero_ctrl.cube_tracker import CubeTracker
from nero_ctrl.interceptor_node import ARM_JOINTS, CubeEstimator
from nero_ctrl.parte1_demo import VERTICAL
from nero_ctrl.tracking_ik import TrackingIK, rotation_error, rpy_to_matrix

BASE_BODY = 'base_link'

# Figuras: centros de los cubos [x, y, z] (z sobre la mesa) y orden de colocacion (1-based).
# Se elige con el parametro 'figura' (launch: figura:=piramide|torre).
FIGURAS = {
    'piramide': {
        'destinos': [
            [-0.165, 0.370, 0.025],  # 1: nivel 1
            [-0.165, 0.430, 0.025],  # 2: nivel 1
            [-0.165, 0.490, 0.025],  # 3: nivel 1
            [-0.165, 0.460, 0.075],  # 4: nivel 2
            [-0.165, 0.400, 0.075],  # 5: nivel 2
            [-0.165, 0.430, 0.125],  # 6: nivel 3
        ],
        'orden': [3, 2, 1, 4, 5, 6],   # de lejos a cerca
    },
    'torre': {
        'destinos': [
            [-0.165, 0.399, 0.135],  # 1: piso 3
            [-0.165, 0.400, 0.080],  # 2: piso 2
            [-0.165, 0.400, 0.025],  # 3: piso 1
            [-0.165, 0.399, 0.190],  # 4: piso 4
            [-0.165, 0.399, 0.240],  # 5: piso 5
            [-0.165, 0.393, 0.295],  # 6: piso 6
        ],
        'orden': [3, 2, 1, 4, 5, 6],   # de abajo hacia arriba
    },
}
FIGURA_DEFAULT = 'piramide'
DESTINOS = FIGURAS[FIGURA_DEFAULT]['destinos']
ORDEN = FIGURAS[FIGURA_DEFAULT]['orden']

def smoothstep(s):
    s = min(max(s, 0.0), 1.0)
    return s * s * (3.0 - 2.0 * s)


class Segment:
    """Recta cartesiana p0 -> p1 recorrida a velocidad media `speed` (perfil suave)."""

    def __init__(self, p0, p1, speed, t0, duration=None, linear=False):
        self.p0 = np.asarray(p0, dtype=float)
        self.p1 = np.asarray(p1, dtype=float)
        self.t0 = t0
        self.linear = linear
        self.T = (duration if duration is not None else
                  max(0.3, 1.5 * float(np.linalg.norm(self.p1 - self.p0)) / max(speed, 1e-3)))

    def at(self, t):
        s = min(max((t - self.t0) / self.T, 0.0), 1.0)
        return self.p0 + (self.p1 - self.p0) * (s if self.linear else smoothstep(s))

    def done(self, t):
        return t - self.t0 >= self.T


class PiramideNode(Node):
    def __init__(self):
        super().__init__('piramide_node')
        dp = self.declare_parameter
        # --- piramide ---
        self.figura = str(dp('figura', FIGURA_DEFAULT).value)
        if self.figura not in FIGURAS:
            raise ValueError(f'figura debe ser una de {list(FIGURAS)}, llego {self.figura!r}')
        fig = FIGURAS[self.figura]
        # 'destinos' / 'orden' explicitos (lista plana x,y,z,...) reemplazan los de la figura.
        dest = list(dp('destinos', [v for d in fig['destinos'] for v in d]).value)
        if len(dest) % 3:
            raise ValueError('destinos debe tener 3 valores por cubo')
        self.destinos = np.array(dest, dtype=float).reshape(-1, 3)
        orden = [int(i) for i in dp('orden', fig['orden']).value]
        if sorted(orden) != list(range(1, len(self.destinos) + 1)):
            raise ValueError(f'orden debe ser una permutacion de 1..{len(self.destinos)}')
        self.orden = orden
        self.z_mesa = float(dp('z_mesa', 0.0).value)          # z de la mesa en base_link
        # Correccion de altura del robot real: se suma a TODOS los objetivos. Si con z_offset=0
        # la punta de los dedos queda d mas alta que lo pedido, usar z_offset = -d.
        self.z_offset = float(dp('z_offset', 0.0).value)
        self.place_clear = float(dp('place_clear', 0.015).value)
        self.place_gap = float(dp('place_gap', 0.003).value)  # se suelta asi de sobre el apoyo
        self.approach = np.array(dp('approach_offset', [0.0, -0.08, 0.0]).value, dtype=float)
        self.z_transport = float(dp('z_transport', 0.15).value)
        # --- orientacion (UNA sola para todo) ---
        self.rpy = list(dp('rpy', list(VERTICAL)).value)
        self.tool_yaw = math.radians(float(dp('tool_yaw_deg', -90.0).value))
        # --- cinta e intercepcion (base_link) ---
        self.cinta_xy = np.array([float(dp('cinta_x', -0.34).value),
                                  float(dp('cinta_y', 0.0).value)])
        self.cinta_yaw = float(dp('cinta_yaw', math.pi / 2).value)
        self.cinta_z = float(dp('cinta_z', 0.065).value)      # superficie de la banda
        self.cube_dir = 1.0 if float(dp('cube_dir', 1.0).value) >= 0 else -1.0
        self.cube_size = float(dp('cube_size', 0.05).value)
        self.intercept_s = float(dp('intercept_s', 0.15).value)   # m desde el centro de la cinta
        self.grasp_depth = float(dp('grasp_depth', 0.012).value)  # punta de dedos bajo el centro
        self.wait_dz = float(dp('wait_dz', 0.06).value)           # sobre el agarre al llegar
        # --- llegada del cubo ---
        self.freeze_dist = float(dp('freeze_dist', 0.15).value)
        self.cube_speed = float(dp('cube_speed', 0.0).value)      # nominal (0 = solo estimada)
        self.v_min = float(dp('v_min', 0.01).value)
        self.v_max = float(dp('v_max', 0.25).value)
        self.close_lead = float(dp('close_lead', 0.1).value)
        self.follow_close = bool(dp('follow_close', False).value)
        self.t_close = float(dp('t_close', 0.8).value)
        # --- pinza ---
        self.gripper_open = float(dp('gripper_open', 0.1).value)
        # Ancho comandado al cerrar (m). Menor que el cubo (5 cm) para que apriete, pero no 0:
        # cierra mas rapido y si no hay cubo queda en este valor (< hold_min -> agarre fallido).
        self.gripper_close = float(dp('gripper_close', 0.03).value)
        self.gripper_effort = float(dp('gripper_effort', 1.0).value)
        self.check_grasp = bool(dp('check_grasp', True).value)
        # Ancho medido minimo para considerar que hay cubo. Debe quedar ENTRE gripper_close y
        # el ancho del cubo (con cubo el ancho medido es ~0.05).
        self.hold_min = float(dp('hold_min_width', 0.04).value)
        if self.hold_min <= self.gripper_close:
            self.get_logger().warn(
                f'hold_min_width ({self.hold_min}) <= gripper_close ({self.gripper_close}): '
                'no se podra detectar un agarre fallido.')
        self.t_open = float(dp('t_open', 0.8).value)
        # --- movimiento ---
        self.rate = float(dp('rate', 50.0).value)
        self.dq_max = float(dp('dq_max', 0.08).value)
        self.speed = float(dp('move_speed', 0.10).value)
        self.slow_speed = float(dp('slow_speed', 0.03).value)  # aproximacion / bajada final
        self.pos_tol = float(dp('pos_tol', 0.01).value)
        self.settle_max = float(dp('settle_max', 3.0).value)
        self.startup_delay = float(dp('startup_delay', 4.0).value)
        # Primer movimiento EN ESPACIO ARTICULAR hasta una configuracion buena sobre la cinta
        # (la IK cartesiana desde una pose cualquiera gira la muneca por caminos largos).
        self.joint_speed = float(dp('joint_speed', 0.3).value)   # rad/s, articulacion mas rapida
        # Prueba en seco (laboratorio, sin cubos): recorre agarre y destinos con pausas para medir.
        self.dry_run = bool(dp('prueba_seco', False).value)
        self.dry_pause = float(dp('pausa_s', 4.0).value)
        # --- estimador ---
        self.estimator = str(dp('estimator', 'simple').value)
        if self.estimator not in ('simple', 'robust'):
            raise ValueError(f"estimator debe ser 'simple' o 'robust', llego {self.estimator!r}")
        self.cube_timeout = float(dp('cube_timeout', 0.5).value)
        self.sensor_xyz = np.array(dp('sensor_xyz', [-0.34, -0.445, 0.09]).value, dtype=float)
        self.sensor_dir = np.array(dp('sensor_dir', [0.0, 1.0, 0.0]).value, dtype=float)
        self.sensor_max_cm = float(dp('sensor_max_cm', 55.0).value)
        self.max_coast = float(dp('max_coast', 5.0).value)
        self.beam_half_angle = float(dp('beam_half_angle_deg', 15.0).value)

        self.dt = 1.0 / self.rate
        self.off = np.array([0.0, 0.0, self.z_offset])
        cz, sz = math.cos(self.tool_yaw), math.sin(self.tool_yaw)
        Rz = np.array([[cz, -sz, 0.0], [sz, cz, 0.0], [0.0, 0.0, 1.0]])
        self.R = Rz @ rpy_to_matrix(self.rpy)
        belt = np.array([math.cos(self.cinta_yaw), math.sin(self.cinta_yaw), 0.0])
        self.u = self.cube_dir * belt                       # sentido en que avanza el cubo
        c = np.array([self.cinta_xy[0], self.cinta_xy[1], 0.0]) + self.intercept_s * self.u
        self.p_grasp = np.array([c[0], c[1],
                                 self.cinta_z + self.cube_size / 2.0 - self.grasp_depth])
        self.p_wait_hi = self.p_grasp + np.array([0.0, 0.0, self.wait_dz])

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.move_j_pub = self.create_publisher(JointState, 'control/move_j', 10)
        self.gripper_pub = self.create_publisher(JointState, 'control/joint_states', 10)
        self.state_pub = self.create_publisher(String, 'piramide/estado', latched)
        self.marker_pub = self.create_publisher(MarkerArray, 'piramide/markers', 10)
        self.create_subscription(PoseStamped, 'cube/pose', self._on_cube, 10)
        self.create_subscription(JointState, 'feedback/joint_states', self._on_js, 10)
        self.create_subscription(String, '/model_path', self._on_model_path, latched)
        self.create_timer(1.0, self._publish_gripper)
        self.create_timer(0.5, self._publish_markers)

        self.tik = None
        self.fk_data = None
        self.est = CubeEstimator()
        self.t_cube = None
        self.tracker = None
        if self.estimator == 'robust':
            sdir = self.sensor_dir / np.linalg.norm(self.sensor_dir)
            self.tracker = CubeTracker(
                self.sensor_xyz, sdir, expected_sign=float(np.sign(self.u @ sdir)),
                speed_prior=self.cube_speed, max_coast=self.max_coast, s_min=-0.02,
                s_max=self.sensor_max_cm / 100.0 + self.cube_size,
                beam_half_angle_deg=self.beam_half_angle, meas_offset=self.cube_size / 2.0)
        self.q_meas = None
        self.qd = None
        self._q_prev = None
        self.gw = None
        self.first_fb = None
        self.still_since = None
        self.q_cmd = None
        self.jmove = None
        self.width = self.gripper_open
        self.state = None
        self.t_state = 0.0
        self.seg = None
        self.queue = []          # segmentos pendientes del estado actual
        self.k = 0               # indice en self.orden
        self.freeze = None       # (t_llegada, v) congelados
        self.follow_from = None
        self.n_fail = 0

        self.create_timer(self.dt, self._tick)
        self._set_state('INICIO')
        self.get_logger().info(
            f'piramide_node: figura {self.figura}, agarre en {np.round(self.p_grasp, 3).tolist()}, cubo avanza '
            f'{np.round(self.u, 2).tolist()}, R fija = Rz({math.degrees(self.tool_yaw):.0f} deg) '
            f'* rpy {np.round(self.rpy, 3).tolist()}, z_mesa = {self.z_mesa:.3f}, '
            f'z_offset = {self.z_offset:.3f}, orden {self.orden}, '
            f'estimador {self.estimator}, dq_max {self.dq_max}, v {self.speed} m/s')

    # ------------------------------------------------------------------ callbacks
    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_model_path(self, msg):
        if not msg.data or self.tik is not None:
            return
        try:
            self.tik = TrackingIK(msg.data)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'No se pudo cargar el modelo {msg.data}: {exc}')
            return
        self.fk_data = mujoco.MjData(self.tik.model)
        mujoco.mj_forward(self.tik.model, self.fk_data)
        bid = mujoco.mj_name2id(self.tik.model, mujoco.mjtObj.mjOBJ_BODY, BASE_BODY)
        if bid >= 0 and not np.allclose(self.fk_data.xpos[bid], 0.0):
            self.get_logger().warn('base_link no esta en el origen del modelo de la IK: los '
                                   'objetivos (en base_link) quedarian desplazados.')
        self.get_logger().info(f'Modelo para la IK: {msg.data}')

    def _on_js(self, msg):
        pos = dict(zip(msg.name, msg.position))
        if all(n in pos for n in ARM_JOINTS):
            self.q_meas = np.array([pos[n] for n in ARM_JOINTS])
        if 'gripper' in pos:
            self.gw = float(pos['gripper'])
        now = self._now()
        if msg.velocity and len(msg.velocity) == len(msg.name):
            vel = dict(zip(msg.name, msg.velocity))
            self.qd = np.array([vel.get(n, 0.0) for n in ARM_JOINTS])
        elif self.q_meas is not None:
            if self._q_prev is not None and now - self._q_prev[0] > 1e-3:
                self.qd = (self.q_meas - self._q_prev[1]) / (now - self._q_prev[0])
            self._q_prev = (now, self.q_meas.copy())
        if self.first_fb is None:
            self.first_fb = now

    def _on_cube(self, msg):
        p = msg.pose.position
        now = self._now()
        p_b = np.array([p.x, p.y, p.z])
        self.t_cube = now
        if self.tracker is None:
            self.est.add(now, p_b)
            return
        occ = []
        if self.q_meas is not None and self.fk_data is not None:
            centers = [self._fk(self.q_meas)[0], self._body_pos('link7')]
            occ = self.tracker.occluder_range(centers, [0.05, 0.05])
        self.tracker.update(now, self.tracker.project(p_b), occ)

    # ------------------------------------------------------------------ helpers
    def _fk(self, q):
        self.fk_data.qpos[:7] = q
        mujoco.mj_forward(self.tik.model, self.fk_data)
        return (self.fk_data.site_xpos[self.tik.site].copy(),
                self.fk_data.site_xmat[self.tik.site].reshape(3, 3).copy())

    def _body_pos(self, name):
        bid = mujoco.mj_name2id(self.tik.model, mujoco.mjtObj.mjOBJ_BODY, name)
        return self.fk_data.xpos[bid].copy()

    def _set_state(self, s):
        if s == self.state:
            return
        n = min(self.k + 1, len(self.orden))
        dest = self.orden[self.k] if self.k < len(self.orden) else '-'
        self.get_logger().info(f'[cubo {n}/{len(self.orden)} -> D{dest}] {self.state} -> {s}')
        self.state = s
        self.t_state = self._now()
        self.state_pub.publish(String(data=s))

    def _go(self, *points, speed=None):
        """Programa segmentos rectos desde el objetivo actual por los puntos dados."""
        now = self._now()
        start = self.seg.at(now) if self.seg is not None else self._fk(self.q_cmd)[0] - self.off
        sp = self.speed if speed is None else speed
        self.queue = []
        for p in points:
            self.queue.append((np.asarray(p, dtype=float), sp))
        self.seg = None
        self._next_segment(start, now)

    def _next_segment(self, start, now):
        if self.queue:
            p, sp = self.queue.pop(0)
            self.seg = Segment(start, p, sp, now)

    def _arrived(self, now):
        """Termino la trayectoria y el brazo medido llego (o se acabo el tiempo)."""
        if self.seg is None or not self.seg.done(now):
            return False
        if self.queue:
            self._next_segment(self.seg.p1, now)
            return False
        err = float(np.linalg.norm(self._fk(self.q_meas)[0] - self.off - self.seg.p1))
        if err < self.pos_tol:
            return True
        if now - (self.seg.t0 + self.seg.T) > self.settle_max:
            self.get_logger().warn(f'No llego a {np.round(self.seg.p1, 3).tolist()} '
                                   f'(error medido {err * 1000:.1f} mm): sigo igual.')
            return True
        return False

    def _cube_state(self, now):
        """(posicion, velocidad) del cubo en base_link, o None."""
        if self.tracker is not None:
            if not self.tracker.valid(now):
                return None
            s, v, _sig = self.tracker.predict(now)
            return self.tracker.point(s), v * self.tracker.sensor_dir
        if self.t_cube is None or now - self.t_cube > self.cube_timeout:
            return None
        fit = self.est.fit()
        if fit is None:
            return None
        t_ref, p_ref, v = fit
        return p_ref + v * (now - t_ref), v

    def _orientation_error_deg(self):
        return math.degrees(float(np.linalg.norm(rotation_error(self.R, self._fk(self.q_meas)[1]))))

    def _place_points(self):
        d = self.destinos[self.orden[self.k] - 1].copy()
        d[2] += self.z_mesa
        place = d - np.array([0.0, 0.0, self.grasp_depth - self.place_gap])
        app_end = place + np.array([0.0, 0.0, self.place_clear])
        app_start = app_end + self.approach
        return d, place, app_end, app_start

    def _return_to_belt(self, to_grasp=True):
        """Vuelta segura a la cinta desde el inicio de la aproximacion: sube en VERTICAL hasta
        z_transport, cruza a esa altura hasta quedar sobre el punto de espera, baja en vertical
        (lento) hasta p_wait_hi y, si to_grasp, baja lento hasta el agarre. Asi nunca entra en
        diagonal y bajo hacia la cinta."""
        _d, _place, _app_end, app_start = self._place_points()
        z_hi = max(self.z_transport, app_start[2], self.p_wait_hi[2])
        up = np.array([app_start[0], app_start[1], z_hi])
        over = np.array([self.p_wait_hi[0], self.p_wait_hi[1], z_hi])
        self._go(up, speed=self.slow_speed * 2)
        self.queue.append((over, self.speed))
        self.queue.append((self.p_wait_hi.copy(), self.slow_speed * 2))
        if to_grasp:
            self.queue.append((self.p_grasp.copy(), self.slow_speed))

    def _set_gripper(self, width):
        self.width = float(width)
        self._publish_gripper()

    def _publish_gripper(self):
        if self.first_fb is None:
            return
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = ['gripper']
        js.position = [self.width]
        js.effort = [self.gripper_effort]
        self.gripper_pub.publish(js)

    def _publish_move_j(self, q):
        # SIEMPRE los 7 joints: el driver real pone en 0 los que faltan en control/move_j.
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = ARM_JOINTS + ['gripper']
        js.position = [float(v) for v in q] + [self.width]
        js.effort = [0.0] * 7 + [self.gripper_effort]
        self.move_j_pub.publish(js)

    def _ready(self, now):
        if self.tik is None or self.q_meas is None or self.first_fb is None:
            return False
        if now - self.first_fb < self.startup_delay:
            return False
        if self.qd is None or float(np.max(np.abs(self.qd))) > 0.02:
            self.still_since = None
            return False
        self.still_since = self.still_since or now
        return now - self.still_since > 0.5

    # ------------------------------------------------------------------ lazo
    def _tick(self):
        now = self._now()
        if self.q_cmd is None:
            if not self._ready(now):
                return
            self.q_cmd = self.q_meas.copy()
            self._set_gripper(self.gripper_open)
            q_home = self._home_config()
            if q_home is None:
                self.get_logger().error('No hay solucion de IK para el punto sobre la cinta '
                                        f'{np.round(self.p_wait_hi + self.off, 3).tolist()}: '
                                        'el brazo no se mueve.')
                self.q_cmd = None
                self.tik = None      # no reintentar en cada tick
                return
            dq = float(np.max(np.abs(q_home - self.q_cmd)))
            T = max(2.0, dq / max(self.joint_speed, 1e-3))
            # La busqueda de la configuracion tarda unos segundos: el reloj parte DESPUES.
            now = self._now()
            self.jmove = (self.q_cmd.copy(), q_home, now, T)
            self.seg = None
            self.get_logger().info(
                f'Movimiento inicial en espacio articular ({T:.1f} s): '
                f'{np.round(self.q_cmd, 2).tolist()} -> {np.round(q_home, 2).tolist()}')
            self._set_state('A_INICIO')

        if self.state == 'A_INICIO':
            q0, q1, t0, T = self.jmove
            s = smoothstep((now - t0) / T)
            self.q_cmd = q0 + (q1 - q0) * s
            if now - t0 >= T and (float(np.max(np.abs(self.q_meas - q1))) < 0.05
                                  or now - t0 > T + self.settle_max):
                self.tik.reset(q1)
                self.q_cmd = q1.copy()
                if self.dry_run:
                    self._start_dry_run()
                else:
                    self._go(self.p_grasp)
                    self._set_state('A_ESPERA')
            self._publish_move_j(self.q_cmd)
            return

        self._step_fsm(now)

        if self.seg is not None:
            target = self.seg.at(now)
            q_nom, _err = self.tik.solve(target + self.off, self.R)
            step = np.clip(q_nom - self.q_cmd, -self.dq_max, self.dq_max)
            self.q_cmd = np.clip(self.q_cmd + step, self.tik.lo, self.tik.hi)
            self.tik.reset(self.q_cmd)
        self._publish_move_j(self.q_cmd)

    def _home_config(self, n_seeds=30):
        """Configuracion para p_wait_hi con la R fija, la mas alejada de los limites articulares
        (semillas deterministas + la pose actual). None si no hay solucion."""
        rng = np.random.default_rng(0)
        lo, hi = self.tik.lo, self.tik.hi
        seeds = [self.q_meas.copy()] + [rng.uniform(lo * 0.8, hi * 0.8) for _ in range(n_seeds)]
        best, best_m = None, -np.inf
        target = self.p_wait_hi + self.off
        for q0 in seeds:
            self.tik.reset(q0)
            err = np.inf
            for _ in range(20):
                q, err = self.tik.solve(target, self.R, iters=30)
                if err < 1e-5:
                    break
            if err < 1e-4:
                m = float(np.min(np.minimum(q - lo, hi - q)))
                if m > best_m:
                    best, best_m = q.copy(), m
        if best is not None:
            self.get_logger().info(f'Configuracion sobre la cinta: margen a los limites '
                                   f'{best_m:.2f} rad')
        return best

    def _start_dry_run(self):
        pts = [('sobre la espera', self.p_wait_hi, self.speed),
               ('AGARRE (punta de dedos)', self.p_grasp, self.slow_speed),
               ('sobre la espera', self.p_wait_hi, self.slow_speed)]
        for k in range(len(self.orden)):
            self.k = k
            d, place, app_end, app_start = self._place_points()
            n = self.orden[k]
            pts += [(f'D{n} inicio aproximacion', app_start, self.speed),
                    (f'D{n} aproximacion', app_end, self.slow_speed),
                    (f'D{n} DEPOSITO (punta de dedos; centro del cubo en '
                     f'{np.round(d, 3).tolist()})', place, self.slow_speed),
                    (f'D{n} aproximacion', app_end, self.slow_speed),
                    (f'D{n} inicio aproximacion', app_start, self.slow_speed)]
        pts.append(('sobre la espera', self.p_wait_hi, self.speed))
        self.k = 0
        self.dry_pts = pts
        self.get_logger().warn(f'PRUEBA EN SECO: {len(pts)} puntos, pausa de {self.dry_pause} s '
                               'en cada uno. Sin cubos en la mesa.')
        self._dry_next()

    def _dry_next(self):
        if not self.dry_pts:
            self._set_state('FIN')
            self.get_logger().info('Prueba en seco terminada.')
            return
        label, p, sp = self.dry_pts.pop(0)
        self.dry_label = label
        self._go(p, speed=sp)
        self._set_state('SECO')
        self.dry_arrived = None

    def _step_fsm(self, now):
        st = self.state
        el = now - self.t_state

        if st == 'SECO':
            if self.dry_arrived is None and self._arrived(now):
                self.dry_arrived = now
                self.get_logger().info(
                    f'[seco] {self.dry_label}: objetivo {np.round(self.seg.p1, 4).tolist()} '
                    f'-> MEDIR AHORA ({self.dry_pause:.0f} s)')
            if self.dry_arrived is not None and now - self.dry_arrived >= self.dry_pause:
                p_meas = self._fk(self.q_meas)[0] - self.off
                self.get_logger().info(
                    f'[seco]   segun el feedback (FK): {np.round(p_meas, 4).tolist()} '
                    f'(error {np.linalg.norm(p_meas - self.seg.p1) * 1000:.1f} mm), orientacion '
                    f'{self._orientation_error_deg():.2f} deg')
                self._dry_next()
            return

        if st == 'FIN':
            self._arrived(now)   # avanza los segmentos pendientes de la vuelta a la cinta
            return

        if st == 'A_ESPERA':
            if self._arrived(now):
                self.freeze = None
                self._set_state('ESPERA')
            return

        if st == 'ESPERA':
            # Quieto en el punto de intercepcion; se mira al cubo hasta que este cerca.
            cs = self._cube_state(now)
            if cs is None:
                return
            p, v = cs
            gap = float((self.p_grasp[:2] - p[:2]) @ self.u[:2])   # > 0: aun no llega
            if gap <= 0.0 or gap > self.freeze_dist:
                return
            v_est = float(v[:2] @ self.u[:2])
            if self.v_min <= v_est <= self.v_max:
                v_f, src = v_est, 'estimada'
            elif self.cube_speed > 0.0:
                v_f, src = self.cube_speed, f'nominal (estimada {v_est * 100:.1f} cm/s descartada)'
            else:
                self.get_logger().warn(f'Cubo a {gap * 100:.0f} cm pero sin velocidad valida '
                                       f'({v_est * 100:.1f} cm/s): se sigue esperando.')
                return
            t_arr = now + gap / v_f
            self.freeze = (t_arr, v_f)
            self.get_logger().info(
                f'Cubo a {gap * 100:.1f} cm: velocidad congelada {v_f * 100:.2f} cm/s ({src}); '
                f'llega en {gap / v_f:.2f} s. Pinch medido '
                f'{np.round(self._fk(self.q_meas)[0], 3).tolist()}, '
                f'error de orientacion {self._orientation_error_deg():.2f} deg.')
            self._set_state('LLEGANDO')
            return

        if st == 'LLEGANDO':
            t_arr, v_f = self.freeze
            if now >= t_arr - self.close_lead:
                self._set_gripper(self.gripper_close)
                if self.follow_close:
                    # Acompanar al cubo (feedforward a velocidad fija) mientras cierran los dedos.
                    p0 = self.p_grasp.copy()
                    p1 = p0 + self.u * v_f * self.t_close
                    self.seg = Segment(p0, p1, v_f, now, duration=self.t_close, linear=True)
                    self.queue = []
                self._set_state('CERRANDO')
            return

        if st == 'CERRANDO':
            if el >= self.t_close:
                w = self.gw
                if self.check_grasp and w is not None and w < self.hold_min:
                    # Los dedos cerraron sin cubo entre medio: se paso. No se levanta; se abre
                    # y se vuelve a esperar el siguiente en el mismo punto de agarre.
                    self.n_fail += 1
                    self.get_logger().warn(
                        f'Cubo no agarrado al cerrar (ancho medido {w * 1000:.1f} mm < '
                        f'{self.hold_min * 1000:.0f} mm): abro y vuelvo a esperar.')
                    self._set_gripper(self.gripper_open)
                    self._go(self.p_grasp, speed=self.slow_speed)
                    self._set_state('A_ESPERA')
                    return
                p = self.seg.at(now) if self.seg is not None else self.p_grasp
                lift = np.array([p[0], p[1], self.z_transport])
                self._go(lift, speed=self.slow_speed * 2)
                self._set_state('LEVANTANDO')
            return

        if st == 'LEVANTANDO':
            if not self._arrived(now):
                return
            w = self.gw
            holding = w is not None and w > self.hold_min
            if self.check_grasp and not holding:
                self.n_fail += 1
                self.get_logger().warn(
                    f'Agarre fallido (ancho medido {w * 1000 if w is not None else float("nan"):.1f}'
                    f' mm): vuelvo a esperar el siguiente cubo.')
                self._set_gripper(self.gripper_open)
                self._go(self.p_wait_hi, speed=self.slow_speed * 2)
                self.queue.append((self.p_grasp.copy(), self.slow_speed))
                self._set_state('A_ESPERA')
                return
            self.get_logger().info(f'Cubo agarrado (ancho {w * 1000 if w is not None else float("nan"):.1f}'
                                   f' mm). Llevandolo a D{self.orden[self.k]}.')
            _d, _place, _app_end, app_start = self._place_points()
            self._go(app_start)
            self._set_state('A_APROX')
            return

        if st == 'A_APROX':
            if self._arrived(now):
                _d, _place, app_end, _s = self._place_points()
                self._go(app_end, speed=self.slow_speed)
                self._set_state('APROXIMANDO')
            return

        if st == 'APROXIMANDO':
            if self._arrived(now):
                _d, place, _e, _s = self._place_points()
                self._go(place, speed=self.slow_speed)
                self._set_state('BAJANDO')
            return

        if st == 'BAJANDO':
            if self._arrived(now):
                d, place, _e, _s = self._place_points()
                p_meas = self._fk(self.q_meas)[0] - self.off
                self.get_logger().info(
                    f'Soltando en D{self.orden[self.k]}: pinch medido {np.round(p_meas, 4).tolist()} '
                    f'(objetivo {np.round(place, 4).tolist()}, error '
                    f'{np.linalg.norm(p_meas - place) * 1000:.1f} mm), error de orientacion '
                    f'{self._orientation_error_deg():.2f} deg.')
                self._set_gripper(self.gripper_open)
                self._set_state('SOLTANDO')
            return

        if st == 'SOLTANDO':
            if el >= self.t_open:
                _d, _place, app_end, app_start = self._place_points()
                self._go(app_end, speed=self.slow_speed)
                self.queue.append((app_start, self.slow_speed))
                self._set_state('RETIRANDO')
            return

        if st == 'RETIRANDO':
            if self._arrived(now):
                self.get_logger().info(f'*** Cubo {self.k + 1}/{len(self.orden)} colocado en '
                                       f'D{self.orden[self.k]} ***')
                fin = self.k + 1 >= len(self.orden)
                self._return_to_belt(to_grasp=not fin)   # usa self.k actual (app_start)
                self.k += 1
                if fin:
                    self._set_state('FIN')
                    self.get_logger().info('Piramide terminada.')
                    return
                self._set_state('A_ESPERA')
            return

    # ------------------------------------------------------------------ RViz
    def _publish_markers(self):
        stamp = self.get_clock().now().to_msg()
        arr = MarkerArray()
        for i, d in enumerate(self.destinos):
            m = Marker()
            m.header.stamp = stamp
            m.header.frame_id = BASE_BODY
            m.ns, m.id, m.type, m.action = 'destinos', i, Marker.CUBE, Marker.ADD
            m.pose.position.x, m.pose.position.y = float(d[0]), float(d[1])
            m.pose.position.z = float(d[2] + self.z_mesa)
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = self.cube_size
            done = i + 1 in self.orden[:self.k]
            m.color.r, m.color.g, m.color.b = (0.1, 0.8, 0.2) if done else (0.9, 0.9, 0.9)
            m.color.a = 0.25
            arr.markers.append(m)
        g = Marker()
        g.header.stamp = stamp
        g.header.frame_id = BASE_BODY
        g.ns, g.id, g.type, g.action = 'agarre', 0, Marker.SPHERE, Marker.ADD
        g.pose.position.x, g.pose.position.y, g.pose.position.z = map(float, self.p_grasp)
        g.pose.orientation.w = 1.0
        g.scale.x = g.scale.y = g.scale.z = 0.015
        g.color.r, g.color.a = 1.0, 0.8
        arr.markers.append(g)
        self.marker_pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = PiramideNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
