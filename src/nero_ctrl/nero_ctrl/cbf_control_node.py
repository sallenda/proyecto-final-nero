#!/usr/bin/env python3
"""
cbf_control_node.py — Tarea 2.1: el brazo se queda sobre la cinta y esquiva los cubos.
=====================================================================================
Lazo a `rate` Hz (dt = 1/rate):

    1. q_nom, _ = tik.solve(target(t))                 controlador nominal (TrackingIK)
    2. si hay medicion reciente del cubo (< cube_timeout):
           obstacle = SphereObstacle(centro, radio, velocidad de CubeEstimator.fit())
           q_safe   = cbf.filter(q_cmd, q_nom, obstacle, dt)
       si no: q_safe = q_nom
    3. tik.reset(q_safe)        la IK sigue desde la solucion FILTRADA
    4. q_cmd = q_safe  ->  control/move_j

q_cmd parte desde feedback/joint_states (sin salto en el primer paso).

Marcos: cube/pose llega en base_link; la cinematica de CBFFilter / TrackingIK esta en el
marco mundo del modelo MuJoCo. En los modelos del repo base_link esta en el origen del
mundo sin rotacion (se verifico), pero igual se transforma con la pose de base_link leida
del modelo, y se avisa en el log si no es la identidad.

Diagnostico:
    cbf/h                     Float64MultiArray  h_i de cada punto de control (en q_cmd)
    cbf/min_distance          Float64            dist. minima superficie-superficie (q_cmd)
    cbf/min_distance_measured Float64            idem con el q medido (feedback)
    cbf/active                Bool               el filtro corrigio el paso nominal
    cbf/slack                 Float64            holgura usada por el QP
    cbf/markers               MarkerArray        esferas del cubo y de los puntos de control
"""

import math

import mujoco
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64, Float64MultiArray, String
from visualization_msgs.msg import Marker, MarkerArray

from nero_ctrl.cbf_filter import CBFFilter, ControlPoint, SphereObstacle
from nero_ctrl.cube_tracker import CubeTracker
from nero_ctrl.interceptor_node import ARM_JOINTS, CubeEstimator
from nero_ctrl.parte1_demo import VERTICAL
from nero_ctrl.tracking_ik import TrackingIK, rpy_to_matrix

BASE_BODY = 'base_link'


class CBFControlNode(Node):
    def __init__(self):
        super().__init__('cbf_control_node')
        dp = self.declare_parameter
        self.use_cbf = bool(dp('use_cbf', True).value)
        self.alpha = float(dp('alpha', 1.0).value)
        self.margin = float(dp('margin', 0.03).value)
        self.slack_penalty = float(dp('slack_penalty', 1e6).value)
        self.dq_max = float(dp('dq_max', 0.08).value)           # rad por tick (por joint)
        self.cube_size = float(dp('cube_size', 0.05).value)     # arista del cubo (m)
        self.r_pinch = float(dp('r_pinch', 0.05).value)         # radio esfera pinch_site
        self.r_link7 = float(dp('r_link7', 0.05).value)         # radio esfera link7
        self.hover = np.array(dp('hover_xyz', [-0.45, 0.0, 0.14]).value, dtype=float)
        self.rpy = list(dp('rpy', list(VERTICAL)).value)
        self.rate = float(dp('rate', 50.0).value)
        self.cube_timeout = float(dp('cube_timeout', 0.5).value)
        self.gripper_width = float(dp('gripper_width', 0.03).value)   # = gripper_open del interceptor
        self.startup_delay = float(dp('startup_delay', 4.0).value)   # s tras el primer feedback

        # Tarea 2.2 (sweep=True): el objetivo nominal recorre la cinta en sentido contrario
        # al cubo. Con sweep=False el comportamiento es exactamente el de la Tarea 2.1.
        self.sweep = bool(dp('sweep', False).value)
        self.arm_speed = float(dp('arm_speed', 0.04).value)        # m/s, tramo contra el cubo
        self.return_speed = float(dp('return_speed', 0.15).value)  # m/s, vuelta al inicio
        self.half_travel = float(dp('half_travel', 0.20).value)    # recorrido +-(m) desde hover
        self.belt_yaw = float(dp('belt_yaw', math.pi / 2).value)   # = cinta_yaw del simulador
        self.cube_dir = 1.0 if float(dp('cube_dir', -1.0).value) >= 0 else -1.0
        self.sync_cube = bool(dp('sync_cube', True).value)   # partir cuando el cubo viene
        self.min_gap = float(dp('min_gap', 0.30).value)      # m: cubo al menos asi de lejos
        self.max_lead = float(dp('max_lead', 0.05).value)    # m que el objetivo adelanta a la pinza
        # Giro de la pinza en torno a la vertical (grados). OJO: probado en el modelo, +-90
        # no es alcanzable sobre la cinta (joint7 llega a +-90 deg) y ya con -30 la IK queda
        # atrapada en el barrido. Dejar en 0 salvo que se verifique en el robot.
        self.tool_yaw = math.radians(float(dp('tool_yaw_deg', 0.0).value))

        # Estimacion del cubo:
        #   simple : CubeEstimator (ajuste lineal de 1 s), como en la Tarea 2.1 / simulador.
        #   robust : CubeTracker (Kalman 1D de velocidad constante sobre el haz del sensor,
        #            descarta lecturas raras y las del brazo tapando el haz).
        self.estimator = str(dp('estimator', 'simple').value)
        if self.estimator not in ('simple', 'robust'):
            raise ValueError(f"estimator debe ser 'simple' o 'robust', llego {self.estimator!r}")
        # Misma recta que usa cube_from_distance (en base_link).
        self.sensor_xyz = np.array(dp('sensor_xyz', [-0.45, -0.40, 0.089]).value, dtype=float)
        self.sensor_dir = np.array(dp('sensor_dir', [0.0, 1.0, 0.0]).value, dtype=float)
        self.cube_speed = float(dp('cube_speed', 0.0).value)       # m/s nominal; 0 = estimar
        self.sensor_max_cm = float(dp('sensor_max_cm', 75.0).value)
        self.max_coast = float(dp('max_coast', 5.0).value)         # s sin lecturas validas
        self.beam_half_angle = float(dp('beam_half_angle_deg', 15.0).value)
        self.sigma_k = float(dp('sigma_k', 2.0).value)       # radio extra = sigma_k * sigma_s
        self.sigma_cap = float(dp('sigma_cap', 0.05).value)  # tope del radio extra (m)

        self.dt = 1.0 / self.rate
        cz, sz = math.cos(self.tool_yaw), math.sin(self.tool_yaw)
        Rz = np.array([[cz, -sz, 0.0], [sz, cz, 0.0], [0.0, 0.0, 1.0]])
        self.R_target = Rz @ rpy_to_matrix(self.rpy)
        self.cube_radius = 0.5 * self.cube_size * math.sqrt(3.0)   # esfera que envuelve al cubo

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.move_j_pub = self.create_publisher(JointState, 'control/move_j', 10)
        # El driver real (agx_arm_ctrl) ignora 'gripper' en control/move_j: la pinza solo
        # se mueve por control/joint_states. Se reenvia 1 vez por segundo (barato, y asi
        # llega aunque el driver aun no estuviera listo al partir).
        self.gripper_pub = self.create_publisher(JointState, 'control/joint_states', 10)
        self.create_timer(1.0, self._publish_gripper)
        self.h_pub = self.create_publisher(Float64MultiArray, 'cbf/h', 10)
        self.dmin_pub = self.create_publisher(Float64, 'cbf/min_distance', 10)
        self.dmin_meas_pub = self.create_publisher(Float64, 'cbf/min_distance_measured', 10)
        self.active_pub = self.create_publisher(Bool, 'cbf/active', 10)
        self.slack_pub = self.create_publisher(Float64, 'cbf/slack', 10)
        self.marker_pub = self.create_publisher(MarkerArray, 'cbf/markers', 10)

        self.create_subscription(PoseStamped, 'cube/pose', self._on_cube, 10)
        self.create_subscription(JointState, 'feedback/joint_states', self._on_js, 10)
        self.create_subscription(String, '/model_path', self._on_model_path, latched)

        self.tik = None
        self.cbf = None
        self.base_R = np.eye(3)      # pose de base_link en el marco mundo del modelo
        self.base_p = np.zeros(3)
        self.est = CubeEstimator()
        self.t_cube = None           # tiempo de la ultima medicion del cubo
        self.q_meas = None
        self.qd = None
        self._q_prev = None
        self.first_fb = None
        self.still_since = None
        self.q_cmd = None            # None hasta que arranca el lazo
        self.t0 = None

        # estadisticas por pasada del cubo (para el log)
        self.pass_resets = 0
        self.pass_dmin_cmd = np.inf
        self.pass_dmin_meas = np.inf
        self.pass_zmax = -np.inf
        self.pass_active = 0
        self.pass_crossed = False

        # estado del barrido (Tarea 2.2). s in [0, 2*half_travel] avanza en el sentido
        # self.arm_dir = -cube_dir * eje de la cinta; s = 0 es el extremo de partida.
        belt_u = np.array([math.cos(self.belt_yaw), math.sin(self.belt_yaw), 0.0])
        self.arm_dir = -self.cube_dir * belt_u
        self.sweep_len = 2.0 * self.half_travel
        self.sweep_phase = 'inicio'      # inicio -> barrido -> final -> vuelta -> inicio ...
        self.sweep_s = 0.0
        self.sweep_resets = 0

        self.tracker = None
        if self.estimator == 'robust':
            sdir = self.sensor_dir / np.linalg.norm(self.sensor_dir)
            # El cubo avanza en cube_dir * eje de la cinta = -arm_dir: signo de ds/dt.
            expected = float(np.sign(-self.arm_dir @ sdir))
            self.tracker = CubeTracker(
                self.sensor_xyz, sdir, expected_sign=expected, speed_prior=self.cube_speed,
                max_coast=self.max_coast, s_min=-0.02,
                s_max=self.sensor_max_cm / 100.0 + self.cube_size,
                beam_half_angle_deg=self.beam_half_angle, meas_offset=self.cube_size / 2.0)
            if self.sweep and expected < 0:
                self.get_logger().warn(
                    'El cubo avanza HACIA el sensor (sensor aguas abajo): en el barrido el brazo '
                    'queda entre el sensor y el cubo y lo tapa. Pon el sensor en el extremo por '
                    'donde ENTRA el cubo (o revisa sensor_dir / cube_dir / cinta_yaw).')
        self.tracker_log_t = None

        self.create_timer(self.dt, self._tick)
        self.get_logger().info(
            f'cbf_control_node: use_cbf={self.use_cbf}, alpha={self.alpha}, margin={self.margin}, '
            f'hover={self.hover.tolist()}, rpy={np.round(self.rpy, 3).tolist()}, rate={self.rate} Hz, '
            f'cubo {self.cube_size * 100:.1f} cm (radio esfera {self.cube_radius:.4f} m), '
            f'estimador {self.estimator}, tool_yaw {math.degrees(self.tool_yaw):.0f} deg'
            + (f', sensor {self.sensor_xyz.tolist()} dir {self.sensor_dir.tolist()}, '
               f'cube_speed {"estimada" if self.cube_speed <= 0 else self.cube_speed}'
               if self.tracker is not None else ''))

    # ------------------------------------------------------------------ objetivo nominal
    def target(self, t):
        """Objetivo del controlador nominal en t [s] desde que parte el lazo: (xyz, R).
        Tarea 2.1: punto fijo sobre la cinta. Tarea 2.2: trayectoria a lo largo de la cinta."""
        if not self.sweep:
            return self.hover, self.R_target
        return self._sweep_point(self.sweep_s), self.R_target

    # ------------------------------------------------------------------ barrido (T2.2)
    def _sweep_point(self, s):
        return self.hover + self.arm_dir * (s - self.half_travel)

    def _cube_coming(self, pinch):
        """True si el cubo avanza hacia el brazo y todavia esta a mas de min_gap (a lo
        largo de la cinta). Si ya esta mas cerca, se espera a la pasada siguiente: asi el
        cruce ocurre a mitad del recorrido y no justo al partir."""
        state = self._cube_state(self._now())
        if state is None:
            return False
        c_world, v_world, _sigma = state
        gap = float((c_world - pinch) @ self.arm_dir)
        return float(v_world @ -self.arm_dir) > 0.01 and gap > self.min_gap

    def _update_sweep(self, now):
        """Avanza la maquina de estados del barrido un tick. Llamar antes de target()."""
        if not self.sweep:
            return
        pinch = self.cbf._kinematics(self.q_cmd)[0][0]
        # Avance de la pinza a lo largo del recorrido (coordenada s medida).
        s_pinch = float((pinch - self._sweep_point(0.0)) @ self.arm_dir)
        phase = self.sweep_phase
        if phase == 'inicio':
            self.sweep_s = 0.0
            arrived = np.linalg.norm(pinch - self._sweep_point(0.0)) < 0.02
            if arrived and (not self.sync_cube or self._cube_coming(pinch)):
                self.sweep_phase = 'barrido'
                self.sweep_resets = self._cube_resets()
        elif phase == 'barrido':
            # El objetivo no se aleja mas de max_lead de la pinza: si la CBF frena o desvia
            # al brazo, la trayectoria lo espera en vez de escaparse.
            if self.sweep_s - s_pinch < self.max_lead:
                self.sweep_s = min(self.sweep_s + self.arm_speed * self.dt, self.sweep_len)
            if self.sweep_s >= self.sweep_len and s_pinch > self.sweep_len - 0.02:
                self.sweep_phase = 'final'
        elif phase == 'final':
            # Volver cuando el cubo ya no estorba la vuelta, que va en su mismo sentido:
            #   - aparecio un cubo nuevo (simulador: la cinta lo devuelve al inicio), o
            #   - se perdio / salio de la cinta, o
            #   - ya paso el punto de partida del brazo (cinta real: nadie lo devuelve).
            state = self._cube_state(now)
            if self.tracker is None:
                lost = self.t_cube is None or now - self.t_cube > 2.0
            else:
                lost = state is None
            passed = False
            if state is not None:
                clearance = self.cube_radius + self.r_pinch + self.margin + 0.05
                passed = float((state[0] - self._sweep_point(0.0)) @ self.arm_dir) < -clearance
            if self._cube_resets() != self.sweep_resets or lost or passed:
                self.sweep_phase = 'vuelta'
        elif phase == 'vuelta':
            self.sweep_s = max(self.sweep_s - self.return_speed * self.dt, 0.0)
            if self.sweep_s <= 0.0:
                self.sweep_phase = 'inicio'
        if self.sweep_phase != phase:
            self.get_logger().info(f'Barrido: {phase} -> {self.sweep_phase} '
                                   f'(pinch_site {np.round(pinch, 3).tolist()})')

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
        model = self.tik.model
        points = [ControlPoint('pinch_site', self.r_pinch, is_site=True),
                  ControlPoint('link7', self.r_link7, is_site=False)]
        self.cbf = CBFFilter(model, points, alpha=self.alpha, margin=self.margin,
                             dq_max=self.dq_max, slack_penalty=self.slack_penalty)

        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, BASE_BODY)
        if bid >= 0:
            self.base_p = data.xpos[bid].copy()
            self.base_R = data.xmat[bid].reshape(3, 3).copy()
        identity = np.allclose(self.base_p, 0.0) and np.allclose(self.base_R, np.eye(3))
        self.get_logger().info(
            f'Modelo {msg.data}: base_link en el mundo p={np.round(self.base_p, 4).tolist()} '
            + ('(identidad: cube/pose ya esta en el marco del modelo)' if identity
               else '(NO es la identidad: se transforma cube/pose)'))

    def _on_js(self, msg):
        pos = dict(zip(msg.name, msg.position))
        if all(n in pos for n in ARM_JOINTS):
            self.q_meas = np.array([pos[n] for n in ARM_JOINTS])
        now = self._now()
        if msg.velocity and len(msg.velocity) == len(msg.name):
            vel = dict(zip(msg.name, msg.velocity))
            self.qd = np.array([vel.get(n, 0.0) for n in ARM_JOINTS])
        elif self.q_meas is not None:
            # El driver real puede no publicar velocidades: estimarlas por diferencias,
            # para que _ready() no crea que el brazo esta quieto cuando no lo esta.
            if self._q_prev is not None and now - self._q_prev[0] > 1e-3:
                self.qd = (self.q_meas - self._q_prev[1]) / (now - self._q_prev[0])
            self._q_prev = (now, self.q_meas.copy())
        if self.first_fb is None:
            self.first_fb = self._now()

    def _on_cube(self, msg):
        p = msg.pose.position
        now = self._now()
        p_b = np.array([p.x, p.y, p.z])                  # en base_link
        self.t_cube = now
        if self.tracker is None:
            self.est.add(now, p_b)
            return
        self.tracker.update(now, self.tracker.project(p_b), self._occluders())
        self._log_tracker(now)

    def _occluders(self):
        """Puntos de control del brazo (pose medida) dentro del haz del sensor."""
        if self.cbf is None or self.q_meas is None:
            return []
        P, _ = self.cbf._kinematics(self.q_meas)
        centers = [self.base_R.T @ (p - self.base_p) for p in P]   # a base_link
        return self.tracker.occluder_range(centers, [cp.radius for cp in self.cbf.points])

    def _log_tracker(self, now):
        if self.tracker_log_t is not None and now - self.tracker_log_t < 2.0:
            return
        self.tracker_log_t = now
        st = self.tracker.stats
        pred = self.tracker.predict(now) if self.tracker.valid(now) else None
        what = (f's={pred[0]:.3f} m, v={pred[1] * 100:+.2f} cm/s, sigma={pred[2] * 1000:.0f} mm'
                if pred else 'sin cubo')
        self.get_logger().info(
            f'Tracker: {what}; lecturas ok={st["ok"]} descartadas={st["outlier"]} '
            f'brazo={st["occluded"]} candidatas={st["candidate"]} cubos={self.tracker.resets}')

    # ------------------------------------------------------------------ helpers
    def _to_world(self, p_b):
        return self.base_p + self.base_R @ p_b

    def _cube_resets(self):
        return self.est.resets if self.tracker is None else self.tracker.resets

    def _cube_state(self, now):
        """(centro, velocidad, sigma) del cubo en el marco del modelo, o None."""
        if self.tracker is not None:
            if not self.tracker.valid(now):
                return None
            s, v, sigma = self.tracker.predict(now)
            return (self._to_world(self.tracker.point(s)),
                    self.base_R @ (v * self.tracker.sensor_dir), sigma)
        if self.t_cube is None or now - self.t_cube > self.cube_timeout:
            return None
        _t, p_b = self.est.last()
        if p_b is None:
            return None
        fit = self.est.fit()
        v_b = fit[2] if fit is not None else np.zeros(3)
        return self._to_world(p_b), self.base_R @ v_b, 0.0

    def _obstacle(self, now):
        """SphereObstacle en el marco del modelo, o None si no hay cubo."""
        state = self._cube_state(now)
        if state is None:
            return None
        center, velocity, sigma = state
        # Con el tracker, la esfera crece con la incertidumbre (p.ej. sin lecturas
        # mientras el brazo tapa el haz).
        extra = min(self.sigma_k * sigma, self.sigma_cap)
        return SphereObstacle(center=center, radius=self.cube_radius + extra, velocity=velocity)

    def _ready(self, now):
        if self.tik is None or self.q_meas is None or self.first_fb is None:
            return False
        if now - self.first_fb < self.startup_delay:
            return False
        # Esperar a que el brazo termine de llegar a la pose inicial (can_module).
        if self.qd is None or float(np.max(np.abs(self.qd))) > 0.02:
            self.still_since = None
            return False
        self.still_since = self.still_since or now
        return now - self.still_since > 0.5

    def _publish_move_j(self, q):
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = ARM_JOINTS + ['gripper']
        js.position = [float(v) for v in q] + [self.gripper_width]
        js.effort = [0.0] * 7 + [1.0]
        self.move_j_pub.publish(js)

    def _publish_gripper(self):
        if self.first_fb is None:
            return
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = ['gripper']
        js.position = [self.gripper_width]
        js.effort = [1.0]
        self.gripper_pub.publish(js)

    # ------------------------------------------------------------------ lazo
    def _tick(self):
        now = self._now()
        if self.q_cmd is None:
            if not self._ready(now):
                return
            self.q_cmd = self.q_meas.copy()
            self.tik.reset(self.q_cmd)
            self.t0 = now
            self.pass_resets = self._cube_resets()
            self.get_logger().info(f'Lazo CBF iniciado desde q = {np.round(self.q_cmd, 3).tolist()}')

        self._update_sweep(now)
        xyz, R = self.target(now - self.t0)
        q_nom, _err = self.tik.solve(np.asarray(xyz, dtype=float), R)

        obstacle = self._obstacle(now)
        # Paso nominal con el mismo limite por joint que usa el filtro (para comparar
        # con/sin CBF en igualdad, y para que 'active' no cuente el simple recorte).
        q_box = np.clip(self.q_cmd + np.clip(q_nom - self.q_cmd, -self.dq_max, self.dq_max),
                        self.cbf.lo, self.cbf.hi)
        active, slack, correction = False, 0.0, 0.0
        if obstacle is not None and self.use_cbf:
            q_safe = self.cbf.filter(self.q_cmd, q_nom, obstacle, self.dt)
            correction = float(np.linalg.norm(q_safe - q_box))   # cuanto corrigio la CBF
            active = correction > 1e-6
            slack = self.cbf.last_slack
        else:
            q_safe = q_box

        self.tik.reset(q_safe)
        self.q_cmd = q_safe
        self._publish_move_j(self.q_cmd)

        self.active_pub.publish(Bool(data=bool(active)))
        self.slack_pub.publish(Float64(data=float(slack)))
        P_cmd, _ = self.cbf._kinematics(self.q_cmd)
        P_meas, _ = self.cbf._kinematics(self.q_meas)
        dmin_cmd = dmin_meas = float('nan')
        if obstacle is not None:
            h = self.cbf.barrier(P_cmd, obstacle)
            dmin_cmd = self.cbf.min_distance(self.q_cmd, obstacle)
            dmin_meas = self.cbf.min_distance(self.q_meas, obstacle)
            self.h_pub.publish(Float64MultiArray(data=[float(v) for v in h]))
            self.dmin_pub.publish(Float64(data=dmin_cmd))
            self.dmin_meas_pub.publish(Float64(data=dmin_meas))
        self._update_pass_stats(obstacle, P_meas[0], dmin_cmd, dmin_meas, active)
        self._publish_markers(obstacle, P_cmd, active)

    def _update_pass_stats(self, obstacle, pinch_meas, dmin_cmd, dmin_meas, active):
        """Resume cada pasada del cubo en el log (cuando el cubo reinicia o se pierde)."""
        finished = self._cube_resets() != self.pass_resets or obstacle is None
        if finished and np.isfinite(self.pass_dmin_meas):
            self.get_logger().info(
                f'Pasada del cubo: dist. minima medida {self.pass_dmin_meas * 1000:.1f} mm, '
                f'comandada {self.pass_dmin_cmd * 1000:.1f} mm; z max de pinch_site con el cubo '
                f'cerca {self.pass_zmax:.3f} m (hover {self.target(0.0)[0][2]:.3f}); '
                f'filtro activo {self.pass_active} ticks '
                f'({"con" if self.use_cbf else "SIN"} CBF)')
            self.pass_dmin_cmd = self.pass_dmin_meas = np.inf
            self.pass_zmax = -np.inf
            self.pass_active = 0
            self.pass_crossed = False
        self.pass_resets = self._cube_resets()
        if obstacle is None:
            return
        self.pass_dmin_cmd = min(self.pass_dmin_cmd, dmin_cmd)
        self.pass_dmin_meas = min(self.pass_dmin_meas, dmin_meas)
        if dmin_meas < 0.10:   # solo con el cubo cerca (no cuenta la llegada desde la pose inicial)
            self.pass_zmax = max(self.pass_zmax, float(pinch_meas[2]))
        self.pass_active += int(active)
        if not self.pass_crossed and abs(obstacle.center[1] - pinch_meas[1]) < 0.005:
            self.pass_crossed = True
            self.get_logger().info(
                f'Cubo bajo la pinza: cubo {np.round(obstacle.center, 3).tolist()}, '
                f'pinch_site medido {np.round(pinch_meas, 3).tolist()}, '
                f'dist. medida {dmin_meas * 1000:.1f} mm')

    # ------------------------------------------------------------------ RViz
    def _sphere(self, ns, idx, p_world, radius, rgba, stamp):
        m = Marker()
        m.header.stamp = stamp
        m.header.frame_id = BASE_BODY
        m.ns, m.id, m.type, m.action = ns, idx, Marker.SPHERE, Marker.ADD
        p_b = self.base_R.T @ (np.asarray(p_world) - self.base_p)
        m.pose.position.x, m.pose.position.y, m.pose.position.z = map(float, p_b)
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 2.0 * float(radius)
        m.color.r, m.color.g, m.color.b, m.color.a = rgba
        return m

    def _publish_markers(self, obstacle, P_cmd, active):
        stamp = self.get_clock().now().to_msg()
        arr = MarkerArray()
        color = (1.0, 0.55, 0.0, 0.45) if active else (0.1, 0.9, 0.3, 0.35)
        for k, cp in enumerate(self.cbf.points):
            arr.markers.append(self._sphere('cbf_puntos', k, P_cmd[k], cp.radius, color, stamp))
        if obstacle is not None:
            arr.markers.append(self._sphere('cbf_cubo', 0, obstacle.center, obstacle.radius,
                                            (0.9, 0.1, 0.1, 0.35), stamp))
            arr.markers.append(self._sphere('cbf_cubo', 1, obstacle.center,
                                            obstacle.radius + self.margin,
                                            (0.9, 0.1, 0.1, 0.12), stamp))
        else:
            for i in (0, 1):
                m = Marker()
                m.header.frame_id = BASE_BODY
                m.ns, m.id, m.action = 'cbf_cubo', i, Marker.DELETE
                arr.markers.append(m)
        self.marker_pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = CBFControlNode()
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
