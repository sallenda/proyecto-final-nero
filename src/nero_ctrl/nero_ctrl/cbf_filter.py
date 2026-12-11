from dataclasses import dataclass, field

import mujoco
import numpy as np
from scipy.optimize import minimize


# ---------------------------------------------------------------------------
# Datos de entrada
# ---------------------------------------------------------------------------
@dataclass
class SphereObstacle:
    """Obstaculo esferico (el cubo, envuelto en una esfera)."""
    center: np.ndarray                                   # posicion [m] en marco mundo
    radius: float                                        # radio que envuelve al cubo [m]
    velocity: np.ndarray = field(default_factory=lambda: np.zeros(3))  # [m/s], marco mundo


@dataclass
class ControlPoint:
    """Punto del brazo que se protege, aproximado por una esfera."""
    name: str           # nombre del body o site en el modelo MuJoCo
    radius: float       # radio de la esfera que envuelve ese link [m]
    is_site: bool = False


# ---------------------------------------------------------------------------
# Filtro
# ---------------------------------------------------------------------------
class CBFFilter:
    def __init__(self, model, control_points, n_arm=7, alpha=5.0, margin=0.03,
                 dq_max=0.08, weights=None, slack_penalty=1e6):
        self.model = model
        self.data = mujoco.MjData(model)       # MjData propio: no pisa el de TrackingIK
        self.n = n_arm
        self.alpha = alpha
        self.margin = margin
        self.dq_max = dq_max
        self.W = np.eye(n_arm) if weights is None else np.diag(weights)
        self.slack_penalty = slack_penalty

        self.lo = model.jnt_range[:n_arm, 0].copy()
        self.hi = model.jnt_range[:n_arm, 1].copy()

        self.points = control_points
        self._ids = self._resolve_ids(control_points)
        self.jacp = np.zeros((3, model.nv))

        # Diagnostico de la ultima llamada (util para loggear / graficar)
        self.last_h = None          # valores de h_i
        self.last_active = None     # mascara de restricciones activas
        self.last_correction = 0.0  # ||dq_safe - dq_nom||
        self.qp_failures = 0        # veces que el QP no convergio (uso fallback)
        self.last_slack = 0.0       # max_i s_i de la ultima llamada (0 si no se uso el QP)

    # ---------------- setup ----------------
    def _resolve_ids(self, control_points):
        """Traduce los nombres de ControlPoint a ids de body/site del modelo."""
        ids = []
        for cp in control_points:
            obj = mujoco.mjtObj.mjOBJ_SITE if cp.is_site else mujoco.mjtObj.mjOBJ_BODY
            i = mujoco.mj_name2id(self.model, obj, cp.name)
            if i < 0:
                kind = 'sitio' if cp.is_site else 'body'
                raise RuntimeError(f'El modelo no tiene el {kind} "{cp.name}"')
            ids.append(i)
        self._radii = np.array([cp.radius for cp in control_points], dtype=float)
        return ids

    # ---------------- cinematica ----------------
    def _kinematics(self, q):
        """
        FK en q. Devuelve:
            P : (m, 3)   posiciones de los m puntos de control
            J : (m, 3, n) Jacobianos de posicion de cada punto (solo columnas del brazo)
        """
        self.data.qpos[:self.n] = q
        mujoco.mj_kinematics(self.model, self.data)
        mujoco.mj_comPos(self.model, self.data)   # necesario para los Jacobianos

        m = len(self.points)
        P = np.zeros((m, 3))
        J = np.zeros((m, 3, self.n))
        for k, (cp, i) in enumerate(zip(self.points, self._ids)):
            if cp.is_site:
                P[k] = self.data.site_xpos[i]
                mujoco.mj_jacSite(self.model, self.data, self.jacp, None, i)
            else:
                P[k] = self.data.xpos[i]
                mujoco.mj_jacBody(self.model, self.data, self.jacp, None, i)
            J[k] = self.jacp[:, :self.n]
        return P, J

    # ---------------- barreras ----------------
    @staticmethod
    def _as_list(obstacle):
        return list(obstacle) if isinstance(obstacle, (list, tuple)) else [obstacle]

    def barrier(self, P, obstacle):
        """h_i = ||p_i - c||^2 - d_i^2 para cada punto. Devuelve (m,)."""
        c = np.asarray(obstacle.center, dtype=float)
        d = self._radii + obstacle.radius + self.margin
        diff = P - c
        return np.einsum('ij,ij->i', diff, diff) - d ** 2

    def constraints(self, q, obstacle, dt):
        """
        Arma las restricciones lineales A dq >= b de la CBF.
            A[i] = 2 (p_i - c)^T J_i
            b[i] = -alpha * h_i * dt + 2 (p_i - c)^T v_obs * dt
        Cada fila se normaliza: A[i] /= max(||A[i]||, 1e-6), b[i] igual.
        Acepta un obstaculo o una lista (apila las filas de todos).
        Devuelve (A (m, n), b (m,), h (m,)).
        """
        P, J = self._kinematics(q)
        A_all, b_all, h_all = [], [], []
        for obs in self._as_list(obstacle):
            c = np.asarray(obs.center, dtype=float)
            v = np.asarray(obs.velocity, dtype=float)
            diff = P - c                                   # (m, 3)
            h = self.barrier(P, obs)                       # (m,)
            A = 2.0 * np.einsum('ij,ijk->ik', diff, J)     # (m, n)
            b = -self.alpha * h * dt + 2.0 * (diff @ v) * dt
            # Normalizar cada fila: A_i dq >= b_i  <=>  (A_i/s) dq >= b_i/s, s > 0.
            # Asi la holgura y el peso slack_penalty tienen la misma escala en todas las
            # restricciones (si no, una fila con ||A_i|| pequeno "cede" barato).
            s = np.maximum(np.linalg.norm(A, axis=1), 1e-6)
            A = A / s[:, None]
            b = b / s
            A_all.append(A)
            b_all.append(b)
            h_all.append(h)
        return np.vstack(A_all), np.concatenate(b_all), np.concatenate(h_all)

    # ---------------- QP ----------------
    def _solve_qp(self, dq_nom, A, b, h, dq_lo, dq_hi):
        """
        min ||dq - dq_nom||_W^2  s.a.  A dq >= b,  dq_lo <= dq <= dq_hi
        Resuelto con scipy SLSQP (7 variables: rapido a 50 Hz).
        Si slack_penalty no es None, agrega holgura s >= 0:  A dq + s >= b, costo + rho*||s||^2
        Devuelve dq (n,) y deja en self.last_slack la holgura usada (max_i s_i).
        Si el QP falla, devuelve un fallback que aleja el punto mas critico (h minimo).
        """
        n, m = self.n, A.shape[0]
        W = self.W
        soft = self.slack_penalty is not None
        rho = float(self.slack_penalty) if soft else 0.0

        if soft:
            # x = [dq, s]
            def cost(x):
                e = x[:n] - dq_nom
                return e @ W @ e + rho * x[n:] @ x[n:]

            def grad(x):
                return np.concatenate([2.0 * W @ (x[:n] - dq_nom), 2.0 * rho * x[n:]])

            Ax = np.hstack([A, np.eye(m)])
            cons = {'type': 'ineq', 'fun': lambda x: Ax @ x - b, 'jac': lambda x: Ax}
            bounds = list(zip(dq_lo, dq_hi)) + [(0.0, None)] * m
            # Partir con s = 0 (aunque sea infactible). Si se parte con s = max(b - A dq_nom, 0)
            # el punto inicial ya es factible y, con rho grande, SLSQP puede declarar
            # convergencia ahi mismo: devuelve dq ~ dq_nom tapando todo con holgura.
            x0 = np.concatenate([np.clip(dq_nom, dq_lo, dq_hi), np.zeros(m)])
        else:
            def cost(x):
                e = x - dq_nom
                return e @ W @ e

            def grad(x):
                return 2.0 * W @ (x - dq_nom)

            cons = {'type': 'ineq', 'fun': lambda x: A @ x - b, 'jac': lambda x: A}
            bounds = list(zip(dq_lo, dq_hi))
            x0 = np.clip(dq_nom, dq_lo, dq_hi)

        res = minimize(cost, x0, jac=grad, bounds=bounds, constraints=[cons],
                       method='SLSQP', options={'maxiter': 100, 'ftol': 1e-10})

        if res.success:
            self.last_slack = float(np.max(res.x[n:])) if soft else 0.0
            return np.clip(res.x[:n], dq_lo, dq_hi)

        # Fallback: moverse en la direccion que mas hace crecer la h mas critica.
        # A[k] = dh_k/dq, asi que A[k]/||A[k]|| es el ascenso mas rapido de h_k.
        self.qp_failures += 1
        k = int(np.argmin(h))
        a = A[k]
        na = np.linalg.norm(a)
        dq = np.zeros(n) if na < 1e-12 else np.clip(a / na * self.dq_max, dq_lo, dq_hi)
        # Holgura "efectiva" del fallback: cuanto quedan violadas las restricciones.
        self.last_slack = float(max(0.0, np.max(b - A @ dq)))
        return dq

    # ---------------- API publica ----------------
    def filter(self, q, q_nom, obstacle, dt):
        """
        q       : configuracion actual (ultima comandada) (n,)
        q_nom   : configuracion propuesta por TrackingIK (n,)
        obstacle: SphereObstacle o lista de SphereObstacle
        dt      : periodo de control [s] (0.02 a 50 Hz)
        Devuelve q_safe (n,).
        """
        q = np.asarray(q[:self.n], dtype=float)
        dq_nom = np.asarray(q_nom[:self.n], dtype=float) - q

        # 1) restricciones CBF
        A, b, h = self.constraints(q, obstacle, dt)

        # 2) cotas de la caja: limites articulares y de velocidad
        dq_lo = np.minimum(np.maximum(self.lo - q, -self.dq_max), 0.0)
        dq_hi = np.maximum(np.minimum(self.hi - q, self.dq_max), 0.0)
        dq_box = np.clip(dq_nom, dq_lo, dq_hi)

        # 3) atajo: si el paso nominal ya es seguro no hace falta el QP
        tol = 1e-9
        self.last_slack = 0.0
        if np.all(A @ dq_box >= b - tol):
            dq = dq_box
        else:
            # 4) QP
            dq = self._solve_qp(dq_nom, A, b, h, dq_lo, dq_hi)

        # 5) diagnostico
        self.last_h = h
        self.last_active = (A @ dq) <= b + 1e-6
        self.last_correction = float(np.linalg.norm(dq - dq_nom))

        return q + dq

    def min_distance(self, q, obstacle):
        """Distancia minima (superficie a superficie) entre el brazo y el obstaculo. Para logs."""
        P, _ = self._kinematics(np.asarray(q[:self.n], dtype=float))
        best = np.inf
        for obs in self._as_list(obstacle):
            dist = np.linalg.norm(P - np.asarray(obs.center, dtype=float), axis=1)
            best = min(best, float(np.min(dist - self._radii - obs.radius)))
        return best
