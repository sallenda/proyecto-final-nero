"""
cube_tracker.py — estimacion robusta del cubo a partir del sensor ultrasonico.
==============================================================================
El sensor esta fijo en un extremo de la cinta y mide a lo largo de ella, asi que el
centro del cubo esta siempre sobre la recta  p = sensor_xyz + s * sensor_dir.
Basta estimar la coordenada s(t) y su velocidad v, que es CONSTANTE (cinta a velocidad
constante). Se usa un filtro de Kalman 1D de velocidad constante, con:

  * gating: una lectura que se aleja de la prediccion mas que
    max(gate_sigma * sigma_innovacion, gate_min) se DESCARTA (no reinicia nada);
  * re-deteccion con evidencia: solo si llegan confirm_n lecturas descartadas seguidas
    que forman entre si una recta coherente (cubo nuevo) se reinicia el filtro;
  * oclusion: si el brazo esta dentro del haz y delante de la prediccion del cubo, una
    lectura a la distancia del brazo se ignora (es el brazo, no el cubo);
  * coasting: sin lecturas validas el cubo sigue avanzando con la velocidad estimada
    (hasta max_coast s); la incertidumbre sigma_s crece y quien use el tracker puede
    agrandar el obstaculo con ella;
  * la velocidad aprendida se conserva entre cubos (la cinta no cambia de velocidad), y
    si se conoce la velocidad nominal (speed_prior > 0) se usa desde el inicio.

Todo esta en metros/segundos. No depende de ROS (se prueba en test/test_cube_tracker.py).
"""

from collections import deque

import numpy as np


class CubeTracker:
    def __init__(self, sensor_xyz, sensor_dir, *, expected_sign=0.0, speed_prior=0.0,
                 meas_std=0.006, accel_std=0.002, gate_sigma=3.0, gate_min=0.03,
                 confirm_n=8, confirm_tol=0.015, confirm_window=1.5, confirm_span=1.0,
                 min_travel=0.03, v_max=0.3,
                 max_coast=5.0, s_min=-0.02, s_max=1.0, beam_half_angle_deg=15.0,
                 occlusion_tol=0.03, meas_offset=0.0):
        self.sensor_xyz = np.asarray(sensor_xyz, dtype=float)
        d = np.asarray(sensor_dir, dtype=float)
        self.sensor_dir = d / np.linalg.norm(d)
        # Signo esperado de ds/dt (+1 se aleja del sensor, -1 se acerca, 0 = no se sabe)
        self.expected_sign = float(np.sign(expected_sign))
        self.speed_prior = abs(float(speed_prior))
        self.R = meas_std ** 2
        self.q = accel_std ** 2
        self.gate_sigma = gate_sigma
        self.gate_min = gate_min
        self.confirm_n = int(confirm_n)
        self.confirm_tol = confirm_tol
        self.confirm_window = confirm_window   # s de candidatas que se miran
        self.confirm_span = confirm_span       # s minimos que deben cubrir
        # Para confirmar un cubo, la recta de las candidatas tiene que recorrer al menos
        # min_travel: con resolucion de 1 cm, algo quieto no lo logra.
        self.min_travel = min_travel
        self.v_max = v_max
        self.max_coast = max_coast
        self.s_min = s_min
        self.s_max = s_max
        self.tan_beam = np.tan(np.radians(beam_half_angle_deg))
        self.occlusion_tol = occlusion_tol
        # cube_from_distance suma media arista a la distancia (supone que ve la cara del
        # cubo). Si lo que ve es el brazo, su lectura queda desplazada en lo mismo.
        self.meas_offset = meas_offset

        self.x = None                 # [s, v] en el tiempo self.t
        self.P = None
        self.t = None
        self.t_last_meas = None       # ultima lectura ACEPTADA
        self.n_updates = 0
        self.candidates = deque()     # lecturas que no calzan con el track actual
        self.v_learned = None         # velocidad (con signo) aprendida de cubos anteriores
        self.resets = 0               # cubos detectados (inicializaciones del filtro)
        self.stats = {'ok': 0, 'outlier': 0, 'occluded': 0, 'init': 0, 'candidate': 0}

    # ------------------------------------------------------------------ geometria
    def project(self, p):
        """Coordenada s de un punto (en el marco del sensor_xyz) a lo largo del haz."""
        return float((np.asarray(p, dtype=float) - self.sensor_xyz) @ self.sensor_dir)

    def point(self, s):
        return self.sensor_xyz + s * self.sensor_dir

    def occluder_range(self, centers, radii):
        """De esferas del brazo (centros, radios), las que estan dentro del cono del haz.
        Devuelve lista de (s_min, s_max): rango de lecturas que produciria ese trozo de
        brazo (ya desplazado en meas_offset, como las lecturas del cubo)."""
        out = []
        for c, r in zip(centers, radii):
            s = self.project(c)
            if s <= 0.0:
                continue
            lateral = np.linalg.norm((np.asarray(c) - self.sensor_xyz) - s * self.sensor_dir)
            if lateral < r + s * self.tan_beam:
                out.append((s - r + self.meas_offset, s + self.meas_offset))
        return out

    # ------------------------------------------------------------------ filtro
    def _predict_state(self, t):
        dt = max(0.0, t - self.t)
        F = np.array([[1.0, dt], [0.0, 1.0]])
        Q = self.q * np.array([[dt ** 3 / 3.0, dt ** 2 / 2.0], [dt ** 2 / 2.0, dt]])
        return F @ self.x, F @ self.P @ F.T + Q

    def predict(self, t):
        """(s, v, sigma_s) en el tiempo t, o None si no hay track."""
        if self.x is None:
            return None
        x, P = self._predict_state(t)
        return float(x[0]), float(x[1]), float(np.sqrt(max(P[0, 0], 0.0)))

    def valid(self, t):
        """Hay un cubo siendo seguido (con lecturas recientes o en coasting acotado)."""
        if self.x is None:
            return False
        if t - self.t_last_meas > self.max_coast:
            return False
        s, _v, _sig = self.predict(t)
        return self.s_min <= s <= self.s_max

    def _drop(self):
        if self.x is not None and self.n_updates >= 10:
            self.v_learned = float(self.x[1])
        self.x = self.P = self.t = None
        self.n_updates = 0

    def _try_confirm(self):
        """Si las lecturas candidatas forman una recta coherente, iniciar un track nuevo."""
        if len(self.candidates) < self.confirm_n:
            return False
        t_last = self.candidates[-1][0]
        pts = [p for p in self.candidates if t_last - p[0] <= self.confirm_window]
        t = np.array([p[0] for p in pts])
        s = np.array([p[1] for p in pts])
        # Ajuste robusto: se repite quitando la lectura con mayor residuo (una espuria
        # dentro de la ventana no debe impedir detectar el cubo), hasta 2 veces.
        for _ in range(3):
            if len(t) < self.confirm_n or t[-1] - t[0] < self.confirm_span:
                return False
            A = np.vstack([np.ones_like(t), t - t[-1]]).T
            coef, *_ = np.linalg.lstsq(A, s, rcond=None)
            resid = s - A @ coef
            worst = int(np.argmax(np.abs(resid)))
            if abs(resid[worst]) <= self.confirm_tol:
                break
            t, s = np.delete(t, worst), np.delete(s, worst)
        else:
            return False
        s0, v0 = float(coef[0]), float(coef[1])
        if abs(v0) > self.v_max:
            return False
        # La cinta se mueve: exigir que el cubo avance (y en el sentido esperado). Asi algo
        # quieto (el fondo, el brazo detenido en el haz) no se confunde con un cubo.
        if abs(v0) * (t[-1] - t[0]) < self.min_travel:
            return False
        if self.expected_sign != 0.0 and v0 * self.expected_sign <= 0.0:
            return False
        # Si ya se conoce la velocidad de la cinta, el cubo nuevo tiene que ser coherente.
        v_ref = self.v_learned
        if v_ref is None and self.speed_prior > 0.0 and self.expected_sign != 0.0:
            v_ref = self.expected_sign * self.speed_prior
        if v_ref is not None and abs(v0 - v_ref) > 0.5 * abs(v_ref) + 0.01:
            return False

        # Velocidad inicial: el ajuste de la ventana, fusionado con lo que ya se sabe
        # (velocidad aprendida de cubos anteriores, o la nominal speed_prior).
        n = len(t)
        var_fit = self.R / max(np.sum((t - t.mean()) ** 2), 1e-6)
        v_prior = None
        if self.v_learned is not None:
            v_prior, var_prior = self.v_learned, 0.003 ** 2
        elif self.speed_prior > 0.0:
            sgn = self.expected_sign if self.expected_sign != 0.0 else np.sign(v0)
            v_prior, var_prior = sgn * self.speed_prior, (0.3 * self.speed_prior) ** 2
        if v_prior is not None:
            w = var_prior / (var_prior + var_fit)
            v0 = v_prior + w * (v0 - v_prior)
            var_v = var_prior * var_fit / (var_prior + var_fit)
        else:
            var_v = var_fit
        self.x = np.array([s0, v0])
        self.P = np.diag([self.R / n + self.R, var_v])
        self.t = self.t_last_meas = float(t[-1])
        self.n_updates = n
        self.candidates.clear()
        self.resets += 1
        return True

    def update(self, t, s_meas, occluders=()):
        """Procesa una lectura s_meas [m] en el tiempo t [s]. occluders: salida de
        occluder_range() con la pose actual del brazo. Devuelve el estado de la lectura:
        'ok', 'outlier', 'occluded', 'candidate' o 'init'."""
        t = float(t)
        # Lectura que coincide con el brazo dentro del haz, delante del cubo predicho.
        pred = self.predict(t)
        for s_face, s_center in occluders:
            if s_face - self.occlusion_tol <= s_meas <= s_center + self.occlusion_tol:
                if pred is None or s_center < pred[0] - 0.02 or abs(s_meas - pred[0]) > self.gate_min:
                    self.stats['occluded'] += 1
                    return 'occluded'

        if self.x is not None and not self.valid(t):
            self._drop()

        if self.x is None:
            self.candidates.append((t, s_meas))
            while self.candidates and t - self.candidates[0][0] > self.confirm_window:
                self.candidates.popleft()
            if self._try_confirm():
                self.stats['init'] += 1
                return 'init'
            self.stats['candidate'] += 1
            return 'candidate'

        x, P = self._predict_state(t)
        H = np.array([1.0, 0.0])
        innov = s_meas - x[0]
        S = P[0, 0] + self.R
        if abs(innov) > max(self.gate_sigma * np.sqrt(S), self.gate_min):
            # No calza: no se toca el track. Se guarda como candidata a cubo nuevo.
            self.candidates.append((t, s_meas))
            while self.candidates and t - self.candidates[0][0] > self.confirm_window:
                self.candidates.popleft()
            if self._try_confirm_new_track():
                self.stats['init'] += 1
                return 'init'
            self.stats['outlier'] += 1
            return 'outlier'

        K = P @ H / S
        self.x = x + K * innov
        self.P = (np.eye(2) - np.outer(K, H)) @ P
        self.t = self.t_last_meas = t
        self.n_updates += 1
        # Una lectura buena rompe la racha de candidatas (eran ruido, no un cubo nuevo).
        self.candidates.clear()
        self.stats['ok'] += 1
        return 'ok'

    def _try_confirm_new_track(self):
        """Racha de lecturas fuera del track que forman un cubo nuevo -> reemplazarlo."""
        if len(self.candidates) < self.confirm_n:
            return False
        old = (self.x, self.P, self.t, self.t_last_meas, self.n_updates)
        v_keep = float(self.x[1]) if self.n_updates >= 10 else self.v_learned
        saved_learned = self.v_learned
        self.v_learned = v_keep
        if self._try_confirm():
            return True
        self.x, self.P, self.t, self.t_last_meas, self.n_updates = old
        self.v_learned = saved_learned
        return False
