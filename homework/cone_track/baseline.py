from __future__ import annotations
import math
import numpy as np
from common.params import STEER_EFF_1117, CarParams
from vehicle.speed_loop import SpeedLoop, SpeedLoopConfig
CP = CarParams()
WHEEL_RADIUS = 0.032
R_CONE_SCAN = 0.09
CONE_RANGE = 2.8
V_FAST, V_SLOW = (1.6, 0.8)
ARCS = np.linspace(-0.95, 0.95, 39)
ARC_S = np.arange(0.05, 2.51, 0.05)
CLEAR = 0.34
NEAR_S, NEAR_W = (0.8, 2.0)

class Controller:

    def __init__(self):
        self.loop = SpeedLoop(SpeedLoopConfig(launch_from=1593, up_rate=60.0, pwm_max=1680))
        self.v = 0.0
        self.gz = 0.0
        self.kappa = 0.0
        self.ahead = 0.0
        self.gz_bias, self.n_bias, self.heading = (0.0, 0, 0.0)
        self.t_imu = None

    def on_encoder(self, m):
        self.v = max(0.0, m.rpm / 60.0 * (2.0 * math.pi * WHEEL_RADIUS))

    def on_imu(self, m):
        if self.t_imu is not None:
            dt = m.t - self.t_imu
            if m.t < 0.5:
                self.n_bias += 1
                self.gz_bias += (m.gyro[2] - self.gz_bias) / self.n_bias
            else:
                self.gz = float(m.gyro[2] - self.gz_bias)
                self.heading += self.gz * dt
        self.t_imu = m.t

    @property
    def laps(self) -> float:
        return self.heading / (2.0 * math.pi)

    def on_scan(self, m):
        cones = find_cones(m)
        self.kappa, self.ahead = pick_arc(np.vstack([cones, fence(cones)]))

    def control(self, t):
        if t < 0.5:
            return (CP.turn_mid, 1540)
        servo = steer_to_servo(math.atan(self.kappa * CP.wheelbase))
        v_t = V_FAST if self.ahead > 2.4 and abs(self.kappa) < 0.3 else V_SLOW
        return (servo, self.loop.update(v_t, self.v, 0.05))

def find_cones(m) -> np.ndarray:
    r = np.asarray(m.ranges, float)
    a = m.angle_min + np.arange(len(r)) * m.angle_increment
    ok = np.isfinite(r) & (r < 4.0)
    if not ok.any():
        return np.zeros((0, 2))
    idx = np.flatnonzero(ok)
    pts = np.stack([r[idx] * np.cos(a[idx]) + CP.lidar_x, r[idx] * np.sin(a[idx])], 1)
    br = np.flatnonzero((np.hypot(*np.diff(pts, axis=0).T) > 0.12) | (np.diff(idx) > 3)) + 1
    out = []
    for g in np.split(np.arange(len(pts)), br):
        q = pts[g]
        if np.hypot(*q[-1] - q[0]) < 0.35:
            c = q.mean(0)
            out.append(c + c / max(np.hypot(*c), 1e-06) * R_CONE_SCAN)
    out = np.array(out).reshape(-1, 2)
    return out[np.hypot(*out.T) < CONE_RANGE]

def pick_arc(obst: np.ndarray) -> tuple[float, float]:
    if len(obst) == 0:
        return (0.0, ARC_S[-1] + 0.5)
    k = ARCS[:, None]
    th = k * ARC_S[None, :]
    safe_k = np.where(np.abs(k) < 1e-06, 1e-06, k)
    xs = np.where(np.abs(k) < 1e-06, ARC_S[None, :], np.sin(th) / safe_k)
    ys = np.where(np.abs(k) < 1e-06, 0.0, (1 - np.cos(th)) / safe_k)
    d = np.hypot(xs[..., None] - obst[:, 0], ys[..., None] - obst[:, 1]).min(-1)
    hit = d < CLEAR
    free = np.where(hit.any(1), ARC_S[np.argmax(hit, 1)], ARC_S[-1] + 0.5)
    score = np.minimum(free, 2.5) + NEAR_W * np.minimum(d[:, ARC_S <= NEAR_S].min(1), 0.75)
    return (float(ARCS[int(np.argmax(score))]), float(free[len(ARCS) // 2]))

def _chain(cones, seed, used, path=None, cos_min=0.0, n=15) -> list:
    if path is None:
        path, d = ([seed], np.array([1.0, 0.0]))
        used.add(seed)
    else:
        path = list(path)
        d = cones[path[-1]] - cones[path[-2]] if len(path) > 1 else np.array([1.0, 0.0])
        d = d / max(math.hypot(*d), 1e-06)
    for _ in range(n):
        p = cones[path[-1]]
        best, bd, bc = (None, 9.0, 9.0)
        for j, q in enumerate(cones):
            if j in used:
                continue
            v = q - p
            dist = math.hypot(*v)
            cos = np.dot(v, d) / dist if dist > 0 else -1.0
            cost = dist * (1.6 - cos)
            if 0.3 < dist < 2.0 and cos > cos_min and (cost < bc):
                best, bd, bc = (j, dist, cost)
        if best is None:
            break
        d = (cones[best] - p) / bd
        used.add(best)
        path.append(best)
    return path

def fence(cones) -> np.ndarray:
    if len(cones) == 0:
        return np.zeros((0, 2))
    near = (cones[:, 0] > -0.6) & (cones[:, 0] < 1.6)
    used, chains = (set(), [])
    for sgn in (1, -1):
        cand = np.flatnonzero(near & (sgn * cones[:, 1] > 0))
        chains.append(_chain(cones, int(cand[np.argmin(np.hypot(*cones[cand].T))]), used) if len(cand) else [])
    sides = [cones[_chain(cones, None, used, c, cos_min=-0.2, n=3)] for c in chains if len(c)]
    pts = [a + (b - a) * f for side in sides for a, b in zip(side[:-1], side[1:]) for f in np.linspace(0, 1, max(2, int(math.dist(a, b) / 0.1)))]
    return np.array(pts).reshape(-1, 2)

def steer_to_servo(delta: float) -> float:
    cmd_deg, eff_deg = zip(*STEER_EFF_1117)
    want = min(abs(math.degrees(delta)), eff_deg[-1])
    cmd = math.copysign(float(np.interp(want, eff_deg, cmd_deg)), delta)
    servo, deg = zip(*CP.steer_curve)
    return float(np.interp(cmd, deg, servo))
