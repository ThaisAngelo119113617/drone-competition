
"""
wall_tour_ekf.py  -  TEL310 Tello: the FINAL TOUR (left / right / up / down before landing) flown with the EKF only

WHAT IT REPLACES
  mission_all_5_v2.py, PLANT_FINAL + _pl_final_phase:  each leg had its own hard-coded move
      P_F23  : "slide LEFT with rc 14 until ID23 is in the image, then centre on it"
      P_F19A : "slide RIGHT until ID19 ..."
      P_F39  : "blind climb with rc 22 (ToF limit) until ID39 ..."
      P_F19B : "blind descent until ID19 ..."
  Here there is ONE leg routine for every marker:   target = (estimated marker) - 0.60 m towards the drone
  and the drone always flies to the target that the EKF computes. The camera, the ToF and the Tello speeds are only EKF
  MEASUREMENTS / INPUTS; every decision (where to fly, when a leg is done, when to land) is taken from the EKF state.

THE EKF (4 + 3*3 = 13 states)
  mu = [x, y, z, theta,  x23, y23, z23,  x39, y39, z39,  x18, y18, z18]
  Wall frame: origin = ID19 marker centre (FIXED anchor), X towards the wall, Y LEFT seen from the drone, Z UP, theta = 0 facing the wall.
  23 / 39 / 18 start at the measured wall layout (0.50 m left, 0.50 m up, 0.52 m right) with sigma 10 cm, so the camera corrects them.
  Prediction : Tello speeds (vgx, vgy, x1.6) + Tello yaw change     mu_bar = g(mu,u),  Sigma_bar = G Sigma G^T + R
  Updates    : marker 3D position (fwd, left, up)   gate 11.34 (chi2 3 dof 99 %)
               ToF height                           gate  6.63 (chi2 1 dof 99 %)
               marker-plane yaw (the wall normal)   gate  6.63
  Correction : K = Sigma_bar H^T S^-1,  mu = mu_bar + K nu,  Sigma = (I-KH) Sigma_bar (I-KH)^T + K Q K^T   (Joseph form)
  A leg is DONE when the EKF says: position error < 7 cm (sideways and height), heading < 5 deg, 6 frames in a row,
  AND sigma(marker - drone) in the EKF is < WALL_LM_KNOWN (the EKF itself "knows" where the marker is relative to the drone).

HOW TO RUN (put it next to mission_all_5_v2.py)
  python wall_tour_ekf.py --sim                       # offline: old label tour vs EKF tour, markers moved, no drone
  python wall_tour_ekf.py --start-at wall             # REAL: place the drone ~1.0 m in front of ID19, nose to the wall.
                                                      #  take off -> find ID19 -> line up (EKF) -> 23 -> 19 -> 39 -> 19 -> land
  python wall_tour_ekf.py --start-at wall --tour 19,23,19,39,19,18     # any order / any of 19, 23, 39, 18
  python wall_tour_ekf.py --start-at id18             # REAL: ID18 -> ID19 (old code) -> EKF tour -> land
  python wall_tour_ekf.py                             # whole mission; only the final tour is replaced
  Keys as always: SPACE pause | P/L land | E/K emergency | Q quit.   Log: logs/wall_ekf_<time>.csv (one row per frame)
"""
import argparse
import csv
import importlib
import math
import sys
import time
from pathlib import Path

import numpy as np

# ============================================================================ TUNABLES (edit here)
WALL_PRIOR = {23: (0.0, +0.50, 0.0), 39: (0.0, 0.0, +0.50), 18: (0.0, -0.52, 0.0)}   # relative to ID19 (Z is added to the ID19 height)
WALL_LM_SIGMA0 = (0.03, 0.10, 0.10)   # m: prior sigma (depth, sideways, height): all markers are on the same flat wall
WALL_LM_KNOWN = 0.10       # m: a marker counts as "known" when sigma(marker - drone) is below this (only camera updates bring it down)
WALL_TOUR = (23, 19, 39, 19)          # the tour after the ID19 alignment
WALL_DIST = 0.60           # m: stand-off in front of each marker (= PLANT_ID19_DIST)
WALL_TOL_XY, WALL_TOL_Z, WALL_TOL_TH, WALL_STABLE = 0.07, 0.07, 5.0, 6
WALL_K, WALL_KZ, WALL_RC, WALL_UD_RC, WALL_MIN_RC, WALL_MIN_UD = 0.55, 0.9, 15, 22, 10, 15
MIN_AXIS_RC = 8            # rc: smallest command that moves the Tello on one axis
MAX_RANGE = 3.0            # m: markers farther than this are ignored (simulator)
WALL_K_YAW, WALL_YAW_RC = 1.0, 15
WALL_SIG_HOVER, WALL_SIG_LAND, WALL_SIG_WAIT = 0.25, 0.45, 4.0
WALL_LEG_S = 15.0          # s: cap per leg -> land
WALL_UNKNOWN_S = 3.0       # s: at the EKF target but the marker is still unknown to the EKF -> land
WALL_TOF_MAX, WALL_TOF_MIN = 205, 98    # cm: hard ToF limits (same as the old tour)
WALL_TOF_OFF = 0.065       # m: the ToF reads ~6.5 cm above the camera
WALL_VG_SCALE = 1.6        # x: Tello speed correction (same as the plant lap)
WALL_Q_XY, WALL_Q_Z, WALL_Q_TH = 0.08, 0.10, math.radians(1.5)
# standalone start (--start-at wall)
START_FIND_S = 8.0         # s: after the take-off, ID19 must be seen within this time -> else land
START_FIND_FRAMES = 3      # frames with ID19 before the EKF is started
START_TOF_CM = 116         # cm: ToF height held while looking for ID19 (ID19 ~1.10 m + 0.065 ToF offset)
GATE_3, GATE_1 = 11.34, 6.63


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def clamp(v, lim):
    return int(max(-lim, min(lim, v)))


def body_speeds(vgx, vgy, yaw_deg):
    """Tello ground-frame speeds (dm/s) -> body forward / left (m/s)  (= mission_all_5_v2._wv_body_speeds)."""
    yw = math.radians(yaw_deg)
    fwd = 0.1 * (vgx * math.cos(yw) + vgy * math.sin(yw))
    right = 0.1 * (-vgx * math.sin(yw) + vgy * math.cos(yw))
    return fwd, -right


# ============================================================================ 1) the EKF
class WallEKF:
    """State mu = [x, y, z, theta, (mx, my, mz) for 23, 39, 18].  ID19 = (0, 0, h19) is the FIXED anchor (it defines the frame).
    Measurements: 3D marker position in the level camera frame (fwd, left, up), ToF height, marker-plane yaw."""

    def __init__(self, pose0, pose_cov, h19, prior=WALL_PRIOR, lm_sig=WALL_LM_SIGMA0):
        self.h19 = h19
        self.ids = list(prior)
        self.idx = {m: 4 + 3 * k for k, m in enumerate(self.ids)}
        n = 4 + 3 * len(self.ids)
        self.mu = np.zeros(n)
        self.mu[:4] = pose0
        self.Sigma = np.zeros((n, n))
        self.Sigma[:4, :4] = pose_cov
        for m, (mx, my, mz) in prior.items():
            j = self.idx[m]
            self.mu[j:j + 3] = mx, my, mz + h19
            self.Sigma[j:j + 3, j:j + 3] = np.diag(np.square(lm_sig))
        self.last = {}
        self.nupd = {m: [0, 0] for m in [19] + self.ids}

    @property
    def pose(self):
        return self.mu[:4]

    def marker(self, mid):
        if mid == 19:
            return np.array([0.0, 0.0, self.h19])
        j = self.idx[mid]
        return self.mu[j:j + 3].copy()

    def marker_sigma(self, mid):
        if mid == 19:
            return 0.0
        j = self.idx[mid]
        return float(math.sqrt(np.trace(self.Sigma[j:j + 3, j:j + 3])))

    def sigma_xy(self):
        return float(math.sqrt(self.Sigma[0, 0] + self.Sigma[1, 1]))

    def rel_sigma(self, mid):
        """sigma of (marker - drone): how well the EKF knows WHERE THE MARKER IS RELATIVE TO THE DRONE.
        Var(m - p) = S_mm + S_pp - S_mp - S_pm   (only a camera update of that marker brings it down quickly)"""
        P = self.Sigma[:3, :3]
        if mid == 19:
            return float(math.sqrt(np.trace(P)))
        j = self.idx[mid]
        C = self.Sigma[j:j + 3, j:j + 3] + P - self.Sigma[j:j + 3, :3] - self.Sigma[:3, j:j + 3]
        return float(math.sqrt(max(np.trace(C), 0.0)))

    def predict(self, v_f, v_l, w, dt):
        x, y, z, th = self.mu[:4]
        c, s = math.cos(th), math.sin(th)
        self.mu[0] = x + (v_f * c - v_l * s) * dt
        self.mu[1] = y + (v_f * s + v_l * c) * dt
        self.mu[3] = wrap(th + w * dt)                       # z: no velocity model, the ToF update holds it
        G = np.eye(4)
        G[0, 3] = -(v_f * s + v_l * c) * dt
        G[1, 3] = (v_f * c - v_l * s) * dt
        R = np.diag([WALL_Q_XY ** 2 * dt, WALL_Q_XY ** 2 * dt, WALL_Q_Z ** 2 * dt, WALL_Q_TH ** 2 * dt])
        S = self.Sigma
        S[:4, :] = G @ S[:4, :]
        S[:, :4] = S[:, :4] @ G.T
        S[:4, :4] += R

    def _correct(self, nu, H, Q, gate, tag):
        S = H @ self.Sigma @ H.T + Q
        d2 = float(nu @ np.linalg.solve(S, nu))
        ok = d2 <= gate
        self.last = {'tag': tag, 'nis': d2, 'ok': ok}
        if not ok:
            return False
        K = self.Sigma @ H.T @ np.linalg.inv(S)
        self.mu = self.mu + K @ nu
        self.mu[3] = wrap(self.mu[3])
        I_KH = np.eye(len(self.mu)) - K @ H
        self.Sigma = I_KH @ self.Sigma @ I_KH.T + K @ Q @ K.T
        return True

    def update_marker(self, mid, lvl):
        """lvl = (x right, y DOWN, f forward) in the level camera frame (mission_all_5_v2._pl_level).
        Model: d = m - p;  fwd = c dx + s dy;  left = -s dx + c dy;  up = dz."""
        f_m, l_m, u_m = lvl[2], -lvl[0], -lvl[1]
        r = math.sqrt(f_m * f_m + l_m * l_m + u_m * u_m)
        x, y, z, th = self.mu[:4]
        c, s = math.cos(th), math.sin(th)
        m = self.marker(mid)
        dx, dy, dz = m[0] - x, m[1] - y, m[2] - z
        fh, lh, uh = c * dx + s * dy, -s * dx + c * dy, dz
        H = np.zeros((3, len(self.mu)))
        H[:, :4] = [[-c, -s, 0, lh], [s, -c, 0, -fh], [0, 0, -1, 0]]
        if mid != 19:
            j = self.idx[mid]
            H[:, j:j + 3] = [[c, s, 0], [-s, c, 0], [0, 0, 1]]
        sd, sl = 0.02 + 0.03 * r, 0.01 + 0.02 * r                  # depth is noisier than sideways / up
        Q = np.diag([sd ** 2, sl ** 2, sl ** 2])
        ok = self._correct(np.array([f_m - fh, l_m - lh, u_m - uh]), H, Q, GATE_3, f'ID{mid}')
        self.nupd[mid][0 if ok else 1] += 1
        return ok

    def update_tof(self, tof_cm):
        H = np.zeros((1, len(self.mu)))
        H[0, 2] = 1.0
        return self._correct(np.array([tof_cm / 100.0 - WALL_TOF_OFF - self.mu[2]]), H, np.array([[0.04 ** 2]]), GATE_1, 'tof')

    def update_yaw(self, marker_yaw_deg):
        """The marker plane is the wall: marker yaw +a deg (nose to the RIGHT of the perpendicular) -> theta = -a."""
        H = np.zeros((1, len(self.mu)))
        H[0, 3] = 1.0
        nu = np.array([wrap(-math.radians(marker_yaw_deg) - self.mu[3])])
        return self._correct(nu, H, np.array([[math.radians(3) ** 2]]), GATE_1, 'myaw')


def wall_cmd(pose, target, tof):
    """Fly to target (x, y, z) facing the wall (theta = 0). Same body-frame P control as the weave + a z loop."""
    x, y, z, th = (float(v) for v in pose)
    ex, ey, ez = target[0] - x, target[1] - y, target[2] - z
    e_f = math.cos(th) * ex + math.sin(th) * ey
    e_l = -math.sin(th) * ex + math.cos(th) * ey
    fb, lr = WALL_K * e_f * 100, -WALL_K * e_l * 100
    sp = math.hypot(fb, lr)
    if sp > 0 and math.hypot(ex, ey) > WALL_TOL_XY / 2 and sp < WALL_MIN_RC:
        fb, lr = fb * WALL_MIN_RC / sp, lr * WALL_MIN_RC / sp
    if abs(e_f) > WALL_TOL_XY / 3 and 0 < abs(fb) < MIN_AXIS_RC:
        fb = math.copysign(MIN_AXIS_RC, fb)
    if abs(e_l) > WALL_TOL_XY / 3 and 0 < abs(lr) < MIN_AXIS_RC:
        lr = math.copysign(MIN_AXIS_RC, lr)
    ud = WALL_KZ * ez * 100
    if abs(ez) > WALL_TOL_Z / 2 and 0 < abs(ud) < WALL_MIN_UD:
        ud = math.copysign(WALL_MIN_UD, ud)
    ud = clamp(ud, WALL_UD_RC)
    if tof is not None:                                         # hard ToF limits
        if tof >= WALL_TOF_MAX:
            ud = min(ud, 0)
        if tof <= WALL_TOF_MIN:
            ud = max(ud, 0)
    yaw = clamp(WALL_K_YAW * math.degrees(wrap(th)), WALL_YAW_RC)
    return clamp(lr, WALL_RC), clamp(fb, WALL_RC), ud, yaw, math.hypot(ex, ey), abs(ez)


class WallBrain:
    """Generic tour: for every marker in `tour`: target = estimated marker - (WALL_DIST, 0, 0). No per-marker special case.
    command() decides ONLY from the EKF state (pose, pose sigma, marker estimate, marker sigma)."""

    def __init__(self, lvl19, tof_cm, now, tour=WALL_TOUR, log=print):
        cam_z = tof_cm / 100.0 - WALL_TOF_OFF
        f, l, u = lvl19[2], -lvl19[0], -lvl19[1]
        h19 = cam_z + u                                     # ID19 height = camera height + marker "up" offset
        pose0 = [-f, -l, cam_z, 0.0]                        # p = m19 - d   (theta ~ 0: nose to the wall)
        self.ekf = WallEKF(pose0, np.diag([0.03 ** 2, 0.03 ** 2, 0.03 ** 2, math.radians(6) ** 2]), h19)
        self.tour, self.k = list(tour), 0
        self.stable, self.t_leg, self.t_arrived, self.t_unsure = 0, now, None, None
        self.log, self.t0 = log, now
        self.leg_log = []                                   # (marker, time, pose) of every finished leg

    def target(self):
        m = self.ekf.marker(self.tour[self.k])
        return np.array([m[0] - WALL_DIST, m[1], m[2]])

    def observe(self, lvl, tof, myaw=None):
        """All sensors go INTO the EKF: markers (19 + the landmarks), ToF, marker-plane yaw."""
        for mid, o in lvl.items():
            if mid == 19 or mid in self.ekf.idx:
                self.ekf.update_marker(mid, o)
        if tof is not None and 20 < tof < 300:
            self.ekf.update_tof(tof)
        if myaw is not None:
            self.ekf.update_yaw(myaw)

    def command(self, now, tof):
        """-> (lr, fb, ud, yaw, status)   status: fly / hover / wait-known / next / done / abort: ..."""
        e = self.ekf
        if self.k >= len(self.tour):
            return 0, 0, 0, 0, 'done'
        mid = self.tour[self.k]
        sig = e.sigma_xy()
        if sig > WALL_SIG_LAND:
            return 0, 0, 0, 0, f'abort: wall EKF lost (sigma={sig:.2f} m)'
        if now - self.t_leg > WALL_LEG_S:
            return 0, 0, 0, 0, f'abort: leg to ID{mid} timeout {WALL_LEG_S:.0f} s'
        lr, fb, ud, yaw, exy, ez = wall_cmd(e.pose, self.target(), tof)
        if sig > WALL_SIG_HOVER:                            # EKF unsure -> stop translating, keep height/heading
            self.t_unsure = self.t_unsure or now
            if now - self.t_unsure > WALL_SIG_WAIT:
                return 0, 0, 0, 0, f'abort: wall EKF unsure {WALL_SIG_WAIT:.0f} s'
            return 0, 0, ud, yaw, 'hover'
        self.t_unsure = None
        arrived = exy < WALL_TOL_XY and ez < WALL_TOL_Z and abs(math.degrees(e.pose[3])) < WALL_TOL_TH
        known = e.rel_sigma(mid) < WALL_LM_KNOWN            # the EKF knows the marker RELATIVE to the drone (camera-corrected)
        if arrived and not known:                           # at the PRIOR position of the marker, the EKF has not "met" it yet
            self.t_arrived = self.t_arrived or now
            self.stable = 0
            if now - self.t_arrived > WALL_UNKNOWN_S:
                return 0, 0, 0, 0, f'abort: at the EKF target but ID{mid} still unknown (relative sigma={e.rel_sigma(mid):.2f} m)'
            return lr, fb, ud, yaw, 'wait-known'
        self.stable = self.stable + 1 if arrived else 0
        if self.stable >= WALL_STABLE:
            self.leg_log.append((mid, round(now - self.t0, 1), tuple(round(float(v), 3) for v in e.pose)))
            self.log(f'WALL-EKF leg {self.k + 1}/{len(self.tour)} ID{mid} done: pose=({e.pose[0]:+.2f},{e.pose[1]:+.2f},{e.pose[2]:.2f}) '
                     f'th={math.degrees(e.pose[3]):+.1f} sigma={sig:.2f} | ' +
                     ' '.join(f'ID{m}=({e.marker(m)[1]:+.2f},{e.marker(m)[2]:.2f})+-{e.marker_sigma(m):.2f}' for m in e.ids))
            self.k += 1
            self.stable, self.t_leg, self.t_arrived = 0, now, None
            return 0, 0, 0, 0, 'next' if self.k < len(self.tour) else 'done'
        return lr, fb, ud, yaw, 'fly'

    def csv_head(self):
        h = ['t', 'leg', 'target', 'x', 'y', 'z', 'theta_deg', 'sigma_xy']
        for m in self.ekf.ids:
            h += [f'id{m}_y', f'id{m}_z', f'id{m}_sigma']
        return h + ['last', 'nis', 'ok']

    def csv_row(self, now):
        e = self.ekf
        row = [round(now - self.t0, 3), self.k, self.tour[self.k] if self.k < len(self.tour) else -1,
               *(round(float(v), 4) for v in e.pose[:3]), round(math.degrees(e.pose[3]), 2), round(e.sigma_xy(), 4)]
        for m in e.ids:
            mm = e.marker(m)
            row += [round(float(mm[1]), 4), round(float(mm[2]), 4), round(e.marker_sigma(m), 4)]
        L = e.last
        return row + [L.get('tag', ''), round(L.get('nis', float('nan')), 3), int(L.get('ok', 0))]




# ============================================================================ 2) plug into mission_all_5_v2 (real flight)
def build_app(M, opts):
    """Subclass of mission_all_5_v2.App. Only two things change:
       - the final tour (P_F23 ...) is replaced by the EKF tour (phase P_FEKF)
       - --start-at wall: after the take-off go straight to the wall (phase P_TFIND), no plant lap."""

    class AppWall(M.App):

        def _wall_csv(self, head):
            try:
                base = Path(self._csv.name).parent if getattr(self, '_csv', None) else Path('logs')
            except Exception:
                base = Path('logs')
            f = open(base / f'wall_ekf_{time.strftime("%Y%m%d_%H%M%S")}.csv', 'w', newline='')
            w = csv.writer(f)
            w.writerow(head)
            return f, w

        def _tof(self):
            return M.valid_alt(self.tele.snapshot()[0].get('tof')) if self.tele else None

        def _wall_predict(self, now):
            """EKF prediction with the Tello speeds (x WALL_VG_SCALE) and the change of the Tello yaw (clockwise -> minus)."""
            try:
                s = self.tele.snapshot()[0] if self.tele else {}
            except Exception:
                s = {}
            vgx, vgy, yaw = s.get('vgx'), s.get('vgy'), s.get('yaw')
            if not all(isinstance(v, (int, float)) for v in (vgx, vgy, yaw)):
                return
            t_prev, yaw_prev = getattr(self, '_wb_tp', (None, None))
            if t_prev is not None and now > t_prev:
                dt = now - t_prev
                v_f, v_l = body_speeds(vgx, vgy, yaw)
                self._wb.ekf.predict(v_f * WALL_VG_SCALE, v_l * WALL_VG_SCALE, -wrap(math.radians(yaw - yaw_prev)) / dt, dt)
            self._wb_tp = (now, yaw)

        def _wall_start(self, now, lvl19, tof, tour, why):
            self._wb = WallBrain(lvl19, tof, now, tour=tour, log=self.ev)
            self._wb_tp = (None, None)
            self._wb_f, self._wb_w = self._wall_csv(self._wb.csv_head())
            e = self._wb.ekf
            self.ev(f'WALL-EKF start ({why}): pose=({e.pose[0]:+.2f},{e.pose[1]:+.2f},{e.pose[2]:.2f}) ID19 height {e.h19:.2f} m, tour {tour}')
            self._wv_stable = 0
            self._wv_goto('P_FEKF', now)

        # ---- standalone start: --start-at wall (the mission runs its --start-at plant take-off / climb, then calls _plant_begin)
        def _plant_begin(self, now, chained=False):
            if not opts.wall_start:
                return super()._plant_begin(now, chained)
            self._plant_on = True                     # plant-mode marker filters (_pl_view_ok) on
            self._wv = None
            self._wv_seen, self._pl_end, self._pl_log_t, self._pl_i = {}, False, 0.0, 0
            self._tf_n = 0
            self.ev(f'WALL TEST: looking for ID19 (hold ToF {START_TOF_CM} cm, max {START_FIND_S:.0f} s)')
            self._wv_goto('P_TFIND', now)

        # ---- chained start: the old code calls _pl_final_goto('P_F23') once it is aligned with ID19
        def _pl_final_goto(self, name, now):
            if name != 'P_F23' or opts.tour_mode != 'ekf':
                return super()._pl_final_goto(name, now)
            lvl = self._pl_level(getattr(self, '_pl_obs', None) or {})
            tof = self._tof()
            if 19 not in lvl or tof is None:
                self.ev('WALL-EKF: no ID19 / ToF at the start -> old label tour')
                return super()._pl_final_goto(name, now)
            tour = list(opts.tour) + ([self.cfg.land_at] if self.cfg.land_at != 19 else [])
            self._wall_start(now, lvl[19], tof, tour, 'after the ID19 alignment')

        def _plant_mission(self, now, obs):
            ph = self.phase
            if ph not in ('P_TFIND', 'P_FEKF'):
                return super()._plant_mission(now, obs)
            if self._pl_end:
                return M.ZERO
            self._pl_obs = obs
            lvl = self._pl_level(obs)
            for i in lvl:
                self._wv_seen.setdefault(i, now)
            tof = self._tof()
            if ph == 'P_TFIND':                        # only before the EKF exists: hold height, wait for ID19
                ud = 0
                if tof is not None and 20 < tof < 280 and abs(START_TOF_CM - tof) > 4:
                    ud = clamp(0.9 * (START_TOF_CM - tof), 18)
                    ud = ud if abs(ud) >= 12 else int(math.copysign(12, ud))
                self._tf_n = self._tf_n + 1 if 19 in lvl else 0
                if self._tf_n >= START_FIND_FRAMES and tof is not None:
                    self._wall_start(now, lvl[19], tof, [19] + list(opts.tour), 'standalone')
                    return M.ZERO
                if now - self._phase_t > START_FIND_S:
                    return self._pl_finish(now, f'wall test: ID19 not seen in {START_FIND_S:.0f} s')
                return self._slew((0, 0, ud, 0))
            # ---- P_FEKF: everything below comes from the EKF
            wb = self._wb
            lvl = {i: o for i, o in lvl.items() if i == 19 or i in wb.ekf.idx}
            self._wall_predict(now)
            myaw = None
            if self.cfg.marker_yaw and lvl:
                try:
                    myaw = self._pl_myaw(min(lvl, key=lambda i: abs(lvl[i][0])))   # the marker nearest the image centre
                except Exception:
                    myaw = None
            wb.observe(lvl, tof, myaw)
            lr, fb, ud, yaw, status = wb.command(now, tof)
            try:
                self._wb_w.writerow(wb.csv_row(now))
            except Exception:
                pass
            if status.startswith('abort'):
                return self._pl_finish(now, 'wall-ekf: ' + status[7:])
            if status == 'done':
                try:
                    self._wb_f.close()
                except Exception:
                    pass
                return self._pl_finish(now, f'wall-EKF tour done {wb.tour}')
            if now - self._pl_log_t > 0.8:
                self._pl_log_t = now
                e, t = wb.ekf, wb.target()
                self.ev(f'WALL-EKF {status} -> ID{wb.tour[wb.k]} pose=({e.pose[0]:+.2f},{e.pose[1]:+.2f},{e.pose[2]:.2f},'
                        f'{math.degrees(e.pose[3]):+.0f}deg) target=({t[0]:+.2f},{t[1]:+.2f},{t[2]:.2f}) sig={e.sigma_xy():.2f} '
                        f'relsig_ID{wb.tour[wb.k]}={e.rel_sigma(wb.tour[wb.k]):.2f} seen={sorted(lvl)} tof={tof} rc=({lr},{fb},{ud},{yaw})')
            return self._slew((lr, fb, ud, yaw))

    return AppWall


# ============================================================================ 3) offline simulator (no drone)
FX, HALF_W, HALF_H = 914.0, 480, 360
HFOV, VFOV = math.atan(HALF_W / FX), math.atan(HALF_H / FX)        # ~27.7 deg / ~21.5 deg half angles


class SimDrone:
    """Very simple Tello: rc -> speed with a dead band and a lag, under-reported speed telemetry (integer dm/s), yaw in deg CW."""

    def __init__(self, x, y, z, th, rng, vg_under=1.25):
        self.p, self.th = np.array([x, y, z], float), th
        self.v = np.zeros(3)
        self.rng, self.vg_under = rng, vg_under
        self.wind = rng.normal(0, 0.02, 2)

    def step(self, lr, fb, ud, yaw, dt):
        def sp(rc, dead=8):
            return 0.0 if abs(rc) < dead else 0.011 * rc
        c, s = math.cos(self.th), math.sin(self.th)
        f, l, u = sp(fb), -sp(lr), sp(ud, 12)
        want = np.array([f * c - l * s + self.wind[0], f * s + l * c + self.wind[1], u])
        self.v += (want - self.v) * min(1.0, dt / 0.35)
        self.p += self.v * dt
        self.th = wrap(self.th - math.radians(1.2 * (0 if abs(yaw) < 5 else yaw)) * dt)

    def tele(self):
        c, s = math.cos(self.th), math.sin(self.th)
        f = (self.v[0] * c + self.v[1] * s) / self.vg_under
        l = (-self.v[0] * s + self.v[1] * c) / self.vg_under
        yaw_cw = -math.degrees(self.th)
        yw = math.radians(yaw_cw)
        # invert body_speeds: right = -l ; vgx, vgy in dm/s
        vgx = round(10 * (f * math.cos(yw) - (-l) * math.sin(yw)))
        vgy = round(10 * (f * math.sin(yw) + (-l) * math.cos(yw)))
        return vgx, vgy, round(yaw_cw)


def sim_see(drone, mpos, normal, rng, max_view_deg=60):
    """Marker -> camera (x right, y down, z fwd) if inside the FOV, < 3 m and seen less than 60 deg edge-on."""
    d = np.asarray(mpos, float) - drone.p
    c, s = math.cos(drone.th), math.sin(drone.th)
    f, l, u = c * d[0] + s * d[1], -s * d[0] + c * d[1], d[2]
    if f < 0.15:
        return None
    r = math.sqrt(f * f + l * l + u * u)
    if r > MAX_RANGE or abs(math.atan2(l, f)) > HFOV * 0.92 or abs(math.atan2(u, f)) > VFOV * 0.92:
        return None
    if normal is not None and np.dot(-d[:2] / np.linalg.norm(d[:2]), normal) < math.cos(math.radians(max_view_deg)):
        return None
    n = rng.normal(0, 1, 3) * np.array([0.01 + 0.01 * r, 0.01 + 0.01 * r, 0.015 + 0.02 * r])
    return (-l + n[0], -u + n[1], f + n[2])


def sim_wall(shift, mode, seed=0, verbose=False):
    """Tour 23 -> 19 -> 39 -> 19 with the TRUE wall markers = prior + shift. mode 'ekf' (this file) or 'labels' (old blind slide/climb)."""
    rng = np.random.default_rng(seed)
    h19 = 1.10
    true = {19: np.array([0.0, 0.0, h19])}
    for m, (x, y, z) in WALL_PRIOR.items():
        s = shift.get(m, (0, 0, 0))
        true[m] = np.array([x + s[0], y + s[1], z + h19 + s[2]])
    d = SimDrone(-0.60 + rng.normal(0, 0.02), rng.normal(0, 0.02), h19 + rng.normal(0, 0.02), math.radians(rng.normal(0, 2)), rng)
    def see_all():
        out = {}
        for m, p in true.items():
            o = sim_see(d, p, np.array([-1.0, 0.0]), rng)
            if o is not None:
                out[m] = o
        return out
    def tof():
        return (d.p[2] + WALL_TOF_OFF) * 100 + rng.normal(0, 1.5)
    dt, t, yaw_prev = 0.05, 0.0, None
    errs = []
    if mode == 'ekf':
        brain = WallBrain(see_all()[19], tof(), 0.0, log=(print if verbose else (lambda m: None)))
    else:
        legs = [(23, -1, 0), (19, +1, 0), (39, 0, +1), (19, 0, -1)]
        k, sub, t_leg, stable = 0, 'seek', 0.0, 0
    result = 'timeout'
    while t < 80:
        vgx, vgy, yaw = d.tele()
        v_f, v_l = body_speeds(vgx, vgy, yaw)
        w = 0.0 if yaw_prev is None else -wrap(math.radians(yaw - yaw_prev)) / dt
        yaw_prev = yaw
        lv = see_all()
        tf = tof()
        if mode == 'ekf':
            brain.ekf.predict(v_f * WALL_VG_SCALE, v_l * WALL_VG_SCALE, w, dt)
            k_before = brain.k
            brain.observe(lv, tf)
            lr, fb, ud, yr, st = brain.command(t, tf)
            if st in ('next', 'done'):
                errs.append(float(np.linalg.norm(d.p - (true[brain.tour[k_before]] - np.array([WALL_DIST, 0, 0])))))
            if st.startswith('abort'):
                result = st
                break
            if st == 'done':
                result = 'done'
                break
        else:                                   # old: slide / climb with a fixed rc until the marker is centred, then P-align on it
            mid, sl, vert = legs[k]
            o = lv.get(mid)
            lr = fb = ud = yr = 0
            if sub == 'seek':
                if o is not None and abs(o[0]) < 0.25 and (not vert or abs(o[1]) < 0.35):
                    sub = 'align'
                else:
                    lr, ud = sl * 14, vert * 22
                    if t - t_leg > (12 if vert else 9):
                        result = f'abort: ID{mid} not found'
                        break
            else:
                if o is None:
                    result = f'abort: ID{mid} lost'
                    break
                ex, ey, z = o
                lr = 0 if abs(ex) < 0.07 else clamp(40 * ex + math.copysign(8, ex), 12)
                fb = 0 if abs(z - 0.6) < 0.07 else clamp(40 * (z - 0.6) + math.copysign(8, z - 0.6), 12)
                if vert and abs(ey) > 0.08:
                    ud = clamp(-60 * ey, 25)
                    ud = ud if abs(ud) >= 12 else int(math.copysign(12, ud))
                ok = abs(ex) < 0.07 and abs(z - 0.6) < 0.07 and (not vert or abs(ey) < 0.08)
                stable = stable + 1 if ok else 0
                if stable >= 6:
                    errs.append(float(np.linalg.norm(d.p - (true[mid] - np.array([WALL_DIST, 0, 0])))))
                    k, sub, t_leg, stable = k + 1, 'seek', t, 0
                    if k >= len(legs):
                        result = 'done'
                        break
        d.step(lr, fb, ud, yr, dt)
        t += dt
    return {'result': result, 'time': round(t, 1), 'stop_err_cm': [round(100 * e, 1) for e in errs]}




def run_sim(runs, verbose):
    cases = {
        'wall as measured': {},
        '23 at 0.58 m, 39 at 0.45 m': {23: (0, 0.08, 0), 39: (0, 0, -0.05)},
        '23 at 0.42 m, 39 at 0.58 m, 23 4 cm low': {23: (0, -0.08, -0.04), 39: (0, 0, 0.08)},
        '23 at 0.60 m, 39 at 0.40 m, 2 cm into the wall': {23: (0.02, 0.10, 0), 39: (0.02, 0, -0.10)},
    }
    print(f'\n=== FINAL TOUR 23 -> 19 -> 39 -> 19: old label moves vs EKF only  ({runs} runs per case) ===')
    print(f'{"case":48s} {"mode":7s} {"done":>6s} {"mean stop err (cm)":>19s} {"worst (cm)":>11s} {"time (s)":>9s}')
    for name, sh in cases.items():
        for mode in ('labels', 'ekf'):
            res = [sim_wall(sh, mode, seed=s, verbose=verbose and s == 0) for s in range(runs)]
            done = sum(r['result'] == 'done' for r in res)
            errs = [e for r in res for e in r['stop_err_cm']]
            mean = float(np.mean(errs)) if errs else float('nan')
            worst = max(errs) if errs else float('nan')
            tt = np.mean([r['time'] for r in res])
            print(f'{name:48s} {mode:7s} {done:>3d}/{runs:<2d} {mean:>19.1f} {worst:>11.1f} {tt:>9.1f}')
            bad = [r['result'] for r in res if r['result'] != 'done']
            if bad:
                print(f'{"":48s}          -> {bad[0]}')


# ============================================================================ 4) main
def main():
    ap = argparse.ArgumentParser(add_help=False)
    ap.add_argument('--tour', default=','.join(str(m) for m in WALL_TOUR), help='markers of the tour, e.g. 23,19,39,19 (any of 19, 23, 39, 18)')
    ap.add_argument('--tour-mode', choices=('ekf', 'labels'), default='ekf', help='ekf = this file; labels = the old hard-coded tour')
    ap.add_argument('--sim', action='store_true', help='offline simulation only (no drone)')
    ap.add_argument('--sim-runs', type=int, default=10)
    ap.add_argument('--sim-verbose', action='store_true')
    opts, rest = ap.parse_known_args()
    opts.tour = [int(v) for v in opts.tour.split(',') if v.strip()]
    bad = [m for m in opts.tour if m not in (19, *WALL_PRIOR)]
    if bad:
        sys.exit(f'--tour: unknown marker(s) {bad}; use 19, 23, 39, 18')
    if opts.sim:
        run_sim(opts.sim_runs, opts.sim_verbose)
        return
    # --start-at wall = our own start: the mission is started as --start-at plant (take-off + climb), then _plant_begin goes to the wall
    opts.wall_start = False
    if '--start-at' in rest and rest.index('--start-at') + 1 < len(rest) and rest[rest.index('--start-at') + 1] == 'wall':
        i = rest.index('--start-at')
        rest[i + 1] = 'plant'
        rest += ['--plant-stop-after', 'lap']        # only to get the 180 s flight limit of the plant mode
        opts.wall_start = True
    elif '--start-at=wall' in rest:
        rest[rest.index('--start-at=wall')] = '--start-at=plant'
        rest += ['--plant-stop-after', 'lap']
        opts.wall_start = True
    try:
        M = importlib.import_module('mission_all_5_v2')
    except ModuleNotFoundError:
        sys.exit('wall_tour_ekf.py: put it in the same folder as mission_all_5_v2.py')
    M.App = build_app(M, opts)             # run_live / run_video create App(...) -> they now create this version
    sys.argv = [sys.argv[0]] + rest
    print(f'wall_tour_ekf: mission_all_5_v2.py, tour={opts.tour} ({opts.tour_mode}), '
          f'{"standalone wall test" if opts.wall_start else "final tour inside the mission"}')
    M.main()


if __name__ == '__main__':
    main()
