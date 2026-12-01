#!/usr/bin/env python3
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

THE EKF (NO map)
  mu = [x, y, z, theta, alpha,  (x, y, z) of every wall marker seen so far]     -> grows by 3 when a new marker is seen
  Frame: the drone's own pose when the tour starts (x = nose direction, y left, z = camera height above the floor).
  alpha = the direction the wall faces (the drone looks straight at the wall when theta = alpha). Only a rough first guess
          ("the wall is in front of the drone", sigma 15 deg); the marker-plane yaw measurements correct it.
  NO marker position is given in advance (not even ID19): each marker enters the EKF the first time the camera sees it.
  If the next marker of the tour has never been seen, ONE generic search is used for every marker:
  sweep the camera +-45 deg -> climb slowly (ToF ceiling) -> descend slowly (ToF floor) -> land if still not found.
  New marker  : m = [x + c f - s l,  y + s f + c l,  z + u],   S_mm = Gp S_pp Gp^T + Gz Q Gz^T,  S_m* = Gp S_p*
  Prediction  : Tello speeds (vgx, vgy, x1.6) + Tello yaw change     mu_bar = g(mu,u),  Sigma_bar = G Sigma G^T + R
  Updates     : marker 3D position (fwd, left, up)   gate 11.34 (chi2 3 dof 99 %)
                ToF height                           gate  6.63 (chi2 1 dof 99 %)
                marker-plane yaw  a = alpha - theta  gate  6.63
  Correction  : K = Sigma_bar H^T S^-1,  mu = mu_bar + K nu,  Sigma = (I-KH) Sigma_bar (I-KH)^T + K Q K^T   (Joseph form)
  Target of a leg = estimated marker - 0.60 m * (cos alpha, sin alpha), heading alpha.
  A leg is DONE when the EKF says: position error < 7 cm (sideways and height), heading error < 5 deg, 6 frames in a row,
  AND sigma(marker - drone) < WALL_LM_KNOWN (the EKF itself "knows" where the marker is relative to the drone).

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
import os
import sys
import time
from pathlib import Path

import numpy as np

# ============================================================================ TUNABLES (edit here)
WALL_IDS = (19, 23, 39, 18, 29, 27)  # wall markers the EKF may use as landmarks (IDs only, NO positions: no map)
WALL_ALPHA_SIG0_DEG = 15.0  # deg: first guess of the wall direction = "the wall is in front of the drone", sigma 15 deg
WALL_SWEEP_DEG, WALL_SWEEP_S = 45.0, 6.0          # search 1: camera sweep +-45 deg around the wall normal, one period
WALL_SEARCH_UD, WALL_SEARCH_VERT_S = 25, 12.0     # search 2/3: climb, then descend, rc 25, at most 12 s each
WALL_SEARCH_TOP_CM = 195   # cm: the climb goes up to this ToF height (ID19 ~110 cm, the top row ~160 cm) unless the marker is found first
WALL_SEARCH_BACK = 0.30    # m: back off this far from the wall during the climb/descent (wider view: more of the wall above fits in the image)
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


# ============================================================================ 1) the EKF (NO map: every marker is added when first seen)
class WallEKF:
    """State mu = [x, y, z, theta, alpha,  (mx, my, mz) for every marker seen so far].
    Frame = the drone's own pose when the tour starts (x = its nose direction, y left, z = camera height above the floor).
    alpha = the direction the WALL faces into (the drone must face alpha to look straight at the wall). It is a state too:
    only a rough first guess (the drone faces the wall, sigma WALL_ALPHA_SIG0), the marker-plane yaw measurements fix it.
    There is NO map: no marker position is given in advance, not even ID19."""

    def __init__(self, z0, alpha_sig0):
        self.mu = np.array([0.0, 0.0, z0, 0.0, 0.0])
        self.Sigma = np.diag([0.02 ** 2, 0.02 ** 2, 0.03 ** 2, math.radians(1) ** 2, alpha_sig0 ** 2])
        self.idx = {}                                    # marker id -> index of its x in mu
        self.last = {}
        self.nupd = {}

    @property
    def pose(self):
        return self.mu[:4]

    @property
    def alpha(self):
        return float(self.mu[4])

    def known(self, mid):
        return mid in self.idx

    def marker(self, mid):
        j = self.idx[mid]
        return self.mu[j:j + 3].copy()

    def marker_sigma(self, mid):
        if mid not in self.idx:
            return float('inf')
        j = self.idx[mid]
        return float(math.sqrt(np.trace(self.Sigma[j:j + 3, j:j + 3])))

    def rel_sigma(self, mid):
        """sigma of (marker - drone): how well the EKF knows WHERE THE MARKER IS RELATIVE TO THE DRONE.
        Var(m - p) = S_mm + S_pp - S_mp - S_pm   (only a camera update of that marker brings it down quickly)"""
        if mid not in self.idx:
            return float('inf')
        j = self.idx[mid]
        C = self.Sigma[j:j + 3, j:j + 3] + self.Sigma[:3, :3] - self.Sigma[j:j + 3, :3] - self.Sigma[:3, j:j + 3]
        return float(math.sqrt(max(np.trace(C), 0.0)))

    def sigma_xy(self):
        return float(math.sqrt(self.Sigma[0, 0] + self.Sigma[1, 1]))

    def predict(self, v_f, v_l, w, dt):
        x, y, z, th = self.mu[:4]
        c, s = math.cos(th), math.sin(th)
        self.mu[0] = x + (v_f * c - v_l * s) * dt
        self.mu[1] = y + (v_f * s + v_l * c) * dt
        self.mu[3] = wrap(th + w * dt)                       # z: no velocity model, the ToF update holds it; alpha + markers do not move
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
        self.mu[4] = wrap(self.mu[4])
        I_KH = np.eye(len(self.mu)) - K @ H
        self.Sigma = I_KH @ self.Sigma @ I_KH.T + K @ Q @ K.T
        return True

    @staticmethod
    def _meas(lvl):
        """lvl = (x right, y DOWN, f forward) in the level camera frame (mission_all_5_v2._pl_level) -> (fwd, left, up) + its noise Q."""
        f_m, l_m, u_m = lvl[2], -lvl[0], -lvl[1]
        r = math.sqrt(f_m * f_m + l_m * l_m + u_m * u_m)
        sd, sl = 0.02 + 0.03 * r, 0.01 + 0.02 * r                  # depth is noisier than sideways / up
        return np.array([f_m, l_m, u_m]), np.diag([sd ** 2, sl ** 2, sl ** 2])

    def add_marker(self, mid, lvl):
        """First sighting (inverse measurement model):  m = [x + c f - s l,  y + s f + c l,  z + u]
        State grows by 3:  S_mm = Gp S_pp Gp^T + Gz Q Gz^T,   S_m* = Gp S_p*   (Gp = dm/d(x,y,z,theta), Gz = dm/d(f,l,u))."""
        zm, Q = self._meas(lvl)
        f, l, u = zm
        x, y, z, th = self.mu[:4]
        c, s = math.cos(th), math.sin(th)
        m = np.array([x + c * f - s * l, y + s * f + c * l, z + u])
        Gp = np.array([[1.0, 0, 0, -s * f - c * l], [0, 1.0, 0, c * f - s * l], [0, 0, 1.0, 0]])
        Gz = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
        n = len(self.mu)
        S = np.zeros((n + 3, n + 3))
        S[:n, :n] = self.Sigma
        cross = Gp @ self.Sigma[:4, :]
        S[n:, :n] = cross
        S[:n, n:] = cross.T
        S[n:, n:] = Gp @ self.Sigma[:4, :4] @ Gp.T + Gz @ Q @ Gz.T
        self.mu, self.Sigma = np.concatenate([self.mu, m]), S
        self.idx[mid] = n
        self.nupd[mid] = [0, 0]
        self.last = {'tag': f'new ID{mid}', 'nis': 0.0, 'ok': True}
        return 'init'

    def update_marker(self, mid, lvl):
        """Model: d = m - p;  fwd = c dx + s dy;  left = -s dx + c dy;  up = dz.   Unknown marker -> add it (no map)."""
        if mid not in self.idx:
            return self.add_marker(mid, lvl)
        zm, Q = self._meas(lvl)
        x, y, z, th = self.mu[:4]
        c, s = math.cos(th), math.sin(th)
        j = self.idx[mid]
        dx, dy, dz = self.mu[j] - x, self.mu[j + 1] - y, self.mu[j + 2] - z
        fh, lh, uh = c * dx + s * dy, -s * dx + c * dy, dz
        H = np.zeros((3, len(self.mu)))
        H[:, :4] = [[-c, -s, 0, lh], [s, -c, 0, -fh], [0, 0, -1, 0]]   # d(fwd, left, up) / d(x, y, z, theta)
        H[:, j:j + 3] = [[c, s, 0], [-s, c, 0], [0, 0, 1]]              # d / d(marker)
        ok = self._correct(zm - np.array([fh, lh, uh]), H, Q, GATE_3, f'ID{mid}')
        self.nupd[mid][0 if ok else 1] += 1
        return ok

    def update_tof(self, tof_cm):
        H = np.zeros((1, len(self.mu)))
        H[0, 2] = 1.0
        return self._correct(np.array([tof_cm / 100.0 - WALL_TOF_OFF - self.mu[2]]), H, np.array([[0.04 ** 2]]), GATE_1, 'tof')

    def update_yaw(self, marker_yaw_deg):
        """Marker-plane yaw: +a deg = the nose is a deg to the RIGHT of the wall normal  ->  model  a = alpha - theta."""
        H = np.zeros((1, len(self.mu)))
        H[0, 3], H[0, 4] = -1.0, 1.0
        nu = np.array([wrap(math.radians(marker_yaw_deg) - (self.mu[4] - self.mu[3]))])
        return self._correct(nu, H, np.array([[math.radians(3) ** 2]]), GATE_1, 'myaw')


def wall_cmd(pose, target, alpha, tof):
    """Fly to target (x, y, z) facing the wall (theta = alpha). Same body-frame P control as the weave + a z loop."""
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
    ud = tof_limit(ud, tof)
    yaw = clamp(WALL_K_YAW * math.degrees(wrap(th - alpha)), WALL_YAW_RC)
    return clamp(lr, WALL_RC), clamp(fb, WALL_RC), ud, yaw, math.hypot(ex, ey), abs(ez)


def tof_limit(ud, tof):
    """Hard ToF limits (same as the old tour): never above WALL_TOF_MAX, never below WALL_TOF_MIN."""
    if tof is not None:
        if tof >= WALL_TOF_MAX:
            ud = min(ud, 0)
        if tof <= WALL_TOF_MIN:
            ud = max(ud, 0)
    return ud


class WallBrain:
    """Generic tour: for every marker in `tour`: target = estimated marker - WALL_DIST * (wall normal), heading = alpha.
    A marker the EKF has never seen is SEARCHED with the same generic routine for every marker (no 'left of 19' / 'above 19'):
      1) hold the position and sweep the camera +-WALL_SWEEP_DEG around the wall normal,
      2) still not found: climb slowly to the ToF ceiling,  3) then descend slowly to the ToF floor.
    command() decides ONLY from the EKF state (pose, alpha, marker estimates, sigmas)."""

    def __init__(self, lvl_first, mid_first, tof_cm, now, tour=WALL_TOUR, log=print):
        self.ekf = WallEKF(tof_cm / 100.0 - WALL_TOF_OFF, math.radians(WALL_ALPHA_SIG0_DEG))
        self.ekf.add_marker(mid_first, lvl_first)
        self.tour, self.k = list(tour), 0
        self.stable, self.t_leg, self.t_arrived, self.t_unsure = 0, now, None, None
        self.search_t, self.hold = None, None
        self.log, self.t0 = log, now
        self.leg_log = []

    def target(self):
        if not self.ekf.known(self.tour[self.k]):
            return None                                      # not in the EKF yet (being searched)
        m = self.ekf.marker(self.tour[self.k])
        a = self.ekf.alpha
        return np.array([m[0] - WALL_DIST * math.cos(a), m[1] - WALL_DIST * math.sin(a), m[2]])

    def observe(self, lvl, tof, myaw=None):
        """All sensors go INTO the EKF: every wall marker (new ones are added), ToF, marker-plane yaw."""
        for mid, o in lvl.items():
            if self.ekf.update_marker(mid, o) == 'init':
                m = self.ekf.marker(mid)
                self.log(f'WALL-EKF new marker ID{mid} at ({m[0]:+.2f},{m[1]:+.2f},{m[2]:.2f}) sigma={self.ekf.marker_sigma(mid):.2f}')
        if tof is not None and 20 < tof < 300:
            self.ekf.update_tof(tof)
        if myaw is not None:
            self.ekf.update_yaw(myaw)

    def _search(self, now, tof):
        """Generic search for a marker that is not in the EKF yet (same for every marker):
        1) sweep the camera +-WALL_SWEEP_DEG,  2) back off WALL_SEARCH_BACK and CLIMB until the ToF reads WALL_SEARCH_TOP_CM
        (well above ID19, so a marker in the top row comes into view),  3) descend to the height where the search started,
        4) still nothing -> land. Each vertical part is capped at WALL_SEARCH_VERT_S."""
        e = self.ekf
        if self.search_t is None:
            self.search_t, self.hold, self.sub, self.sub_t = now, e.pose[:3].copy(), 'sweep', now
            self.tof0 = tof
            self.log(f'WALL-EKF searching ID{self.tour[self.k]} (not in the EKF yet)')
        t = now - self.sub_t
        a = e.alpha
        if self.sub == 'sweep':                                    # 1) camera sweep left/right around the wall normal
            if t >= WALL_SWEEP_S:
                self.sub, self.sub_t = 'up', now
                self.log(f'WALL-EKF ID{self.tour[self.k]} not found by the sweep -> back off {WALL_SEARCH_BACK:.2f} m and climb to ToF {WALL_SEARCH_TOP_CM} cm')
            else:
                head = a + math.radians(WALL_SWEEP_DEG) * math.sin(2 * math.pi * t / WALL_SWEEP_S)
                lr, fb, _, _, _, _ = wall_cmd(e.pose, np.array([self.hold[0], self.hold[1], e.pose[2]]), a, tof)
                yaw = clamp(WALL_K_YAW * math.degrees(wrap(e.pose[3] - head)), WALL_YAW_RC)
                return lr, fb, 0, yaw, 'search-sweep'
        back = np.array([self.hold[0] - WALL_SEARCH_BACK * math.cos(a), self.hold[1] - WALL_SEARCH_BACK * math.sin(a), e.pose[2]])
        lr, fb, _, yaw, _, _ = wall_cmd(e.pose, back, a, tof)     # hold the backed-off point (wider view), face the wall
        if self.sub == 'up':                                       # 2) climb well above ID19
            if (tof is not None and tof >= WALL_SEARCH_TOP_CM) or t >= WALL_SEARCH_VERT_S:
                self.sub, self.sub_t = 'down', now
                self.log(f'WALL-EKF top of the search reached (ToF {tof} cm) -> descending back')
            else:
                return lr, fb, tof_limit(WALL_SEARCH_UD, tof), yaw, 'search-up'
        if self.sub == 'down':                                     # 3) back down to the start height of the search
            low = max(WALL_TOF_MIN, (self.tof0 or WALL_TOF_MIN) - 5)
            if (tof is not None and tof <= low) or t >= WALL_SEARCH_VERT_S:
                return 0, 0, 0, 0, f'abort: ID{self.tour[self.k]} not found (sweep + climb to {WALL_SEARCH_TOP_CM} cm + descent)'
            return lr, fb, tof_limit(-WALL_SEARCH_UD, tof), yaw, 'search-down'
        return 0, 0, 0, 0, 'abort: search state'

    def command(self, now, tof):
        """-> (lr, fb, ud, yaw, status)   status: fly / hover / search-... / wait-known / next / done / abort: ..."""
        e = self.ekf
        if self.k >= len(self.tour):
            return 0, 0, 0, 0, 'done'
        mid = self.tour[self.k]
        sig = e.sigma_xy()
        if sig > WALL_SIG_LAND:
            return 0, 0, 0, 0, f'abort: wall EKF lost (sigma={sig:.2f} m)'
        if not e.known(mid):
            return self._search(now, tof)                   # the search has its own time caps
        if self.search_t is not None:                       # just found by the search: the leg clock starts now
            self.search_t, self.t_leg = None, now
        if now - self.t_leg > WALL_LEG_S:
            return 0, 0, 0, 0, f'abort: leg to ID{mid} timeout'
        lr, fb, ud, yaw, exy, ez = wall_cmd(e.pose, self.target(), e.alpha, tof)
        if sig > WALL_SIG_HOVER:                            # EKF unsure -> stop translating, keep height/heading
            self.t_unsure = self.t_unsure or now
            if now - self.t_unsure > WALL_SIG_WAIT:
                return 0, 0, 0, 0, f'abort: wall EKF unsure {WALL_SIG_WAIT:.0f} s'
            return 0, 0, ud, yaw, 'hover'
        self.t_unsure = None
        arrived = exy < WALL_TOL_XY and ez < WALL_TOL_Z and abs(math.degrees(wrap(e.pose[3] - e.alpha))) < WALL_TOL_TH
        known = e.rel_sigma(mid) < WALL_LM_KNOWN            # the EKF knows the marker RELATIVE to the drone (camera-corrected)
        if arrived and not known:
            self.t_arrived = self.t_arrived or now
            self.stable = 0
            if now - self.t_arrived > WALL_UNKNOWN_S:
                return 0, 0, 0, 0, f'abort: at the EKF target but ID{mid} still unknown (relative sigma={e.rel_sigma(mid):.2f} m)'
            return lr, fb, ud, yaw, 'wait-known'
        self.stable = self.stable + 1 if arrived else 0
        if self.stable >= WALL_STABLE:
            self.leg_log.append((mid, round(now - self.t0, 1), tuple(round(float(v), 3) for v in e.pose)))
            self.log(f'WALL-EKF leg {self.k + 1}/{len(self.tour)} ID{mid} done: pose=({e.pose[0]:+.2f},{e.pose[1]:+.2f},{e.pose[2]:.2f}) '
                     f'th={math.degrees(e.pose[3]):+.1f} alpha={math.degrees(e.alpha):+.1f} sigma={sig:.2f} | ' +
                     ' '.join(f'ID{m}=({e.marker(m)[0]:+.2f},{e.marker(m)[1]:+.2f},{e.marker(m)[2]:.2f})' for m in sorted(e.idx)))
            self.k += 1
            self.stable, self.t_leg, self.t_arrived = 0, now, None
            return 0, 0, 0, 0, 'next' if self.k < len(self.tour) else 'done'
        return lr, fb, ud, yaw, 'fly'

    def csv_head(self):
        h = ['t', 'leg', 'target', 'x', 'y', 'z', 'theta_deg', 'alpha_deg', 'sigma_xy']
        for m in WALL_IDS:
            h += [f'id{m}_x', f'id{m}_y', f'id{m}_z', f'id{m}_relsigma']
        return h + ['last', 'nis', 'ok']

    def csv_row(self, now):
        e = self.ekf
        row = [round(now - self.t0, 3), self.k, self.tour[self.k] if self.k < len(self.tour) else -1,
               *(round(float(v), 4) for v in e.pose[:3]), round(math.degrees(e.pose[3]), 2), round(math.degrees(e.alpha), 2),
               round(e.sigma_xy(), 4)]
        for m in WALL_IDS:
            row += ([*(round(float(v), 4) for v in e.marker(m)), round(e.rel_sigma(m), 4)] if e.known(m) else ['', '', '', ''])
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
            f = open(base / f'wall_ekf_{time.strftime("%Y%m%d_%H%M%S")}.csv', 'w', newline='', buffering=1)   # line-buffered: rows survive a landing / crash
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
            self._wb = WallBrain(lvl19, 19, tof, now, tour=tour, log=self.ev)
            self._wb_tp = (None, None)
            self._wb_f, self._wb_w = self._wall_csv(self._wb.csv_head())
            e = self._wb.ekf
            m19 = e.marker(19)
            self.ev(f'WALL-EKF start ({why}), NO map: frame = drone pose now; ID19 added at ({m19[0]:+.2f},{m19[1]:+.2f},{m19[2]:.2f}); tour {tour}')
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
            lvl = {i: o for i, o in lvl.items() if i in WALL_IDS}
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
                e = wb.ekf
                mid = wb.tour[min(wb.k, len(wb.tour) - 1)]
                if e.known(mid):                                   # the target exists only once the marker is in the EKF
                    t = wb.target()
                    tgt = f'({t[0]:+.2f},{t[1]:+.2f},{t[2]:.2f})'
                else:
                    tgt = 'unknown (searching)'
                self.ev(f'WALL-EKF {status} -> ID{mid} pose=({e.pose[0]:+.2f},{e.pose[1]:+.2f},{e.pose[2]:.2f},'
                        f'{math.degrees(e.pose[3]):+.0f}deg) target={tgt} sig={e.sigma_xy():.2f} '
                        f'relsig_ID{mid}={e.rel_sigma(mid):.2f} seen={sorted(lvl)} tof={tof} rc=({lr},{fb},{ud},{yaw})')
            return self._slew((lr, fb, ud, yaw))

    return AppWall


# ============================================================================ loop timer (finds the cause of "WATCHDOG: GUI stalled")
def install_loop_timer(M, AppCls, limit=0.25):
    """The Commander lands the drone when the main loop (app.step -> cv2.imshow -> cv2.waitKey) does not run for 3 s.
    This times the three parts and the gap between loops and writes SLOW LOOP lines in the events log, so the log shows WHICH part froze."""
    cv2 = M.cv2
    _imshow, _waitkey = cv2.imshow, cv2.waitKey
    last = {'end': None}

    def log(msg):
        try:
            M.LOG.warning(msg)
        except Exception:
            print(msg)

    def imshow(*a, **k):
        t = time.monotonic()
        r = _imshow(*a, **k)
        d = time.monotonic() - t
        if d > limit:
            log(f'SLOW LOOP: cv2.imshow took {d:.2f} s (window moved / clicked / minimised?)')
        return r

    def waitkey(*a, **k):
        t = time.monotonic()
        r = _waitkey(*a, **k)
        d = time.monotonic() - t
        if d > limit:
            log(f'SLOW LOOP: cv2.waitKey took {d:.2f} s (window dragged / resized, or Windows froze the window)')
        last['end'] = time.monotonic()
        return r

    cv2.imshow, cv2.waitKey = imshow, waitkey

    class Timed(AppCls):
        def step(self, raw):
            t = time.monotonic()
            if last['end'] is not None and t - last['end'] > limit:
                log(f'SLOW LOOP: {t - last["end"]:.2f} s between waitKey and the next step (Python blocked: OneDrive / antivirus / CPU)')
            out = super().step(raw)
            d = time.monotonic() - t
            if d > limit:
                log(f'SLOW LOOP: app.step took {d:.2f} s in phase {getattr(self, "phase", "?")} (detection / EKF / log writing)')
            return out
    return Timed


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


SIM_WALL = {23: (0.0, +0.50, 0.0), 39: (0.0, 0.0, +0.50), 18: (0.0, -0.52, 0.0)}   # SIMULATOR ONLY: the true wall (relative to ID19)


def sim_wall(shift, mode, seed=0, verbose=False, yaw0_deg=0.0):
    """Tour 23 -> 19 -> 39 -> 19 with the TRUE wall markers = SIM_WALL + shift. mode 'ekf' (this file) or 'labels' (old blind slide/climb).
    The EKF does not get SIM_WALL: it only sees what the simulated camera sees."""
    rng = np.random.default_rng(seed)
    h19 = 1.10
    true = {19: np.array([0.0, 0.0, h19])}
    for m, (x, y, z) in SIM_WALL.items():
        s = shift.get(m, (0, 0, 0))
        true[m] = np.array([x + s[0], y + s[1], z + h19 + s[2]])
    d = SimDrone(-0.60 + rng.normal(0, 0.02), rng.normal(0, 0.02), h19 + rng.normal(0, 0.02), math.radians(yaw0_deg + rng.normal(0, 2)), rng)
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
        brain = WallBrain(see_all()[19], 19, tof(), 0.0, log=(print if verbose else (lambda m: None)))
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
            myaw = (math.degrees(-d.th) + rng.normal(0, 1.0)) if lv else None     # marker-plane yaw (the true wall faces +x)
            brain.observe(lv, tf, myaw)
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
        'drone starts turned 10 deg': {'yaw0': 10.0},
    }
    print(f'\n=== FINAL TOUR 23 -> 19 -> 39 -> 19: old label moves vs EKF only  ({runs} runs per case) ===')
    print(f'{"case":48s} {"mode":7s} {"done":>6s} {"mean stop err (cm)":>19s} {"worst (cm)":>11s} {"time (s)":>9s}')
    for name, sh in cases.items():
        for mode in ('labels', 'ekf'):
            res = [sim_wall({k: v for k, v in sh.items() if k != 'yaw0'}, mode, seed=s, verbose=verbose and s == 0,
                            yaw0_deg=sh.get('yaw0', 0.0)) for s in range(runs)]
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
    if not any(a == '--start-at' or a.startswith('--start-at=') for a in rest):
        rest += ['--start-at', 'wall']             # default for this file (also for the VS Code Run button): wall tour test
    bad = [m for m in opts.tour if m not in WALL_IDS]
    if bad:
        sys.exit(f'--tour: unknown marker(s) {bad}; use {WALL_IDS}')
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
    # run from the folder of THIS file, so tello_calibration.npz / the YAML / mission_all_5_v2.py are found
    # even when VS Code starts Python from drone-competition/ (logs/ is then also created in DRONE_CHALLENGE/)
    here = Path(__file__).resolve().parent
    os.chdir(here)
    sys.path.insert(0, str(here))
    try:
        M = importlib.import_module('mission_all_5_v2')
    except ModuleNotFoundError:
        sys.exit('wall_tour_ekf.py: put it in the same folder as mission_all_5_v2.py')
    M.App = install_loop_timer(M, build_app(M, opts))             # run_live / run_video create App(...) -> they now create this version
    sys.argv = [sys.argv[0]] + rest
    print(f'wall_tour_ekf: mission_all_5_v2.py, tour={opts.tour} ({opts.tour_mode}), '
          f'{"standalone wall test" if opts.wall_start else "final tour inside the mission"}')
    if opts.wall_start:
        print('WALL TEST: IGNORE the "PLANT TEST: place the drone 1.10 m from the plant centre" line below. '
              'Place the drone ~1.0 m in front of ID19, nose to the wall. T then Y = take off.')
    M.main()


if __name__ == '__main__':
    main()