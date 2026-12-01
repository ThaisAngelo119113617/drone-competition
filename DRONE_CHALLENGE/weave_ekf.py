#!/usr/bin/env python3
"""
weave_ekf.py  -  TEL310 Tello: EKF-driven weave + EKF-driven final wall tour (test file)

WHY THIS FILE
  mission_all_5_v2.py flies the weave to FIXED waypoints (WV_WAYPOINTS) computed from a FIXED pole map (WV_MAP).
  If a pole is moved, the EKF is corrected towards the WRONG map and the drone flies to the wrong place.
  The final tour (23 -> 19 -> 39 -> 19) used hard-coded per-marker moves ("slide left until 23 is seen", "blind climb").

  This file keeps EVERYTHING else of the mission (Commander, safety, keys, hoop, slalom, plant lap, logging) and replaces
  only those two parts:
    1) WEAVE  = EKF-SLAM with NO map: each pole enters the EKF state the first time the camera sees it
                (landmark initialisation). Waypoints are recomputed every frame relative to the ESTIMATED poles.
                The weave ENDS past green (no plant part: the plant is done by another team member) -> _weave_done().
    2) TOUR   = 3D EKF in a "wall frame" anchored on ID19. The wall markers 23 / 39 / 18 are landmarks in the state.
                Each leg is the same code: "fly to 0.60 m in front of the estimated marker" (no label-specific moves).

HOW TO RUN (put this file next to mission_all_5_v2.py)
  python weave_ekf.py --sim both                      # offline test, no drone: old vs new, poles moved
  python weave_ekf.py                                 # real flight: weave only (EKF-SLAM, no map), lands past green
  python weave_ekf.py --start-at id18                 # real flight: ID18 -> ID19 -> EKF tour -> land
  python weave_ekf.py --start-at weave --weave-mode fixed   # the OLD weave, for an A/B comparison
  python weave_ekf.py --start-at id18 --tour-mode labels    # the OLD tour
  Every other flag of mission_all_5_v2 still works (they are passed through).

LOGS: logs/weave_slam_<time>.csv and logs/wall_ekf_<time>.csv (one row per camera frame: pose, sigma, landmarks, NIS).

FORMULAS (Thrun, Probabilistic Robotics)
  Prediction (holonomic velocity model):   mu_bar = g(mu, u),   Sigma_bar = G Sigma G^T + Fx^T R Fx
  New landmark (first sighting, Table 10.1):  m = [x + r cos(phi+theta), y + r sin(phi+theta)]
      state grows by 2:  S_mm = Gp S_pp Gp^T + Gz Q Gz^T,  S_m* = Gp S_p*   (Gp = dm/d pose, Gz = dm/d(r,phi))
  Range-bearing measurement (Table 7.2 / 10.1):
      dx = m_x - x,  dy = m_y - y,  q = dx^2 + dy^2
      z_hat = [ sqrt(q) ,  atan2(dy, dx) - theta ]
  Innovation        nu = z - z_hat
  Innovation cov.   S  = H Sigma_bar H^T + Q
  Mahalanobis gate  d2 = nu^T S^-1 nu  <=  chi2(dof, 99 %)   (9.21 for 2 dof, 11.34 for 3 dof, 6.63 for 1 dof)
  Kalman gain       K  = Sigma_bar H^T S^-1
  Correction        mu = mu_bar + K nu,   Sigma = (I - K H) Sigma_bar (I - K H)^T + K Q K^T   (Joseph form)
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
# ---- weave (local weave frame, as in mission_all_5_v2: X forward along the poles, Y LEFT, theta CCW, origin = start)
WS_POLES = ('purple', 'blue', 'green')                                   # the three weave poles (NO coordinates: no map)
WS_ID2LM = {8: 'purple', 5: 'purple', 6: 'blue', 7: 'green', 13: 'id13'}  # known correspondences: ArUco ID -> landmark (8 and 5 are the same pole)
#   id13 = the marker after the course, used ONLY as an extra landmark (no plant task here): past green no pole marker is in view
#   (they face the start), so without it the EKF would only dead-reckon on the last leg. It is also added when first seen (no map).
WS_LOOK_ID = {'purple': 5, 'blue': 6, 'green': 7, 'id13': 13}                        # marker used for the height hold when looking at a pole
WS_SWEEP_DEG, WS_SWEEP_PERIOD = 30.0, 4.0  # deg, s: camera sweep around the course direction while a needed pole was never seen
WS_LM_READY = 0.15         # m: a pole must be known this well before a waypoint that depends on it is flown
WS_SIDE = 0.40             # m: lateral distance when passing a pole (old waypoints used 0.40)
WS_CLEAR = 0.30            # m: a waypoint is pushed out to at least this distance from every pole
WS_MIN_POLE_DIST = 0.15    # m: EKF says the drone is closer than this to a pole -> land
WS_REPEL_R, WS_REPEL_K = 0.30, 2.0   # m, gain: pole repulsion radius / strength (shifts the target away from a close pole)
WS_LOOK_S = 8.0            # s: max time spent hovering + turning to find / look at a pole that is not known yet -> land
WS_VG_SCALE = 1.0          # x: Tello speed correction in the weave (the plant lap uses 1.6)
WS_ROUTE = [               # (anchor, along the course, side +1 = LEFT / -1 = RIGHT, pole to look at (None = along the course), poles that must be known)
    ('purple', -0.30, -1, 'purple', ('purple',)),            # before purple, RIGHT side          (old WP1 0.45,-0.40)
    ('purple', +0.35, -1, 'blue',   ('purple', 'blue')),     # past purple, still RIGHT           (old WP2 1.10,-0.40)
    ('purple', +0.50, +1, 'blue',   ('purple', 'blue')),     # crossed behind purple -> LEFT      (old WP3 1.25,+0.40)
    ('mid_bg',  0.00, +1, 'green',  ('blue', 'green')),      # between blue and green, LEFT       (old WP4 1.85,+0.40)
    ('mid_bg',  0.00, -1, 'id13',   ('blue', 'green')),      # in FRONT of green -> RIGHT         (old WP5 1.85,-0.40)
    ('green',  +0.34, -1, 'id13',   ('green',)),             # past green on the RIGHT = END of the weave (old WP6 2.45,-0.40)
]
# ---- wall tour (wall frame: origin = ID19 marker centre, X towards the wall, Y LEFT seen from the drone, Z UP; theta = 0 = facing the wall)
WALL_PRIOR = {23: (0.0, +0.50, 0.0), 39: (0.0, 0.0, +0.50), 18: (0.0, -0.52, 0.0)}   # relative to ID19 (Z is added to the ID19 height)
WALL_LM_SIGMA0 = (0.03, 0.10, 0.10)   # m: prior sigma (depth, sideways, height): all markers are on the same flat wall
WALL_DIST = 0.60           # m: stand-off in front of each marker (= PLANT_ID19_DIST)
WALL_TOL_XY, WALL_TOL_Z, WALL_STABLE = 0.07, 0.07, 6
WALL_K, WALL_KZ, WALL_RC, WALL_UD_RC, WALL_MIN_RC, WALL_MIN_UD = 0.55, 0.9, 15, 22, 10, 15
WALL_K_YAW, WALL_YAW_RC = 1.0, 15
WALL_SIG_HOVER, WALL_SIG_LAND, WALL_SIG_WAIT = 0.25, 0.45, 4.0
WALL_LEG_S = 15.0          # s: cap per leg -> land
WALL_UNSEEN_S = 3.0        # s: EKF says "arrived" but the target marker was never seen in this leg -> land
WALL_TOF_MAX, WALL_TOF_MIN = 205, 98    # cm: hard ToF limits (same as the old tour)
WALL_TOF_OFF = 0.065       # m: the ToF reads ~6.5 cm above the camera
WALL_VG_SCALE = 1.6        # x: same correction as the plant lap
WALL_Q_XY, WALL_Q_Z, WALL_Q_TH = 0.08, 0.10, math.radians(1.5)
WALL_TOUR = (23, 19, 39, 19)            # the tour, flown with ONE generic leg routine
# ---- measurement noise / gates (as in WvEKF / ekf_tello)
SIG_R0, SIG_R1, SIG_PHI = 0.03, 0.03, math.radians(1.5)
GATE_2, GATE_3, GATE_1 = 9.21, 11.34, 6.63
MAX_RANGE = 3.0
# ---- old weave constants used by the controller (same values as mission_all_5_v2)
WV_K_WP, WV_WP_RC, WV_WP_TOL, WV_WP_STABLE, WV_K_YAW, WV_YAW_RC, WV_TURN_FIRST, WV_MIN_WP_RC = 0.5, 15, 0.10, 5, 1.0, 20, 15, 10
WV_SIGMA_HOVER, WV_SIGMA_LAND, WV_SIGMA_WAIT = 0.35, 0.60, 4.0
WV_Q_XY, WV_Q_TH = 0.08, math.radians(3)
WV_PLANT_DIST = 0.60
MIN_AXIS_RC = 8             # rc: smallest command that moves the Tello on one axis


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def clamp(v, lim):
    return int(max(-lim, min(lim, v)))


# ============================================================================ 1) EKF-SLAM for the weave (NO map: poles are added when first seen)
class SlamEKF:
    """State mu = [x, y, theta,  m1x, m1y,  m2x, m2y, ...]  = robot pose + every pole SEEN SO FAR.
    No map: a pole enters the state the first time the camera sees it (EKF-SLAM landmark initialisation),
    so moving a pole changes nothing. The frame is the drone's own start pose (x forward, y left)."""

    def __init__(self, pose0, pose_cov, q_xy=WV_Q_XY, q_th=WV_Q_TH):
        self.mu = np.array(pose0, float)
        self.Sigma = np.array(pose_cov, float)
        self.idx = {}                                    # landmark name -> index of its x in mu
        self.q_xy, self.q_th = q_xy, q_th
        self.last = {}
        self.nupd = {k: [0, 0] for k in set(WS_ID2LM.values())}   # accepted / rejected per landmark

    @property
    def pose(self):
        return self.mu[:3]

    def known(self, name):
        return name in self.idx

    def predict(self, v_f, v_l, w, dt):
        """Holonomic velocity model. Only the robot block moves (the poles do not move): Sigma_bar = G Sigma G^T + Fx^T R Fx."""
        x, y, th = self.mu[:3]
        c, s = math.cos(th), math.sin(th)
        self.mu[0] = x + (v_f * c - v_l * s) * dt
        self.mu[1] = y + (v_f * s + v_l * c) * dt
        self.mu[2] = wrap(th + w * dt)
        G = np.eye(3)
        G[0, 2] = -(v_f * s + v_l * c) * dt
        G[1, 2] = (v_f * c - v_l * s) * dt
        R = np.diag([self.q_xy ** 2 * dt, self.q_xy ** 2 * dt, self.q_th ** 2 * dt])
        S = self.Sigma
        S[:3, :] = G @ S[:3, :]          # G only touches rows/cols 0..2  ->  cheap version of G_full Sigma G_full^T
        S[:, :3] = S[:, :3] @ G.T
        S[:3, :3] += R

    @staticmethod
    def _z(cam_x, cam_z):
        r = math.hypot(cam_x, cam_z)
        return r, math.atan2(-cam_x, cam_z), np.diag([(SIG_R0 + SIG_R1 * r) ** 2, SIG_PHI ** 2])

    def add_landmark(self, name, cam_x, cam_z):
        """First sighting (inverse measurement model, Thrun Table 10.1):  m = [x + r cos(phi+theta),  y + r sin(phi+theta)]
        The state grows by 2. New covariance blocks:  S_mm = Gp S_pp Gp^T + Gz Q Gz^T,   S_m* = Gp S_p*
        with Gp = dm/d(x,y,theta) and Gz = dm/d(r,phi)."""
        r, phi, Q = self._z(cam_x, cam_z)
        x, y, th = self.mu[:3]
        a = th + phi
        m = np.array([x + r * math.cos(a), y + r * math.sin(a)])
        Gp = np.array([[1.0, 0.0, -r * math.sin(a)], [0.0, 1.0, r * math.cos(a)]])
        Gz = np.array([[math.cos(a), -r * math.sin(a)], [math.sin(a), r * math.cos(a)]])
        n = len(self.mu)
        S = np.zeros((n + 2, n + 2))
        S[:n, :n] = self.Sigma
        cross = Gp @ self.Sigma[:3, :]                   # 2 x n
        S[n:, :n] = cross
        S[:n, n:] = cross.T
        S[n:, n:] = Gp @ self.Sigma[:3, :3] @ Gp.T + Gz @ Q @ Gz.T
        self.mu = np.concatenate([self.mu, m])
        self.Sigma = S
        self.idx[name] = n
        self.last = {'name': name, 'nis': 0.0, 'ok': True, 'init': True}
        return 'init'

    def update(self, name, cam_x, cam_z, gate=GATE_2):
        """Range-bearing to landmark `name` (Thrun Table 10.1). cam_x right, cam_z forward (camera frame).
        Unknown landmark -> add it to the state instead (no map)."""
        if name not in self.idx:
            return self.add_landmark(name, cam_x, cam_z)
        r, phi_m, Q = self._z(cam_x, cam_z)
        z = np.array([r, phi_m])
        j = self.idx[name]
        x, y, th = self.mu[:3]
        dx, dy = self.mu[j] - x, self.mu[j + 1] - y
        q = dx * dx + dy * dy
        sq = math.sqrt(q)
        z_hat = np.array([sq, wrap(math.atan2(dy, dx) - th)])
        H = np.zeros((2, len(self.mu)))
        H[:, :3] = [[-dx / sq, -dy / sq, 0.0], [dy / q, -dx / q, -1.0]]         # d z / d robot
        H[:, j:j + 2] = [[dx / sq, dy / sq], [-dy / q, dx / q]]                  # d z / d landmark
        nu = z - z_hat
        nu[1] = wrap(nu[1])
        S = H @ self.Sigma @ H.T + Q
        d2 = float(nu @ np.linalg.solve(S, nu))                                   # Mahalanobis distance^2 (NIS)
        ok = d2 <= gate
        self.last = {'name': name, 'nis': d2, 'ok': ok, 'nu_r': float(nu[0]), 'nu_b': math.degrees(nu[1])}
        self.nupd[name][0 if ok else 1] += 1
        if not ok:
            return False
        K = self.Sigma @ H.T @ np.linalg.inv(S)                                  # Kalman gain
        self.mu = self.mu + K @ nu
        self.mu[2] = wrap(self.mu[2])
        I_KH = np.eye(len(self.mu)) - K @ H
        self.Sigma = I_KH @ self.Sigma @ I_KH.T + K @ Q @ K.T                    # Joseph form (stays symmetric / positive)
        return True

    def lm(self, name):
        j = self.idx[name]
        return float(self.mu[j]), float(self.mu[j + 1])

    def lm_sigma(self, name):
        if name not in self.idx:
            return float('inf')
        j = self.idx[name]
        return float(math.sqrt(self.Sigma[j, j] + self.Sigma[j + 1, j + 1]))

    def sigma_xy(self):
        return float(math.sqrt(self.Sigma[0, 0] + self.Sigma[1, 1]))

    def rel_sigma(self, name):
        """sigma of (pole - drone) = how well the EKF knows where the pole is RELATIVE TO THE DRONE (what matters for not hitting it).
        Var(m - p) = S_mm + S_pp - S_mp - S_pm.  (The absolute sigma can never drop below the drone's own sigma.)"""
        if name not in self.idx:
            return float('inf')
        j = self.idx[name]
        C = self.Sigma[j:j + 2, j:j + 2] + self.Sigma[:2, :2] - self.Sigma[j:j + 2, :2] - self.Sigma[:2, j:j + 2]
        return float(math.sqrt(max(np.trace(C), 0.0)))


def ws_axis(ekf):
    """Course direction u (purple -> green, from the ESTIMATED poles) and its LEFT normal n.
    Before both are known: the start heading (x axis = the drone's nose at the start)."""
    if ekf.known('purple') and ekf.known('green') and ekf.rel_sigma('purple') < 0.20 and ekf.rel_sigma('green') < 0.20:
        d = np.array(ekf.lm('green')) - np.array(ekf.lm('purple'))
        if np.linalg.norm(d) > 0.3:
            u = d / np.linalg.norm(d)
            return u, np.array([-u[1], u[0]])
    return np.array([1.0, 0.0]), np.array([0.0, 1.0])


def ws_waypoint(ekf, i):
    """Waypoint i, recomputed from the CURRENT pole estimates:  wp = anchor + along * u + side * WS_SIDE * n,
    then pushed out to WS_CLEAR from every known pole. Returns (X, Y, look_name, needed) or None if a needed pole is not in the EKF yet."""
    anchor, along, side, look, need = WS_ROUTE[i]
    if not all(ekf.known(n) for n in need):
        return None
    u, n = ws_axis(ekf)
    if anchor == 'mid_bg':
        a = 0.5 * (np.array(ekf.lm('blue')) + np.array(ekf.lm('green')))
    else:
        a = np.array(ekf.lm(anchor))
    wp = a + along * u + side * WS_SIDE * n
    for pole in WS_POLES:
        if ekf.known(pole):
            p = np.array(ekf.lm(pole))
            d = wp - p
            if np.linalg.norm(d) < WS_CLEAR:
                wp = p + (d / max(np.linalg.norm(d), 1e-6)) * WS_CLEAR
    return float(wp[0]), float(wp[1]), look, need


def fly_to(pose, X, Y, look_xy, head=0.0):
    """Same P controller as mission_all_5_v2._wv_fly_to: world error -> body error (rotate by -theta), turn first if |heading error| > 15 deg.
    look_xy None -> hold the heading `head` (rad)."""
    x, y, th = (float(v) for v in pose)
    ex, ey = X - x, Y - y
    e_fwd = math.cos(th) * ex + math.sin(th) * ey
    e_left = -math.sin(th) * ex + math.cos(th) * ey
    fb, lr = WV_K_WP * e_fwd * 100, -WV_K_WP * e_left * 100
    speed = math.hypot(fb, lr)
    if speed > 0 and math.hypot(ex, ey) > WV_WP_TOL / 2 and speed < WV_MIN_WP_RC:
        fb, lr = fb * WV_MIN_WP_RC / speed, lr * WV_MIN_WP_RC / speed
    if abs(e_fwd) > WV_WP_TOL / 3 and 0 < abs(fb) < MIN_AXIS_RC:      # per-axis minimum: below ~8 the Tello does not move on that axis
        fb = math.copysign(MIN_AXIS_RC, fb)
    if abs(e_left) > WV_WP_TOL / 3 and 0 < abs(lr) < MIN_AXIS_RC:
        lr = math.copysign(MIN_AXIS_RC, lr)
    fb, lr = clamp(fb, WV_WP_RC), clamp(lr, WV_WP_RC)
    th_t = math.atan2(look_xy[1] - y, look_xy[0] - x) if look_xy is not None else head
    head_err = math.degrees(wrap(th - th_t))
    yaw = clamp(WV_K_YAW * head_err, WV_YAW_RC)
    if abs(head_err) > WV_TURN_FIRST:
        lr = fb = 0
    return lr, fb, yaw, math.hypot(ex, ey)


class WeaveBrain:
    """The decision part of the EKF weave (shared by the real App and the simulator).
    command(now) -> (lr, fb, yaw_rc, status). status: 'fly' / 'look' / 'search' / 'hover' / 'done' / 'abort: ...'"""

    def __init__(self, pose0, now, log=print):
        self.ekf = SlamEKF(pose0, np.diag([0.05 ** 2, 0.05 ** 2, math.radians(5) ** 2]))
        self.i, self.stable, self.t_look, self.t_unsure = 0, 0, None, None
        self.ready, self.hold = set(), None
        self.log = log
        self.t0 = now

    def observe(self, obs):
        """obs: {id: (cam_x, cam_z)} -> one EKF update per marker (8 and 5 both update 'purple'); first sighting = new landmark."""
        for mid, (cx, cz) in obs.items():
            name = WS_ID2LM.get(mid)
            if name is None or math.hypot(cx, cz) > MAX_RANGE:
                continue
            if self.ekf.update(name, cx, cz) == 'init':
                x, y = self.ekf.lm(name)
                self.log(f'WEAVE-SLAM new landmark {name} (ID{mid}) at ({x:.2f},{y:+.2f}) sigma={self.ekf.rel_sigma(name):.2f}')

    def command(self, now):
        e = self.ekf
        sig = e.sigma_xy()
        if sig > WV_SIGMA_LAND:
            return 0, 0, 0, f'abort: EKF lost (sigma={sig:.2f} m)'
        for pole in WS_POLES:
            if e.known(pole):
                dp = math.hypot(*(np.array(e.lm(pole)) - e.pose[:2]))
                if dp < WS_MIN_POLE_DIST and pole in self.ready:
                    return 0, 0, 0, f'abort: EKF says {dp:.2f} m from the {pole} pole'
        if self.i >= len(WS_ROUTE):
            return 0, 0, 0, 'done'
        for n in WS_POLES:                              # a pole is READY once the EKF has known it well (relative sigma) at least once;
            if e.known(n) and e.rel_sigma(n) < WS_LM_READY:     # after that the drone may lose sight of it (markers face the start)
                self.ready.add(n)
        need = WS_ROUTE[self.i][4]
        missing = [n for n in need if not e.known(n)]
        unsure = [n for n in need if e.known(n) and n not in self.ready]
        if missing or unsure:                           # ACTIVE SENSING: hold the position, turn to the pole (or sweep to find it)
            if self.t_look is None:
                self.t_look, self.hold = now, (float(e.pose[0]), float(e.pose[1]))
            if now - self.t_look > WS_LOOK_S:
                return 0, 0, 0, f'abort: {missing or unsure} not found / not known after {WS_LOOK_S:.0f} s'
            self.stable = 0
            if unsure:
                lr, fb, yaw, _ = fly_to(e.pose, self.hold[0], self.hold[1], e.lm(unsure[0]))
                return lr, fb, yaw, 'look'
            u, _ = ws_axis(e)                           # never seen: sweep the camera +-WS_SWEEP_DEG around the course direction
            k = (now - self.t_look) / WS_SWEEP_PERIOD
            head = math.atan2(u[1], u[0]) + math.radians(WS_SWEEP_DEG) * math.sin(2 * math.pi * k)
            lr, fb, yaw, _ = fly_to(e.pose, self.hold[0], self.hold[1], None, head)
            return lr, fb, yaw, 'search'
        self.t_look = None
        X, Y, look, _ = ws_waypoint(e, self.i)
        u, _ = ws_axis(e)
        look_xy = e.lm(look) if (look is not None and e.known(look)) else None
        # REPULSION: when the EKF puts the drone closer than WS_REPEL_R to a known pole, shift the target away from it
        rx = ry = 0.0
        for pole in WS_POLES:
            if pole in self.ready:
                v = e.pose[:2] - np.array(e.lm(pole))
                dp = float(np.linalg.norm(v))
                if dp < WS_REPEL_R:
                    rx, ry = rx + WS_REPEL_K * (WS_REPEL_R - dp) * v[0] / dp, ry + WS_REPEL_K * (WS_REPEL_R - dp) * v[1] / dp
        dist = math.hypot(X - e.pose[0], Y - e.pose[1])
        lr, fb, yaw, _ = fly_to(e.pose, X + rx, Y + ry, look_xy, math.atan2(u[1], u[0]))
        if sig > WV_SIGMA_HOVER:
            self.t_unsure = self.t_unsure or now
            if now - self.t_unsure > WV_SIGMA_WAIT:
                return 0, 0, 0, f'abort: EKF unsure {WV_SIGMA_WAIT:.0f} s (sigma={sig:.2f} m)'
            return 0, 0, yaw, 'hover'
        self.t_unsure = None
        self.stable = self.stable + 1 if dist < WV_WP_TOL else max(0, self.stable - 2)
        if self.stable >= WV_WP_STABLE:
            self.log(f'WEAVE-SLAM WP {self.i + 1}/{len(WS_ROUTE)} reached at ({e.pose[0]:+.2f},{e.pose[1]:+.2f}) target ({X:+.2f},{Y:+.2f}) '
                     f'sigma={sig:.2f} | poles: ' + ' '.join(f'{n}=({e.lm(n)[0]:.2f},{e.lm(n)[1]:+.2f})+-{e.rel_sigma(n):.2f}'
                                                             for n in WS_POLES if e.known(n)))
            self.i += 1
            self.stable = 0
        return lr, fb, yaw, 'fly'

    def csv_row(self, now, phase):
        e = self.ekf
        row = [round(now - self.t0, 3), phase, self.i, *(round(float(v), 4) for v in e.pose), round(e.sigma_xy(), 4)]
        for n in WS_POLES:
            row += [round(e.lm(n)[0], 4), round(e.lm(n)[1], 4), round(e.rel_sigma(n), 4)] if e.known(n) else ['', '', '']
        L = e.last
        row += [L.get('name', ''), round(L.get('nis', float('nan')), 3), int(L.get('ok', 0))]
        return row

    def csv_head(self):
        h = ['t', 'phase', 'wp', 'x', 'y', 'theta', 'sigma_xy']
        for n in WS_POLES + ('id13',):
            h += [f'{n}_x', f'{n}_y', f'{n}_relsigma']
        return h + ['last_lm', 'last_nis', 'last_ok']


# ============================================================================ 2) 3D EKF for the wall tour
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
    """Generic tour: for each marker in `tour`: target = estimated marker - (WALL_DIST, 0, 0). No per-marker special case."""

    def __init__(self, lvl19, tof_cm, now, tour=WALL_TOUR, log=print):
        cam_z = tof_cm / 100.0 - WALL_TOF_OFF
        f, l, u = lvl19[2], -lvl19[0], -lvl19[1]
        h19 = cam_z + u                                     # ID19 height = camera height + marker "up" offset
        pose0 = [-f, -l, cam_z, 0.0]                        # p = m19 - d  (theta ~ 0 after the ID19 alignment)
        self.ekf = WallEKF(pose0, np.diag([0.03 ** 2, 0.03 ** 2, 0.03 ** 2, math.radians(4) ** 2]), h19)
        self.tour, self.k = list(tour), 0
        self.stable, self.t_leg, self.seen_leg, self.t_arrived, self.t_unsure = 0, now, False, None, None
        self.log, self.t0 = log, now

    def target(self):
        m = self.ekf.marker(self.tour[self.k])
        return np.array([m[0] - WALL_DIST, m[1], m[2]])

    def observe(self, lvl, tof, myaw=None):
        for mid, o in lvl.items():
            if mid == 19 or mid in self.ekf.idx:
                if self.ekf.update_marker(mid, o) and self.k < len(self.tour) and mid == self.tour[self.k]:
                    self.seen_leg = True
        if tof is not None and 20 < tof < 300:
            self.ekf.update_tof(tof)
        if myaw is not None:
            self.ekf.update_yaw(myaw)

    def command(self, now, tof):
        e = self.ekf
        if self.k >= len(self.tour):
            return 0, 0, 0, 0, 'done'
        sig = e.sigma_xy()
        if sig > WALL_SIG_LAND:
            return 0, 0, 0, 0, f'abort: wall EKF lost (sigma={sig:.2f} m)'
        if now - self.t_leg > WALL_LEG_S:
            return 0, 0, 0, 0, f'abort: leg to ID{self.tour[self.k]} timeout {WALL_LEG_S:.0f} s'
        lr, fb, ud, yaw, exy, ez = wall_cmd(e.pose, self.target(), tof)
        if sig > WALL_SIG_HOVER:
            self.t_unsure = self.t_unsure or now
            if now - self.t_unsure > WALL_SIG_WAIT:
                return 0, 0, 0, 0, f'abort: wall EKF unsure {WALL_SIG_WAIT:.0f} s'
            return 0, 0, ud, yaw, 'hover'
        self.t_unsure = None
        arrived = exy < WALL_TOL_XY and ez < WALL_TOL_Z and abs(math.degrees(e.pose[3])) < 5
        self.stable = self.stable + 1 if arrived else 0
        if arrived and not self.seen_leg:                    # the EKF says "here" but the camera has not confirmed it yet
            self.t_arrived = self.t_arrived or now
            if now - self.t_arrived > WALL_UNSEEN_S:
                return 0, 0, 0, 0, f'abort: at the EKF target but ID{self.tour[self.k]} never seen'
            return lr, fb, ud, yaw, 'wait-see'
        if self.stable >= WALL_STABLE:
            mid = self.tour[self.k]
            self.log(f'WALL-EKF leg {self.k + 1}/{len(self.tour)} ID{mid} done: pose=({e.pose[0]:+.2f},{e.pose[1]:+.2f},{e.pose[2]:.2f}) '
                     f'th={math.degrees(e.pose[3]):+.1f} sigma={sig:.2f} | ' +
                     ' '.join(f'ID{m}=({e.marker(m)[1]:+.2f},{e.marker(m)[2]:.2f})±{e.marker_sigma(m):.2f}' for m in e.ids))
            self.k += 1
            self.stable, self.t_leg, self.seen_leg, self.t_arrived = 0, now, False, None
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


# ============================================================================ 3) plug into mission_all_5_v2 (live flight)
def body_speeds(vgx, vgy, yaw_deg):
    """Tello ground-frame speeds (dm/s) -> body forward / left (m/s)  (= mission_all_5_v2._wv_body_speeds)."""
    yw = math.radians(yaw_deg)
    fwd = 0.1 * (vgx * math.cos(yw) + vgy * math.sin(yw))
    right = 0.1 * (-vgx * math.sin(yw) + vgy * math.cos(yw))
    return fwd, -right


def build_app(M, opts):
    """Subclass of mission_all_5.App: only the weave waypoints and the final tour are replaced."""

    class AppEKF(M.App):

        # ---------------- helpers
        def _ekf_csv(self, name, head):
            try:
                base = Path(getattr(self, '_csv').name).parent if getattr(self, '_csv', None) else Path('logs')
            except Exception:
                base = Path('logs')
            f = open(base / f'{name}_{time.strftime("%Y%m%d_%H%M%S")}.csv', 'w', newline='', buffering=1)   # line-buffered: rows survive a landing / crash
            w = csv.writer(f)
            w.writerow(head)
            return f, w

        def _speeds(self, scale):
            try:
                s = self.tele.snapshot()[0] if self.tele else {}
            except Exception:
                s = {}
            vgx, vgy, yaw = s.get('vgx'), s.get('vgy'), s.get('yaw')
            if not all(isinstance(v, (int, float)) for v in (vgx, vgy, yaw)):
                return None
            v_f, v_l = body_speeds(vgx, vgy, yaw)
            return v_f * scale, v_l * scale, yaw

        def _predict(self, ekf, now, scale, key):
            sp = self._speeds(scale)
            if sp is None:
                return
            v_f, v_l, yaw = sp
            t_prev, yaw_prev = getattr(self, key, (None, None))
            if t_prev is not None and now > t_prev:
                dt = now - t_prev
                ekf.predict(v_f, v_l, -wrap(math.radians(yaw - yaw_prev)) / dt, dt)   # Tello yaw is clockwise -> minus
            setattr(self, key, (now, yaw))

        # ---------------- WEAVE (EKF-SLAM)
        def _weave_begin(self, now, chained):
            super()._weave_begin(now, chained)
            self._ws = None
            if opts.weave_mode == 'slam':
                x0, y0, th0 = (float(v) for v in self._wv.mu)
                self._ws = WeaveBrain([x0, y0, th0], now, log=self.ev)
                self._ws_tp = (None, None)
                self._ws_f, self._ws_w = self._ekf_csv('weave_slam', self._ws.csv_head())
                self.ev('WEAVE-SLAM on: NO map - every pole enters the EKF when first seen; waypoints follow the estimated poles; the weave ends past green')

        def _wv_step(self, now, obs):
            ws = getattr(self, '_ws', None)
            if ws is None or self._plant_on or not str(self.phase).startswith('W_'):
                return super()._wv_step(now, obs)
            self._predict(ws.ekf, now, WS_VG_SCALE, '_ws_tp')
            meas = {}
            for i, o in obs.items():
                if i in WS_ID2LM:
                    cx, _, cz = (float(v) for v in o['xyz'])
                    if self._wv_meas.get(i) != (cx, cz):            # skip a repeated (stale) frame
                        self._wv_meas[i] = (cx, cz)
                        meas[i] = (cx, cz)
                        if i not in self._wv_seen:
                            self._wv_seen[i] = (now - self._wv_t0, math.hypot(cx, cz))
            ws.observe(meas)
            x, y, th = ws.ekf.pose                                  # keep the old WvEKF in step (the rest of the file reads it)
            self._wv.mu = np.array([x, y, th])
            self._wv.Sigma = ws.ekf.Sigma[:3, :3].copy()
            try:
                self._ws_w.writerow(ws.csv_row(now, self.phase))
            except Exception:
                pass
            return {i: tuple(float(v) for v in o['xyz']) for i, o in obs.items() if i in WS_ID2LM}

        def _ws_approach(self, now, obs):
            """Flight 22:48:18: ID8 (low purple) was below the image at take-off height, the old search CLIMBED (wrong way)
            and ID5 was in view for 6 s but ignored -> 'ID8 never seen'. Fix: ID5 in view -> go straight to W_CLIMB (it centres
            on ID5 at 0.70 m). Neither ID8 nor ID5 -> back off slowly at constant height (wider view), never climb blindly.
            Returns None when ID8 is in view (the old W_APPROACH handles it)."""
            ids = set(obs)
            if 8 in ids:
                return None
            if 5 in ids:
                self.ev('WEAVE-SLAM: ID5 in view during APPROACH (ID8 not) -> W_CLIMB (centre on ID5)')
                self._wv_seen_once = True
                self._wv_goto('W_CLIMB', now)
                return M.ZERO
            if now - self._phase_t > M.WV_START_WAIT:
                return self._abort('weave-slam: neither ID8 nor ID5 seen')
            return self._slew((0, -10, 0, 0))                       # back off slowly, keep the height

        def _weave_mission(self, now, obs):
            ws = getattr(self, '_ws', None)
            if ws is not None and self.phase == 'W_APPROACH':
                r = self._ws_approach(now, obs)
                if r is not None:
                    return r
            if ws is None or self.phase != 'W_WP':
                return super()._weave_mission(now, obs)            # W_APPROACH / W_CLIMB are visual (marker-relative), W_PLANT... = plant team
            poses = {i: tuple(float(v) for v in o['xyz']) for i, o in obs.items() if i in WS_ID2LM}
            tof = M.valid_alt(self.tele.snapshot()[0].get('tof')) if self.tele else None
            lr, fb, yaw, status = ws.command(now)
            ud = 0
            if ws.i < len(WS_ROUTE):                               # height: hold the marker of the pole we look at at camera height
                look = WS_ROUTE[ws.i][3]
                lid = WS_LOOK_ID.get(look) if look else None
                if lid in poses:
                    ud = M._wv_pcmd(-poses[lid][1], min_rc=M.WV_MIN_UD_RC)
            if status.startswith('abort'):
                return self._abort('weave-slam: ' + status[7:])
            if status == 'done':
                return self._weave_done(now)
            if now - getattr(self, '_ws_logt', 0) > 1.0:
                self._ws_logt = now
                e = ws.ekf
                self.ev(f'WEAVE-SLAM {status} wp={ws.i + 1} pose=({e.pose[0]:+.2f},{e.pose[1]:+.2f},{math.degrees(e.pose[2]):+.0f}) '
                        f'sig={e.sigma_xy():.2f} poles={[n for n in WS_POLES if e.known(n)]} rc=({lr},{fb},{ud},{yaw})')
            if tof is not None and 20 < tof < M.WV_MIN_HEIGHT_CM:
                ud = max(ud, 0)
            return self._slew((lr, fb, ud, yaw))

        def _weave_done(self, now):
            """END of the weave (past green on the right). No plant here (another team member makes the plant part EKF).
            HAND-OFF for the combined mission: replace the body of this function with the call to the plant code.
            Hand-off data: self._ws.ekf.pose (x, y, theta in the weave frame = drone start pose) and the poles self._ws.ekf.lm(name)."""
            e = self._ws.ekf
            self.ev(f'WEAVE-SLAM DONE: pose=({e.pose[0]:+.2f},{e.pose[1]:+.2f},{math.degrees(e.pose[2]):+.0f}deg) sigma={e.sigma_xy():.2f} | '
                    + ' '.join(f'{n}=({e.lm(n)[0]:.2f},{e.lm(n)[1]:+.2f})+-{e.lm_sigma(n):.2f}' for n in WS_POLES if e.known(n))
                    + f' | updates ok/rejected={e.nupd}')
            try:
                self._ws_f.close()
            except Exception:
                pass
            self.cmd.request_land('weave done (EKF-SLAM)')
            return M.ZERO

        # ---------------- FINAL TOUR (wall EKF)
        def _pl_final_goto(self, name, now):
            if name != 'P_F23' or opts.tour_mode != 'ekf':
                return super()._pl_final_goto(name, now)
            lvl = self._pl_level(getattr(self, '_pl_obs', None) or {})
            tof = M.valid_alt(self.tele.snapshot()[0].get('tof')) if self.tele else None
            if 19 not in lvl or tof is None:
                self.ev('WALL-EKF: no ID19 / ToF at the start -> old label tour')
                return super()._pl_final_goto(name, now)
            tour = list(WALL_TOUR) + ([self.cfg.land_at] if self.cfg.land_at != 19 else [])
            self._wb = WallBrain(lvl[19], tof, now, tour=tour, log=self.ev)
            self._wb_tp = (None, None)
            self._wb_f, self._wb_w = self._ekf_csv('wall_ekf', self._wb.csv_head())
            e = self._wb.ekf
            self.ev(f'WALL-EKF start: pose=({e.pose[0]:+.2f},{e.pose[1]:+.2f},{e.pose[2]:.2f}) ID19 height {e.h19:.2f} m, tour {tour}')
            self._wv_stable = 0
            self._wv_goto('P_FEKF', now)

        def _plant_mission(self, now, obs):
            if self.phase != 'P_FEKF':
                return super()._plant_mission(now, obs)
            if self._pl_end:
                return M.ZERO
            self._pl_obs = obs
            wb = self._wb
            lvl = {i: o for i, o in self._pl_level(obs).items() if i == 19 or i in wb.ekf.idx}
            tof = M.valid_alt(self.tele.snapshot()[0].get('tof')) if self.tele else None
            self._predict(wb.ekf, now, WALL_VG_SCALE, '_wb_tp')
            myaw = None
            if self.cfg.marker_yaw and lvl:
                try:
                    myaw = self._pl_myaw(min(lvl, key=lambda i: abs(lvl[i][0])))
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
                return self._pl_finish(now, f'wall-EKF tour done ({wb.tour})')
            if now - self._pl_log_t > 0.8:
                self._pl_log_t = now
                e = wb.ekf
                t = wb.target()
                self.ev(f'WALL-EKF {status} ID{wb.tour[min(wb.k, len(wb.tour) - 1)]} pose=({e.pose[0]:+.2f},{e.pose[1]:+.2f},{e.pose[2]:.2f}) '
                        f'target=({t[0]:+.2f},{t[1]:+.2f},{t[2]:.2f}) sig={e.sigma_xy():.2f} seen={sorted(lvl)} tof={tof} rc=({lr},{fb},{ud},{yaw})')
            return self._slew((lr, fb, ud, yaw))

    return AppEKF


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


# ============================================================================ 4) offline simulator (no drone)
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


SIM_COURSE = {'purple': (0.75, 0.0), 'blue': (1.60, 0.0), 'green': (2.11, 0.0), 'plant': (3.90, -0.10)}   # simulator only: the TRUE course before shifts (= old WV_MAP)


def sim_weave(shift, mode, seed=0, verbose=False):
    """Fly WP route around TRUE poles = prior + shift. mode 'slam' (this file) or 'fixed' (old: WvEKF + fixed map + fixed waypoints)."""
    rng = np.random.default_rng(seed)
    true = {k: (v[0] + shift.get(k, (0, 0))[0], v[1] + shift.get(k, (0, 0))[1]) for k, v in SIM_COURSE.items()}
    hz = {8: 0.95, 5: 1.50, 6: 1.45, 7: 1.45, 13: 1.40}
    lmk = {8: 'purple', 5: 'purple', 6: 'blue', 7: 'green', 13: 'plant'}
    # start as after W_CLIMB: centred 0.70 m in front of purple ID5 (the real purple pole), at ID5 height
    d = SimDrone(true['purple'][0] - 0.70, true['purple'][1], 1.50, 0.0, rng)
    # both modes start like the real chained weave: centred 0.70 m in front of ID5 -> EKF pose (0.05, 0, 0), purple prior at 0.75
    est0 = [SIM_COURSE['purple'][0] - 0.70, 0.0, 0.0]
    off = np.array([true['purple'][0] - 0.70, true['purple'][1]]) - np.array(est0[:2])     # EKF frame -> sim truth (only for scoring)
    if mode == 'slam':
        brain = WeaveBrain(est0, 0.0, log=(print if verbose else (lambda m: None)))
    old = None
    if mode == 'fixed':
        old = {'mu': np.array(est0, float), 'S': np.diag([0.05 ** 2, 0.05 ** 2, math.radians(5) ** 2])}
        wv_map = {8: SIM_COURSE['purple'], 5: SIM_COURSE['purple'], 6: SIM_COURSE['blue'], 7: SIM_COURSE['green'], 13: SIM_COURSE['plant']}   # the OLD fixed map
        old_wps = [(0.45, -0.40, 5), (1.10, -0.40, 6), (1.25, 0.40, 6), (1.85, 0.40, 7), (1.85, -0.40, 13), (2.45, -0.40, 13)]
        wi, stable = 0, 0
    dt, t, yaw_prev = 0.05, 0.0, None
    min_d = {k: 9.0 for k in ('purple', 'blue', 'green')}
    side = {}
    prev_xy = d.p[:2].copy()
    result = 'timeout'
    while t < 90:
        vgx, vgy, yaw = d.tele()
        v_f, v_l = body_speeds(vgx, vgy, yaw)
        w = 0.0 if yaw_prev is None else -wrap(math.radians(yaw - yaw_prev)) / dt
        yaw_prev = yaw
        obs = {}
        for mid, name in lmk.items():
            o = sim_see(d, (true[name][0], true[name][1], hz[mid]), np.array([-1.0, 0.0]), rng)
            if o is not None:
                obs[mid] = (o[0], o[2])
        if mode == 'slam':
            brain.ekf.predict(v_f * WS_VG_SCALE, v_l * WS_VG_SCALE, w, dt)
            brain.observe(obs)
            lr, fb, yr, st = brain.command(t)
            if st.startswith('abort'):
                result = st
                break
            if st == 'done':
                result = 'done'
                break
        else:
            ek = M_WvEKF(old['mu'], old['S'])
            ek.predict(v_f, v_l, w, dt)
            for mid, (cx, cz) in obs.items():
                ek.update(cx, cz, wv_map[mid])
            old['mu'], old['S'] = ek.mu, ek.Sigma
            X, Y, look = old_wps[wi]
            lr, fb, yr, dist = fly_to(ek.mu, X, Y, wv_map[look])
            stable = stable + 1 if dist < WV_WP_TOL else max(0, stable - 2)
            if stable >= WV_WP_STABLE:
                wi, stable = wi + 1, 0
                if wi >= len(old_wps):
                    result = 'done'
                    break
        d.step(lr, fb, 0, yr, dt)
        for k in min_d:
            min_d[k] = min(min_d[k], float(np.hypot(*(d.p[:2] - np.array(true[k])))))
            px = true[k][0]
            if (prev_xy[0] - px) * (d.p[0] - px) <= 0 and k not in side:          # crossing the pole's x line
                side[k] = 'L' if d.p[1] > true[k][1] else 'R'
        prev_xy = d.p[:2].copy()
        t += dt
    ok_sides = side.get('purple') == 'R' and side.get('blue') == 'L' and side.get('green') == 'R'
    est_err = None
    if mode == 'slam':
        est_err = {k: float(np.hypot(*(np.array(brain.ekf.lm(k)) + off - np.array(true[k])))) for k in WS_POLES}
    return {'result': result, 'time': round(t, 1), 'min_dist': {k: round(v, 2) for k, v in min_d.items()}, 'sides': side,
            'sides_ok': ok_sides, 'pole_est_err': est_err}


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


M_WvEKF = None


def run_sim(which, runs, verbose):
    global M_WvEKF

    class _OldWvEKF:                       # = mission_all_5.WvEKF (copied so the simulator needs no cv2 / djitellopy)
        def __init__(self, mu, S):
            self.mu, self.Sigma = np.array(mu, float), np.array(S, float)

        def predict(self, v_f, v_l, w, dt):
            x, y, th = self.mu
            c, s = math.cos(th), math.sin(th)
            self.mu = np.array([x + (v_f * c - v_l * s) * dt, y + (v_f * s + v_l * c) * dt, wrap(th + w * dt)])
            G = np.array([[1, 0, -(v_f * s + v_l * c) * dt], [0, 1, (v_f * c - v_l * s) * dt], [0, 0, 1]])
            self.Sigma = G @ self.Sigma @ G.T + np.diag([WV_Q_XY ** 2 * dt, WV_Q_XY ** 2 * dt, WV_Q_TH ** 2 * dt])

        def update(self, cx, cz, lm):
            r = math.hypot(cx, cz)
            z = np.array([r, math.atan2(-cx, cz)])
            dx, dy = lm[0] - self.mu[0], lm[1] - self.mu[1]
            q = dx * dx + dy * dy
            zh = np.array([math.sqrt(q), wrap(math.atan2(dy, dx) - self.mu[2])])
            H = np.array([[-dx / math.sqrt(q), -dy / math.sqrt(q), 0], [dy / q, -dx / q, -1]])
            Q = np.diag([(SIG_R0 + SIG_R1 * r) ** 2, SIG_PHI ** 2])
            S = H @ self.Sigma @ H.T + Q
            nu = z - zh
            nu[1] = wrap(nu[1])
            if float(nu @ np.linalg.solve(S, nu)) > GATE_2:
                return False
            K = self.Sigma @ H.T @ np.linalg.inv(S)
            self.mu = self.mu + K @ nu
            self.mu[2] = wrap(self.mu[2])
            self.Sigma = (np.eye(3) - K @ H) @ self.Sigma
            return True
    M_WvEKF = _OldWvEKF
    weave_cases = {
        'map as measured': {},
        'blue 0.15 m back (towards purple)': {'blue': (-0.15, 0.0)},
        'green 0.20 fwd, 0.10 left': {'green': (0.20, 0.10)},
        'purple 0.15 right, blue 0.15 left': {'purple': (0.0, -0.15), 'blue': (0.0, 0.15)},
        'purple 0.25 fwd (closer to blue)': {'purple': (0.25, 0.0)},
        'all moved (purple +.15, blue +.10/+.10, green +.25/-.10)': {'purple': (0.15, 0.0), 'blue': (0.10, 0.10), 'green': (0.25, -0.10)},
    }
    wall_cases = {
        'wall as measured': {},
        '23 at 0.58 m, 39 at 0.45 m': {23: (0, 0.08, 0), 39: (0, 0, -0.05)},
        '23 at 0.42 m, 39 at 0.58 m, 23 4 cm low': {23: (0, -0.08, -0.04), 39: (0, 0, 0.08)},
    }
    if which in ('weave', 'both'):
        print('\n=== WEAVE: old fixed waypoints vs EKF-SLAM  (runs per case: %d) ===' % runs)
        print(f'{"case":56s} {"mode":6s} {"done":>5s} {"sides ok":>9s} {"min pole dist (m) P/B/G":>24s} {"pole est. err (cm)":>20s} {"time":>6s}')
        for name, sh in weave_cases.items():
            for mode in ('fixed', 'slam'):
                res = [sim_weave(sh, mode, seed=s, verbose=verbose and s == 0) for s in range(runs)]
                done = sum(r['result'] == 'done' for r in res)
                sides = sum(r['sides_ok'] for r in res)
                md = [min(r['min_dist'][k] for r in res) for k in ('purple', 'blue', 'green')]
                ee = '-' if mode == 'fixed' else '%.0f' % (100 * max(max(v for k, v in r['pole_est_err'].items() if k != 'plant') for r in res))
                tt = np.mean([r['time'] for r in res])
                print(f'{name:56s} {mode:6s} {done:>3d}/{runs:<1d} {sides:>6d}/{runs:<2d} {md[0]:>10.2f}/{md[1]:.2f}/{md[2]:.2f} {ee:>20s} {tt:>6.1f}')
                bad = [r['result'] for r in res if r['result'] != 'done']
                if bad:
                    print(f'{"":56s}        -> {bad[0]}')
    if which in ('wall', 'both'):
        print('\n=== WALL TOUR: old label moves vs wall EKF  (runs per case: %d) ===' % runs)
        print(f'{"case":44s} {"mode":7s} {"done":>6s} {"worst stop error (cm)":>22s} {"time":>6s}')
        for name, sh in wall_cases.items():
            for mode in ('labels', 'ekf'):
                res = [sim_wall(sh, mode, seed=s, verbose=verbose and s == 0) for s in range(runs)]
                done = sum(r['result'] == 'done' for r in res)
                worst = max([max(r['stop_err_cm']) for r in res if r['stop_err_cm']] or [float('nan')])
                tt = np.mean([r['time'] for r in res])
                print(f'{name:44s} {mode:7s} {done:>3d}/{runs:<2d} {worst:>22.1f} {tt:>6.1f}')
                bad = [r['result'] for r in res if r['result'] != 'done']
                if bad:
                    print(f'{"":44s}         -> {bad[0]}')


# ============================================================================ 5) main
def main():
    ap = argparse.ArgumentParser(add_help=False)
    ap.add_argument('--weave-mode', choices=('slam', 'fixed'), default='slam', help='slam = this file (poles in the EKF); fixed = old WV_WAYPOINTS')
    ap.add_argument('--tour-mode', choices=('ekf', 'labels'), default='ekf', help='ekf = wall EKF tour; labels = old hard-coded tour')
    ap.add_argument('--sim', choices=('weave', 'wall', 'both'), default=None, help='offline simulation only (no drone)')
    ap.add_argument('--sim-runs', type=int, default=10)
    ap.add_argument('--sim-verbose', action='store_true')
    opts, rest = ap.parse_known_args()
    if not any(a == '--start-at' or a.startswith('--start-at=') for a in rest):
        rest += ['--start-at', 'weave']            # default for this file (also for the VS Code Run button): weave test, not the whole mission
    if opts.sim:
        run_sim(opts.sim, opts.sim_runs, opts.sim_verbose)
        return
    # run from the folder of THIS file, so tello_calibration.npz / the YAML / mission_all_5_v2.py are found
    # even when VS Code starts Python from drone-competition/ (logs/ is then also created in DRONE_CHALLENGE/)
    here = Path(__file__).resolve().parent
    os.chdir(here)
    sys.path.insert(0, str(here))
    try:
        M = importlib.import_module('mission_all_5_v2')
    except ModuleNotFoundError:
        sys.exit('weave_ekf.py: put it in the same folder as mission_all_5_v2.py')
    M.App = install_loop_timer(M, build_app(M, opts))            # run_live / run_video create App(...) -> they now create the EKF version
    sys.argv = [sys.argv[0]] + rest
    print(f'weave_ekf: using mission_all_5_v2.py, weave={opts.weave_mode}, tour={opts.tour_mode}')
    M.main()


if __name__ == '__main__':
    main()