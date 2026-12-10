"""Driver basis myAGV untuk gerak LURUS sepanjang lorong (sumbu x).

Dua implementasi:
  * SimBase      — integrasi kecepatan konstan (uji tanpa robot).
  * OdomLineBase — pengendali P di atas /odom + /cmd_vel standar driver myAGV.
                   Posisi dihitung dalam bingkai lorong yang di-nol-kan di HOME:
                     x        = jarak sepanjang lorong dari HOME (+ maju)
                     lateral  = simpangan tegak lurus garis (+ kiri)
                     heading  = simpangan arah dari sumbu lorong (derajat)
                   myAGV beroda mecanum, jadi simpangan lateral dikoreksi dengan
                   kecepatan samping (linear.y) tanpa memutar badan.
"""

import math
from typing import Optional, Tuple

from mycobot_280_pi_scanner.agv_executor_core import BaseDriverBase


class SimBase(BaseDriverBase):
    def __init__(self, tol_m: float = 0.03, lateral_noise_m: float = 0.0):
        self.x = 0.0
        self.lateral = 0.0
        self.heading_deg = 0.0
        self.tol = tol_m
        self.noise = lateral_noise_m
        self.target: Optional[float] = None
        self.speed = 0.0
        self._t = None
        self.obstacle = False

    def start(self, target_x, max_speed, now):
        self.target, self.speed, self._t = target_x, max_speed, now

    def stop(self):
        self.target = None

    def zero_here(self):
        self.x, self.lateral, self.heading_deg = 0.0, 0.0, 0.0

    def update(self, now):
        if self.target is None or self.obstacle:
            self._t = now
            return
        dt = now - (self._t if self._t is not None else now)
        self._t = now
        err = self.target - self.x
        step = math.copysign(min(abs(err), self.speed * dt), err)
        self.x += step
        self.lateral = self.noise

    def arrived(self):
        return self.target is not None and abs(self.target - self.x) <= self.tol

    def moving(self):
        return self.target is not None and not self.arrived()

    def blocked(self):
        return self.obstacle


def yaw_from_quaternion(qx, qy, qz, qw) -> float:
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


class OdomLineBase(BaseDriverBase):
    """Pengendali gerak lurus. Node ROS memanggil on_odom() dan mengirim keluaran cmd() ke /cmd_vel."""

    def __init__(self, tol_m=0.03, kp_x=1.2, kp_y=1.5, kp_yaw=2.0, min_speed=0.03,
                 max_lateral_speed=0.05, max_yaw_rate=0.3, accel=0.2, use_strafe=True):
        self.tol = tol_m
        self.kp_x, self.kp_y, self.kp_yaw = kp_x, kp_y, kp_yaw
        self.min_speed = min_speed
        self.max_vy, self.max_wz = max_lateral_speed, max_yaw_rate
        self.accel = accel
        self.use_strafe = use_strafe
        self.origin: Optional[Tuple[float, float, float]] = None
        self._raw: Optional[Tuple[float, float, float]] = None
        self.x = self.lateral = self.heading_deg = 0.0
        self.target: Optional[float] = None
        self.max_speed = 0.15
        self.v_cmd = 0.0
        self._last = None
        self.obstacle = False
        self._out = (0.0, 0.0, 0.0)

    def reset_origin(self, ox, oy, oyaw):
        """Panggil saat robot berada di HOME menghadap maju."""
        self.origin = (ox, oy, oyaw)

    def zero_here(self):
        if self._raw is not None:
            self.reset_origin(*self._raw)
            self.on_odom(*self._raw)

    def on_odom(self, px, py, yaw):
        self._raw = (px, py, yaw)
        if self.origin is None:
            self.reset_origin(px, py, yaw)
        ox, oy, oyaw = self.origin
        dx, dy = px - ox, py - oy
        c, s = math.cos(oyaw), math.sin(oyaw)
        self.x = c * dx + s * dy
        self.lateral = -s * dx + c * dy
        h = yaw - oyaw
        self.heading_deg = math.degrees(math.atan2(math.sin(h), math.cos(h)))

    def start(self, target_x, max_speed, now):
        self.target, self.max_speed, self._last = target_x, max_speed, now

    def stop(self):
        self.target = None
        self.v_cmd = 0.0
        self._out = (0.0, 0.0, 0.0)

    def update(self, now):
        if self.target is None:
            self._out = (0.0, 0.0, 0.0)
            return
        dt = 0.0 if self._last is None else max(0.0, now - self._last)
        self._last = now
        err = self.target - self.x
        if abs(err) <= self.tol or self.obstacle:
            self.v_cmd = 0.0
            self._out = (0.0, 0.0, 0.0)
            return
        v_des = max(self.min_speed, min(self.max_speed, self.kp_x * abs(err)))
        v_des = math.copysign(v_des, err)
        dv = self.accel * dt
        self.v_cmd += max(-dv, min(dv, v_des - self.v_cmd))
        # koreksi dibalik saat mundur supaya tetap menuju garis
        vy = max(-self.max_vy, min(self.max_vy, -self.kp_y * self.lateral)) if self.use_strafe else 0.0
        wz = max(-self.max_wz, min(self.max_wz, -self.kp_yaw * math.radians(self.heading_deg)))
        # perintah dalam bingkai badan robot: putar dari bingkai lorong sebesar heading
        h = math.radians(self.heading_deg)
        vx_b = math.cos(h) * self.v_cmd + math.sin(h) * vy
        vy_b = -math.sin(h) * self.v_cmd + math.cos(h) * vy
        self._out = (vx_b, vy_b, wz)

    def cmd(self) -> Tuple[float, float, float]:
        return self._out

    def arrived(self):
        return self.target is not None and abs(self.target - self.x) <= self.tol

    def moving(self):
        return self.target is not None and not self.arrived()

    def blocked(self):
        return self.obstacle
