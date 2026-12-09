"""Driver lengan myCobot 280 untuk executor kontrak myAGV: pose bernama STOW / RIGHT / LEFT.

Sudut sendi tiap pose (derajat, urutan J1..J6) adalah parameter yang WAJIB dikalibrasi
di lokasi, lalu dibekukan selama eksperimen:

  STOW  : lengan aman saat basis bergerak (tidak menonjol dari tapak robot)
  RIGHT : kamera menghadap tegak lurus ke kanan robot, ke tengah area kanan
  LEFT  : cermin RIGHT ke kiri

Nilai bawaan diturunkan dari pose pindai repo ini (J2 -25°, J3 -15°, J4 = -45° - J2 - J3)
dengan J1 diputar ±90°. Arah tanda J1 bergantung pemasangan lengan di myAGV: bila kamera
menghadap sisi yang salah, tukar tanda J1 pada RIGHT/LEFT.
"""

import time
from typing import Dict, List, Optional

from mycobot_280_pi_scanner.agv_executor_core import ArmDriverBase

DEFAULT_POSES: Dict[str, List[float]] = {
    'STOW': [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    'RIGHT': [-90.0, -25.0, -15.0, -5.0, 0.0, 0.0],
    'LEFT': [90.0, -25.0, -15.0, -5.0, 0.0, 0.0],
}


class _SettleMixin:
    def _init_settle(self, settle_s: float):
        self.settle_s = settle_s
        self.target_name = 'STOW'
        self.pose_name = 'STOW'
        self._in_tol_since: Optional[float] = 0.0
        self._settled = True

    def _track(self, in_tol: bool, now: float):
        if in_tol:
            if self._in_tol_since is None:
                self._in_tol_since = now
            if now - self._in_tol_since >= self.settle_s:
                self._settled = True
                self.pose_name = self.target_name
        else:
            self._in_tol_since = None
            self._settled = False

    def settled(self) -> bool:
        return self._settled


class SimArm(_SettleMixin, ArmDriverBase):
    """Lengan simulasi: interpolasi linear selama move_time_s, lalu redam settle_s."""

    def __init__(self, poses: Dict[str, List[float]] = None, move_time_s: float = 2.0,
                 settle_s: float = 1.0):
        self.poses = dict(poses or DEFAULT_POSES)
        self.move_time = move_time_s
        self.angles = list(self.poses['STOW'])
        self._from = list(self.angles)
        self._t0 = 0.0
        self._init_settle(settle_s)

    def command(self, pose_name: str, now: float) -> None:
        self.target_name = pose_name
        self._from = list(self.angles)
        self._t0 = now
        self._settled = False
        self._in_tol_since = None
        self.pose_name = 'MOVING' if pose_name != self.pose_name else pose_name

    def update(self, now: float) -> None:
        target = self.poses[self.target_name]
        a = min(1.0, (now - self._t0) / max(self.move_time, 1e-6))
        self.angles = [f + a * (t - f) for f, t in zip(self._from, target)]
        if not self._settled:
            self._track(a >= 1.0, now)


class MyCobotArm(_SettleMixin, ArmDriverBase):
    """Lengan nyata via pymycobot: send_angles lalu pantau get_angles sampai dalam toleransi."""

    def __init__(self, mc, poses: Dict[str, List[float]] = None, speed: int = 35,
                 tol_deg: float = 3.0, settle_s: float = 1.0, poll_period_s: float = 0.1,
                 resend_period_s: float = 2.0):
        self.mc = mc
        self.poses = dict(poses or DEFAULT_POSES)
        self.speed = max(1, min(100, int(speed)))
        self.tol = tol_deg
        self.poll = poll_period_s
        self.resend = resend_period_s
        self.angles = [0.0] * 6
        self._last_poll = 0.0
        self._last_send = 0.0
        self._fail = False
        self.responsive = True
        self._init_settle(settle_s)
        self._settled = False
        self.command('STOW', time.time())

    def command(self, pose_name: str, now: float) -> None:
        self.target_name = pose_name
        self._settled = False
        self._in_tol_since = None
        self.pose_name = 'MOVING'
        self._send(now)

    def _send(self, now: float):
        self._last_send = now
        try:
            self.mc.send_angles([round(a, 2) for a in self.poses[self.target_name]], self.speed)
        except Exception:
            self.responsive = False

    def update(self, now: float) -> None:
        if now - self._last_poll < self.poll:
            return
        self._last_poll = now
        try:
            res = self.mc.get_angles()
        except Exception:
            res = None
        if not (isinstance(res, list) and len(res) == 6):
            self.responsive = False
            return
        self.responsive = True
        self.angles = [float(a) for a in res]
        target = self.poses[self.target_name]
        in_tol = max(abs(a - t) for a, t in zip(self.angles, target)) <= self.tol
        if not in_tol and not self._settled and now - self._last_send >= self.resend:
            self._send(now)   # servo kadang melewatkan perintah; kirim ulang target yang sama
        self._track(in_tol, now)

    def failed(self) -> bool:
        return self._fail
