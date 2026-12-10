"""Uji inti executor myAGV (tanpa ROS/hardware): pola lorong lurus S12/S34, interlock, idempotensi.

Robot TIDAK kembali ke titik awal setelah misi: operator memindahkannya sendiri sebelum tiap run.

Jalankan: python3 -m pytest tests/test_agv_executor.py
"""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from mycobot_280_pi_scanner.agv_executor_core import MissionExecutor  # noqa: E402
from mycobot_280_pi_scanner.arm_driver import SimArm  # noqa: E402
from mycobot_280_pi_scanner.base_driver import OdomLineBase, SimBase  # noqa: E402

AREAS = {1: (1.20, 'RIGHT'), 2: (1.20, 'LEFT'), 3: (2.70, 'RIGHT'), 4: (2.70, 'LEFT'), 0: (0.0, 'STOW')}


class Rig:
    def __init__(self, **kw):
        self.fb = []
        self.base = SimBase()
        self.arm = SimArm(move_time_s=1.0, settle_s=1.0)
        self.exe = MissionExecutor(self.arm, self.base, self.fb.append, **kw)
        self.t = 0.0

    def run(self, seconds, dt=0.05):
        for _ in range(int(seconds / dt)):
            self.t += dt
            self.exe.step(self.t)

    def goal(self, area, seq, m_id='M1', speed=0.5, reset_origin=None):
        x, side = AREAS[area]
        body = {'m_id': m_id, 'area_id': area, 'seq': seq, 'target_x_m': x,
                'arm_side': side, 'max_speed_mps': speed, 'nav_timeout_s': 30}
        if reset_origin is not None:
            body['reset_origin'] = reset_origin
        self.exe.on_goal(body, self.t)

    def done(self, seq, m_id='M1'):
        self.exe.on_area_done({'m_id': m_id, 'seq': seq}, self.t)

    def states(self, seq):
        return [f['state'] for f in self.fb if f['seq'] == seq and f['state'] != 'MOVING']


def full_area(r, area, seq):
    r.goal(area, seq)
    r.run(10)
    assert r.exe.state == 'SCAN_READY', r.states(seq)
    r.done(seq)
    r.run(5)
    assert r.exe.state == 'DONE'


def test_aisle_pattern_right_left_forward():
    r = Rig()
    for seq, area in enumerate((1, 2, 3, 4), 1):
        full_area(r, area, seq)
    r.run(15)                                    # tidak ada goal kembali: robot diam di S34
    arrived = [(f['area_id'], f['moved'], round(f['x_m'], 1)) for f in r.fb if f['state'] == 'ARRIVED']
    assert all(abs(f['dist_m']) <= 0.03 for f in r.fb if f['state'] == 'ARRIVED')
    assert arrived == [(1, True, 1.2), (2, False, 1.2), (3, True, 2.7), (4, False, 2.7)]
    scans = [(f['area_id'], f['arm_pose']) for f in r.fb if f['state'] == 'SCAN_READY']
    assert scans == [(1, 'RIGHT'), (2, 'LEFT'), (3, 'RIGHT'), (4, 'LEFT')]
    assert r.states(1) == ['ACCEPTED', 'ARRIVED', 'ARM_MOVING', 'SCAN_READY', 'ARM_STOWING', 'DONE']
    assert r.exe.state == 'DONE' and r.arm.pose_name == 'STOW'
    assert abs(r.base.x - 2.7) <= 0.03 and not r.base.moving()


def test_scan_ready_only_after_arm_settled():
    r = Rig()
    r.goal(1, 1)
    r.run(10)
    ready = [f for f in r.fb if f['state'] == 'SCAN_READY'][0]
    arm_cmd = [f for f in r.fb if f['state'] == 'ARM_MOVING'][0]
    assert (ready['stamp_ms'] - arm_cmd['stamp_ms']) / 1000.0 >= 2.0 - 1e-6   # 1 s gerak + 1 s redam


def test_interlock_stows_before_moving():
    r = Rig()
    r.goal(1, 1)
    r.run(10)                        # lengan di RIGHT, tanpa area_done
    moving_with_arm_out = []
    r.goal(3, 2)                     # goal baru m_id sama -> harus STOW dulu
    for _ in range(300):
        r.t += 0.05
        r.exe.step(r.t)
        if r.base.moving() and r.arm.pose_name != 'STOW':
            moving_with_arm_out.append(r.t)
    assert not moving_with_arm_out
    assert r.states(2)[:3] == ['ACCEPTED', 'ARM_STOWING', 'MOVING'] or r.states(2)[:2] == ['ACCEPTED', 'ARM_STOWING']
    assert r.exe.state == 'SCAN_READY' and abs(r.base.x - 2.7) <= 0.03


def test_duplicate_and_busy():
    r = Rig()
    r.goal(1, 1)
    r.goal(1, 1)                     # sama persis
    assert r.fb[-1]['state'] == 'DUPLICATE'
    r.goal(2, 1, m_id='M2')          # misi lain saat sibuk
    assert r.fb[-1]['state'] == 'BUSY'
    r.run(10)
    assert r.exe.goal['m_id'] == 'M1' and r.exe.state == 'SCAN_READY'
    assert sum(1 for f in r.fb if f['state'] == 'ARRIVED') == 1


def test_invalid_goal_and_timeouts():
    r = Rig(area_done_timeout_s=3.0)
    r.exe.on_goal({'m_id': 'M1', 'area_id': 9, 'seq': 1, 'target_x_m': 99.0, 'arm_side': 'UP'}, 0.0)
    assert r.fb[-1]['state'] == 'FAILED' and r.fb[-1]['err_code'] == 50
    r.goal(1, 2)
    r.run(10)
    assert r.fb[-1]['err_code'] == 21                    # area_done tidak datang
    r.run(3)
    assert r.arm.pose_name == 'STOW'


def test_obstacle_fails_with_code_10_and_cancel():
    r = Rig()
    r.base.obstacle = True
    r.goal(3, 1, speed=0.1)
    r.run(7)
    assert r.fb[-1]['state'] == 'FAILED' and r.fb[-1]['err_code'] == 10
    r.base.obstacle = False
    r.goal(1, 2)
    r.run(1)
    r.exe.on_cancel({'m_id': 'M1', 'reason': 'ABORT'}, r.t)
    assert r.fb[-1]['state'] == 'CANCELLED' and not r.base.moving()


def test_odom_line_controller_drives_straight_with_drift():
    """Basis mecanum tiruan dengan drift kanan & yaw: pengendali harus tiba lurus dalam toleransi."""
    b = OdomLineBase()
    px = py = yaw = 0.0
    b.on_odom(px, py, yaw)
    b.start(2.7, 0.15, 0.0)
    t, dt = 0.0, 0.05
    max_lat = 0.0
    while not b.arrived() and t < 60:
        t += dt
        b.update(t)
        vx, vy, wz = b.cmd()
        vy_drift = -0.01                        # roda selip ke kanan 1 cm/s
        yaw += (wz + 0.02) * dt                 # bias yaw 0,02 rad/s
        px += (math.cos(yaw) * vx - math.sin(yaw) * (vy + vy_drift)) * dt
        py += (math.sin(yaw) * vx + math.cos(yaw) * (vy + vy_drift)) * dt
        b.on_odom(px, py, yaw)
        max_lat = max(max_lat, abs(b.lateral))
    assert b.arrived(), (t, b.x)
    assert abs(b.lateral) <= 0.05 and abs(b.heading_deg) <= 3.0
    assert max_lat <= 0.05
    # mundur ke HOME
    b.start(0.0, 0.10, t)
    while not b.arrived() and t < 120:
        t += dt
        b.update(t)
        vx, vy, wz = b.cmd()
        yaw += wz * dt
        px += (math.cos(yaw) * vx - math.sin(yaw) * vy) * dt
        py += (math.sin(yaw) * vx + math.cos(yaw) * vy) * dt
        b.on_odom(px, py, yaw)
    assert b.arrived() and abs(b.x) <= 0.03


def test_first_goal_resets_origin_where_operator_placed_robot():
    """Run berikutnya: robot diletakkan manual di titik awal; goal pertama membawa reset_origin."""
    r = Rig()
    for seq, area in enumerate((1, 2, 3, 4), 1):
        full_area(r, area, seq)
    assert abs(r.base.x - 2.7) <= 0.03
    r.base.x = 2.7 + 0.35        # operator mengangkat robot; odometri masih membaca posisi lama
    r.goal(1, 1, m_id='M2', reset_origin=True)
    r.run(10)
    assert r.exe.origin_resets == 1
    arrived = [f for f in r.fb if f['state'] == 'ARRIVED' and f['m_id'] == 'M2'][0]
    assert arrived['moved'] and abs(arrived['x_m'] - 1.2) <= 0.03     # 1,20 m dari titik letak baru


def test_reset_origin_ignored_while_busy():
    r = Rig()
    r.goal(1, 1, reset_origin=True)
    r.run(10)
    x_before = r.base.x
    r.goal(3, 2, reset_origin=True)          # m_id sama, saat sibuk: bingkai tidak boleh digeser
    assert r.exe.origin_resets == 1 and r.base.x == x_before


def test_odom_zero_here_uses_latest_pose():
    b = OdomLineBase()
    b.on_odom(0.0, 0.0, 0.0)
    b.on_odom(3.0, 0.4, 0.5)                  # robot dipindah tangan ke tempat lain
    b.zero_here()
    assert (round(b.x, 6), round(b.lateral, 6), round(b.heading_deg, 6)) == (0.0, 0.0, 0.0)
    b.on_odom(3.0 + math.cos(0.5), 0.4 + math.sin(0.5), 0.5)   # maju 1 m searah hadap baru
    assert abs(b.x - 1.0) < 1e-9 and abs(b.lateral) < 1e-9
