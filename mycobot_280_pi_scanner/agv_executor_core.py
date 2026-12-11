"""Inti mesin state sisi myAGV untuk kontrak misi Jetson <-> myAGV (tanpa ROS, tanpa hardware).

Kontrak: KONTRAK_MISI_JETSON_MYAGV.md (repo tesis), pola lorong lurus:

    titik awal --maju--> S12: lengan KANAN (area 1), lalu KIRI (area 2)
               --maju--> S34: lengan KANAN (area 3), lalu KIRI (area 4)   [misi selesai, robot diam]

Robot tidak kembali sendiri ke titik awal; operator memindahkannya sebelum run berikutnya.
Goal pertama misi membawa reset_origin=true sehingga x = 0 di posisi robot saat itu.

Setiap goal = (target_x_m sepanjang lorong, arm_side). Urutan state per goal:

    ACCEPTED -> [ARM_STOWING ->] [MOVING ->] ARRIVED -> ARM_MOVING -> SCAN_READY
             -(area_done)-> ARM_STOWING -> DONE
    goal arm_side=STOW (opsional, mis. uji manual): ACCEPTED -> [MOVING ->] ARRIVED -> DONE

Aturan yang dijaga di sini:
  * interlock: basis hanya bergerak bila lengan STOW;
  * idempotensi (m_id, seq) -> DUPLICATE tanpa eksekusi ulang;
  * goal m_id lain saat sibuk -> BUSY; goal m_id sama (seq baru) menggantikan goal aktif;
  * batas waktu ACK/gerak/lengan dan kode galat §5.5.

Driver lengan & basis disuntikkan (lihat arm_driver.py, base_driver.py) sehingga logika ini
bisa diuji dengan driver simulasi.
"""

from collections import OrderedDict
from typing import Callable, Dict, Optional

TERMINAL = ('DONE', 'FAILED', 'CANCELLED')

ERR_OK = 0
ERR_BLOCKED = 10
ERR_NAV_TIMEOUT = 11
ERR_DEVIATION = 12
ERR_ARM_POSE = 20
ERR_AREA_DONE_TIMEOUT = 21
ERR_ARM_STOW = 22
ERR_BATTERY = 30
ERR_ESTOP = 40
ERR_INVALID = 50


class ArmDriverBase:
    """Antarmuka driver lengan. Pose dikenali dengan nama (STOW/RIGHT/LEFT/...)."""

    pose_name = 'STOW'

    def command(self, pose_name: str, now: float) -> None:
        raise NotImplementedError

    def update(self, now: float) -> None:
        pass

    def settled(self) -> bool:
        """True bila lengan sudah diam di pose terakhir yang diperintahkan (termasuk waktu redam)."""
        raise NotImplementedError

    def failed(self) -> bool:
        return False


class BaseDriverBase:
    """Antarmuka driver basis bergerak lurus sepanjang sumbu x lorong."""

    x = 0.0
    lateral = 0.0
    heading_deg = 0.0

    def start(self, target_x: float, max_speed: float, now: float) -> None:
        raise NotImplementedError

    def zero_here(self) -> None:
        """Jadikan posisi sekarang titik awal lorong (x = 0, lateral = 0, heading = 0)."""
        raise NotImplementedError

    def stop(self) -> None:
        raise NotImplementedError

    def update(self, now: float) -> None:
        pass

    def arrived(self) -> bool:
        raise NotImplementedError

    def moving(self) -> bool:
        raise NotImplementedError

    def blocked(self) -> bool:
        return False


class MissionExecutor:
    def __init__(self, arm: ArmDriverBase, base: BaseDriverBase,
                 emit: Callable[[Dict], None], *,
                 poses=('STOW', 'RIGHT', 'LEFT'), x_max: float = 10.0,
                 pos_tol_m: float = 0.03, lateral_tol_m: float = 0.05, heading_tol_deg: float = 3.0,
                 arm_timeout_s: float = 10.0, area_done_timeout_s: float = 120.0,
                 blocked_timeout_s: float = 5.0, feedback_period_s: float = 1.0,
                 dedup_history: int = 32, sweep: Optional[Dict[str, tuple]] = None):
        self.arm, self.base, self.emit = arm, base, emit
        self.poses = set(poses)
        self.x_max = x_max
        self.pos_tol, self.lat_tol, self.head_tol = pos_tol_m, lateral_tol_m, heading_tol_deg
        self.arm_timeout = arm_timeout_s
        self.area_done_timeout = area_done_timeout_s
        self.blocked_timeout = blocked_timeout_s
        self.fb_period = feedback_period_s
        self.seen: "OrderedDict[tuple, str]" = OrderedDict()
        self.dedup_history = dedup_history
        self.goal: Optional[Dict] = None
        self.state = 'IDLE'
        self.moved = False
        self.origin_resets = 0
        self.phase_started = 0.0
        self.last_fb = 0.0
        self.blocked_since: Optional[float] = None
        self.estop = False
        self.battery_critical = False
        # Pindai mengayun: selama SCAN_READY lengan bolak-balik antara dua pose turunan sisi,
        # mis. {'RIGHT': ('RIGHT+', 'RIGHT-')}. Kosong = lengan diam di pose sisi (perilaku lama).
        self.sweep = dict(sweep or {})
        self.sweep_count = 0

    # ------------------------------------------------------------ helpers
    def busy(self) -> bool:
        return self.goal is not None and self.state not in TERMINAL

    def _feedback(self, state: str, now: float, err: int = ERR_OK, msg: str = '', goal=None,
                  moved: Optional[bool] = None):
        g = goal or self.goal or {}
        body = {
            'm_id': g.get('m_id', ''), 'area_id': int(g.get('area_id', -1)),
            'seq': int(g.get('seq', -1)), 'state': state,
            'moved': bool(self.moved if moved is None else moved),
            'x_m': round(self.base.x, 3), 'lateral_m': round(self.base.lateral, 3),
            'heading_deg': round(self.base.heading_deg, 2),
            'dist_m': round(abs(float(g.get('target_x_m', self.base.x)) - self.base.x), 3),
            'arm_pose': self.arm.pose_name if self.arm.settled() else 'MOVING',
            'err_code': int(err), 'err_msg': msg[:64], 'stamp_ms': int(now * 1000),
        }
        self.last_fb = now
        self.emit(body)

    def _enter(self, state: str, now: float, **kw):
        self.state = state
        self.phase_started = now
        if self.goal is not None:
            self.seen[(self.goal['m_id'], self.goal['seq'])] = state
        self._feedback(state, now, **kw)

    def _fail(self, code: int, msg: str, now: float):
        self.base.stop()
        self._enter('FAILED', now, err=code, msg=msg)
        if code != ERR_ARM_STOW and self.arm.pose_name != 'STOW':
            self.arm.command('STOW', now)   # bawa lengan ke posisi aman bila bisa

    def _remember(self, key, state):
        self.seen[key] = state
        while len(self.seen) > self.dedup_history:
            self.seen.popitem(last=False)

    # ------------------------------------------------------------ inputs
    def on_goal(self, g: Dict, now: float) -> None:
        try:
            g = {
                'm_id': str(g['m_id']), 'area_id': int(g['area_id']), 'seq': int(g['seq']),
                'station_id': int(g.get('station_id', -1)), 'target_x_m': float(g['target_x_m']),
                'arm_side': str(g.get('arm_side', 'STOW')).upper(),
                'max_speed_mps': float(g.get('max_speed_mps', 0.15)),
                'nav_timeout_s': float(g.get('nav_timeout_s', 60.0)),
                'sweep_points': int(g.get('sweep_points', 1)),
                'reset_origin': bool(g.get('reset_origin', False)),
            }
        except (KeyError, TypeError, ValueError) as exc:
            self._feedback('FAILED', now, err=ERR_INVALID, msg=f'goal tidak valid: {exc}',
                           goal=g if isinstance(g, dict) else {})
            return
        key = (g['m_id'], g['seq'])
        if key in self.seen:
            self._feedback('DUPLICATE', now, msg=self.seen[key], goal=g)
            return
        if self.busy() and g['m_id'] != self.goal['m_id']:
            self._feedback('BUSY', now, msg=f"aktif {self.goal['m_id']}", goal=g)
            return
        if g['arm_side'] not in self.poses or not (0.0 <= g['target_x_m'] <= self.x_max):
            self._remember(key, 'FAILED')
            self._feedback('FAILED', now, err=ERR_INVALID, msg='arm_side/target_x_m di luar batas', goal=g)
            return
        if self.estop or self.battery_critical:
            self._remember(key, 'FAILED')
            code = ERR_ESTOP if self.estop else ERR_BATTERY
            self._feedback('FAILED', now, err=code, msg='estop' if self.estop else 'baterai kritis', goal=g)
            return
        if self.busy():  # m_id sama, seq baru: goal lama digantikan
            self.base.stop()
        elif g['reset_origin']:
            # Goal pertama misi: operator sudah meletakkan robot di titik awal secara manual,
            # jadi posisi sekarang = x 0. Diabaikan saat sibuk (tidak boleh menggeser bingkai
            # di tengah gerak).
            self.base.zero_here()
            self.origin_resets += 1
        self.goal = g
        self.moved = False
        self.blocked_since = None
        self._remember(key, 'ACCEPTED')
        self._enter('ACCEPTED', now)

    def on_area_done(self, d: Dict, now: float) -> None:
        g = self.goal
        if g is None or d.get('m_id') != g['m_id'] or int(d.get('seq', -1)) != g['seq']:
            return
        if self.state == 'SCAN_READY':
            self.arm.command('STOW', now)
            self._enter('ARM_STOWING', now)

    def on_cancel(self, c: Dict, now: float) -> None:
        g = self.goal
        if g is None or c.get('m_id') != g['m_id'] or self.state in TERMINAL:
            return
        self.base.stop()
        if self.arm.pose_name != 'STOW':
            self.arm.command('STOW', now)
        self._enter('CANCELLED', now, msg=str(c.get('reason', ''))[:64])

    # ------------------------------------------------------------ loop
    def step(self, now: float) -> None:
        self.arm.update(now)
        self.base.update(now)
        g = self.goal
        if g is None or self.state in TERMINAL:
            return
        if self.estop:
            self._fail(ERR_ESTOP, 'estop', now)
            return
        elapsed = now - self.phase_started
        st = self.state

        if st == 'ACCEPTED':
            need_move = abs(self.base.x - g['target_x_m']) > self.pos_tol
            if need_move and self.arm.pose_name != 'STOW':
                self.arm.command('STOW', now)            # interlock
                self._enter('ARM_STOWING', now)
                g['_stow_before_move'] = True
            elif need_move:
                self._start_move(now)
            else:
                self._arrive(now)

        elif st == 'ARM_STOWING':
            if self.arm.failed() or elapsed > self.arm_timeout:
                self._fail(ERR_ARM_STOW, 'lengan gagal STOW (basis dikunci)', now)
            elif self.arm.settled() and self.arm.pose_name == 'STOW':
                if g.pop('_stow_before_move', False):
                    self._start_move(now)
                else:
                    self._enter('DONE', now)

        elif st == 'MOVING':
            if self.base.blocked():
                self.blocked_since = self.blocked_since or now
                if now - self.blocked_since > self.blocked_timeout:
                    self._fail(ERR_BLOCKED, 'lorong terhalang', now)
                    return
            else:
                self.blocked_since = None
            if self.base.arrived():
                if abs(self.base.lateral) > self.lat_tol or abs(self.base.heading_deg) > self.head_tol:
                    self._fail(ERR_DEVIATION, f'simpangan lat={self.base.lateral:.3f} '
                                              f'hdg={self.base.heading_deg:.1f}', now)
                else:
                    self._arrive(now)
            elif elapsed > g['nav_timeout_s']:
                self._fail(ERR_NAV_TIMEOUT, 'timeout gerak basis', now)
            elif now - self.last_fb >= self.fb_period:
                self._feedback('MOVING', now)

        elif st == 'ARM_MOVING':
            if self.arm.failed() or elapsed > self.arm_timeout:
                self._fail(ERR_ARM_POSE, f"lengan gagal ke {g['arm_side']}", now)
            elif self.arm.settled() and self.arm.pose_name == g['arm_side']:
                self._enter('SCAN_READY', now)

        elif st == 'SCAN_READY':
            if elapsed > self.area_done_timeout:
                self._fail(ERR_AREA_DONE_TIMEOUT, 'area_done tidak datang', now)
                return
            ends = self.sweep.get(g['arm_side'])
            if ends and self.arm.settled():
                # ayun ke ujung berikutnya; area_done (ARM_STOWING) memotong ayunan kapan saja
                nxt = ends[0] if self.arm.pose_name != ends[0] else ends[1]
                self.arm.command(nxt, now)
                self.sweep_count += 1

    def _start_move(self, now: float):
        g = self.goal
        self.moved = True
        self.base.start(g['target_x_m'], g['max_speed_mps'], now)
        self._enter('MOVING', now)

    def _arrive(self, now: float):
        g = self.goal
        self.base.stop()
        self._enter('ARRIVED', now)
        if g['arm_side'] == 'STOW':
            if self.arm.pose_name != 'STOW' or not self.arm.settled():
                self.arm.command('STOW', now)
                self._enter('ARM_STOWING', now)
            else:
                self._enter('DONE', now)
        else:
            self.arm.command(g['arm_side'], now)
            self._enter('ARM_MOVING', now)

    def scanning(self) -> bool:
        """True selama lengan diam di pose pindai (dipakai untuk /scan_phase)."""
        return self.state == 'SCAN_READY'
