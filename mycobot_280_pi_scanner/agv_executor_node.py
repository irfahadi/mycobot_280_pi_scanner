"""Node ROS 2 sisi myAGV: menjalankan goal misi dari Jetson (kontrak varian JSON).

Topik (KONTRAK_MISI_JETSON_MYAGV.md, repo tesis):
  sub  /agv/goal_json        goal per area {m_id, area_id, seq, target_x_m, arm_side, ...}
  sub  /agv/area_done_json   inspeksi area selesai -> lengan kembali STOW
  sub  /agv/cancel_json      batalkan goal aktif
  pub  /agv/feedback_json    transisi state + 1 Hz saat MOVING
  pub  /agv/heartbeat_json   1 Hz
  pub  /scan_phase           'FORWARD_SCANNING' hanya saat SCAN_READY (kamera Jetson tersinkron)
  pub  /joint_states         sudut lengan (RViz)
  base_mode=odom: sub /odom (nav_msgs/Odometry), pub /cmd_vel (geometry_msgs/Twist)
  opsional: sub /agv/obstacle (Bool), /agv/estop (Bool), /battery_state (BatteryState)
  sub  /agv/reset_origin (Empty): nol-kan x lorong di posisi sekarang (manual). Dalam eksperimen
       tidak perlu: goal pertama misi membawa reset_origin=true sehingga titik awal = posisi robot
       saat misi dimulai (operator meletakkan robot di titik awal sebelum tiap run).

Contoh:
  ros2 launch mycobot_280_pi_scanner agv_executor.launch.py arm_mode:=real base_mode:=odom
  ros2 launch mycobot_280_pi_scanner agv_executor.launch.py arm_mode:=sim base_mode:=sim
"""

import json
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Empty, String

from mycobot_280_pi_scanner.agv_executor_core import MissionExecutor
from mycobot_280_pi_scanner.arm_driver import DEFAULT_POSES, MyCobotArm, SimArm
from mycobot_280_pi_scanner.base_driver import OdomLineBase, SimBase, yaw_from_quaternion
from mycobot_280_pi_scanner.kinematics import JOINT_NAMES, deg_to_rad


class AgvExecutorNode(Node):
    def __init__(self):
        super().__init__('agv_executor_node')
        p = self.declare_parameter
        p('robot_id', 'RB01')
        p('arm_mode', 'real')              # real | sim
        p('base_mode', 'odom')             # odom | sim
        p('port', '/dev/ttyUSB0')
        p('baud', 115200)
        p('arm_speed', 35)
        p('arm_tol_deg', 3.0)
        p('arm_settle_s', 1.0)
        p('arm_timeout_s', 10.0)
        p('pose_stow', DEFAULT_POSES['STOW'])
        p('pose_right', DEFAULT_POSES['RIGHT'])
        p('pose_left', DEFAULT_POSES['LEFT'])
        # Pindai mengayun: J1 bolak-balik ±scan_sweep_deg di sekitar pose RIGHT/LEFT selama
        # SCAN_READY (kamera menyapu lebar area, bukan diam). 0 = diam seperti versi lama.
        p('scan_sweep_deg', 20.0)
        p('x_max_m', 6.0)
        p('pos_tol_m', 0.03)
        p('lateral_tol_m', 0.05)
        p('heading_tol_deg', 3.0)
        p('use_strafe', True)
        p('area_done_timeout_s', 120.0)
        p('blocked_timeout_s', 5.0)
        p('battery_critical_pct', 15.0)
        p('odom_topic', '/odom')
        p('cmd_vel_topic', '/cmd_vel')
        p('rate_hz', 20.0)

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.robot_id = str(g('robot_id'))
        poses = {'STOW': list(g('pose_stow')), 'RIGHT': list(g('pose_right')),
                 'LEFT': list(g('pose_left'))}
        for name, ang in poses.items():
            if len(ang) != 6:
                raise ValueError(f'pose_{name.lower()} harus 6 sudut')
        sweep_deg = abs(float(g('scan_sweep_deg')))
        sweep = {}
        if sweep_deg > 0:
            for side in ('RIGHT', 'LEFT'):
                ends = []
                for sign, tag in ((1, '+'), (-1, '-')):
                    a = list(poses[side])
                    a[0] = max(-165.0, min(165.0, a[0] + sign * sweep_deg))
                    poses[side + tag] = a
                    ends.append(side + tag)
                sweep[side] = tuple(ends)

        if str(g('arm_mode')) == 'sim':
            self.arm = SimArm(poses, settle_s=float(g('arm_settle_s')))
        else:
            try:
                from pymycobot import MyCobot280 as _Mc
            except ImportError:
                from pymycobot.mycobot import MyCobot as _Mc
            mc = _Mc(str(g('port')), int(g('baud')))
            time.sleep(1.5)
            try:
                mc.power_on()
            except Exception as exc:
                self.get_logger().warn(f'power_on: {exc}')
            self.arm = MyCobotArm(mc, poses, speed=int(g('arm_speed')), tol_deg=float(g('arm_tol_deg')),
                                  settle_s=float(g('arm_settle_s')))

        self.base_mode = str(g('base_mode'))
        self.cmd_pub = None
        if self.base_mode == 'sim':
            self.base = SimBase(tol_m=float(g('pos_tol_m')))
        else:
            from geometry_msgs.msg import Twist
            from nav_msgs.msg import Odometry
            self._Twist = Twist
            self.base = OdomLineBase(tol_m=float(g('pos_tol_m')), use_strafe=bool(g('use_strafe')))
            self.cmd_pub = self.create_publisher(Twist, str(g('cmd_vel_topic')), 10)
            self.create_subscription(Odometry, str(g('odom_topic')), self._on_odom, 20)
            self._last_pose = None

        self.fb_pub = self.create_publisher(String, '/agv/feedback_json', 50)
        self.hb_pub = self.create_publisher(String, '/agv/heartbeat_json', 10)
        self.phase_pub = self.create_publisher(String, '/scan_phase', 10)
        self.js_pub = self.create_publisher(JointState, '/joint_states', 10)

        self.exe = MissionExecutor(
            self.arm, self.base, self._emit, poses=tuple(poses), x_max=float(g('x_max_m')),
            pos_tol_m=float(g('pos_tol_m')), lateral_tol_m=float(g('lateral_tol_m')),
            heading_tol_deg=float(g('heading_tol_deg')), arm_timeout_s=float(g('arm_timeout_s')),
            area_done_timeout_s=float(g('area_done_timeout_s')),
            blocked_timeout_s=float(g('blocked_timeout_s')), sweep=sweep)
        self.bat_pct = -1.0
        self.bat_v = -1.0
        self.bat_crit = float(g('battery_critical_pct'))

        self.create_subscription(String, '/agv/goal_json', self._on_goal, 10)
        self.create_subscription(String, '/agv/area_done_json', self._on_done, 10)
        self.create_subscription(String, '/agv/cancel_json', self._on_cancel, 10)
        self.create_subscription(Bool, '/agv/obstacle', self._on_obstacle, 10)
        self.create_subscription(Bool, '/agv/estop', self._on_estop, 10)
        self.create_subscription(Empty, '/agv/reset_origin', self._on_reset, 10)
        try:
            from sensor_msgs.msg import BatteryState
            self.create_subscription(BatteryState, '/battery_state', self._on_battery, 10)
        except ImportError:
            pass

        self.create_timer(1.0 / max(5.0, float(g('rate_hz'))), self._on_timer)
        self.create_timer(1.0, self._on_heartbeat)
        self.get_logger().info(
            f'Executor myAGV siap (arm={g("arm_mode")}, base={self.base_mode}). '
            'Letakkan robot di titik awal menghadap maju; x = 0 di-set otomatis saat goal pertama misi.')

    # ---------------------------------------------------------------- io
    def _emit(self, body):
        m = String()
        m.data = json.dumps(body, separators=(',', ':'))
        self.fb_pub.publish(m)
        self.get_logger().info(f"[{body['state']}] m_id={body['m_id']} area={body['area_id']} "
                               f"seq={body['seq']} x={body['x_m']:.3f} arm={body['arm_pose']}"
                               + (f" err={body['err_code']} {body['err_msg']}" if body['err_code'] else ''))

    @staticmethod
    def _json(msg):
        try:
            return json.loads(msg.data)
        except ValueError:
            return None

    def _on_goal(self, msg):
        d = self._json(msg)
        if isinstance(d, dict):
            self.exe.on_goal(d, time.time())

    def _on_done(self, msg):
        d = self._json(msg)
        if isinstance(d, dict):
            self.exe.on_area_done(d, time.time())

    def _on_cancel(self, msg):
        d = self._json(msg)
        if isinstance(d, dict):
            self.exe.on_cancel(d, time.time())

    def _on_obstacle(self, msg):
        self.base.obstacle = bool(msg.data)

    def _on_estop(self, msg):
        self.exe.estop = bool(msg.data)
        if self.exe.estop:
            self.base.stop()

    def _on_battery(self, msg):
        pct = float(msg.percentage)
        if pct == pct and pct >= 0:  # bukan NaN / tidak diketahui (-1)
            self.bat_pct = pct * 100.0 if pct <= 1.0 else pct
            self.exe.battery_critical = self.bat_pct < self.bat_crit
        self.bat_v = float(msg.voltage)

    def _on_odom(self, msg):
        q = msg.pose.pose.orientation
        p = msg.pose.pose.position
        self._last_pose = (p.x, p.y, yaw_from_quaternion(q.x, q.y, q.z, q.w))
        self.base.on_odom(*self._last_pose)

    def _on_reset(self, _msg):
        if self.exe.busy():
            self.get_logger().warn('reset_origin ditolak: goal masih aktif')
            return
        self.base.zero_here()
        self.get_logger().info('Titik awal (x = 0) di-set ulang di posisi sekarang')

    # -------------------------------------------------------------- loop
    def _on_timer(self):
        now = time.time()
        self.exe.step(now)
        if self.cmd_pub is not None:
            vx, vy, wz = self.base.cmd()
            t = self._Twist()
            t.linear.x, t.linear.y, t.angular.z = float(vx), float(vy), float(wz)
            self.cmd_pub.publish(t)
        ph = String()
        ph.data = 'FORWARD_SCANNING' if self.exe.scanning() else 'UPRIGHT'
        self.phase_pub.publish(ph)
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = list(JOINT_NAMES)
        js.position = deg_to_rad(list(getattr(self.arm, 'angles', [0.0] * 6)))
        self.js_pub.publish(js)

    def _on_heartbeat(self):
        e = self.exe
        if e.estop:
            st = 'ESTOP'
        elif e.busy():
            st = 'BUSY'
        else:
            st = 'IDLE'
        g = e.goal or {}
        body = {'r_id': self.robot_id, 'state': st, 'm_id': g.get('m_id', '') if e.busy() else '',
                'area_id': int(g.get('area_id', -1)) if e.busy() else -1,
                'station_id': int(g.get('station_id', -1)) if e.state in ('ARRIVED', 'ARM_MOVING',
                                                                         'SCAN_READY', 'ARM_STOWING',
                                                                         'DONE') else -1,
                'x_m': round(self.base.x, 3), 'arm_pose': self.arm.pose_name,
                'bat_pct': round(self.bat_pct, 1) if self.bat_pct >= 0 else None, 'bat_voltage': round(self.bat_v, 2),
                'stamp_ms': int(time.time() * 1000)}
        m = String()
        m.data = json.dumps(body, separators=(',', ':'))
        self.hb_pub.publish(m)

    def safe_stop(self):
        try:
            self.base.stop()
            if self.cmd_pub is not None:
                self.cmd_pub.publish(self._Twist())
            self.arm.command('STOW', time.time())
        except Exception:
            pass


def main(args=None):
    rclpy.init(args=args)
    node = AgvExecutorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.safe_stop()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
