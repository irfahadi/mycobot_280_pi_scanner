"""ROS 2 node for running upright + downward scanning directly on myCobot 280 Pi."""

import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from mycobot_280_pi_scanner.kinematics import (
    JOINT_NAMES,
    ScanConfig,
    compute_trajectory_point,
    deg_to_rad,
)

try:
    from pymycobot import MyCobot280 as _MyCobotClass
except ImportError:
    try:
        from pymycobot.mycobot import MyCobot as _MyCobotClass
    except ImportError:
        _MyCobotClass = None


class DeviceScannerNode(Node):
    def __init__(self) -> None:
        super().__init__('device_scanner_node')

        self.declare_parameter('port', '/dev/ttyAMA0')
        self.declare_parameter('baud', 1000000)
        self.declare_parameter('speed', 40)
        self.declare_parameter('upright_duration', 60.0)
        self.declare_parameter('transition_duration', 5.0)
        self.declare_parameter('scan_duration', 60.0)
        self.declare_parameter('pitch_sign', 1.0)
        self.declare_parameter('control_rate_hz', 10.0)
        self.declare_parameter('keep_tool_yaw', False)

        self.port = str(self.get_parameter('port').value)
        self.baud = int(self.get_parameter('baud').value)
        self.speed = max(1, min(100, int(self.get_parameter('speed').value)))
        self.cfg = ScanConfig(
            upright_duration=float(self.get_parameter('upright_duration').value),
            transition_duration=float(self.get_parameter('transition_duration').value),
            scan_duration=float(self.get_parameter('scan_duration').value),
            pitch_sign=float(self.get_parameter('pitch_sign').value),
            keep_tool_yaw=bool(self.get_parameter('keep_tool_yaw').value),
        )
        rate_hz = max(2.0, min(20.0, float(self.get_parameter('control_rate_hz').value)))

        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.phase_pub = self.create_publisher(String, '/scan_phase', 10)

        if _MyCobotClass is None:
            raise RuntimeError(
                'Pustaka pymycobot belum terpasang. Jalankan: pip3 install --user pymycobot'
            )

        self.get_logger().info(
            f'Menghubungkan ke myCobot 280 Pi di {self.port} (baud={self.baud})...'
        )
        self.mc = _MyCobotClass(self.port, self.baud)
        time.sleep(1.5)
        self.mc.power_on()
        time.sleep(0.5)

        # Kirim posisi awal berdiri lurus terlebih dahulu
        self.get_logger().info('Menggerakkan robot ke posisi awal berdiri lurus [0,0,0,0,0,0]...')
        self.mc.send_angles([0.0, 0.0, 0.0, 0.0, 0.0, 0.0], self.speed)
        time.sleep(2.5)

        self.start_time = self.get_clock().now()
        self.last_phase = ''
        self.upright_sent = False
        self.completed_logged = False

        self.timer = self.create_timer(1.0 / rate_hz, self._on_timer)
        self.get_logger().info(
            f'Eksekusi hardware dimulai: upright={self.cfg.upright_duration:.1f}s, '
            f'scan={self.cfg.scan_duration:.1f}s, speed={self.speed}'
        )

    def _on_timer(self) -> None:
        now = self.get_clock().now()
        elapsed = (now - self.start_time).nanoseconds * 1e-9
        phase, angles_deg, finished = compute_trajectory_point(elapsed, self.cfg)

        if phase != self.last_phase:
            self.last_phase = phase
            self.get_logger().info(f'[t={elapsed:6.1f}s] Phase -> {phase}')

        if phase == 'UPRIGHT':
            if not self.upright_sent:
                self.mc.send_angles(angles_deg, self.speed)
                self.upright_sent = True
        elif phase in ('TRANSITION_TO_SCAN', 'FORWARD_SCANNING'):
            rounded = [round(a, 2) for a in angles_deg]
            self.mc.send_angles(rounded, self.speed)
        elif finished and not self.completed_logged:
            self.completed_logged = True
            self.get_logger().info(
                'Siklus selesai (1 menit berdiri lurus + 1 menit forward scanning).'
            )

        # Publish /scan_phase
        phase_msg = String()
        phase_msg.data = phase
        self.phase_pub.publish(phase_msg)

        # Publish feedback /joint_states (jika robot merespons get_angles, gunakan pembacaan aktual)
        actual_angles = None
        try:
            readback = self.mc.get_angles()
            if isinstance(readback, list) and len(readback) == 6:
                actual_angles = readback
        except Exception:
            actual_angles = None

        js = JointState()
        js.header.stamp = now.to_msg()
        js.name = list(JOINT_NAMES)
        js.position = deg_to_rad(actual_angles if actual_angles is not None else angles_deg)
        self.joint_pub.publish(js)

    def safe_stop(self) -> None:
        self.get_logger().info('Menghentikan node device dengan aman (menahan servo)...')


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = DeviceScannerNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        if node is not None:
            node.safe_stop()
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
