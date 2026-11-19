"""ROS 2 node for simulating myCobot 280 Pi upright + downward scanning in RViz2."""

from geometry_msgs.msg import Point
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from visualization_msgs.msg import Marker

from mycobot_280_pi_scanner.kinematics import (
    JOINT_NAMES,
    ScanConfig,
    compute_trajectory_point,
    deg_to_rad,
    forward_kinematics_tip,
)


class RvizScannerNode(Node):
    def __init__(self) -> None:
        super().__init__('rviz_scanner_node')

        self.declare_parameter('upright_duration', 60.0)
        self.declare_parameter('transition_duration', 5.0)
        self.declare_parameter('scan_duration', 60.0)
        self.declare_parameter('pitch_sign', 1.0)
        self.declare_parameter('publish_rate_hz', 30.0)
        self.declare_parameter('keep_tool_yaw', False)

        self.cfg = ScanConfig(
            upright_duration=float(self.get_parameter('upright_duration').value),
            transition_duration=float(self.get_parameter('transition_duration').value),
            scan_duration=float(self.get_parameter('scan_duration').value),
            pitch_sign=float(self.get_parameter('pitch_sign').value),
            keep_tool_yaw=bool(self.get_parameter('keep_tool_yaw').value),
        )
        rate_hz = max(5.0, float(self.get_parameter('publish_rate_hz').value))

        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.phase_pub = self.create_publisher(String, '/scan_phase', 10)
        self.marker_pub = self.create_publisher(Marker, '/scanner_trajectory', 10)

        self.start_time = self.get_clock().now()
        self.last_phase = ''
        self.scan_points = []

        self.timer = self.create_timer(1.0 / rate_hz, self._on_timer)
        self.get_logger().info(
            f'RViz2 simulator started: upright={self.cfg.upright_duration:.1f}s, '
            f'transition={self.cfg.transition_duration:.1f}s, '
            f'scan={self.cfg.scan_duration:.1f}s'
        )

    def _on_timer(self) -> None:
        now = self.get_clock().now()
        elapsed = (now - self.start_time).nanoseconds * 1e-9
        phase, angles_deg, finished = compute_trajectory_point(elapsed, self.cfg)

        if phase != self.last_phase:
            self.last_phase = phase
            self.get_logger().info(f'[t={elapsed:6.1f}s] Phase -> {phase}')
            if finished:
                self.get_logger().info(
                    'Siklus selesai (1 menit berdiri lurus + 1 menit forward scanning).'
                )

        # Publish /joint_states
        js = JointState()
        js.header.stamp = now.to_msg()
        js.name = list(JOINT_NAMES)
        js.position = deg_to_rad(angles_deg)
        self.joint_pub.publish(js)

        # Publish /scan_phase
        phase_msg = String()
        phase_msg.data = phase
        self.phase_pub.publish(phase_msg)

        # Record and visualize tip trajectory during FORWARD_SCANNING
        if phase == 'FORWARD_SCANNING':
            (x, y, z), _axis = forward_kinematics_tip(angles_deg)
            p = Point(x=float(x), y=float(y), z=float(z))
            if not self.scan_points or (
                (p.x - self.scan_points[-1].x) ** 2
                + (p.y - self.scan_points[-1].y) ** 2
                + (p.z - self.scan_points[-1].z) ** 2
            ) > 1e-5:
                self.scan_points.append(p)
            self._publish_scan_marker(now)

    def _publish_scan_marker(self, now) -> None:
        marker = Marker()
        marker.header.frame_id = 'base_link'
        marker.header.stamp = now.to_msg()
        marker.ns = 'forward_scan_path'
        marker.id = 0
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        marker.scale.x = 0.005
        marker.color.r = 0.10
        marker.color.g = 0.90
        marker.color.b = 0.45
        marker.color.a = 0.9
        marker.points = self.scan_points
        self.marker_pub.publish(marker)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RvizScannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
