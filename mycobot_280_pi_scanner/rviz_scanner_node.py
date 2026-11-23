"""ROS 2 node for simulating myCobot 280 M5 upright + downward scanning in RViz2."""

import json
import random
from typing import List, Tuple
from geometry_msgs.msg import Point
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, String
from visualization_msgs.msg import Marker, MarkerArray

from mycobot_280_pi_scanner.kinematics import (
    JOINT_NAMES,
    ScanConfig,
    _scan_angles_deg,
    _smoothstep,
    compute_trajectory_point,
    deg_to_rad,
    forward_kinematics_tip,
)


class RvizScannerNode(Node):
    def __init__(self) -> None:
        super().__init__('rviz_scanner_node')

        self.declare_parameter('wait_for_mission', True)
        self.declare_parameter('upright_duration', 5.0)
        self.declare_parameter('transition_duration', 3.0)
        self.declare_parameter('scan_duration', 30.0)
        self.declare_parameter('pitch_sign', 1.0)
        self.declare_parameter('pitch_total_deg', -45.0)
        self.declare_parameter('publish_rate_hz', 30.0)
        self.declare_parameter('keep_tool_yaw', False)

        self.wait_for_mission = bool(self.get_parameter('wait_for_mission').value)
        self.cfg = ScanConfig(
            upright_duration=float(self.get_parameter('upright_duration').value),
            transition_duration=float(self.get_parameter('transition_duration').value),
            scan_duration=float(self.get_parameter('scan_duration').value),
            pitch_sign=float(self.get_parameter('pitch_sign').value),
            pitch_total_deg=float(self.get_parameter('pitch_total_deg').value),
            keep_tool_yaw=bool(self.get_parameter('keep_tool_yaw').value),
        )
        rate_hz = max(5.0, float(self.get_parameter('publish_rate_hz').value))

        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.phase_pub = self.create_publisher(String, '/scan_phase', 10)
        self.marker_pub = self.create_publisher(Marker, '/scanner_trajectory', 10)
        self.world_pub = self.create_publisher(MarkerArray, '/world/seedling_tray', 10)

        # Integrasi perintah misi MQTT & trigger scan
        self.create_subscription(String, '/mission/command/raw', self._on_mission_cmd_raw, 10)
        self.create_subscription(String, '/mission/status/raw', self._on_mission_status_raw, 10)
        self.create_subscription(Empty, '/scan/trigger', self._on_scan_trigger, 10)

        self.start_time = self.get_clock().now()
        self.is_scanning = False
        self.scan_start_time = None
        self.last_phase = ''
        self.scan_points = []
        self.world_markers = self._build_world_markers()

        self.timer = self.create_timer(1.0 / rate_hz, self._on_timer)
        mode_str = 'Menunggu misi MQTT (cmd: INSPECT)' if self.wait_for_mission else 'Timer otomatis'
        self.get_logger().info(
            f'RViz2 simulator myCobot 280 M5 aktif [{mode_str}]: transisi={self.cfg.transition_duration:.1f}s, '
            f'durasi_scan={self.cfg.scan_duration:.1f}s'
        )

    def _on_mission_cmd_raw(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
            cmd = str(payload.get('cmd', '')).upper()
            if cmd == 'INSPECT':
                m_id = payload.get('m_id', '-')
                self.get_logger().info(
                    f"[MQTT -> myCobot 280 M5] Perintah INSPECT diterima (misi: {m_id}). "
                    "Robot mulai bergerak memindai baki semai!"
                )
                self.start_scan()
        except Exception as exc:
            self.get_logger().warn(f"Gagal mem-parse /mission/command/raw: {exc}")

    def _on_mission_status_raw(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
            st = str(payload.get('st', '')).upper()
            if st == 'IN_PROGRESS' and not self.is_scanning and self.wait_for_mission:
                self.get_logger().info(
                    "[Status Misi: IN_PROGRESS] Mengaktifkan pemindaian baki semai!"
                )
                self.start_scan()
        except Exception:
            pass

    def _on_scan_trigger(self, _msg: Empty) -> None:
        self.get_logger().info("Trigger manual pemindaian diterima (/scan/trigger).")
        self.start_scan()

    def start_scan(self) -> None:
        self.is_scanning = True
        self.scan_start_time = self.get_clock().now()
        self.scan_points = []

    def _compute_motion(self, now) -> Tuple[str, List[float], bool]:
        if self.wait_for_mission:
            if not self.is_scanning:
                return 'UPRIGHT', [0.0, 0.0, 0.0, 0.0, 0.0, 0.0], False

            elapsed = (now - self.scan_start_time).nanoseconds * 1e-9
            t_trans = self.cfg.transition_duration
            t_scan = self.cfg.scan_duration
            upright_pose = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
            scan_start_pose = _scan_angles_deg(0.0, self.cfg)

            if elapsed < t_trans:
                alpha = _smoothstep(elapsed / max(t_trans, 1e-6))
                angles = [u + alpha * (v - u) for u, v in zip(upright_pose, scan_start_pose)]
                return 'TRANSITION_TO_SCAN', angles, False
            elif elapsed < t_trans + t_scan:
                t_sweep = elapsed - t_trans
                angles = _scan_angles_deg(t_sweep, self.cfg)
                return 'FORWARD_SCANNING', angles, False
            elif elapsed < t_trans + t_scan + t_trans:
                t_back = elapsed - (t_trans + t_scan)
                alpha = _smoothstep(t_back / max(t_trans, 1e-6))
                scan_end_pose = _scan_angles_deg(t_scan, self.cfg)
                angles = [u + alpha * (v - u) for u, v in zip(scan_end_pose, upright_pose)]
                return 'TRANSITION_TO_UPRIGHT', angles, False
            else:
                self.is_scanning = False
                return 'UPRIGHT', upright_pose, True
        else:
            elapsed = (now - self.start_time).nanoseconds * 1e-9
            return compute_trajectory_point(elapsed, self.cfg)

    def _on_timer(self) -> None:
        now = self.get_clock().now()
        phase, angles_deg, finished = self._compute_motion(now)

        if phase != self.last_phase:
            self.last_phase = phase
            self.get_logger().info(f'Fase Gerakan Robot -> {phase}')
            if finished:
                self.get_logger().info(
                    'Siklus pemindaian selesai. Robot kembali standby di posisi tegak lurus.'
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

        # Publish world environment markers (baki semai + rerumputan bibit padi)
        self._publish_world_markers(now)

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

    def _build_world_markers(self) -> MarkerArray:
        ma = MarkerArray()

        # 1. Base table (meja inspeksi robot)
        m_table = Marker()
        m_table.header.frame_id = 'base_link'
        m_table.ns = 'world_table'
        m_table.id = 0
        m_table.type = Marker.CUBE
        m_table.action = Marker.ADD
        m_table.pose.position.x = 0.16
        m_table.pose.position.y = 0.0
        m_table.pose.position.z = -0.012
        m_table.scale.x = 0.68
        m_table.scale.y = 0.60
        m_table.scale.z = 0.02
        m_table.color.r = 0.22
        m_table.color.g = 0.24
        m_table.color.b = 0.27
        m_table.color.a = 1.0
        ma.markers.append(m_table)

        # 2. Tray frame / rim (baki semai plastik hitam)
        m_tray = Marker()
        m_tray.header.frame_id = 'base_link'
        m_tray.ns = 'world_tray_rim'
        m_tray.id = 1
        m_tray.type = Marker.CUBE
        m_tray.action = Marker.ADD
        m_tray.pose.position.x = 0.20
        m_tray.pose.position.y = -0.05
        m_tray.pose.position.z = 0.008
        m_tray.scale.x = 0.26
        m_tray.scale.y = 0.38
        m_tray.scale.z = 0.02
        m_tray.color.r = 0.08
        m_tray.color.g = 0.08
        m_tray.color.b = 0.08
        m_tray.color.a = 1.0
        ma.markers.append(m_tray)

        # 3. Soil / media tanam (tanah humus gelap)
        m_soil = Marker()
        m_soil.header.frame_id = 'base_link'
        m_soil.ns = 'world_soil'
        m_soil.id = 2
        m_soil.type = Marker.CUBE
        m_soil.action = Marker.ADD
        m_soil.pose.position.x = 0.20
        m_soil.pose.position.y = -0.05
        m_soil.pose.position.z = 0.015
        m_soil.scale.x = 0.24
        m_soil.scale.y = 0.36
        m_soil.scale.z = 0.012
        m_soil.color.r = 0.18
        m_soil.color.g = 0.12
        m_soil.color.b = 0.08
        m_soil.color.a = 1.0
        ma.markers.append(m_soil)

        # 4. Grass bed (hamparan bibit padi hijau subur)
        m_bed = Marker()
        m_bed.header.frame_id = 'base_link'
        m_bed.ns = 'world_grass_bed'
        m_bed.id = 3
        m_bed.type = Marker.CUBE
        m_bed.action = Marker.ADD
        m_bed.pose.position.x = 0.20
        m_bed.pose.position.y = -0.05
        m_bed.pose.position.z = 0.022
        m_bed.scale.x = 0.23
        m_bed.scale.y = 0.35
        m_bed.scale.z = 0.006
        m_bed.color.r = 0.16
        m_bed.color.g = 0.76
        m_bed.color.b = 0.24
        m_bed.color.a = 0.96
        ma.markers.append(m_bed)

        # 5. Grass blades (ratusan helai 3D bibit padi/rerumputan)
        m_blades = Marker()
        m_blades.header.frame_id = 'base_link'
        m_blades.ns = 'world_grass_blades'
        m_blades.id = 4
        m_blades.type = Marker.LINE_LIST
        m_blades.action = Marker.ADD
        m_blades.scale.x = 0.002
        m_blades.color.r = 0.22
        m_blades.color.g = 0.90
        m_blades.color.b = 0.30
        m_blades.color.a = 0.92

        rng = random.Random(42)
        for _ in range(500):
            gx = rng.uniform(0.09, 0.31)
            gy = rng.uniform(-0.23, 0.13)
            gz = 0.025
            gh = rng.uniform(0.02, 0.045)
            lean_x = rng.uniform(-0.012, 0.012)
            lean_y = rng.uniform(-0.012, 0.012)
            m_blades.points.append(Point(x=gx, y=gy, z=gz))
            m_blades.points.append(Point(x=gx + lean_x, y=gy + lean_y, z=gz + gh))
        ma.markers.append(m_blades)

        # 6. Floating label (nama baki semai)
        m_label = Marker()
        m_label.header.frame_id = 'base_link'
        m_label.ns = 'world_label'
        m_label.id = 5
        m_label.type = Marker.TEXT_VIEW_FACING
        m_label.action = Marker.ADD
        m_label.pose.position.x = 0.20
        m_label.pose.position.y = -0.05
        m_label.pose.position.z = 0.14
        m_label.scale.z = 0.028
        m_label.text = 'Baki Bibit Padi (Tray #1)'
        m_label.color.r = 0.95
        m_label.color.g = 0.98
        m_label.color.b = 0.95
        m_label.color.a = 1.0
        ma.markers.append(m_label)

        return ma

    def _publish_world_markers(self, now) -> None:
        for m in self.world_markers.markers:
            m.header.stamp = now.to_msg()
        self.world_pub.publish(self.world_markers)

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
