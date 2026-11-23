"""ROS 2 node for running upright + downward scanning directly on myCobot 280 M5 (M5Stack)."""

import glob
import json
import os
import time
from typing import List, Optional

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, String

from mycobot_280_pi_scanner.kinematics import (
    JOINT_NAMES,
    ScanConfig,
    _scan_angles_deg,
    _smoothstep,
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

        # myCobot 280 M5 standard defaults: /dev/ttyUSB0 (auto-detect fallback ttyACM0), baud=115200
        self.declare_parameter('port', '/dev/ttyUSB0')
        self.declare_parameter('baud', 115200)
        self.declare_parameter('speed', 35)
        self.declare_parameter('upright_duration', 5.0)
        self.declare_parameter('transition_duration', 4.0)
        self.declare_parameter('scan_duration', 30.0)
        self.declare_parameter('pitch_sign', 1.0)
        self.declare_parameter('pitch_total_deg', -45.0)
        self.declare_parameter('control_rate_hz', 10.0)
        self.declare_parameter('keep_tool_yaw', False)
        self.declare_parameter('wait_for_mission', False)
        self.declare_parameter('force_sim_joint_states', False)

        self.port = str(self.get_parameter('port').value)
        self.baud = int(self.get_parameter('baud').value)
        self.speed = max(1, min(100, int(self.get_parameter('speed').value)))
        self.wait_for_mission = bool(self.get_parameter('wait_for_mission').value)
        self.force_sim_joint_states = bool(self.get_parameter('force_sim_joint_states').value)
        self.cfg = ScanConfig(
            upright_duration=float(self.get_parameter('upright_duration').value),
            transition_duration=float(self.get_parameter('transition_duration').value),
            scan_duration=float(self.get_parameter('scan_duration').value),
            pitch_sign=float(self.get_parameter('pitch_sign').value),
            pitch_total_deg=float(self.get_parameter('pitch_total_deg').value),
            keep_tool_yaw=bool(self.get_parameter('keep_tool_yaw').value),
        )
        rate_hz = max(2.0, min(20.0, float(self.get_parameter('control_rate_hz').value)))

        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.phase_pub = self.create_publisher(String, '/scan_phase', 10)

        # Status hardware & feedback nyata
        self.hardware_responsive = False
        self.last_valid_actual_angles = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        self._comm_warn_counter = 0

        # Integrasi sinyal misi MQTT & trigger manual
        self.create_subscription(String, '/mission/command/raw', self._on_mission_cmd_raw, 10)
        self.create_subscription(String, '/mission/status/raw', self._on_mission_status_raw, 10)
        self.create_subscription(Empty, '/scan/trigger', self._on_scan_trigger, 10)

        if _MyCobotClass is None:
            raise RuntimeError(
                'Pustaka pymycobot belum terpasang. Jalankan: pip3 install --user pymycobot'
            )

        self._check_serial_port_availability()

        self.get_logger().info(
            f'Menghubungkan ke Elephant Robotics myCobot 280 M5 di {self.port} (baud={self.baud})...'
        )
        try:
            self.mc = _MyCobotClass(self.port, self.baud)
        except Exception as exc:
            self._handle_serial_exception(exc)
            raise

        # Waktu tunggu inisialisasi boot serial ESP32 / M5Stack
        time.sleep(1.5)
        try:
            self.mc.power_on()
            time.sleep(0.5)
            self.get_logger().info('Daya servo myCobot 280 M5 diinisialisasi (power_on).')
        except Exception as exc:
            self.get_logger().warn(f'Peringatan saat power_on: {exc}')

        try:
            if hasattr(self.mc, 'set_fresh_mode'):
                self.mc.set_fresh_mode(1)
        except Exception:
            pass

        # Periksa respon komunikasi
        self._verify_m5_communication()

        # Kirim robot ke posisi awal tegak lurus [0, 0, 0, 0, 0, 0]
        self.get_logger().info('Menggerakkan robot ke posisi awal berdiri lurus [0,0,0,0,0,0]...')
        try:
            self.mc.send_angles([0.0, 0.0, 0.0, 0.0, 0.0, 0.0], self.speed)
            time.sleep(2.0)
        except Exception as exc:
            self.get_logger().warn(f'Peringatan saat send_angles awal: {exc}')

        self.start_time = self.get_clock().now()
        self.is_scanning = False
        self.scan_start_time = None
        self.last_phase = ''
        self.upright_sent = False
        self.completed_logged = False

        self.timer = self.create_timer(1.0 / rate_hz, self._on_timer)
        mode_str = 'Menunggu misi MQTT / trigger' if self.wait_for_mission else 'Timer otomatis'
        self.get_logger().info(
            f'Hardware myCobot 280 M5 siap [{mode_str}]: '
            f'port={self.port}, baud={self.baud}, speed={self.speed}, '
            f'upright={self.cfg.upright_duration:.1f}s, scan={self.cfg.scan_duration:.1f}s'
        )

    def _check_serial_port_availability(self) -> None:
        """Cek ketersediaan port serial dan berikan petunjuk atau fallback bila belum terdeteksi."""
        if not os.path.exists(self.port):
            available = glob.glob('/dev/ttyUSB*') + glob.glob('/dev/ttyACM*')
            if available:
                self.get_logger().info(
                    f"Port '{self.port}' tidak ditemukan. Menggunakan port terdeteksi: '{available[0]}'"
                )
                self.port = available[0]
            else:
                msg = (
                    f"Port serial '{self.port}' tidak ditemukan pada sistem.\n"
                    "Port USB yang terdeteksi: Tidak ada\n"
                    "Petunjuk penyambungan myCobot 280 M5:\n"
                    " 1. Sambungkan kabel USB Type-C dari M5Stack Basic ke komputer/laptop.\n"
                    " 2. Pastikan lampu layar M5Stack menyala.\n"
                    " 3. Jika memakai WSL, lakukan attach port USB dari Windows menggunakan usbipd:\n"
                    "    usbipd attach --wsl --busid <BUSID>\n"
                )
                self.get_logger().warn(msg)

    def _handle_serial_exception(self, exc: Exception) -> None:
        err_msg = str(exc)
        self.get_logger().error(f"Gagal membuka komunikasi serial ke {self.port}: {err_msg}")
        if 'Permission' in err_msg or 'Access' in err_msg:
            self.get_logger().error(
                "Masalah izin akses port serial Linux. Berikan izin dengan:\n"
                f"  sudo usermod -a -G dialout $USER\n"
                f"  sudo chmod 666 {self.port}\n"
                "(Setelah usermod, lakukan re-login / newgrp dialout)"
            )

    def _verify_m5_communication(self) -> None:
        angles = None
        for attempt in range(4):
            try:
                res = self.mc.get_angles()
                if isinstance(res, list) and len(res) == 6:
                    angles = res
                    break
            except Exception:
                pass
            time.sleep(0.25)

        if angles is not None:
            self.hardware_responsive = True
            self.last_valid_actual_angles = list(angles)
            self.get_logger().info(f'Feedback myCobot 280 M5 AKTIF. Sudut aktual hardware: {angles}')
        else:
            self.hardware_responsive = False
            self.last_valid_actual_angles = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
            self.get_logger().error(
                "=================================================================\n"
                "PERINGATAN KRITIS: Robot fisik myCobot 280 M5 TIDAK merespon data!\n"
                "Fungsi get_angles() mengembalikan status -1 atau gagal.\n"
                "Penyebab utama robot fisik tidak bergerak:\n"
                " 1. Adaptor daya 12V belum dicolok ke base robot atau saklar belum ON.\n"
                " 2. Layar LCD M5Stack belum di mode 'Transponder' (pilih pakai tombol di layar).\n"
                " 3. Kabel USB dicolok ke Atom (ujung robot), wajib dicolok ke Base M5 (bawah).\n"
                "Topik /joint_states mencerminkan kondisi riil hardware (tidak mensimulasikan gerakan palsu di RViz).\n"
                "================================================================="
            )

    def _on_mission_cmd_raw(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
            cmd = str(payload.get('cmd', '')).upper()
            if cmd == 'INSPECT':
                m_id = payload.get('m_id', '-')
                self.get_logger().info(
                    f"[MQTT -> myCobot 280 M5] Perintah INSPECT diterima (misi: {m_id}). Memulai scan!"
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
                    "[Status Misi: IN_PROGRESS] Mengaktifkan pemindaian hardware myCobot 280 M5!"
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

    def _compute_motion(self, now) -> tuple[str, List[float], bool]:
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
            self.get_logger().info(f'Fase Gerakan myCobot 280 M5 -> {phase}')

        # Kirim sudut target ke hardware myCobot 280 M5
        rounded = [round(a, 2) for a in angles_deg]
        if phase == 'UPRIGHT':
            if not self.upright_sent:
                try:
                    self.mc.send_angles(rounded, self.speed)
                except Exception as exc:
                    self.get_logger().warn(f'Peringatan send_angles UPRIGHT: {exc}')
                self.upright_sent = True
        elif phase in ('TRANSITION_TO_SCAN', 'FORWARD_SCANNING', 'TRANSITION_TO_UPRIGHT'):
            try:
                self.mc.send_angles(rounded, self.speed)
            except Exception as exc:
                self.get_logger().warn(f'Peringatan send_angles ({phase}): {exc}')
        elif finished and not self.completed_logged:
            self.completed_logged = True
            self.get_logger().info('Siklus pemindaian myCobot 280 M5 selesai (30 detik scan).')

        # Publish /scan_phase
        phase_msg = String()
        phase_msg.data = phase
        self.phase_pub.publish(phase_msg)

        # Baca sudut aktual dari feedback servo myCobot
        try:
            readback = self.mc.get_angles()
            if isinstance(readback, list) and len(readback) == 6:
                self.last_valid_actual_angles = list(readback)
                if not self.hardware_responsive:
                    self.hardware_responsive = True
                    self.get_logger().info(f'[FEEDBACK HARDWARE PULIH] Sudut servo: {readback}')
            else:
                if self.hardware_responsive:
                    self.hardware_responsive = False
                    self.get_logger().warn('Feedback sudut servo myCobot terputus.')
        except Exception:
            pass

        # Peringatan periodik jika hardware tidak merespon
        if not self.hardware_responsive and not self.force_sim_joint_states:
            self._comm_warn_counter += 1
            if self._comm_warn_counter % 50 == 0:  # setiap ~5 detik pada 10Hz
                self.get_logger().warn(
                    'Menunggu feedback hardware (robot fisik tidak merespon/bergerak). '
                    'Pastikan LCD M5 di mode Transponder dan adaptor 12V aktif!'
                )

        # Publikasikan sudut aktual riil robot ke /joint_states agar simulasi RViz jujur mencerminkan robot fisik
        js = JointState()
        js.header.stamp = now.to_msg()
        js.name = list(JOINT_NAMES)
        if self.force_sim_joint_states:
            js.position = deg_to_rad(angles_deg)
        else:
            js.position = deg_to_rad(self.last_valid_actual_angles)
        self.joint_pub.publish(js)

    def safe_stop(self) -> None:
        self.get_logger().info('Menghentikan node myCobot 280 M5 dengan aman...')
        try:
            # Tidak mematikan servo seketika agar lengan robot tidak jatuh bebas
            if hasattr(self, 'mc') and self.mc:
                self.mc.send_angles([0.0, 0.0, 0.0, 0.0, 0.0, 0.0], 20)
        except Exception:
            pass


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
