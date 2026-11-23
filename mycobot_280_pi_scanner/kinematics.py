"""Kinematics & trajectory generator for Elephant Robotics myCobot 280 M5.

Timeline:
  1. Standby / Upright pose:
     Robot stands straight upright: [0, 0, 0, 0, 0, 0] deg.
  2. Smooth transition (transition_duration: 3.0s):
     Cosine-eased interpolation from upright to forward downward scanning start pose.
  3. Scanning phase (scan_duration: 30.0s):
     End-effector points forward-downward directly at the seedling tray in front of robot (+X):
     Uses official Elephant Robotics myCobot 280 joint coordinate conventions:
         J2 < 0 pitches shoulder forward toward +X
         J3 < 0 bends elbow downward toward tray
         J2 + J3 + J4 = pitch_total_deg (~ -85° to -90° for downward tray inspection).
     J1 sweeps left-right across tray width.
  4. Return transition:
     Smooth cosine-eased return back to standby pose.
"""

from dataclasses import dataclass
import math
from typing import List, Tuple

JOINT_NAMES: List[str] = [
    'joint2_to_joint1',
    'joint3_to_joint2',
    'joint4_to_joint3',
    'joint5_to_joint4',
    'joint6_to_joint5',
    'joint6output_to_joint6',
]


@dataclass
class ScanConfig:
    upright_duration: float = 5.0       # Phase 1: Straight upright duration (seconds)
    transition_duration: float = 3.0    # Smooth transition duration to/from scan pose
    scan_duration: float = 30.0         # Phase 2: Scanning duration (seconds) - 30 detik
    pitch_sign: float = 1.0             # Pitch sign multiplier
    pitch_total_deg: float = -45.0      # Pitch constraint: J2+J3+J4 (sudut pandang ~45° ke depan, tegap & tidak membungkuk curam)
    yaw_amplitude_deg: float = 28.0     # J1 sweep range: [-28, +28] deg across tray
    yaw_cycles: float = 2.0             # Number of full left-right sweeps during 30s
    radial_cycles: float = 1.0          # Number of radial in-out bands during scan
    j2_center_deg: float = -25.0        # Shoulder condong ke depan
    j3_center_deg: float = -15.0        # Elbow tidak terlalu menekuk (postur tegap dan maju)
    j2_amp_deg: float = 3.0             # Modulasi radial halus pada shoulder
    j3_amp_deg: float = -3.0            # Counter-modulasi radial pada elbow
    keep_tool_yaw: bool = False         # If True, J6 counter-rotates -J1


def _smoothstep(u: float) -> float:
    """Cosine-eased smooth interpolation in [0, 1]."""
    u_clamped = max(0.0, min(1.0, u))
    return 0.5 * (1.0 - math.cos(math.pi * u_clamped))


def _scan_angles_deg(scan_t: float, cfg: ScanConfig) -> List[float]:
    """Compute 6 joint angles (degrees) for forward-downward tray scanning on real myCobot 280."""
    progress = max(0.0, min(1.0, scan_t / max(cfg.scan_duration, 1e-6)))
    s = 1.0 if cfg.pitch_sign >= 0.0 else -1.0

    # Smooth sinusoidal base yaw sweep
    j1 = cfg.yaw_amplitude_deg * math.sin(2.0 * math.pi * cfg.yaw_cycles * progress)

    # Radial modulation while preserving J2 + J3 + J4 = s * pitch_total_deg
    radial_wave = math.sin(2.0 * math.pi * cfg.radial_cycles * progress)
    j2 = s * (cfg.j2_center_deg + cfg.j2_amp_deg * radial_wave)
    j3 = s * (cfg.j3_center_deg + cfg.j3_amp_deg * radial_wave)
    j4 = s * cfg.pitch_total_deg - j2 - j3

    j5 = 0.0
    j6 = -j1 if cfg.keep_tool_yaw else 0.0
    return [j1, j2, j3, j4, j5, j6]


def compute_trajectory_point(
    elapsed_sec: float,
    cfg: ScanConfig,
) -> Tuple[str, List[float], bool]:
    """Return (phase_name, angles_deg, is_finished) for elapsed_sec."""
    upright_pose = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

    # Phase 1: Stand straight upright
    if elapsed_sec < cfg.upright_duration:
        return ('UPRIGHT', upright_pose, False)

    # Smooth transition from upright to forward scan start pose
    t_trans = elapsed_sec - cfg.upright_duration
    scan_start_pose = _scan_angles_deg(0.0, cfg)
    if t_trans < cfg.transition_duration:
        alpha = _smoothstep(t_trans / max(cfg.transition_duration, 1e-6))
        interp = [
            u + alpha * (v - u) for u, v in zip(upright_pose, scan_start_pose)
        ]
        return ('TRANSITION_TO_SCAN', interp, False)

    # Phase 2: Forward-angled scanning (30s)
    t_scan = t_trans - cfg.transition_duration
    if t_scan <= cfg.scan_duration:
        angles = _scan_angles_deg(t_scan, cfg)
        return ('FORWARD_SCANNING', angles, False)

    # Completed: hold final scan pose
    final_pose = _scan_angles_deg(cfg.scan_duration, cfg)
    return ('COMPLETED', final_pose, True)


def deg_to_rad(angles_deg: List[float]) -> List[float]:
    return [math.radians(a) for a in angles_deg]


def _mat_mult(A, B):
    return [
        [sum(A[i][k] * B[k][j] for k in range(4)) for j in range(4)]
        for i in range(4)
    ]


def _tf_rpy_xyz(xyz, rpy):
    cr, cp, cy = [math.cos(a) for a in rpy]
    sr, sp, sy = [math.sin(a) for a in rpy]
    # R = Rz(cy) * Ry(cp) * Rx(cr)
    r00 = cy * cp
    r01 = cy * sp * sr - sy * cr
    r02 = cy * sp * cr + sy * sr
    r10 = sy * cp
    r11 = sy * sp * sr + cy * cr
    r12 = sy * sp * cr - cy * sr
    r20 = -sp
    r21 = cp * sr
    r22 = cp * cr
    return [
        [r00, r01, r02, xyz[0]],
        [r10, r11, r12, xyz[1]],
        [r20, r21, r22, xyz[2]],
        [0.0, 0.0, 0.0, 1.0],
    ]


def _rot_z(angle_rad: float):
    c = math.cos(angle_rad)
    s = math.sin(angle_rad)
    return [
        [c, -s, 0.0, 0.0],
        [s,  c, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]


def forward_kinematics_tip(angles_deg: List[float]) -> Tuple[Tuple[float, float, float], Tuple[float, float, float]]:
    """Compute (tip_xyz_m, tip_z_axis_unit) in base_link frame matching official Elephant Robotics URDF."""
    rad = deg_to_rad(angles_deg)
    pi = math.pi

    # Exact official URDF transformations:
    # J1: origin 0 0 0.13156, rpy 0 0 0, rot_z
    T = _mat_mult(_tf_rpy_xyz([0.0, 0.0, 0.13156], [0.0, 0.0, 0.0]), _rot_z(rad[0]))
    # J2: origin 0 0 0, rpy 0 pi/2 -pi/2, rot_z
    T = _mat_mult(T, _mat_mult(_tf_rpy_xyz([0.0, 0.0, 0.0], [0.0, pi / 2, -pi / 2]), _rot_z(rad[1])))
    # J3: origin -0.1104 0 0, rpy 0 0 0, rot_z
    T = _mat_mult(T, _mat_mult(_tf_rpy_xyz([-0.1104, 0.0, 0.0], [0.0, 0.0, 0.0]), _rot_z(rad[2])))
    # J4: origin -0.096 0 0.06462, rpy 0 0 -pi/2, rot_z
    T = _mat_mult(T, _mat_mult(_tf_rpy_xyz([-0.096, 0.0, 0.06462], [0.0, 0.0, -pi / 2]), _rot_z(rad[3])))
    # J5: origin 0 -0.07318 0, rpy pi/2 -pi/2 0, rot_z
    T = _mat_mult(T, _mat_mult(_tf_rpy_xyz([0.0, -0.07318, 0.0], [pi / 2, -pi / 2, 0.0]), _rot_z(rad[4])))
    # J6: origin 0 0.0456 0, rpy -pi/2 0 0, rot_z
    T = _mat_mult(T, _mat_mult(_tf_rpy_xyz([0.0, 0.0456, 0.0], [-pi / 2, 0.0, 0.0]), _rot_z(rad[5])))
    # Scanner tip offset (5cm along flange z)
    T_tip = _mat_mult(T, _tf_rpy_xyz([0.0, 0.0, 0.05], [0.0, 0.0, 0.0]))

    tip_xyz = (round(T_tip[0][3], 4), round(T_tip[1][3], 4), round(T_tip[2][3], 4))
    tip_z_axis = (round(T[0][2], 4), round(T[1][2], 4), round(T[2][2], 4))
    return tip_xyz, tip_z_axis
