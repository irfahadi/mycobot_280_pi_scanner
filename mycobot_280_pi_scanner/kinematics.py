"""Kinematics & trajectory generator for Elephant Robotics myCobot 280 Pi (2023).

Timeline:
  1. Phase 1 (0 .. upright_duration):
     Robot stands completely straight upright: [0, 0, 0, 0, 0, 0] deg.
  2. Smooth transition (transition_duration):
     Cosine-eased interpolation from upright to forward-scanning start pose.
  3. Phase 2 (scan_duration):
     End-effector points forward at ~45° from vertical using the pitch constraint:
         J2 + J3 + J4 = pitch_sign * pitch_total_deg
     while performing a slow, smooth 2D sweep scan across the workspace
     (base yaw J1 sweep + subtle radial reach modulation on J2/J3/J4).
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

# Approximate link lengths (meters) matching mycobot_280_pi.urdf
L_BASE = 0.13156
L_UPPER = 0.1104
L_FORE = 0.0960
L_WRIST1 = 0.06639
L_WRIST2 = 0.0440
L_FLANGE_TIP = 0.0240 + 0.0300  # flange + scanner tip


@dataclass
class ScanConfig:
    upright_duration: float = 60.0      # Phase 1: 1 minute straight up
    transition_duration: float = 5.0    # Smooth transition to forward scan pose (longer = smoother)
    scan_duration: float = 60.0         # Phase 2: 1 minute forward scanning
    pitch_sign: float = 1.0             # +1.0 or -1.0 depending on hardware calibration
    pitch_total_deg: float = 135.0      # Pitch constraint: J2+J3+J4 = this value (~135 = 45° from vertical)
    yaw_amplitude_deg: float = 40.0     # J1 sweep range: [-40, +40] deg (narrower, more controlled)
    yaw_cycles: float = 2.0            # Number of full left-right sweeps during scan (slower)
    radial_cycles: float = 1.0          # Number of radial in-out bands during scan (slower)
    j2_center_deg: float = 45.0         # Shoulder center angle for 45° forward pose
    j3_center_deg: float = 50.0         # Elbow center angle for 45° forward pose
    j2_amp_deg: float = 5.0             # Radial modulation on shoulder (subtler)
    j3_amp_deg: float = -6.0            # Counter-modulation on elbow (subtler)
    keep_tool_yaw: bool = False         # If True, J6 counter-rotates -J1


def _smoothstep(u: float) -> float:
    '''Cosine-eased smooth interpolation in [0, 1].'''
    u_clamped = max(0.0, min(1.0, u))
    return 0.5 * (1.0 - math.cos(math.pi * u_clamped))


def _scan_angles_deg(scan_t: float, cfg: ScanConfig) -> List[float]:
    '''Compute 6 joint angles (degrees) with end-effector pointing ~45° forward.'''
    progress = max(0.0, min(1.0, scan_t / max(cfg.scan_duration, 1e-6)))
    s = 1.0 if cfg.pitch_sign >= 0.0 else -1.0

    # Smooth sinusoidal base yaw sweep (slower, narrower)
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
    '''Return (phase_name, angles_deg, is_finished) for elapsed_sec.'''
    upright_pose = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

    # Phase 1: Stand straight upright for 1 minute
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

    # Phase 2: Forward-angled scanning for 1 minute
    t_scan = t_trans - cfg.transition_duration
    if t_scan <= cfg.scan_duration:
        angles = _scan_angles_deg(t_scan, cfg)
        return ('FORWARD_SCANNING', angles, False)

    # Completed: hold final scan pose
    final_pose = _scan_angles_deg(cfg.scan_duration, cfg)
    return ('COMPLETED', final_pose, True)


def deg_to_rad(angles_deg: List[float]) -> List[float]:
    return [math.radians(a) for a in angles_deg]


def forward_kinematics_tip(angles_deg: List[float]) -> Tuple[Tuple[float, float, float], Tuple[float, float, float]]:
    '''Compute (tip_xyz_m, tip_z_axis_unit) in base_link frame for verification & markers.'''
    j1, j2, j3, j4, _j5, _j6 = [math.radians(a) for a in angles_deg]
    # Planar radial (r) and vertical (z) in the J1 vertical plane
    a2 = j2
    a23 = j2 + j3
    a234 = j2 + j3 + j4

    r = (
        L_UPPER * math.sin(a2)
        + L_FORE * math.sin(a23)
        + (L_WRIST1 + L_WRIST2 + L_FLANGE_TIP) * math.sin(a234)
    )
    z = (
        L_BASE
        + L_UPPER * math.cos(a2)
        + L_FORE * math.cos(a23)
        + (L_WRIST1 + L_WRIST2 + L_FLANGE_TIP) * math.cos(a234)
    )
    x = r * math.cos(j1)
    y = r * math.sin(j1)

    # Unit vector along end-effector Z-axis
    zx = math.sin(a234) * math.cos(j1)
    zy = math.sin(a234) * math.sin(j1)
    zz = math.cos(a234)
    return (x, y, z), (zx, zy, zz)
