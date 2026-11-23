import json
import pytest
import rclpy
from std_msgs.msg import String

from mycobot_280_pi_scanner.rviz_scanner_node import RvizScannerNode


@pytest.fixture(scope="module")
def rclpy_init():
    if not rclpy.ok():
        rclpy.init()
    yield
    if rclpy.ok():
        rclpy.shutdown()


def test_rviz_scanner_standby_and_mission_trigger(rclpy_init):
    node = RvizScannerNode()
    
    # Secara default, robot harus standby di posisi UPRIGHT
    assert node.wait_for_mission is True
    assert node.is_scanning is False
    now = node.get_clock().now()
    phase, angles, _ = node._compute_motion(now)
    assert phase == 'UPRIGHT'
    assert angles == [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

    # Kirim perintah INSPECT
    cmd_msg = String()
    cmd_msg.data = json.dumps({
        "m_id": "M20261023-01",
        "h_id": "GH01",
        "cmd": "INSPECT",
        "trays": [1],
        "crit_lvl": 1,
        "ts": 1761200010
    })
    node._on_mission_cmd_raw(cmd_msg)

    # Robot harus beralih ke state scanning
    assert node.is_scanning is True
    phase_after, _, _ = node._compute_motion(now)
    assert phase_after == 'TRANSITION_TO_SCAN'

    node.destroy_node()
