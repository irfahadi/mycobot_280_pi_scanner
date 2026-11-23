import os
import xml.etree.ElementTree as ET
import yaml
import pytest
import rclpy

from mycobot_280_pi_scanner.kinematics import JOINT_NAMES
from mycobot_280_pi_scanner.check_m5 import scan_serial_ports


@pytest.fixture(scope="module")
def rclpy_init():
    if not rclpy.ok():
        rclpy.init()
    yield
    if rclpy.ok():
        rclpy.shutdown()


def test_m5_urdf_structure():
    pkg_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    urdf_path = os.path.join(pkg_dir, 'urdf', 'mycobot_280_m5.urdf')
    assert os.path.exists(urdf_path), f"URDF M5 file not found: {urdf_path}"

    tree = ET.parse(urdf_path)
    root = tree.getroot()
    assert root.tag == 'robot'
    assert root.attrib.get('name') == 'mycobot_280_m5'

    # Check joints
    joint_elements = {j.attrib['name'] for j in root.findall('joint')}
    for j_name in JOINT_NAMES:
        assert j_name in joint_elements, f"Missing joint: {j_name}"

    assert 'flange_to_scanner_tip' in joint_elements
    assert 'flange_to_camera' in joint_elements
    assert 'camera_to_optical' in joint_elements

    # Check links
    link_elements = {link.attrib['name'] for link in root.findall('link')}
    assert 'base_link' in link_elements
    assert 'scanner_tip' in link_elements
    assert 'camera_link' in link_elements
    assert 'camera_optical_frame' in link_elements


def test_m5_rviz_config():
    pkg_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    rviz_path = os.path.join(pkg_dir, 'rviz', 'mycobot_280_m5.rviz')
    assert os.path.exists(rviz_path), f"RViz M5 file not found: {rviz_path}"

    with open(rviz_path, 'r', encoding='utf-8') as f:
        data = yaml.safe_load(f)

    assert 'Visualization Manager' in data
    assert 'Displays' in data['Visualization Manager']


def test_device_scanner_defaults(rclpy_init, monkeypatch):
    # Mock MyCobot to avoid connecting to real hardware during unit test
    class DummyMyCobot:
        def __init__(self, port, baudrate):
            self.port = port
            self.baudrate = baudrate
        def power_on(self):
            pass
        def send_angles(self, angles, speed):
            pass
        def get_angles(self):
            return [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

    import mycobot_280_pi_scanner.device_scanner_node as dev_mod
    monkeypatch.setattr(dev_mod, '_MyCobotClass', DummyMyCobot)

    node = dev_mod.DeviceScannerNode()
    assert node.port == '/dev/ttyUSB0'
    assert node.baud == 115200
    assert node.speed == 40
    assert node.wait_for_mission is False
    node.destroy_node()


def test_scan_serial_ports():
    ports, by_id = scan_serial_ports()
    assert isinstance(ports, list)
    assert isinstance(by_id, list)
