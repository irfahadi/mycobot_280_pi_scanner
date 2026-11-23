# myCobot 280 M5 Scanner ROS 2 Package

Paket ROS 2 untuk pengendalian dan simulasi lengan robot 6-DOF **Elephant Robotics myCobot 280 M5** (dan kompatibel dengan versi Pi).

## Fitur Utama
1. **Dukungan Penuh myCobot 280 M5**: Koneksi USB-Serial standar (`/dev/ttyUSB0`, baudrate `115200`).
2. **Kinematics & Smooth Motion**: Gerakan posisi berdiri tegak (upright standby) dan pemindaian tray bibit tanaman (forward angled scanning trajectory) dengan easing sinus/cosine yang halus.
3. **Simulasi RViz2 Standalone**: Dilengkapi model URDF 3D visual myCobot 280 M5 (enclosure M5Stack LCD & tombol), baki bibit padi (`/world/seedling_tray`), camera link fisik, dan jejak trajectory scanner.
4. **Integrasi Misi MQTT**: Menerima trigger inspeksi baki dari broker MQTT (`INSPECT` command).
5. **Tool Diagnostik**: Dilengkapi utilitas pengecekan port USB dan koneksi M5 (`check_m5_connection`).

## Cara Build & Penggunaan
```bash
cd ~/ros2_ws
colcon build --packages-select mycobot_280_pi_scanner
source install/setup.bash

# Cek koneksi hardware:
ros2 run mycobot_280_pi_scanner check_m5_connection

# Simulasi RViz2:
ros2 launch mycobot_280_pi_scanner rviz_sim.launch.py

# Hardware myCobot 280 M5:
ros2 launch mycobot_280_pi_scanner real_device.launch.py port:=/dev/ttyUSB0 baud:=115200
```
Lihat [DEPLOYMENT_M5.md](file:///home/tesis/ros2_ws/src/mycobot_280_pi_scanner/DEPLOYMENT_M5.md) untuk rincian konfigurasi hardware lengkap.
