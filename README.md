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
Lihat [DEPLOYMENT_M5.md](DEPLOYMENT_M5.md) untuk rincian konfigurasi hardware lengkap.

## Executor misi myAGV (eksperimen kolaborasi, pola lorong lurus)

`agv_executor_node` menjalankan sisi myAGV dari `KONTRAK_MISI_JETSON_MYAGV.md` (repo tesis,
folder `eksperimen_perangkat_nyata/`). Jetson (`rice_vision_ros2`, node `agv_mission_bridge_node`)
mengirim goal per area lewat LAN/DDS; node ini menggerakkan basis lurus di sumbu lorong dan
mengarahkan lengan ke kanan/kiri.

Robot **tidak** kembali sendiri ke titik awal setelah misi. Operator memindahkannya ke titik awal
sebelum setiap run. Goal pertama setiap misi membawa `"reset_origin": true`, sehingga executor
menjadikan posisi robot saat itu sebagai x = 0 (bingkai lorong baru). Flag ini diabaikan bila
executor masih sibuk.

```
titik awal (x=0) ──► S12 (x≈1,20 m): RIGHT = area 1, LEFT = area 2 ──► S34 (x≈2,70 m): RIGHT = area 3, LEFT = area 4  [selesai, robot diam di S34]
```

| Topik (`std_msgs/String`, JSON) | Arah | Isi |
|---|---|---|
| `/agv/goal_json` | Jetson → AGV | `{m_id, area_id, seq, station_id, target_x_m, arm_side, max_speed_mps, nav_timeout_s, ...}` |
| `/agv/area_done_json` | Jetson → AGV | `{m_id, seq}`, foto/klasifikasi area selesai, lengan boleh STOW |
| `/agv/cancel_json` | Jetson → AGV | `{m_id, reason}` |
| `/agv/feedback_json` | AGV → Jetson | `ACCEPTED → [ARM_STOWING] → [MOVING] → ARRIVED → ARM_MOVING → SCAN_READY → ARM_STOWING → DONE`, juga `BUSY`, `DUPLICATE`, `FAILED{err_code}`, `CANCELLED` |
| `/agv/heartbeat_json` | AGV → Jetson | 1 Hz: state, x, lateral, heading, `bat_pct`, pose lengan |
| `/scan_phase` | AGV → Jetson | `FORWARD_SCANNING` hanya selama `SCAN_READY` (camera_node `sync_with_scanner`) |

Topik masukan lain: `/odom`, `/battery_state`, `/agv/obstacle` (Bool), `/agv/estop` (Bool),
`/agv/reset_origin` (Empty, set titik awal = pose sekarang secara manual; tidak wajib karena goal pertama sudah membawa `reset_origin`). Keluaran: `/cmd_vel`, `/joint_states`.

Aturan keselamatan dan kode galat:
- **Interlock:** basis hanya bergerak bila lengan STOW; goal baru saat lengan terbuka → `ARM_STOWING` dulu.
- **Idempoten:** goal identik → `DUPLICATE` (tanpa gerak ulang); misi lain saat sibuk → `BUSY`.
- Kode galat: 10 terhalang, 11 timeout navigasi, 12 simpangan lateral/heading, 20 lengan tidak mencapai pose,
  21 `area_done` tidak datang, 22 lengan gagal STOW, 30 baterai kritis, 40 e-stop, 50 goal tidak valid.

```bash
# di myAGV (ROS 2; driver basis myAGV harus menerbitkan /odom dan menerima /cmd_vel)
export ROS_DOMAIN_ID=42
export CYCLONEDDS_URI=file://$HOME/cyclonedds-lan.xml    # ikat DDS ke eth0
ros2 launch mycobot_280_pi_scanner agv_executor.launch.py
# sebelum tiap run: letakkan robot di titik awal, sejajar lorong, lengan STOW.
# x = 0 di-set otomatis oleh goal pertama misi (reset_origin=true).

# uji tanpa hardware (lengan & basis tiruan)
ros2 launch mycobot_280_pi_scanner agv_executor.launch.py arm_mode:=sim base_mode:=sim
```

Kalibrasi pose `pose_right` / `pose_left` dan jarak stasiun di `config/agv_executor.yaml` serta
`area_map.yaml` (rice_vision_ros2), lalu **bekukan selama 30 run**. `sweep_points > 1` belum
diimplementasikan; setiap area dipindai dengan satu pose.

Uji logika tanpa ROS/hardware:

```bash
python3 -m pytest -q tests/test_agv_executor.py
```
