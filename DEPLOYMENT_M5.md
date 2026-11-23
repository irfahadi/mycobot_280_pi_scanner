# Panduan Deployment Elephant Robotics myCobot 280 M5

Paket ini telah dikonfigurasi secara penuh untuk kompatibilitas dengan **Elephant Robotics myCobot 280 M5 (M5Stack Basic / ESP32)**.

---

## 1. Perbedaan Utama Hardware (M5 vs Pi)

| Parameter | myCobot 280 Pi | myCobot 280 M5 |
| :--- | :--- | :--- |
| **Koneksi Controller** | Internal GPIO UART | **Kabel USB Type-C** ke PC/Laptop |
| **Port Serial Standar** | `/dev/ttyAMA0` | **`/dev/ttyUSB0`** (atau `/dev/ttyACM0`) |
| **Default Baud Rate** | `1000000` bps | **`115200`** bps |
| **Bentuk Base** | Raspberry Pi 4 Enclosure | **M5Stack Basic (Layar LCD + 3 Tombol)** |
| **Pustaka Python** | `pymycobot` (MyCobot280/MyCobot) | `pymycobot` (MyCobot280 / MyCobot) |

---

## 2. Persiapan Koneksi USB & Izin Serial

### A. Izin Akses Serial Linux
Jika port USB belum memiliki izin akses, masukkan user ke grup `dialout`:
```bash
sudo usermod -a -G dialout $USER
sudo chmod 666 /dev/ttyUSB0
```
*(Atau jalankan script otomatis: `bash scripts/setup_m5_udev.sh`)*

### B. Jika Menggunakan WSL 2 (Windows Subsystem for Linux)
Jika menjalankan ROS 2 dari dalam WSL di Windows, forward perangkat USB dari PowerShell Windows menggunakan `usbipd`:
```powershell
# Jalankan di PowerShell Windows (Administrator):
usbipd list
# Temukan busid perangkat CP210x / CH9102 (misal 1-4)
usbipd bind --busid 1-4
usbipd attach --wsl --busid 1-4
```
Lalu verifikasi di terminal WSL/Ubuntu:
```bash
ls -l /dev/ttyUSB*
```

---

## 3. Uji Diagnostik Koneksi M5

Jalankan script diagnostik bawaan untuk memverifikasi sambungan hardware, servo power, dan pembacaan sudut:
```bash
# Melalui ros2 run:
ros2 run mycobot_280_pi_scanner check_m5_connection

# Atau langsung via python:
python3 -m mycobot_280_pi_scanner.check_m5 --port /dev/ttyUSB0 --baud 115200
```

---

## 4. Menjalankan Deployment Hardware (Real Robot)

Jalankan node kontrol hardware myCobot 280 M5:
```bash
# Menjalankan kontrol hardware langsung (default port=/dev/ttyUSB0, baud=115200):
ros2 launch mycobot_280_pi_scanner real_device.launch.py

# Atau dengan rviz visualisasi bersamaan:
ros2 launch mycobot_280_pi_scanner real_device.launch.py with_rviz:=true

# Atau menggunakan launch file khusus M5:
ros2 launch mycobot_280_pi_scanner real_device_m5.launch.py
```

### Parameter yang Dapat Disesuaikan:
- `port`: Port serial perangkat (default: `/dev/ttyUSB0`).
- `baud`: Baud rate (default: `115200`).
- `speed`: Kecepatan pergerakan servo (default: `40`).
- `wait_for_mission`: Tunggu sinyal misi MQTT `INSPECT` (default: `false` pada hardware, `true` pada sim).
- `upright_duration`: Durasi posisi tegak lurus (default: `5.0` detik).
- `scan_duration`: Durasi pemindaian melengkung ke depan (default: `30.0` detik).
- `force_sim_joint_states`: Paksa animasi simulasi jika feedback hardware mati (default: `false`).

---

## 5. Menjalankan Simulasi RViz2 (M5 Model)

Untuk memvisualisasikan model 3D myCobot 280 M5 dengan baki semai padi, kamera, dan trajectory:
```bash
# Menjalankan simulasi RViz2 (menunggu perintah misi MQTT atau trigger manual):
ros2 launch mycobot_280_pi_scanner rviz_sim.launch.py

# Atau dengan launch file khusus M5:
ros2 launch mycobot_280_pi_scanner rviz_sim_m5.launch.py
```

### Trigger Pemindaian:
- **Melalui MQTT:**
  Kirim perintah `INSPECT` ke topik `gh01/agent/mission/command`.
- **Melalui ROS 2 Topic:**
  ```bash
  ros2 topic pub --once /scan/trigger std_msgs/msg/Empty "{}"
  ```
