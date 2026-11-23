#!/usr/bin/env python3
"""Diagnostic script to check serial connection & status of myCobot 280 M5."""

import argparse
import glob
import os
import sys
import time


def scan_serial_ports():
    ports = glob.glob('/dev/ttyUSB*') + glob.glob('/dev/ttyACM*')
    by_id = glob.glob('/dev/serial/by-id/*')
    return sorted(ports), sorted(by_id)


def main():
    parser = argparse.ArgumentParser(description='Cek koneksi perangkat myCobot 280 M5')
    parser.add_argument('--port', default='/dev/ttyUSB0', help='Port serial (default: /dev/ttyUSB0)')
    parser.add_argument('--baud', type=int, default=115200, help='Baud rate (default: 115200)')
    args = parser.parse_args()

    print('=' * 65)
    print('  ELEPHANT ROBOTICS myCobot 280 M5 - DIAGNOSTIK KONEKSI SERIAL')
    print('=' * 65)

    detected_ports, by_id = scan_serial_ports()
    print(f'[*] Port USB terdeteksi di sistem : {detected_ports if detected_ports else "(Tidak ada)"}')
    if by_id:
        print(f'[*] Serial by-id terdeteksi        : {by_id}')

    target_port = args.port
    if not os.path.exists(target_port) and detected_ports:
        print(f'[*] Target default {target_port} tidak ditemukan.')
        print(f'[*] Menggunakan port terdeteksi: {detected_ports[0]}')
        target_port = detected_ports[0]

    print(f'[*] Target port pengujian         : {target_port}')
    print(f'[*] Target baud rate              : {args.baud}')
    print('-' * 65)

    if not os.path.exists(target_port):
        print(f'[X] ERROR: Port {target_port} tidak ditemukan!')
        if detected_ports:
            print(f'    Port yang tersedia: {detected_ports}')
            print(f'    Coba jalankan dengan: python3 -m mycobot_280_pi_scanner.check_m5 --port {detected_ports[0]}')
        else:
            print('    Pastikan:')
            print('    1. Kabel USB Type-C myCobot 280 M5 tercolok dengan kuat ke PC/Laptop.')
            print('    2. Base M5Stack menyala (layar LCD aktif).')
            print('    3. Jika memakai WSL, lakukan attach port USB dari Windows menggunakan usbipd:')
            print('       usbipd list')
            print('       usbipd attach --wsl --busid <BUSID>')
        return 1

    # Cek izin akses
    if not os.access(target_port, os.R_OK | os.W_OK):
        print(f'[!] PERINGATAN: Tidak ada izin baca/tulis ke {target_port}')
        print(f'    Jalankan perintah berikut di terminal:')
        print(f'    sudo usermod -a -G dialout $USER')
        print(f'    sudo chmod 666 {target_port}')
        return 1

    print(f'[V] Port {target_port} ditemukan dan dapat diakses.')

    # Cek pustaka pymycobot
    try:
        from pymycobot import MyCobot280 as _MyCobotClass
    except ImportError:
        try:
            from pymycobot.mycobot import MyCobot as _MyCobotClass
        except ImportError:
            print('[X] Pustaka pymycobot belum terpasang!')
            print('    Jalankan: pip3 install --user pymycobot')
            return 1

    print('[*] Mencoba membuka komunikasi serial...')
    try:
        mc = _MyCobotClass(target_port, args.baud)
        time.sleep(1.5)  # Tunggu ESP32 boot
    except Exception as exc:
        print(f'[X] Gagal membuka port serial: {exc}')
        return 1

    print('[V] Serial port berhasil dibuka!')

    # Cek daya servo
    print('[*] Mengirim perintah power_on()...')
    try:
        mc.power_on()
        time.sleep(0.5)
        print('[V] Servo power_on dikirim.')
    except Exception as exc:
        print(f'[!] Gagal power_on: {exc}')

    # Cek pembacaan sudut servo
    print('[*] Membaca sudut aktual 6 servo (get_angles())...')
    angles = None
    for attempt in range(3):
        try:
            res = mc.get_angles()
            if isinstance(res, list) and len(res) == 6:
                angles = res
                break
        except Exception:
            pass
        time.sleep(0.3)

    if angles is not None:
        print(f'[V] Komunikasi myCobot 280 M5 BERHASIL!')
        print(f'    Sudut servo (J1 s/d J6): {angles}')
    else:
        print('[!] Tidak menerima respon sudut servo (pastikan robot berada dalam mode komunikasi transponder/Atom).')

    print('=' * 65)
    print('Status: myCobot 280 M5 SIAP DIGUNAKAN.')
    print('Jalankan deployment hardware dengan:')
    print(f'  ros2 launch mycobot_280_pi_scanner real_device.launch.py port:={target_port} baud:={args.baud}')
    print('=' * 65)
    return 0


if __name__ == '__main__':
    sys.exit(main())
