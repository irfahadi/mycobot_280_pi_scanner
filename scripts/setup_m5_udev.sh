#!/usr/bin/env bash
# Script setup udev rules untuk myCobot 280 M5
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PKG_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
RULES_SRC="${PKG_DIR}/udev/99-mycobot-m5.rules"
RULES_DEST="/etc/udev/rules.d/99-mycobot-m5.rules"

echo "=== Setup Izin USB & Udev Rules myCobot 280 M5 ==="

# Tambahkan user saat ini ke grup dialout
if groups "$USER" | grep &>/dev/null '\bdialout\b'; then
    echo "✓ User '$USER' sudah terdaftar di grup 'dialout'."
else
    echo "Menambahkan user '$USER' ke grup 'dialout'..."
    sudo usermod -a -G dialout "$USER"
    echo "✓ Berhasil. Catatan: Lakukan relogin atau jalankan 'newgrp dialout' untuk menerapkan perubahan grup."
fi

# Salin rules udev bila berjalan di lingkungan Linux dengan udev
if [ -f "$RULES_SRC" ]; then
    echo "Menyalin rules ke ${RULES_DEST}..."
    sudo cp "$RULES_SRC" "$RULES_DEST"
    if command -v udevadm &>/dev/null; then
        sudo udevadm control --reload-rules && sudo udevadm trigger || true
        echo "✓ Rules udev berhasil diperbarui."
    fi
fi

echo "=== Selesai. myCobot 280 M5 dapat diakses melalui /dev/ttyUSB0 atau symlink /dev/mycobot ==="
