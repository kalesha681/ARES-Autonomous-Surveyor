#!/bin/bash
# =========================================================
# Setup script to configure ASCEND pipeline to run at boot
# =========================================================

set -e

SERVICE_FILE="$(pwd)/ascend.service"
TARGET_FILE="/etc/systemd/system/ascend.service"

if [ ! -f "$SERVICE_FILE" ]; then
    echo "[-] Error: ascend.service not found in current directory ($(pwd))"
    exit 1
fi

echo "[*] Installing systemd service from $SERVICE_FILE..."
sudo cp "$SERVICE_FILE" "$TARGET_FILE"
sudo chmod 644 "$TARGET_FILE"

echo "[*] Reloading systemctl daemon..."
sudo systemctl daemon-reload

echo "[*] Enabling ascend.service to start automatically on system boot..."
sudo systemctl enable ascend.service

echo "[*] Starting ascend.service immediately..."
sudo systemctl restart ascend.service

echo "========================================================="
echo "[+] SUCCESS! ascend.service is installed and enabled."
echo "    - It will automatically run ./main.sh every time the board powers on."
echo "    - To check status:  ./manage_service.sh status"
echo "    - To stop service:  ./manage_service.sh stop"
echo "    - To view logs:     ./manage_service.sh logs"
echo "========================================================="
