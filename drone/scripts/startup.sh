#!/bin/bash

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd -- "$SCRIPT_DIR/../.." && pwd)"

cd "$PROJECT_ROOT" || exit 1

# Base station IP — override via environment for non-default networks.
# Default is the USB-tethered Wi-Fi hotspot address (10.42.0.1).
BASE_STATION_IP="${ARES_BASE_STATION_IP:-10.42.0.1}"

echo "=========================================="
echo "    ARES UAV - Drone Systems Activated    "
echo "=========================================="

# 1. Cleanup old streams (added sync_status.sh to cleanup)
sudo killall -9 gst-launch-1.0 mavproxy.py sync_status.sh 2>/dev/null
sudo systemctl restart nvargus-daemon.service
sleep 2

# 2. Start MAVLink Forwarding
echo "[*] Starting MAVLink Telemetry..."
mavproxy.py --master=/dev/ttyACM1 --baudrate=115200 \
  --out=udp:${BASE_STATION_IP}:14550 \
  --out=udp:127.0.0.1:14550 \
  --daemon &

# 3. Start Mission Status Sync (The script we just created)
echo "[*] Starting Mission Status Sync..."
"$SCRIPT_DIR/sync_status.sh" &
SYNC_PID=$!

# 4. Start High-Speed Video Stream (Added '&' at the end to prevent blocking!)
echo "[*] Starting Video Stream on /dev/video2..."
gst-launch-1.0 -v v4l2src device=/dev/video2 ! 'video/x-raw,format=YUY2,width=1280,height=720,framerate=30/1' ! nvvidconv ! 'video/x-raw(memory:NVMM),format=I420' ! nvv4l2h264enc ! h264parse ! tee name=t \
  t. ! queue ! rtph264pay config-interval=1 pt=96 ! udpsink host=${BASE_STATION_IP} port=5000 sync=false \
  t. ! queue ! rtph264pay config-interval=1 pt=96 ! udpsink host=127.0.0.1 port=5005 sync=false &

# 5. Define the cleanup function 
cleanup () {
    echo -e "\n[!] Script interrupted by User... cleaning up..."
    kill $SYNC_PID 2>/dev/null
    exit 1
}
trap cleanup SIGINT
echo "Script is running... press ctrl+c to stop me"

# 6. Watch the loop 
while true; do
      sleep 1
done
