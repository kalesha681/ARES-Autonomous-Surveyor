#!/bin/bash
echo "=========================================="
echo "     ARES UAV - Base Station Pipeline      "
echo "=========================================="

# --- Single source of truth for all paths. ---
# Using $(pwd) ensures it works from wherever you place this folder.
# or wherever you move this folder later.
export ASCEND_BASE="$(pwd)"
export ASCEND_SHM="/dev/shm/ascend_data"
export ASCEND_LOGS="$ASCEND_BASE/logs"
export ASCEND_RECORDINGS="$ASCEND_BASE/recordings"
export ASCEND_DETECTED="$ASCEND_BASE/detected"

# Parse arguments
while [[ "$#" -gt 0 ]]; do
    case $1 in
        --demo)
            export ARES_DEMO_VIDEO="$(realpath "$2")"
            if [ ! -f "$ARES_DEMO_VIDEO" ]; then
                echo "[!] Error: Demo video file not found at '$2'"
                exit 1
            fi
            shift 2
            ;;
        *)
            echo "Unknown parameter passed: $1"
            exit 1
            ;;
    esac
done

if [ -n "$ARES_DEMO_VIDEO" ]; then
    echo "[*] DEMO MODE ACTIVATED: Using video $ARES_DEMO_VIDEO"
fi

if [ -z "$ARES_DEMO_VIDEO" ]; then
    sudo mkdir -p "$ASCEND_SHM"
    sudo chmod -R 777 "$ASCEND_SHM"
else
    mkdir -p "$ASCEND_SHM"
    chmod -R 777 "$ASCEND_SHM" 2>/dev/null || true
fi

mkdir -p "$ASCEND_LOGS"
mkdir -p "$ASCEND_RECORDINGS"
mkdir -p "$ASCEND_DETECTED"
chmod -R 777 "$ASCEND_LOGS" 2>/dev/null || true
chmod -R 777 "$ASCEND_RECORDINGS" 2>/dev/null || true
chmod -R 777 "$ASCEND_DETECTED" 2>/dev/null || true

cleanup () {
    echo -e "\n[!] Cleaning up background processes..."
    kill "$EDGE_PID" 2>/dev/null
    kill "$SERVER_PID" 2>/dev/null
    kill "$BASE_STATION_PID" 2>/dev/null
    sudo killall -9 gst-launch-1.0 mavlink2rest 2>/dev/null
    pkill -f edge_computing.py 2>/dev/null
    pkill -f server.py 2>/dev/null
    pkill -f activate_base_station.py 2>/dev/null
    exit 0
}

trap cleanup SIGINT SIGTERM EXIT

# --- Ensure UDP:5000 counting rule exists for live bitrate readout ---
# (iptables rules don't persist across reboots, so we re-apply here on every run)
if [ -z "$ARES_DEMO_VIDEO" ]; then
    if ! sudo iptables -C INPUT -p udp --dport 5000 -j ACCEPT 2>/dev/null; then
        echo "[*] Adding iptables counting rule for video bitrate (UDP:5000)..."
        sudo iptables -I INPUT -p udp --dport 5000 -j ACCEPT
    else
        echo "[*] iptables counting rule for UDP:5000 already present."
    fi
fi

echo '{"status": "Booting", "best_match": "None", "score": 0.0}' > "$ASCEND_SHM/ai_results.json"

if [ -z "$ARES_DEMO_VIDEO" ]; then
    sudo killall -9 gst-launch-1.0 mavlink2rest python3 2>/dev/null
else
    pkill -f edge_computing.py 2>/dev/null
    pkill -f server.py 2>/dev/null
    pkill -f communication.py 2>/dev/null
fi
sleep 3

if [ -z "$ARES_DEMO_VIDEO" ]; then
    echo "[*] Starting MAVLink REST API..."
    # Ensure the binary has execute permissions
    chmod +x ./mavlink2rest
    ./mavlink2rest --connect udpin:0.0.0.0:14550 --server 0.0.0.0:8088 > "$ASCEND_LOGS/mavlink2rest.log" 2>&1 &
    sleep 5
else
    echo "[*] DEMO MODE: Skipping MAVLink REST API..."
fi

echo "[*] Hosting Local Web Dashboard..."
python3 server.py > "$ASCEND_LOGS/http_server.log" 2>&1 &
SERVER_PID=$!
sleep 2

if [ -z "$ARES_DEMO_VIDEO" ]; then
    echo "[*] Starting Base Station Arduino Link..."
    python3 "$ASCEND_BASE/activate_base_station.py" >> "$ASCEND_LOGS/base_station.log" 2>&1 &
    BASE_STATION_PID=$!
    sleep 2
else
    echo "[*] DEMO MODE: Skipping Base Station Arduino Link..."
fi

if [ -z "$ARES_DEMO_VIDEO" ]; then
    echo "[*] Setting Jetson Nano to max performance mode..."
    sudo nvpmodel -m 0 2>/dev/null
    sudo jetson_clocks 2>/dev/null
fi

echo "[*] Starting Edge Computing (AI Vision)..."
python3 "$ASCEND_BASE/ascend_vision/main.py" >> "$ASCEND_LOGS/edge_computing.log" 2>&1 &
EDGE_PID=$!
sleep 3

if [ -z "$ARES_DEMO_VIDEO" ]; then
    echo "[*] Starting Communication & Sync Node..."
    sudo -E python3 communication.py >> "$ASCEND_LOGS/com.log" 2>&1
    COM_EXIT=$?
else
    echo "[*] DEMO MODE: Starting Communication & Sync Node..."
    python3 communication.py >> "$ASCEND_LOGS/com.log" 2>&1
    COM_EXIT=$?
fi

echo "=========================================="
echo "[!] com.py exited (code $COM_EXIT). Cleaning up..."
echo "=========================================="


