#!/bin/bash

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd -- "$SCRIPT_DIR/../.." && pwd)"
STATUS_FILE="$PROJECT_ROOT/mission_status.json"

if [ ! -f "$STATUS_FILE" ] && [ -f "$PROJECT_ROOT/drone/agent/mission_status.json" ]; then
    STATUS_FILE="$PROJECT_ROOT/drone/agent/mission_status.json"
fi

BASE_STATION_IP="${ARES_BASE_STATION_IP:-10.42.0.1}"
PORT="8000"

echo "[*] Base Station IP: $BASE_STATION_IP"
echo "[*] Starting mission status sync to Base Station..."

while true; do
    # Only try to send if the JSON file actually exists
    if [ -f "$STATUS_FILE" ]; then
        curl -s -X POST "http://$BASE_STATION_IP:$PORT/api/drone-status" \
             -H "Content-Type: application/json" \
             -d @"$STATUS_FILE" > /dev/null
    fi
    sleep 1
done
