#!/bin/bash

# Automatically extract the Base Station's IP from the SSH connection variable
BASE_STATION_IP=$(echo http://10.42.0.1 | awk '{print $1}')
PORT="8000"

echo "[*] Detected Base Station IP: 10.42.0.1"
echo "[*] Starting mission status sync to Base Station..."

while true; do
    # Only try to send if the JSON file actually exists
    if [ -f "mission_status.json" ]; then
        curl -s -X POST "http://10.42.0.1:8000/api/drone-status" \
             -H "Content-Type: application/json" \
             -d @mission_status.json > /dev/null
    fi
    sleep 1
done
