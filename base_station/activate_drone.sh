#!/bin/bash
# activate_drone.sh — SSH into the drone and start the mission script.
#
# Required environment variables (set these before running, or in config/local.yaml):
#   DRONE_USER       — SSH username on the drone   (default: "drone")
#   DRONE_IP         — drone IP address             (default: "10.42.0.50")
#   DRONE_PASSWORD   — SSH password                 (REQUIRED — never commit this)
#   DRONE_SCRIPT_PATH — path to the mission script on the drone
#                       (default: "~/ARES/drone/mission/start_mission.py")

DRONE_USER="${DRONE_USER:-drone}"
DRONE_IP="${DRONE_IP:-10.42.0.50}"
DRONE_PASSWORD="${DRONE_PASSWORD:?Set DRONE_PASSWORD before running this script}"
DRONE_SCRIPT_PATH="${DRONE_SCRIPT_PATH:-~/ARES/drone/mission/start_mission.py}"

echo "Connecting to Drone ($DRONE_USER@$DRONE_IP)..."

# Ensure sshpass is installed
if ! command -v sshpass &> /dev/null; then
    echo "[*] sshpass not found. Installing..."
    sudo apt-get update && sudo apt-get install -y sshpass
fi

# Use sshpass to supply password automatically, disable StrictHostKeyChecking so it doesn't block on prompts,
# and execute the script based on its file extension (bash for .sh, python3 for .py) in the background using nohup
sshpass -p "$DRONE_PASSWORD" ssh -o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null "$DRONE_USER@$DRONE_IP" "nohup bash -c 'if [[ \"$DRONE_SCRIPT_PATH\" == *.sh ]]; then exec bash \"$DRONE_SCRIPT_PATH\"; else exec python3 \"$DRONE_SCRIPT_PATH\"; fi' > /dev/null 2>&1 &"

echo "Drone streams activated successfully."
