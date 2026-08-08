#!/bin/bash

DRONE_USER="raalab"         
DRONE_IP="10.42.0.50"      
DRONE_PASSWORD="raalab@123"
DRONE_SCRIPT_PATH="/home/raalab/boundary/start_mission.py" 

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
