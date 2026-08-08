import time
import requests
import serial
import sys
import os
import json

# --- CONFIGURATION ---
SERIAL_PORT = '/dev/ttyACM0'  # NOTE: Change to /dev/ttyUSB0 if your Arduino uses a CH340 chip
BAUD_RATE = 9600

# Battery status file — uses ASCEND_BASE if set (exported by main.sh), else falls back to this script's folder
ASCEND_BASE = os.environ.get("ASCEND_BASE", os.path.dirname(os.path.abspath(__file__)))
BATTERY_STATUS_FILE = os.path.join(ASCEND_BASE, "battery_status.txt")
DRONE_STATUS_FILE = os.path.join(ASCEND_BASE, "full_drone_status.json")

print("=========================================")
print("  BASE STATION ARDUINO LINK ACTIVATED    ")
print("=========================================")

# 1. Connect to Arduino (Bulletproof retry loop)
arduino = None
while arduino is None:
    try:
        arduino = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=1)
        print(f"[+] Connected to Arduino on {SERIAL_PORT}")
        time.sleep(2)  # Give Arduino 2 seconds to reboot after serial connect
    except Exception as e:
        print(f"[!] Waiting for Arduino on {SERIAL_PORT}... Error: {e}")
        time.sleep(2)

previous_drone_status = "Idle"
loop_count = 0

print(f"[*] Listening for Drone Status from {DRONE_STATUS_FILE}...")
print(f"[*] Battery status will be written to {BATTERY_STATUS_FILE}")


def write_battery_status(status):
    """Atomically write the battery status so readers (like the website) never see a half-written file."""
    tmp_path = BATTERY_STATUS_FILE + ".tmp"
    try:
        with open(tmp_path, "w") as f:
            f.write(status)
        os.replace(tmp_path, BATTERY_STATUS_FILE)  # atomic rename on same filesystem
        print(f"[BATTERY] Status written -> {status}")
    except Exception as e:
        print(f"[!] Failed to write battery status: {e}")


# 2. Continuous State Machine
while True:
    loop_count += 1
    try:
        if os.path.exists(DRONE_STATUS_FILE):
            with open(DRONE_STATUS_FILE, 'r') as f:
                json_data = json.load(f)
            
            current_status = json_data.get("status", "Idle")

            if current_status != previous_drone_status:
                print(f"[DEBUG] Status changed from {previous_drone_status} to {current_status}")

                # Trigger TAKEOFF
                if current_status == "Takeoff":
                    print("[>>] Drone TAKEOFF! Sending 'T' to Arduino.")
                    arduino.write(b'T\n')
                    arduino.flush()
                    write_battery_status("Discharging")

                # Trigger LAND
                elif current_status == "Landed":
                    print("[<<] Drone LANDED! Sending 'L' to Arduino.")
                    arduino.write(b'L\n')
                    arduino.flush()
                    write_battery_status("Charging")

                previous_drone_status = current_status

    except json.JSONDecodeError:
        pass # Ignore incomplete JSON reads
    except serial.SerialException:
        print("[!] FATAL: Arduino disconnected mid-flight!")
        sys.exit(1)
    except Exception as e:
        print(f"[!] Unexpected error in loop: {e}")

    time.sleep(0.5)  # Run twice a second (zero CPU load)
