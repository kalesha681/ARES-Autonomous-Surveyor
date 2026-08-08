# Hardware & Assembly

## Bill of Materials (BOM)

| Component | Details |
|-----------|---------|
| **Flight Controller** | Pixhawk — runs ArduPilot/PX4, ARES talks to it over MAVLink via MAVSDK |
| **Drone Computer** | NVIDIA Jetson Nano 4 GB — runs the mission script and streams video |
| **Base Station Computer** | NVIDIA Jetson Orin Nano Super + Arduino Mega — AI inference, GCS, charging control |
| **Camera** | Intel RealSense D455 — used for HSV line detection, AprilTag landing |
| **Optical Flow** | PX4Flow — provides velocity estimates for GPS-denied position hold |
| **Battery** | 4S LiPo, ~18 min flight at 17.33 A average draw |
| **Network** | TP-Link Wi-Fi AP — local network for MAVLink UDP and H.264 video |

## Electrical Wiring

> **TODO (Contributor Task):** Fill in the exact physical pinouts used for the Arduino Mega to Jetson Orin Nano Super and Pixhawk serial connections.

| Device | Interface | Pin (Device) | Pin (Controller) | Voltage | Purpose |
| ------ | --------- | ------------ | ---------------- | ------- | ------- |
| Arduino Mega | USB Serial | USB-B | USB-A (Jetson) | 5V | BMS telemetry |
| RealSense D455 | USB 3.0 | USB-C | USB-A (Jetson) | 5V | Video feed |
| PX4Flow | I2C | SCL/SDA | I2C (Pixhawk) | 3.3V | Optical flow |
| Telemetry Radio | UART | TX/RX | TELEM1 (Pixhawk) | 5V | MAVLink broadcast |
