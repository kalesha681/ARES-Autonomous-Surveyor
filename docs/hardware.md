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

### Arduino Mega — Charging Controller Pin Map

The following pin assignments are extracted from [`charging_controller.ino`](../base_station/arduino/charging_controller/charging_controller.ino):

| Arduino Mega Pin | Function | Direction | Purpose |
| ---------------- | -------- | --------- | ------- |
| **A1** | Analog Input (pull-up) | IN | Battery voltage sense — detects charge-full condition |
| **A2** | Digital Input (pull-up) | IN | Terminal 1 polarity detection |
| **A3** | Digital Input (pull-up) | IN | Terminal 2 polarity detection |
| **D3** | Digital Output | OUT | Stepper motor IN1 (docking arm) |
| **D4** | Digital Output | OUT | Stepper motor IN2 |
| **D5** | Digital Output | OUT | Stepper motor IN3 |
| **D6** | Digital Output | OUT | Stepper motor IN4 |
| **D7** | Digital Output | OUT | H-bridge direction pin 2 (charge polarity) |
| **D8** | Digital Output | OUT | H-bridge direction pin 1 |
| **D9** | Digital Output (PWM) | OUT | H-bridge PWM channel 1 (charge current) |
| **D10** | Digital Output (PWM) | OUT | H-bridge PWM channel 2 |
| **USB-B** | Serial (9600 baud) | IN/OUT | Telemetry to Jetson Orin Nano (USB-A) — receives `L`/`T` commands, sends charge status |

### Inter-System Connections

| Device | Interface | Pin (Device) | Pin (Controller) | Voltage | Purpose |
| ------ | --------- | ------------ | ---------------- | ------- | ------- |
| Arduino Mega | USB Serial (9600 baud) | USB-B | USB-A (Jetson Orin) | 5 V | BMS telemetry + charge commands |
| RealSense D455 | USB 3.0 | USB-C | USB-A (Jetson Nano) | 5 V | Video feed for line detection / AprilTag |
| PX4Flow | I²C | SCL / SDA | I2C (Pixhawk) | 3.3 V | Optical flow velocity estimates |
| Pixhawk ↔ Jetson Nano | UART (MAVProxy) | TELEM2 (TX/RX) | /dev/ttyACM1 | 3.3 V | MAVLink telemetry + offboard commands |
| Telemetry Radio | UART | TX / RX | TELEM1 (Pixhawk) | 5 V | MAVLink broadcast (GCS fallback) |

> [!NOTE]
> **Known gap:** Exact wire colors, JST connector part numbers, and physical routing paths are not documented here — they depend on the specific airframe build. The pin assignments above are derived from the firmware source code and deployment scripts. If you are replicating this build, trace the connections on your hardware and verify with a multimeter before powering on.
