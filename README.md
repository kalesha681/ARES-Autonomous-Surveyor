<div align="center">

# ARES
### Autonomous Reconnaissance & Exploration System

> *A GPS-denied, two-system autonomous UAV platform for planetary terrain surveying and visual landmark detection*

<img src="https://img.shields.io/badge/Python-3.8-3776ab?style=flat-square&logo=python&logoColor=white" alt="Python">
<img src="https://img.shields.io/badge/License-MIT-22c55e?style=flat-square" alt="License">
<img src="https://img.shields.io/badge/Platform-Jetson%20Nano-76b900?style=flat-square&logo=nvidia&logoColor=white" alt="Platform">
<img src="https://img.shields.io/badge/Flight%20Control-MAVLink%20%2F%20MAVSDK-e11d48?style=flat-square" alt="MAVLink">
<img src="https://img.shields.io/badge/Status-Active-6366f1?style=flat-square" alt="Status">

</div>

---

## Highlights

- **Fully Autonomous:** Takes off, maps boundaries, sweeps interiors, and precision lands with zero human intervention.
- **GPS-Denied Navigation:** Relies entirely on visual boundary tracing, optical flow, and AprilTags.
- **Edge AI:** Custom Surface Feature Recognition (SFR) pipeline running at 30+ FPS on a Jetson Orin Nano Super.
- **Split-Compute Architecture:** Scout drone handles flight logic; Base Station (Lander) handles heavy AI and video decoding.
- **Autonomous Charging:** Integrated CC-CV Battery Management System via Arduino Mega.
- **Production-Ready Software:** Centralized YAML configuration, structured JSON logging, and a pytest testing suite.

---

## Overview

UAVs operating in extraterrestrial or extreme remote environments completely lack access to global positioning satellites. Designed for autonomous surface surveying, ARES solves this by relying entirely on vision and optical flow to map unknown terrain and identify critical surface landmarks.

The system uses a split-compute architecture, mimicking the relationship between a lightweight scout drone and a heavy-compute surface lander. The aerial vehicle handles real-time flight logic and video encoding to conserve mass and power, while the companion base station handles the expensive Surface Feature Recognition (SFR) AI and Ground Control Station UI.

### System Capabilities

<div align="center">
  <table>
    <tr>
      <td align="center"><img src="docs/figures/surface_heatmap.png" width="350" /><br/><em>Surface Feature Heatmap</em></td>
      <td align="center"><img src="docs/figures/Bustropedan_drone_Path.jpg" width="350" /><br/><em>Boustrophedon Flight Path</em></td>
    </tr>
    <tr>
      <td align="center"><img src="docs/figures/Image_Preprocessing.png" width="350" /><br/><em>Vision Preprocessing Pipeline</em></td>
      <td align="center"><img src="docs/figures/Charging_Polarity_Circuit.jpg" width="350" /><br/><em>Autonomous Charging Circuit</em></td>
    </tr>
  </table>
</div>

## Software Stack

- **OS:** Ubuntu 20.04 (Focal)
- **Flight Control:** PX4 / ArduPilot via MAVSDK-Python
- **Computer Vision:** NVIDIA JetPack (Hardware GStreamer + OpenCV)
- **AI Inference:** TensorRT FP16
- **Web Backend:** Flask

---

## System Architecture

ARES relies on a split-deploy system communicating over a local Wi-Fi AP via MAVLink and HTTP.

```mermaid
%%{init: {"flowchart": {"defaultRenderer": "elk", "curve": "stepBefore"}}}%%
flowchart TB
    %% Node Styling Definitions
    classDef proc fill:#e0f7fa,stroke:#006064,stroke-width:2px,color:#000
    classDef hw   fill:#eeeeee,stroke:#424242,stroke-width:2px,color:#000
    classDef net  fill:#fff8e1,stroke:#f57f17,stroke-width:2px,stroke-dasharray:5 5,color:#000
    classDef out  fill:#e8eaf6,stroke:#283593,stroke-width:2px,color:#000

    %% System I
    subgraph S1 [" System I: Drone (Jetson Nano) "]
        direction TB
        MC("Mission Controller<br/>start_mission.py")
        AG("Remote Agent<br/>drone_agent.py :8000")
        FC["Flight Control<br/>Pixhawk FC | MAVSDK | PX4Flow"]
        VC["Video Capture<br/>RealSense D455 | GStreamer H.264"]
        
        MC -.->|"Commands"| FC
        MC -.->|"Start/Stop"| VC
    end

    %% Network AP
    AP(("IEEE 802.11 Wi-Fi<br/>TP-Link Access Point"))

    %% System II
    subgraph S2 [" System II: Base Station (Jetson Orin Nano Super + Arduino) "]
        direction TB
        MB("MAVLink Bridge<br/>mavlink2rest | REST :8088")
        CN("Communication Node<br/>communication.py | Flask :5001")
        VP("Surface Feature Recognition<br/>ascend_vision | MobileNet FPN | TRT FP16")
        GC("Ground Control Station<br/>server.py | HTTP :8000")
        AR["Charging Controller<br/>Arduino Mega | CC-CV BMS"]
        
        MB -.->|"State"| CN
        CN -.->|"Frames"| VP
        CN -.->|"Telemetry"| GC
        VP -.->|"Detections"| GC
        GC ==>|"Serial"| AR
    end

    %% Network Connections (Thick Arrows)
    AG ==>|"HTTP :8000"| CN
    VC ==>|"H.264 RTP UDP :5000"| CN
    FC -->|"MAVLink UDP :14550"| AP
    AP -->|"MAVLink UDP :14550"| MB

    %% Apply Classes
    class MC,AG,MB,CN,VP proc
    class FC,VC,AR hw
    class AP net
    class GC out
    
    %% Subgraph Styling
    style S1 fill:#f9fbe7,stroke:#827717,stroke-width:2px,rx:10,ry:10
    style S2 fill:#eceff1,stroke:#37474f,stroke-width:2px,rx:10,ry:10
```

> **Deep Dive:** Read [Architecture Design](docs/architecture.md) for rationale on the protocols used and the 5-phase mission flow.

---

## Setup & Execution

### System 1 — Drone (Jetson Nano)

```bash
# 1. Install Python dependencies (on the drone Jetson)
pip3 install -r drone/requirements.txt
# Note: do NOT pip install opencv — JetPack provides a hardware-accelerated build

# 2. Copy the drone folder to the drone's Jetson
scp -r drone/ user@<drone-ip>:~/ARES/

# 3. SSH into the drone and launch the full stack
ssh user@<drone-ip>
cd ~/ARES && bash drone/scripts/startup.sh
```

### System 2 — Base Station (Jetson Orin Nano Super)

```bash
# 1. Install vision pipeline dependencies
pip3 install -r base_station/ascend_vision/requirements.txt

# 2. Compile the TensorRT engine on the Jetson (one-time setup)
cd base_station/ascend_vision/model
bash build_engine_p456.sh

# 3. Place reference seed images in base_station/seed/

# 4. Launch the full base station stack
cd base_station/
bash main.sh
```

### System Verification

To verify the two systems are successfully integrated and communicating:
1. Power on both the Drone and Base Station.
2. Open the GCS Dashboard at **http://\<base-station-ip\>:8000** in any browser.
3. **Check Telemetry**: The dashboard should show live battery voltage and MAVLink heartbeat packets from the drone's Pixhawk.
4. **Check Video**: The video widget should display a live, low-latency H.264 stream from the drone's RealSense camera.
5. If both are active, the system is ready to launch via the "Start Mission" button.

---

## Troubleshooting

### Video feed is laggy or broken on the dashboard
- **Check GStreamer pipelines:** Ensure `nvv4l2h264enc` is running on the drone and `nvv4l2decoder` is running on the base station. Standard CPU decoding will not keep up.
- **Check network:** UDP packets may be dropping due to 2.4 GHz interference. Force the TP-Link AP to 5 GHz.

### Drone fails to arm via the GCS
- **Check MAVLink Bridge:** Verify that `mavlink2rest` is running on port `:8088`.
- **Check PX4 params:** Ensure the drone has a valid 3D GPS lock or optical flow (PX4Flow) integration is healthy. ArduPilot will reject the ARM command if EKF is unhealthy.

### Vision pipeline crashes on startup
- **Check TensorRT:** You must compile the `.trt` engine on the target device. Copying the engine from a different GPU architecture will cause a segfault. See the Quick Start.

---

## Documentation Deep Dives

For exhaustive details on how ARES operates, please refer to the `docs/` folder:

- **[Algorithm Details](docs/algorithms.md)**: How boundary tracing, Boustrophedon sweeps, and Surface Feature Recognition work.
- **[Architecture Design](docs/architecture.md)**: Detailed data-flow rationale and phase execution logic.
- **[Hardware & Wiring](docs/hardware.md)**: Full Bill of Materials and electrical connection schematics.
- **[API & Configuration](docs/api_and_config.md)**: Network endpoints and YAML tuning parameters.
- **[Technical Report](docs/ares_project_report.pdf)**: Original full PDF project report.

---

## Known Limitations

- **Jetson-only:** The video pipeline uses JetPack-specific plugins and will not run on standard Linux hardware.
- **No simulation support:** ARES is designed for physical hardware; Gazebo/SITL is not currently supported.

## Future Work

We are actively looking to expand the capabilities of ARES. Key areas for future development include:
- **Gazebo SITL Integration:** Developing a simulation environment to allow software-in-the-loop testing of the vision pipeline without physical hardware.
- **Dynamic Obstacle Avoidance:** Integrating depth maps from the RealSense camera to avoid unmapped vertical obstacles during the boustrophedon sweep.
- **Onboard AI Deployment:** Migrating the TensorRT SFR pipeline directly onto the drone's Jetson to eliminate the Wi-Fi bandwidth dependency, paving the way for truly isolated operation.

---

## Feedback & Contributing

We welcome contributions and feedback! If you found this project helpful, have suggestions, or want to report an issue:
- Start a discussion or open an issue on GitHub.
- See our [Contributing Guide](CONTRIBUTING.md) for details on our split-deploy architecture and PR conventions.

---

## License

This project is licensed under the **MIT License** — see [`LICENSE`](LICENSE) for details.
