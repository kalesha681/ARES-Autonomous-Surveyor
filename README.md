<div align="center">

# ARES
### Autonomous Reconnaissance & Exploration System

> *A GPS-denied, two-system autonomous UAV platform for planetary terrain surveying and visual landmark detection*

<img src="https://img.shields.io/badge/Python-3.8-3776ab?style=flat-square&logo=python&logoColor=white" alt="Python">
<img src="https://img.shields.io/badge/License-MIT-22c55e?style=flat-square" alt="License">
<img src="https://img.shields.io/badge/Platform-Jetson%20Nano%20%2B%20Orin%20Nano-76b900?style=flat-square&logo=nvidia&logoColor=white" alt="Platform">
<img src="https://img.shields.io/badge/Flight%20Control-MAVLink%20%2F%20MAVSDK-e11d48?style=flat-square" alt="MAVLink">
<img src="https://img.shields.io/badge/Status-Active-6366f1?style=flat-square" alt="Status">
</div>

<div align="center">
  <h2><a href="https://youtu.be/ioSG0SbZH6A">🎥 Watch the ARES Demonstration Video</a></h2>
</div>

> **🚀 Quick Try (No Hardware Required):** You can test the ARES Ground Control Station and video pipeline directly on your laptop!
> ```bash
> git clone https://github.com/kalesha681/ARES-Autonomous-Surveyor.git
> cd ARES-Autonomous-Surveyor
> pip3 install -r base_station/requirements.txt
> cd base_station && bash main.sh --demo ../docs/figures/video_demonstration.mp4
> # Then open http://localhost:8000 in your browser!
> ```

----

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
      <td align="center"><img src="docs/figures/Boustrophedon_drone_Path.jpg" width="350" /><br/><em>Boustrophedon Flight Path</em></td>
    </tr>
    <tr>
      <td align="center"><img src="docs/figures/Image_Preprocessing.png" width="350" /><br/><em>Vision Preprocessing Pipeline</em></td>
      <td align="center"><img src="docs/figures/Charging_Polarity_Circuit.jpg" width="350" /><br/><em>Autonomous Charging Circuit</em></td>
    </tr>
  </table>
</div>

### Hardware & Testing Environment

<div align="center">
  <table>
    <tr>
      <td align="center"><img src="docs/figures/drone_hardware.jpeg" width="350" /><br/><em>ARES Scout Drone Hardware</em></td>
      <td align="center"><img src="docs/figures/test_environment.jpeg" width="350" /><br/><em>Simulated Planetary Surface Test Area</em></td>
    </tr>
  </table>
  <br/><br/>
  <h3>🎥 Full System Demonstration</h3>
  <a href="https://youtu.be/ioSG0SbZH6A" target="_blank">
    <img src="https://img.youtube.com/vi/ioSG0SbZH6A/maxresdefault.jpg" width="715" alt="ARES Demonstration Video (Click to Play)">
  </a>
</div>

## Software Stack

- **OS:** Ubuntu 20.04 (Focal)
- **Flight Control:** PX4 / ArduPilot via MAVSDK-Python
- **Computer Vision:** NVIDIA JetPack (Hardware GStreamer + OpenCV)
- **AI Inference:** TensorRT FP16
- **Web Backend:** Flask

---

## System Architecture

ARES relies on a split-deploy system communicating over a point-to-point Wi-Fi bridge via MAVLink and HTTP. In this architecture, the **Drone uses a TP-Link router in Client Mode**, and the **Communication Base Station uses a TP-Link router in Access Point (Server) Mode**.

For the video pipeline, the camera stream is duplicated using a GStreamer `tee` split rather than a single direct feed. This ensures that one stream is routed for autonomous navigation and processing, while the exact same live stream is simultaneously broadcast to both ground teams.

<div align="center">
  <img src="docs/figures/architecture.png" alt="ARES System Architecture" width="800"/>
</div>

> **Deep Dive:** Read [Architecture Design](docs/architecture.md) for rationale on the protocols used and the 5-phase mission flow.

---

## Setup & Execution

<details>
<summary><b>System 1 — Drone (Jetson Nano)</b></summary>

```bash
# 1. Install Python dependencies (on the drone Jetson)
pip3 install -r drone/requirements.txt
# Note: do NOT pip install opencv — JetPack provides a hardware-accelerated build

# 2. Copy the project to the drone's Jetson
scp -r . user@<drone-ip>:~/ARES/

# 3. SSH into the drone and launch the full stack
ssh user@<drone-ip>
cd ~/ARES && bash drone/scripts/startup.sh
```
</details>

<details>
<summary><b>System 2 — Base Station (Jetson Orin Nano Super)</b></summary>

```bash
# 1. Install Ground Control Station dependencies
pip3 install -r base_station/requirements.txt

# 2. (Optional) Install vision pipeline dependencies for AI features
pip3 install -r base_station/ascend_vision/requirements.txt

# 2. Compile the TensorRT engine on the Jetson (one-time setup)
cd base_station/ascend_vision/model
bash build_engine_p456.sh
cd ../../..

# 3. Place reference seed images in base_station/seed/

# 4. Launch the full base station stack
cd base_station/
bash main.sh
```
</details>

<details>
<summary><b>System 3 — Laptop Demo Mode (No Hardware Required)</b></summary>

```bash
# You can test the Ground Control Station UI and video pipeline on any laptop
cd base_station/
bash main.sh --demo ../docs/figures/video_demonstration.mp4

# Open http://localhost:8000 in your browser to view the GCS and video feed
```
</details>

### System Verification

> [!IMPORTANT]
> To verify the two systems are successfully integrated and communicating, perform the following checklist:
> 1. Power on both the Drone and Base Station.
> 2. Open the GCS Dashboard at **http://\<base-station-ip\>:8000** in any browser.
> 3. **Check Telemetry**: The dashboard should show live battery voltage and MAVLink heartbeat packets from the drone's Pixhawk.
> 4. **Check Video**: The video widget should display a live, low-latency H.264 stream from the drone's RealSense camera.
> 5. If both are active, the system is ready to launch via the "Start Mission" button.

---

## Troubleshooting

> [!WARNING]
> **Video feed is laggy or broken on the dashboard**
> - **Check GStreamer pipelines:** Ensure `nvv4l2h264enc` is running on the drone and `nvv4l2decoder` is running on the base station. Standard CPU decoding will not keep up.
> - **Check network:** UDP packets may be dropping due to 2.4 GHz interference. Force the TP-Link AP to 5 GHz.

> [!CAUTION]
> **Drone fails to arm via the GCS**
> - **Check MAVLink Bridge:** Verify that `mavlink2rest` is running on port `:8088`.
> - **Check PX4 params:** Ensure the drone has a valid 3D GPS lock or optical flow (PX4Flow) integration is healthy. ArduPilot will reject the ARM command if EKF is unhealthy.

> [!NOTE]
> **Vision pipeline crashes on startup**
> - **Check TensorRT:** You must compile the `.trt` engine on the target device. Copying the engine from a different GPU architecture will cause a segfault. See the Setup guide.

---

## Documentation Deep Dives

For exhaustive details on how ARES operates, please refer to the `docs/` folder:

- **[Algorithm Details](docs/algorithms.md)**: How boundary tracing, Boustrophedon sweeps, and Surface Feature Recognition work.
- **[Architecture Design](docs/architecture.md)**: Detailed data-flow rationale and phase execution logic.
- **[Hardware & Wiring](docs/hardware.md)**: Full Bill of Materials and electrical connection schematics.
- **[API & Configuration](docs/api_and_config.md)**: Network endpoints and YAML tuning parameters.
- **[Technical Report](docs/ARES_Project_Report.docx)**: Original full project report.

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
