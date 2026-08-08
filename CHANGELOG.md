# Changelog

All notable changes to the ARES project are documented here.
Format follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/).

---

## [1.0.0] — 2026-07

### Added — Drone (System 1)
- Outward spiral search algorithm with HSV-based yellow boundary line detection
- Hybrid 3×3 grid + centroid line-follower for yaw-locked boundary tracing
- Loop-closure detection to extract closed boundary polygon as NED waypoints
- Boustrophedon (lawnmower) coverage sweep over the detected arena (1.0 m row spacing, ~73% overlap)
- AprilTag precision landing with yaw-aware stepped descent and blind-land handover
- PX4Flow optical flow integration for GPS-denied drift suppression
- Simulated battery drain watchdog + TP-Link Wi-Fi association watchdog
- `drone_agent.py` — always-on HTTP agent for remote start/stop of the mission

### Added — Base Station (System 2)
- `communication.py` — multi-threaded Flask server handling video stream, telemetry, and AI result relay
- H.264 GStreamer pipeline from drone camera to base station (UDP, hardware-accelerated decode)
- `ascend_vision/` — edge computing pipeline for Surface Feature Recognition (SFR):
  - MobileNetV3-Small + FPN TensorRT FP16 engine (~7.5 MB, 30+ FPS on Jetson)
  - Dense cosine similarity heatmap matching across FPN pyramid levels (P4, P5, P6)
  - Fusion NMS to suppress overlapping bounding boxes
  - Temporal verifier with configurable patience for stable feature confirmation
  - Coordinate projector: image-space detection → NED arena coordinates
- `server.py` — HTTP dashboard server for Ground Control Station UI
- `index.html` — real-time GCS dashboard (telemetry, video, AI detection results, mission log)
- Arduino serial bridge for autonomous charging (CC-CV contact charging, BMS protection)
- systemd service files for autonomous boot of base station pipeline

### Changed
- Vision engine migrated from DINOv2 FPN to MobileNetV3-Small FPN for 4× faster inference
  on Jetson hardware without meaningful matching accuracy loss
- Reference prototype strategy upgraded to 4-augmentation rotation-invariant averaging
  (0°, 90°, 180°, 270°) for heading-independent detection

---

## [0.2.0] — Early 2026

### Added
- DINOv2 FPN TensorRT prototype (initial vision engine)
- Basic MJPEG video stream and telemetry relay
- AprilTag landing approach (initial version, no yaw correction)

---

## [0.1.0] — Late 2025

### Added
- Initial MAVLink offboard control via MAVSDK Python
- Basic HSV line detection proof-of-concept
- GStreamer H.264 streaming pipeline
- Hardware-in-loop testing with Pixhawk + PX4Flow
