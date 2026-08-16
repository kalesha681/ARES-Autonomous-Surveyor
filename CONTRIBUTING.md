# Contributing to ARES

Thanks for your interest in ARES. This document covers how to report issues,
propose changes, and understand the constraints of contributing to an
embedded two-system UAV platform.

---

## Architecture Constraint

ARES is a **split-deploy** system. The drone runs on a **Jetson Nano**, and
the base station runs on a **Jetson Orin Nano Super**. They are connected
over a local Wi-Fi AP. Keep this in mind when making changes:

- Code under `drone/` runs **on the drone** — latency, memory, and
  reliability are critical. Avoid heavy dependencies.
- Code under `base_station/` runs **on the base station** — it has more
  headroom for compute (edge AI, web serving, video decoding).
- The two systems communicate only over HTTP and MAVLink UDP.
  Never assume a shared filesystem.

---

## Reporting Issues

Please open a GitHub Issue and include:

- Which system is affected: **drone**, **base station**, or **both**
- Hardware config (Pixhawk firmware version, Jetson JetPack version)
- Exact error message or log output
- Steps to reproduce

Label hardware-specific bugs with `hardware` and software-only bugs with `bug`.

---

## Making Changes

1. **Fork** the repository and create a feature branch:
   ```
   git checkout -b feature/your-description
   ```

2. **Scope your PR** to one system (drone or base station) where possible.

3. **Test on hardware** before submitting. Simulation is not available for
   this project — all testing is on physical Jetson + Pixhawk hardware.

4. **Document your change** in `CHANGELOG.md` under an `[Unreleased]` section.

5. Open a Pull Request with a clear description of what changed and why.

---

## Running the Pipeline Locally (Headless Demo Mode)

You can run the entire Base Station pipeline (GCS Dashboard, Video Feed, and Vision AI) on a standard Linux laptop without any drone hardware using the **Demo Mode**.

Demo Mode bypasses hardware-specific routines (Jetson GStreamer pipelines, Arduino links, MAVLink) and simulates a live feed using a provided `.mp4` video.

```bash
cd base_station/
bash main.sh --demo ../docs/figures/video_demonstration.mp4
```

Once running, navigate to `http://localhost:8000` in your browser to view the Ground Control Station dashboard.

> ⚠️ **Note on AI Vision (ascend_vision)**: The AI process requires a CUDA-capable GPU and TensorRT installed on your machine. If you do not have TensorRT, the `ascend_vision` background process will crash, but the **Dashboard and Video Feed will still run perfectly**. 
> To run the AI locally, you must compile the `.trt` engine from ONNX on your target device. See `ascend_vision/configs/config.yaml` for the expected engine path.

---

## Code Style

- Python: follow **PEP 8**. Type hints encouraged on new functions.
- Shell scripts: POSIX-compatible `#!/bin/bash`, `set -e` on critical paths.
- Keep inline comments for non-obvious hardware interactions (MAVLink quirks,
  GStreamer pipeline flags, TensorRT buffer management).
