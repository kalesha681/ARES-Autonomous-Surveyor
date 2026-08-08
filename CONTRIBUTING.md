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

## Running `ascend_vision` Locally (Without Hardware)

The vision pipeline can run in headless mode on any Linux machine with a
CUDA-capable GPU and TensorRT installed:

```bash
cd base_station/
python3 ascend_vision/main.py
```

Without a live GStreamer feed, `io_handler.read_latest_frame()` will return
`None` and the pipeline will idle-loop safely. Place test frames in
`/dev/shm/ascend_data/latest_frame.jpg` to inject test data.

> ⚠️ The TensorRT `.trt` engine file is **not included** in the repository
> (GPU-architecture-specific). You must compile it from the ONNX source on
> your target device. See `ascend_vision/configs/config.yaml` for the
> expected engine path.

---

## Code Style

- Python: follow **PEP 8**. Type hints encouraged on new functions.
- Shell scripts: POSIX-compatible `#!/bin/bash`, `set -e` on critical paths.
- Keep inline comments for non-obvious hardware interactions (MAVLink quirks,
  GStreamer pipeline flags, TensorRT buffer management).
