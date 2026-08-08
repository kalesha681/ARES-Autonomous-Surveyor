# API Reference & Configuration

## Configuration

All tunable parameters for the vision pipeline live in one file: `base_station/ascend_vision/configs/config.yaml`.

```yaml
matching:
  similarity_threshold: 0.30   # A match must score above this. Too low → false positives.
  margin_threshold: 0.05       # Best class must beat 2nd-best by at least this much.
                               # This rejects ambiguous frames where two targets look similar.
  fpn_weights:
    p4: 0.50   # Fine texture — most discriminative for small distinct features
    p5: 0.30   # Mid-scale shape
    p6: 0.20   # Coarse context — least specific, weighted lowest

tracking:
  temporal_patience: 3         # Require 3 consecutive matches before logging a detection.

reference:
  upscale_size: 224            # Seed images resized to 224×224 (native TRT input size)
  num_augmentations: 4         # 1=original only, 4=all rotations (recommended)

camera:
  fov_horizontal_deg: 87.0    # RealSense D455 horizontal field of view
  fov_vertical_deg: 58.0      # RealSense D455 vertical field of view

telemetry:
  arena_size_m:
    x: 35.0   # Physical arena X dimension, used for coordinate projection
    y: 25.0   # Physical arena Y dimension
```

> **Tuning advice:** If you are getting too many false detections, raise `similarity_threshold` first. If the system misses real targets, lower it or increase `num_augmentations`. If detections flicker on and off, raise `temporal_patience`.

---

## API Reference

### Drone Agent — `:8000` (on the drone)

| Method | Endpoint | Description |
|--------|----------|-------------|
| `POST` | `/start` | Launch `start_mission.py` as a subprocess |
| `POST` | `/stop` | Kill the mission and all child processes (SIGINT → SIGKILL) |
| `GET` | `/status` | `{"running": bool, "pid": int or null}` |

### Base Station Communication — `:5001` (on the base station)

| Method | Endpoint | Description |
|--------|----------|-------------|
| `GET` | `/video_feed` | MJPEG stream — `multipart/x-mixed-replace` |
| `GET` | `/status` | Telemetry, armed state, AI results, recording state |
| `POST` | `/phase_update` | Drone pushes `{status, x, y, timestamp}` each phase change |

### GCS Dashboard Server — `:8000` (on the base station)

| Method | Endpoint | Description |
|--------|----------|-------------|
| `GET` | `/` | Serve `index.html` (Ground Control Station UI) |
| `GET` | `/api/status` | Connection quality, bitrate, drone status, battery |
| `GET` | `/api/docking-data` | Seed + detected image pairs for the SFR results table |
| `POST` | `/run-bash` | Trigger `activate_drone.sh` on base station side |
