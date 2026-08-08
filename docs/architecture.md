# System Architecture Deep Dive

ARES uses a split-compute architecture connecting two distinct physical systems over Wi-Fi.

## Protocol and Data Flow Rationale

Every data flow in ARES was chosen for specific networking and hardware constraints:

- **MAVLink over UDP (:14550)** — The flight controller (Pixhawk) speaks MAVLink. `mavlink2rest` on the base station converts those messages into a REST API so Python can read position and arm state with a simple HTTP GET. UDP prevents head-of-line blocking if the Wi-Fi connection is noisy.
- **H.264 video over RTP (:5000)** — Raw video is too large to stream. GStreamer encodes it on the drone using hardware H.264 (`nvv4l2h264enc`), sends it over UDP, and the base station decodes it hardware-side too (`nvv4l2decoder`). The result: 1280×720 at 30 FPS using almost no CPU on either side, running seamlessly over standard Wi-Fi.
- **HTTP between systems (:8000, :5001)** — Every command (start mission, stop mission, phase update) travels over plain HTTP. HTTP is simple, debuggable, and requires no shared state or persistent connection. If the Wi-Fi drops, nothing corrupts — both sides just wait for the timeout or retry.

## Mission Execution Flow

While Phases 3–4 (Boundary Following and Interior Sweep) run on the drone, the base station is watching every frame of video through the AI pipeline and reporting landmark detections in real time. 

The drone does not need to know about detections — the base station handles that independently. This decoupling means the drone's flight logic can never be blocked or crashed by an AI inference spike.

<div align="center">

![Fig. 1 — ARES Mission Pipeline](figures/fig_mission_pipeline.png)

*Fig. 1 — ARES mission pipeline. Five sequential phases; SFR runs concurrently on the base station during Phases 3–4.*

</div>
