# Core Algorithms

## Phase 2 — Finding the Boundary (HSV Detection)

The drone does not know where it is or where the boundary is. It only knows what its camera sees.

The boundary is a colored line painted on the ground. The camera looks down. Every frame, we run HSV (Hue-Saturation-Value) thresholding — we define the color range of the line and produce a binary mask: white where the line is, black everywhere else.

HSV is used instead of RGB for one important reason. RGB mixes brightness and color together. A yellow line in shadow looks like a different RGB color than the same line in sunlight. In HSV, hue is separated from brightness — so the same yellow line looks like the same hue across lighting conditions. That robustness is exactly what you need outdoors.

The spiral search gives the drone a systematic way to sweep outward from its starting position until the camera sees the line. Once detected, Phase 3 begins.

---

## Phase 3 — Following the Boundary (Hybrid Grid + Centroid)

This is the central navigation algorithm. The drone must follow the line and stay on it, even through curves and corners.

Here is the key idea: **we do not try to model the line mathematically**. Instead, we divide the camera frame into a 3×3 grid and ask a simple question for each cell — is the line in this cell? The pattern of which cells contain the line tells us the line's local direction and whether the drone is drifting left or right.

The centroid adds precision. After masking the line, we find the center of mass of all the white pixels. This centroid gives a continuous position error — how far is the line center from the image center? We use this error to issue yaw and lateral velocity corrections to the flight controller via MAVLink NED setpoints.

The drone does this continuously, updating corrections at ~30 Hz. The result: the drone smoothly traces the perimeter, even through tight corners.

Loop closure is detected when the drone returns to within a threshold distance of its starting NED position. At that moment, all the recorded waypoints form a closed polygon. This polygon is the arena boundary.

---

## Phase 4 — Covering the Interior (Boustrophedon Sweep)

Boustrophedon is Greek for "as the ox plows" — back and forth, row by row. It is the optimal strategy for covering an area with minimum turns.

Given the boundary polygon from Phase 3, we compute a bounding box and fill it with parallel rows spaced 1.0 m apart. At 2.5 m altitude with the RealSense D455's 87° horizontal FOV, each row covers about 3.9 m of ground width. With 1.0 m spacing, consecutive rows overlap by ~73%. That overlap ensures no strip of ground is missed even with small positional errors.

The drone visits each waypoint in sequence, using PX4Flow optical flow to hold position accurately between corrections. The base station watches every frame throughout this phase and runs the AI pipeline on the live feed.

<div align="center">

![Fig. 2 — Boustrophedon Coverage Sweep](figures/fig_boustrophedon.png)

*Fig. 2 — Boustrophedon (lawnmower) coverage pattern over a 35×25 m arena. Row spacing: 1.0 m. Camera overlap: ~73% at 2.5 m altitude.*

</div>

---

## Base Station — Surface Feature Recognition (SFR)

This is the most algorithmically rich component. The goal: recognize specific landmarks from a drone camera at altitude, with varying orientation and lighting.

**The setup.** Before the mission, we take one reference photograph of each target landmark. These are our *seed images*. The question is: does the live video frame contain any of these targets?

**Why not template matching?** Template matching (sliding a window and comparing pixels) fails at different scales and rotations. At 2.5 m altitude, the target may appear smaller or larger than the reference, and the drone may be approaching from any direction, so the target may be rotated.

**The solution: feature pyramids + dense cosine similarity.**

A MobileNetV3-Small backbone with a Feature Pyramid Network (FPN) head extracts feature maps at three scales: P4 (high resolution, captures fine texture), P5 (medium resolution, captures shape), and P6 (low resolution, captures overall layout). Each scale captures different kinds of information — the same target looks different at each scale, and together they provide a complete representation.

For each seed image, we compute these feature maps at four rotations: 0°, 90°, 180°, 270°. Then we average them into a single *rotation-invariant prototype*. This prototype represents the target regardless of which direction the drone approaches from.

During flight, every live frame goes through the same network. For each scale, we compute a **cosine similarity heatmap** — sliding the prototype across the feature map and measuring how similar each local region is to the prototype. High similarity = the target is probably here.

The three heatmaps (P4, P5, P6) are fused with weighted averaging (P4=0.50, P5=0.30, P6=0.20, reflecting that fine texture matters most), then Non-Maximum Suppression removes overlapping detections.

**The temporal verifier** prevents false positives. A single-frame match is unreliable — noise or partial occlusion can briefly trigger a match. Instead, the verifier requires the same target to appear in the same location for `patience` consecutive frames before logging it as a confirmed detection.

The entire pipeline runs in TensorRT FP16 on the Jetson Orin Nano Super GPU at 30+ FPS.

```
Seed image (reference)                   Live video frame
      │                                         │
      ▼                                         ▼
  4 rotations (0°/90°/180°/270°)           MobileNetV3 + FPN
      │                                         │
  MobileNetV3 + FPN                       Feature maps: P4, P5, P6
      │                                         │
  SPP prototypes per scale                      │
      │                                         ▼
      └──────────────────► Dense cosine similarity heatmap (per scale)
                                                │
                                          Weighted fusion (0.50 / 0.30 / 0.20)
                                                │
                                          Non-Maximum Suppression
                                                │
                                          Temporal verifier (N-frame confirmation)
                                                │
                                          Confirmed detection → coordinate projector
                                                │
                                    NED arena coordinates → logged + shown on dashboard
```

<div align="center">

![Fig. 3 — Surface Feature Recognition Pipeline](figures/fig_vpr_pipeline.png)

*Fig. 3 — SFR pipeline. Reference seeds are encoded as rotation-invariant SPP prototypes.*

</div>

---

## Phase 5 — Precision Landing (AprilTag)

GPS gives you ±3 m accuracy at best. To land on a charging dock, you need ±5 cm. GPS is not an option.

AprilTags are visual fiducial markers — printed patterns that a camera can detect and localize precisely even at angles and distances. The tag encodes its own ID, so the drone knows exactly which tag it is looking at.

ARES uses the `tag36h11` family, detected by `pupil_apriltags`. The landing algorithm works in steps:

1. **Descend to 2.0 m.** At this height, the tag is large enough to detect reliably.
2. **Measure offset.** The tag detector returns the tag's pixel position. We compute the lateral error (how far left/right, how far forward/back the drone is from center).
3. **Correct.** Issue a velocity correction setpoint via MAVLink to center the drone over the tag.
4. **Yaw correction.** Use the tag's corner geometry to measure heading error. Correct yaw to align with the tag's orientation.
5. **Descend one step.** Repeat from step 2.
6. **Blind land.** Below a threshold height (~0.4 m), the tag becomes partially occluded by rotor wash and the drone's own body. At this point, we switch to a timed blind descent at a fixed vertical velocity — no more correction — and let it land.

Each step waits for positional error to drop below a threshold before descending further. This staged approach trades speed for accuracy and is robust to small vibrations and sensor noise.

---

## Autonomous Charging (CC-CV)

The Arduino Mega monitors battery cell voltages and controls the charging relay. CC-CV (Constant Current, Constant Voltage) is the standard safe charging method for LiPo batteries:

- **CC phase:** Charge at a fixed current until the battery reaches target voltage. This fast-charges most of the battery.
- **CV phase:** Hold voltage constant and let current naturally taper to near zero. This tops up the final capacity safely.

Full BMS (Battery Management System) protection prevents overcharge, over-discharge, and cell imbalance. The Python bridge on the base station reads charging state over serial and exposes it on the GCS dashboard.
