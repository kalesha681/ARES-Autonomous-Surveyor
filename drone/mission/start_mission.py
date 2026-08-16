import sys
print(sys.executable)
import asyncio
import time
import os
import threading
import subprocess
import cv2
import numpy as np
import requests
from mavsdk import System
from mavsdk.offboard import PositionNedYaw, OffboardError
from datetime import datetime

try:
    from pupil_apriltags import Detector as AprilTagDetector
except ImportError:
    AprilTagDetector = None

import json

# Add project root to path for config module
sys.path.append(os.path.join(os.path.dirname(__file__), '..', '..'))
from utils.config import get
from utils.logger import logger

_PROJECT_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
STATUS_FILE = os.path.join(_PROJECT_ROOT, "mission_status.json")

def update_dashboard_status(status, length=None, width=None):
    data = {
        "status": status,
        "x": None if length is None else round(length, 3),
        "y": None if width is None else round(width, 3),
    }

    with open(STATUS_FILE, "w") as f:
        json.dump(data, f, indent=4)

# ─────────────────────────────────────────────
# CONNECTION
# ─────────────────────────────────────────────
CONNECTION = get('drone', 'mavlink_connection', "udp://0.0.0.0:14550")

# ─────────────────────────────────────────────
# FLIGHT SETTINGS  (line follow / boustrophedon)
# ─────────────────────────────────────────────
FLIGHT_HEIGHT      = get('flight', 'flight_height', 2.5)
TOLERANCE          = get('flight', 'tolerance', 0.10)
SCAN_STEP          = get('flight', 'scan_step', 0.04)
FOLLOW_STEP        = get('flight', 'follow_step', 0.40)
LOOP_CLOSE_DIST    = get('flight', 'loop_close_dist', 3.0)
MIN_WAYPOINTS      = get('flight', 'min_waypoints', 30)
LOOP_CLOSE_MIN_WP  = get('flight', 'loop_close_min_wp', 30)
SETPOINT_DT        = get('flight', 'setpoint_dt', 0.05)
GOTO_TIMEOUT       = get('flight', 'goto_timeout', 30)
SCAN_RADIUS_MAX    = get('flight', 'scan_radius_max', 3.0)
HOLD_RECOVERY_STEP = get('flight', 'hold_recovery_step', 0.05)      # 5 cm
MAX_HOLD_RECOVERY  = get('flight', 'max_hold_recovery', 8)

# LOCKED_YAW is NOT hardcoded — captured from live telemetry after position fix.
LOCKED_YAW: float = 0.0

BOUSTROPHEDON_ROW_PAUSE    = get('flight', 'boustrophodon_row_pause', 1)
BOUSTROPHEDON_GOTO_TIMEOUT = get('flight', 'boustrophodon_goto_timeout', 60)

BOUSTROPHEDON_ROW_SPACING_M  = get('flight', 'boustrophodon_row_spacing_m', 1.0)
BOUSTROPHEDON_MIN_WP_PER_ROW = get('flight', 'boustrophodon_min_wp_per_row', 5)

# Skip the final row of the boustrophedon coverage pattern entirely.
BOUSTROPHEDON_SKIP_LAST_ROW = get('flight', 'boustrophodon_skip_last_row', True)

# ── Inset applied to BOTH endpoints of EVERY individual row, along the
# row's direction of travel, so the drone stops this many meters
# short of the arena edge at the start and end of each row.
BOUSTROPHEDON_ENDPOINT_INSET_M = get('flight', 'boustrophodon_endpoint_inset_m', 1.0)

# ── Empirical home-position correction ───────────────────────────────
HOME_EMPIRICAL_OFFSET_N = get('flight', 'home_empiracle_offset_n', 0)    # cancels the observed ~+0.3 to +0.5 m N error
HOME_EMPIRICAL_OFFSET_E = get('flight', 'home_empiracle_offset_e', 0)    # cancels the observed ~+0.2 to +0.4 m E error
SAFE_STEP_M            = get('flight', 'safe_step_m', 0.5)
SAFE_STEP_HOLD_S       = get('flight', 'safe_step_hold_s', 1.0)
SAFE_STEP_GOTO_TIMEOUT = get('flight', 'safe_step_goto_timeout', 30)

GEOFENCE_MARGIN_M     = get('flight', 'geofence_margin_m', 0.30)
GEOFENCE_SEARCH_STEPS = get('flight', 'geofence_search_steps', 200)

LATERAL_CORRECTION_GAIN   = get('flight', 'lateral_correction_gain', 0.15)
LATERAL_CORRECTION_THRESH = get('flight', 'lateral_correction_thresh', 0.20)
LATERAL_CORRECTION_MAX    = get('flight', 'lateral_correction_max', 0.10)
LATERAL_CORRECTION_SETTLE = get('flight', 'lateral_correction_settle', 0.10)

# ─────────────────────────────────────────────
# BATTERY FAILSAFE (SIMULATED)
# ─────────────────────────────────────────────
# There is no real battery telemetry wired up in this frame, so instead
# we self-manage ("write") a simulated battery percentage that drains
# over the course of the mission and is treated exactly like a real
# low-battery failsafe would be.
SIMULATED_BATTERY_START_PCT    = get('failsafe', 'simulated_battery_start_pct', 100.0)   # starting battery %, edit freely
SIMULATED_BATTERY_DRAIN_PCT_S  = get('failsafe', 'simulated_battery_drain_pct_s', 0.05)    # % drained per second of runtime — tune to taste
BATTERY_FAILSAFE_THRESHOLD_PCT = get('failsafe', 'battery_failsafe_threshold_pct', 30.0)    # ex: 30% → failsafe triggers below this

# ─────────────────────────────────────────────
# NETWORK / WIFI (TP-LINK) FAILSAFE
# ─────────────────────────────────────────────
# This checks ONLY whether the Jetson's wifi interface (wlan0 by default)
# is still ASSOCIATED with the TP-Link Wi-Fi AP at the 802.11 level —
# i.e. the actual radio link state. It deliberately does NOT check:
#   - internet/WAN reachability
#   - DNS
#   - ping / ICMP
#   - the router's web server or any TCP/HTTP port (e.g. port 80)
#   - any base-station application heartbeat
# so it can't be fooled by the router's web UI being disabled/busy, and
# it can't false-negative just because there's no internet — only the
# Wi-Fi association to the TP-Link itself matters.
#
# Flow (see failsafe_watchdog() below):
#   wlan0 still associated with the TP-Link AP?
#     Yes -> continue mission normally.
#     No  -> start a 40s (NETWORK_FAILSAFE_GRACE_S) timer.
#            - Re-associates before 40s elapses -> timer resets, continue.
#            - Still disconnected after 40s      -> trigger failsafe:
#                 stop mission -> abort line-follow/boustrophedon ->
#                 return home -> AprilTag precision landing.
#
# This covers all of:
#   - TP-Link powered OFF                  -> wlan0 de-associates -> failsafe after 40s
#   - Drone flies out of TP-Link Wi-Fi range -> wlan0 de-associates -> failsafe after 40s
#   - Drone disconnects from the TP-Link AP  -> wlan0 de-associates -> failsafe after 40s
#   - TP-Link powered ON / in range / associated -> mission continues, no failsafe

WIFI_INTERFACE   = get('network', 'wifi_interface', "wlan0")   # the Jetson's wifi interface associated with the TP-Link AP — EDIT if different
TP_LINK_SSID     = get('network', 'tp_link_ssid', "")        # set to your TP-Link's exact SSID to also verify it's THIS
                              # network (recommended, e.g. "TP-Link_Drone"); leave "" to
                              # accept ANY Wi-Fi association on this interface as "connected"
WIFI_CHECK_TIMEOUT_S = get('network', 'wifi_check_timeout_s', 1.5)   # timeout for the underlying `iw` subprocess call itself

NETWORK_CHECK_INTERVAL_S = get('network', 'network_check_interval_s', 2.0)            # how often the watchdog polls the wlan0 association state

# Grace/recheck window: the very first failed check does NOT trip the
# failsafe. Instead the watchdog keeps rechecking the TP-Link link for
# this many seconds — if it's still down once the window elapses, THEN
# the failsafe fires. If it reconnects before the window elapses, the
# timer resets and nothing happens.
NETWORK_FAILSAFE_GRACE_S = get('network', 'network_failsafe_grace_s', 40.0)   # fixed 40s recheck window before failsafe fires
# ─────────────────────────────────────────────
# CAMERA / VIDEO  (single shared GStreamer feed — port 5005, used by
# the line follower / boustrophedon phases. The AprilTag landing
# phase opens its own capture on the same port, after this shared
# capture is released — see main().)
# ─────────────────────────────────────────────
FRAME_W = get('camera', 'frame_w', 640)
FRAME_H = get('camera', 'frame_h', 480)
FPS     = get('camera', 'fps', 30)

YELLOW_HSV_LOW  = np.array(get('camera', 'yellow_hsv_low', [19, 140, 150]), dtype=np.uint8)
YELLOW_HSV_HIGH = np.array(get('camera', 'yellow_hsv_high', [35, 255, 255]), dtype=np.uint8)

MIN_YELLOW_PIXELS = get('camera', 'min_yellow_pixels', 150)
MIN_CENTROID_PX   = get('camera', 'min_centroid_px', 300)

# ── BOUSTROPHEDON ROW-SKIP COLOR MONITORING ───────────────────────
# Secondary "ground/target" color the coverage sweep is expected to be
# flying over, checked each waypoint purely for situational awareness
# against a 40-50% frame-coverage window (informational — printed but
# not a skip trigger on its own).
TARGET_COLOR_HEX          = get('camera', 'target_color_hex', "#a48062")
TARGET_COLOR_MIN_COVERAGE = get('camera', 'target_color_min_coverage', 0.40)   # 40%
TARGET_COLOR_MAX_COVERAGE = get('camera', 'target_color_max_coverage', 0.50)   # 50%

# If the yellow line re-appears covering more than this fraction of the
# frame while flying a boustrophedon row, the REST of that row is
# aborted (this is the actual row-skip trigger).
YELLOW_ROW_SKIP_MAX_COVERAGE = 0.05   # 5%

# After a row is aborted for yellow coverage, suppress the yellow
# pre-check for this many points once flying resumes on the next row,
# so the same patch of line doesn't immediately re-trigger a skip.
YELLOW_CHECK_SUPPRESS_POINTS = get('camera', 'yellow_check_suppress_points', 2)


def _hex_to_hsv_bounds(hex_color: str, h_tol: int = 10,
                       s_tol: int = 60, v_tol: int = 60):
    """Convert a #RRGGBB hex color into an HSV (low, high) bound pair
    (OpenCV H:0-179, S:0-255, V:0-255 scale) with the given tolerance."""
    hex_color = hex_color.lstrip("#")
    r = int(hex_color[0:2], 16)
    g = int(hex_color[2:4], 16)
    b = int(hex_color[4:6], 16)
    bgr_px = np.uint8([[[b, g, r]]])
    h, s, v = [int(x) for x in cv2.cvtColor(bgr_px, cv2.COLOR_BGR2HSV)[0][0]]
    low  = np.array([max(0, h - h_tol),   max(0, s - s_tol),   max(0, v - v_tol)],   dtype=np.uint8)
    high = np.array([min(179, h + h_tol), min(255, s + s_tol), min(255, v + v_tol)], dtype=np.uint8)
    return low, high


TARGET_COLOR_HSV_LOW, TARGET_COLOR_HSV_HIGH = _hex_to_hsv_bounds(TARGET_COLOR_HEX)


def compute_frame_coverage(frame_bgr):
    """Return (yellow_fraction, target_color_fraction) covering the
    WHOLE frame — both as a 0.0-1.0 fraction of total pixels."""
    hsv = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2HSV)
    yellow_mask = cv2.inRange(hsv, YELLOW_HSV_LOW, YELLOW_HSV_HIGH)
    target_mask = cv2.inRange(hsv, TARGET_COLOR_HSV_LOW, TARGET_COLOR_HSV_HIGH)
    total_px = frame_bgr.shape[0] * frame_bgr.shape[1]
    yellow_fraction = cv2.countNonZero(yellow_mask) / total_px
    target_fraction = cv2.countNonZero(target_mask) / total_px
    return yellow_fraction, target_fraction


BLOCK_FORWARD = get('vision', 'BLOCK_FORWARD', 1)
BLOCK_LEFT    = get('vision', 'BLOCK_LEFT', 3)
BLOCK_RIGHT   = get('vision', 'BLOCK_RIGHT', 5)
BLOCK_BACK    = get('vision', 'BLOCK_BACK', 7)

LATERAL_STEP     = get('vision', 'lateral_step', 0.20)
LATERAL_GAIN     = get('vision', 'lateral_gain', 0.4)
LOST_FRAME_LIMIT = get('vision', 'lost_frame_limit', 10)

pos = {"n": 0.0, "e": 0.0, "d": 0.0}
vw_color = None
vw_mask  = None
cap      = None   # shared GStreamer capture handle (port 5005), used by
                   # the line follower / boustrophedon phases.

# ── Arena dimensions (populated in main() once the boundary has been
# traced by the line follower). Declared at module scope so that any
# function — e.g. precision_landing() — can read the latest values via
# update_dashboard_status() without needing them passed in explicitly.
line_length_m = None
line_width_m  = None

# ─────────────────────────────────────────────
# FAILSAFE STATE  (battery + network) — shared globals + helpers
# ─────────────────────────────────────────────
battery_lock  = threading.Lock()
battery_state = {"pct": SIMULATED_BATTERY_START_PCT}

network_lock  = threading.Lock()
network_state = {"connected": True, "disconnected_since": None}

failsafe_lock  = threading.Lock()
failsafe_state = {"triggered": False, "reason": None}


def get_battery_pct() -> float:
    with battery_lock:
        return battery_state["pct"]


def set_battery_pct(pct: float):
    """Manually override the simulated battery percentage — handy for
    testing a failsafe on demand, e.g. set_battery_pct(28)."""
    with battery_lock:
        battery_state["pct"] = float(pct)


def is_network_connected() -> bool:
    with network_lock:
        return network_state["connected"]


def trigger_failsafe(reason: str):
    with failsafe_lock:
        if not failsafe_state["triggered"]:
            failsafe_state["triggered"] = True
            failsafe_state["reason"]    = reason
            logger.error(f"FAILSAFE TRIGGERED: {reason}")


def failsafe_active():
    with failsafe_lock:
        return failsafe_state["triggered"], failsafe_state["reason"]


def should_abort() -> bool:
    """Convenience check used inside flight-phase loops so they can bail
    out early the moment a failsafe (battery or network) fires."""
    triggered, _ = failsafe_active()
    return triggered


def _wifi_associated(interface: str = WIFI_INTERFACE,
                     expected_ssid: str = TP_LINK_SSID,
                     timeout: float = WIFI_CHECK_TIMEOUT_S) -> bool:
    """Check the Wi-Fi ASSOCIATION state of `interface` directly, via
    `iw dev <interface> link` — i.e. whether this Jetson is still
    associated with an access point at the 802.11 radio level.

    This deliberately does NOT check internet/WAN reachability, DNS,
    ping, or the router's web server/port — only whether the wifi link
    itself is up. If TP_LINK_SSID is set, the currently-associated SSID
    must match it exactly, so associating with some other AP (e.g. if
    the Jetson roams) does not count as "still connected to the TP-Link".
    """
    try:
        result = subprocess.run(
                 ["iw", "dev", interface, "link"],
                  stdout=subprocess.PIPE,
                  stderr=subprocess.PIPE,
                  universal_newlines=True,
                  timeout=timeout,
        )
    except (subprocess.TimeoutExpired, FileNotFoundError, OSError) as e:
        print(f"[NETWORK] ⚠ Could not query '{interface}' wifi state via "
              f"'iw' ({e}) — treating as DISCONNECTED for safety.")
        return False

    output = result.stdout or ""

    if result.returncode != 0 or "Not connected" in output:
        return False

    if expected_ssid:
        ssid_line = next((ln for ln in output.splitlines()
                          if ln.strip().startswith("SSID:")), None)
        current_ssid = ssid_line.split("SSID:", 1)[1].strip() if ssid_line else None
        if current_ssid != expected_ssid:
            print(f"[NETWORK] ⚠ '{interface}' is associated, but to SSID "
                  f"'{current_ssid}', not the expected TP-Link SSID "
                  f"'{expected_ssid}' — treating as DISCONNECTED.")
            return False

    return True


def failsafe_watchdog(stop_event: threading.Event):
    """Background thread for the whole mission: drains the simulated
    battery, polls the TP-Link link (router-only, not full internet)
    every NETWORK_CHECK_INTERVAL_S seconds, and raises the shared
    failsafe flag the instant either condition trips.

    TP-Link link logic:
      - Connected            -> nothing happens, mission continues.
      - Disconnected         -> start (or keep running) a
                                 NETWORK_FAILSAFE_GRACE_S (40s) timer.
      - Reconnects in time   -> timer resets, mission continues.
      - Still down at 40s    -> trigger_failsafe(...) is called once,
                                 which every flight-phase loop checks
                                 via should_abort() to unwind to
                                 return-home + AprilTag landing.
    """
    while not stop_event.is_set():
        with battery_lock:
            battery_state["pct"] = max(
                0.0, battery_state["pct"] - SIMULATED_BATTERY_DRAIN_PCT_S)
            pct = battery_state["pct"]

        # ── TP-Link Wi-Fi association check (wlan0-only, no internet) ──
        net_ok = _wifi_associated()
        with network_lock:
            network_state["connected"] = net_ok
            if net_ok:
                if network_state["disconnected_since"] is not None:
                    print(f"[NETWORK] '{WIFI_INTERFACE}' re-associated with "
                          f"the TP-Link AP ✓ — recheck timer reset.")
                network_state["disconnected_since"] = None
            else:
                if network_state["disconnected_since"] is None:
                    network_state["disconnected_since"] = time.time()
                    print(f"[NETWORK] '{WIFI_INTERFACE}' is no longer "
                          f"associated with the TP-Link AP — rechecking for "
                          f"{NETWORK_FAILSAFE_GRACE_S:.0f}s before treating "
                          f"this as a real disconnect...")

        if pct < BATTERY_FAILSAFE_THRESHOLD_PCT:
            trigger_failsafe(
                f"Charging threshold reached ({pct:.1f}%) — "
                f"other phases are aborted.")

        with network_lock:
            disconnected_since = network_state["disconnected_since"]

        if disconnected_since is not None:
            down_for = time.time() - disconnected_since
            if down_for >= NETWORK_FAILSAFE_GRACE_S:
                trigger_failsafe(
                    f"'{WIFI_INTERFACE}' not associated with the TP-Link AP "
                    f"for 40s — aborting all phases, returning to home and "
                    f"AprilTag landing.")
            else:
                remaining = NETWORK_FAILSAFE_GRACE_S - down_for
                print(f"[NETWORK] Still not associated ({down_for:.0f}s) — "
                      f"{remaining:.0f}s left before failsafe triggers.")

        # Poll at NETWORK_CHECK_INTERVAL_S (was previously hardcoded to
        # 1.0s regardless of the constant above — fixed).
        stop_event.wait(NETWORK_CHECK_INTERVAL_S)


def print_battery_status(phase_label: str):
    """Print the battery level exactly ONCE, right after a phase
    finishes. If it's already under threshold this also (re)prints the
    charging-threshold message and raises the failsafe flag."""
    pct = get_battery_pct()
    logger.info(f"[BATTERY] After {phase_label}: {pct:.1f}%")
    if pct < BATTERY_FAILSAFE_THRESHOLD_PCT:
        trigger_failsafe(
            f"Charging threshold reached ({pct:.1f}%) — "
            f"other phases are aborted.")



GSTREAMER_RECEIVE_PIPELINE = (
    "udpsrc port=5005 ! application/x-rtp, encoding-name=H264, payload=96 ! "
    "rtph264depay ! h264parse ! nvv4l2decoder ! nvvidconv ! video/x-raw,format=BGRx ! "
    "videoconvert ! video/x-raw,format=BGR ! appsink drop=true max-buffers=1"
)

# ─────────────────────────────────────────────
# APRILTAG / PRECISION-LANDING SETTINGS
# ─────────────────────────────────────────────
TAG_FAMILY    = get('vision', 'tag_family', "tag36h11")
TARGET_TAG_ID = get('vision', 'target_tag_id', 0)
TAG_SIZE_M    = get('vision', 'tag_size_m', 0.17)

HOVER_HEIGHT_APRILTAG_M = get('vision', 'hover_height_apriltag_m', 3)
BLIND_LAND_ALT_M        = get('vision', 'blind_land_alt_m', 0.7)
DESCENT_STEP_M          = get('vision', 'descent_step_m', 0.25)
CORRECTION_HZ           = get('vision', 'correction_hz', 5)
LANDING_GAIN            = get('vision', 'landing_gain', 0.25)
APPROACH_TOL_M          = get('vision', 'approach_tol_m', 0.10)
LAND_TOL_M              = get('vision', 'land_tol_m', 0.08)

APRILTAG_VIDEO_DIR = get('vision', 'apriltag_video_dir', "flight_recordings")
APRILTAG_VIDEO_FPS = get('vision', 'apriltag_video_fps', 30)
APRILTAG_VIDEO_W   = get('vision', 'apriltag_video_w', 640)
APRILTAG_VIDEO_H   = get('vision', 'apriltag_video_h', 480)

APRILTAG_CAM_FX = float(APRILTAG_VIDEO_W)
APRILTAG_CAM_FY = float(APRILTAG_VIDEO_W)
APRILTAG_CAM_CX = APRILTAG_VIDEO_W / 2.0
APRILTAG_CAM_CY = APRILTAG_VIDEO_H / 2.0

# Fallback goto timeout used inside the precision-landing descent loop
# (kept distinct from SAFE_STEP_GOTO_TIMEOUT so landing behaviour can be
# tuned independently of the boustrophedon/return-home stepping).
SAFE_STEP_GOTO_TIMEOUT_FALLBACK = get('vision', 'safe_step_goto_timeout_fallback', 30)

# Shared tag-state dictionary + lock, updated by the AprilTag camera
# thread and read by the approach / landing coroutines.
tag_lock = threading.Lock()
tag_state = {
    "detected": False,
    "x_err": 0,
    "y_err": 0,
    "range_m": None,
    "timestamp": 0.0,
}

_phase_label = "IDLE"
_phase_lock  = threading.Lock()


def set_phase(label):
    global _phase_label
    with _phase_lock:
        _phase_label = label
    print(f"[PHASE] → {label}")


def get_phase():
    with _phase_lock:
        return _phase_label


# ─────────────────────────────────────────────
# YAW TELEMETRY
# ─────────────────────────────────────────────
_yaw_deg = 0.0


async def _yaw_listener(drone):
    global _yaw_deg
    async for euler in drone.telemetry.attitude_euler():
        _yaw_deg = euler.yaw_deg


async def capture_stable_yaw(samples: int = 20, interval: float = 0.05) -> float:
    readings = []
    for _ in range(samples):
        readings.append(_yaw_deg)
        await asyncio.sleep(interval)
    sin_sum = sum(np.sin(np.radians(r)) for r in readings)
    cos_sum = sum(np.cos(np.radians(r)) for r in readings)
    mean_yaw = float(np.degrees(np.arctan2(sin_sum, cos_sum))) % 360.0
    print(f"[YAW-LOCK] Sampled {samples} readings → locked yaw = {mean_yaw:.2f}°")
    return mean_yaw


# ══════════════════════════════════════════════════════════════════
# VIDEO HELPERS  (line-follower recordings)
# ══════════════════════════════════════════════════════════════════

def make_video_writers(out_dir: str = "."):
    os.makedirs(out_dir, exist_ok=True)
    ts     = datetime.now().strftime("%Y%m%d_%H%M%S")
    fourcc = cv2.VideoWriter_fourcc(*"XVID")
    vc = cv2.VideoWriter(
        os.path.join(out_dir, f"{ts}_color.avi"),
        fourcc, FPS, (FRAME_W, FRAME_H))
    vm = cv2.VideoWriter(
        os.path.join(out_dir, f"{ts}_mask.avi"),
        fourcc, FPS, (FRAME_W, FRAME_H))
    return vc, vm


def _write_frames(color_frame_bgr, mask_1ch):
    global vw_color, vw_mask
    if vw_color is not None and vw_color.isOpened():
        vw_color.write(color_frame_bgr)
    if vw_mask is not None and vw_mask.isOpened():
        mask_bgr = cv2.cvtColor(mask_1ch, cv2.COLOR_GRAY2BGR)
        vw_mask.write(mask_bgr)


def release_video_writers():
    global vw_color, vw_mask
    if vw_color is not None:
        vw_color.release()
    if vw_mask is not None:
        vw_mask.release()


# ══════════════════════════════════════════════════════════════════
# SHARED CAMERA  (line follower / boustrophedon, port 5005)
# ══════════════════════════════════════════════════════════════════

def open_camera():
    print("[*] Waiting for local GStreamer feed on port 5005...")
    cap_local = cv2.VideoCapture(GSTREAMER_RECEIVE_PIPELINE, cv2.CAP_GSTREAMER)

    if not cap_local.isOpened():
        print("[!] ERROR: Could not open local stream. Is start_drone.sh running?")
        sys.exit(1)

    print("[+] Successfully connected to shared camera feed (port 5005)! "
          "Used for the line-follow and boustrophedon phases.")
    return cap_local, None


def capture_frame(cap, align):
    ret, c_frame = cap.read()
    if not ret:
        return None, None
    return c_frame, None

# --------------------------------------------------------
# Capture one image during boustrophedon
# --------------------------------------------------------
def save_boustrophedon_image(cap, image_index):
    ret, frame = cap.read()
    if not ret:
        print("[IMAGE] Failed to capture image")
        return

    os.makedirs("boustrophedon_images", exist_ok=True)

    filename = os.path.join(
        "boustrophedon_images",
        f"img_{image_index:04d}.jpg"
    )

    cv2.imwrite(filename, frame)
    print(f"[IMAGE] Saved {filename}")



# ══════════════════════════════════════════════════════════════════
# MASK / DETECTION  (line follower)
# ══════════════════════════════════════════════════════════════════

def build_mask(frame_bgr, depth_uint16):
    h, w = frame_bgr.shape[:2]
    blurred = cv2.GaussianBlur(frame_bgr, (3, 3), 0)
    hsv     = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)
    mask    = cv2.inRange(hsv, YELLOW_HSV_LOW, YELLOW_HSV_HIGH)
    kernel  = np.ones((3, 3), np.uint8)
    mask    = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    mask    = cv2.dilate(mask, kernel, iterations=1)

    if depth_uint16 is not None:
        depth_m = depth_uint16 * 0.001
        dmask   = ((depth_m > 0.3) & (depth_m < 6.0)).astype(np.uint8) * 255
        mask    = cv2.bitwise_and(mask, dmask)

    annotated = frame_bgr.copy()
    bh, bw = h // 3, w // 3
    for r in range(1, 3):
        cv2.line(annotated, (0, r * bh), (w, r * bh), (0, 200, 0), 1)
    for c in range(1, 3):
        cv2.line(annotated, (c * bw, 0), (c * bw, h), (0, 200, 0), 1)

    labels = {
        BLOCK_FORWARD: "F", BLOCK_LEFT: "L",
        BLOCK_RIGHT: "R",   BLOCK_BACK: "B", 4: "C",
    }
    for idx, lbl in labels.items():
        row, col = divmod(idx, 3)
        cx = col * bw + bw // 2 - 6
        cy = row * bh + bh // 2 + 6
        cv2.putText(annotated, lbl, (cx, cy),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
    return mask, annotated


def detect_centroid(frame_bgr, mask_1ch):
    h, w = frame_bgr.shape[:2]
    roi_mask = mask_1ch[int(h * 0.75):h, int(w * 0.2):int(w * 0.8)]
    px_count = cv2.countNonZero(roi_mask)
    if px_count < MIN_CENTROID_PX:
        return False, 0.0, 0.0
    M = cv2.moments(roi_mask)
    if M["m00"] == 0:
        return False, 0.0, 0.0
    cx_pixel = M["m10"] / M["m00"]
    cy_pixel = M["m01"] / M["m00"]
    cx = (cx_pixel - (w * 0.6) / 2) / ((w * 0.6) / 2)
    cy = -(cy_pixel / (h * 0.25))
    return True, float(cx), float(cy)


def _block_has_line(mask_1ch, row, col):
    h, w = mask_1ch.shape
    bh, bw = h // 3, w // 3
    r0, r1 = row * bh, (row + 1) * bh
    c0, c1 = col * bw, (col + 1) * bw
    return int(cv2.countNonZero(mask_1ch[r0:r1, c0:c1])) >= MIN_YELLOW_PIXELS


def detect_blocks(mask_1ch):
    result = []
    for row in range(3):
        for col in range(3):
            result.append(_block_has_line(mask_1ch, row, col))
    return result


def fused_detect(cap, align):
    frame_bgr, depth = capture_frame(cap, align)
    if frame_bgr is None:
        return _empty_result()

    mask_1ch, annotated_bgr = build_mask(frame_bgr, depth)
    cent_ok, cx, cy = detect_centroid(frame_bgr, mask_1ch)
    blocks  = detect_blocks(mask_1ch)
    grid_ok = any(blocks[i] for i in [BLOCK_FORWARD, BLOCK_LEFT,
                                       BLOCK_RIGHT, BLOCK_BACK, 4])

    h, w = mask_1ch.shape
    bh, bw = h // 3, w // 3
    mask_annotated = mask_1ch.copy()
    active_blocks = {BLOCK_FORWARD, BLOCK_LEFT, BLOCK_RIGHT, BLOCK_BACK, 4}
    for idx in range(9):
        row, col = divmod(idx, 3)
        r0, c0 = row * bh, col * bw
        if idx in active_blocks and blocks[idx]:
            cv2.rectangle(mask_annotated, (c0 + 2, r0 + 2),
                          (c0 + bw - 2, r0 + bh - 2), 200, 3)
    for r in range(1, 3):
        cv2.line(mask_annotated, (0, r * bh), (w, r * bh), 128, 1)
    for c in range(1, 3):
        cv2.line(mask_annotated, (c * bw, 0), (c * bw, h), 128, 1)

    if cent_ok:
        roi_w  = int(w * 0.6)
        roi_x0 = int(w * 0.2)
        roi_y0 = int(h * 0.75)
        px = int((cx + 1.0) / 2.0 * roi_w) + roi_x0
        py = int(roi_y0 + (1.0 - cy) * (h * 0.25) / 2.0)
        cv2.drawMarker(annotated_bgr, (px, py), (0, 0, 255),
                       cv2.MARKER_CROSS, 20, 2)
        cv2.putText(annotated_bgr, f"cx={cx:+.2f} cy={cy:+.2f}",
                    (10, h - 10), cv2.FONT_HERSHEY_SIMPLEX,
                    0.5, (0, 0, 255), 1)

    status = f"CENTROID:{'OK' if cent_ok else '--'}  GRID:{'OK' if grid_ok else '--'}"
    cv2.putText(annotated_bgr, status, (10, 20),
                cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 0), 2)
    fwd_s  = "F:" + ("1" if blocks[BLOCK_FORWARD] else "0")
    left_s = "L:" + ("1" if blocks[BLOCK_LEFT]    else "0")
    rgt_s  = "R:" + ("1" if blocks[BLOCK_RIGHT]   else "0")
    bak_s  = "B:" + ("1" if blocks[BLOCK_BACK]    else "0")
    cv2.putText(mask_annotated, f"{fwd_s} {left_s} {rgt_s} {bak_s}",
                (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.55, 200, 2)

    _write_frames(annotated_bgr, mask_annotated)

    if cent_ok:
        steering = cx
    elif blocks[BLOCK_RIGHT] and not blocks[BLOCK_LEFT]:
        steering = +0.6
    elif blocks[BLOCK_LEFT] and not blocks[BLOCK_RIGHT]:
        steering = -0.6
    else:
        steering = 0.0

    detected = cent_ok or grid_ok
    return {
        "detected":    detected,
        "blocks":      blocks,
        "cx":          cx,
        "cy":          cy,
        "centroid_ok": cent_ok,
        "grid_ok":     grid_ok,
        "steering":    steering,
    }


def _empty_result():
    return {
        "detected": False, "blocks": [False] * 9,
        "cx": 0.0, "cy": 0.0,
        "centroid_ok": False, "grid_ok": False,
        "steering": 0.0,
    }


# ══════════════════════════════════════════════════════════════════
# HEADING HELPERS
# ══════════════════════════════════════════════════════════════════

def heading_to_yaw(hn, he):
    return float(np.degrees(np.arctan2(he, hn))) % 360.0


def dist3(n, e, d):
    return ((pos["n"] - n) ** 2 + (pos["e"] - e) ** 2 + (pos["d"] - d) ** 2) ** 0.5


def dist2(n1, e1, n2, e2):
    return ((n1 - n2) ** 2 + (e1 - e2) ** 2) ** 0.5


def yaw_to_unit_vectors(yaw_deg: float):
    rad   = np.radians(yaw_deg)
    fwd_n = float(np.cos(rad))
    fwd_e = float(np.sin(rad))
    rgt_n = float(-np.sin(rad))
    rgt_e = float( np.cos(rad))
    return fwd_n, fwd_e, rgt_n, rgt_e


# ══════════════════════════════════════════════════════════════════
# TELEMETRY
# ══════════════════════════════════════════════════════════════════

async def position_listener(drone):
    async for pv in drone.telemetry.position_velocity_ned():
        pos["n"] = pv.position.north_m
        pos["e"] = pv.position.east_m
        pos["d"] = pv.position.down_m


# ══════════════════════════════════════════════════════════════════
# NAVIGATION HELPERS
# ══════════════════════════════════════════════════════════════════

async def goto(drone, n, e, d, yaw_deg: float, timeout=GOTO_TIMEOUT):
    print(f"  → GOTO  N:{n:7.3f}  E:{e:7.3f}  D:{d:7.3f}  yaw:{yaw_deg:.1f}°")
    start = time.monotonic()
    while dist3(n, e, d) > TOLERANCE:
        if time.monotonic() - start > timeout:
            print("    ⚠ GOTO timeout")
            return False
        await drone.offboard.set_position_ned(PositionNedYaw(n, e, d, yaw_deg))
        await asyncio.sleep(SETPOINT_DT)
    return True


async def hold(drone, n, e, d, yaw_deg: float, duration=1.0):
    end = time.monotonic() + duration
    while time.monotonic() < end:
        await drone.offboard.set_position_ned(PositionNedYaw(n, e, d, yaw_deg))
        await asyncio.sleep(SETPOINT_DT)
async def hold_recovery(drone,
                        cap, align,
                        cur_n, cur_e,
                        target_d,
                        locked_yaw,
                        fwd_n, fwd_e,
                        rgt_n, rgt_e,
                        forward, turn, x):

    for attempt in range(MAX_HOLD_RECOVERY):

        # -------------------------------------------------
        # Move another 5 cm in the SAME direction
        # -------------------------------------------------

        if x:

            if forward:
                next_n = cur_n + fwd_n * HOLD_RECOVERY_STEP
                next_e = cur_e + fwd_e * HOLD_RECOVERY_STEP
                print(f"    Recovery {attempt+1}: +5cm FORWARD")

            else:
                next_n = cur_n - fwd_n * HOLD_RECOVERY_STEP
                next_e = cur_e - fwd_e * HOLD_RECOVERY_STEP
                print(f"    Recovery {attempt+1}: +5cm BACKWARD")

        else:

            if turn:
                next_n = cur_n + rgt_n * HOLD_RECOVERY_STEP
                next_e = cur_e + rgt_e * HOLD_RECOVERY_STEP
                print(f"    Recovery {attempt+1}: +5cm RIGHT")

            else:
                next_n = cur_n - rgt_n * HOLD_RECOVERY_STEP
                next_e = cur_e - rgt_e * HOLD_RECOVERY_STEP
                print(f"    Recovery {attempt+1}: +5cm LEFT")

        await goto(
            drone,
            next_n,
            next_e,
            target_d,
            yaw_deg=locked_yaw
        )

        await hold(
            drone,
            next_n,
            next_e,
            target_d,
            locked_yaw,
            duration=0.05
        )

        cur_n = next_n
        cur_e = next_e

        # --------------------------------------------
        # Capture a NEW frame
        # --------------------------------------------

        result = fused_detect(cap, align)

        blocks = result["blocks"]

        fwd    = blocks[BLOCK_FORWARD]
        left   = blocks[BLOCK_LEFT]
        right  = blocks[BLOCK_RIGHT]
        back   = blocks[BLOCK_BACK]

        # --------------------------------------------
        # If hold condition disappeared, exit recovery
        # --------------------------------------------

        hold_case = (
            (back and left and right) or
            (fwd and left and right) or
            (right and fwd and back) or
            (left and fwd and back)
        )

        if not hold_case:
            print("    Recovery successful")
            break

    return cur_n, cur_e

# ══════════════════════════════════════════════════════════════════
# SAFE STEPPED MOVE  — universal long-distance mover
# ══════════════════════════════════════════════════════════════════

async def safe_stepped_move(drone, start_n, start_e, end_n, end_e,
                            target_d, locked_yaw: float,
                            step_m: float = SAFE_STEP_M,
                            hold_s: float = SAFE_STEP_HOLD_S,
                            label: str = ""):
    dn = end_n - start_n
    de = end_e - start_e
    total_dist = (dn ** 2 + de ** 2) ** 0.5

    tag = f"[SAFE-MOVE{' ' + label if label else ''}]"

    if total_dist < 1e-4:
        return [], False

    if total_dist <= step_m:
        print(f"  {tag} short hop {total_dist:.3f} m → direct goto + {hold_s:.1f}s hold")
        ok = await goto(drone, end_n, end_e, target_d, yaw_deg=locked_yaw,
                        timeout=SAFE_STEP_GOTO_TIMEOUT)
        await hold(drone, end_n, end_e, target_d, yaw_deg=locked_yaw, duration=hold_s)
        return [(end_n, end_e)], (not ok)

    steps = max(1, int(np.ceil(total_dist / step_m)))
    print(f"  {tag} long move {total_dist:.3f} m → {steps} sub-steps of "
          f"~{total_dist / steps:.3f} m, holding {hold_s:.1f}s at each")

    visited = []
    timed_out = False
    for i in range(1, steps + 1):
        frac = i / steps
        wp_n = start_n + dn * frac
        wp_e = start_e + de * frac
        print(f"    [SAFE-MOVE step {i}/{steps}] → N:{wp_n:7.3f}  E:{wp_e:7.3f}")
        ok = await goto(drone, wp_n, wp_e, target_d, yaw_deg=locked_yaw,
                        timeout=SAFE_STEP_GOTO_TIMEOUT)
        if not ok:
            print(f"    [SAFE-MOVE step {i}/{steps}] ⚠ goto timeout")
            timed_out = True
        await hold(drone, wp_n, wp_e, target_d, yaw_deg=locked_yaw, duration=hold_s)
        visited.append((wp_n, wp_e))
        if timed_out:
            break

    return visited, timed_out


# ══════════════════════════════════════════════════════════════════
# LATERAL CORRECTION HELPER  (line follower)
# ══════════════════════════════════════════════════════════════════

async def apply_lateral_correction(drone, cur_n, cur_e, target_d,
                                    locked_yaw, rgt_n, rgt_e,
                                    cx, source=""):
    if abs(cx) < LATERAL_CORRECTION_THRESH:
        return cur_n, cur_e

    raw_correction = cx * LATERAL_CORRECTION_GAIN
    correction = max(-LATERAL_CORRECTION_MAX,
                     min(LATERAL_CORRECTION_MAX, raw_correction))

    next_n = cur_n + rgt_n * correction
    next_e = cur_e + rgt_e * correction

    tag = f"[LAT-CORR{' ' + source if source else ''}]"
    print(f"    {tag} cx={cx:+.3f}  raw={raw_correction:+.4f} m"
          f"  clamped={correction:+.4f} m"
          f"  Δ(N,E)=({rgt_n * correction:+.4f},{rgt_e * correction:+.4f})")

    await drone.offboard.set_position_ned(
        PositionNedYaw(next_n, next_e, target_d, locked_yaw))
    await asyncio.sleep(LATERAL_CORRECTION_SETTLE)

    return next_n, next_e


# ══════════════════════════════════════════════════════════════════
# PHASE 2 — SPIRAL SCAN
# ══════════════════════════════════════════════════════════════════

async def scan_for_line(drone, cap, align, home_n, home_e, target_d):
    print("\n[SCAN] Spiral scan for yellow line...")
    directions = [(0, 5), (-5, 0), (0, -5), (5, 0)]
    cur_n, cur_e = home_n, home_e
    step_count = 1
    dir_idx = leg_steps = legs_done = 0
    cur_yaw = LOCKED_YAW

    while True:
        if should_abort():
            print("[SCAN] Failsafe triggered — aborting spiral scan.")
            return False, cur_n, cur_e

        dn, de = directions[dir_idx % 4]
        cur_n += dn * SCAN_STEP
        cur_e += de * SCAN_STEP
        leg_steps += 1

        if dist2(cur_n, cur_e, home_n, home_e) > SCAN_RADIUS_MAX:
            print("[SCAN] Max radius — line not found.")
            return False, home_n, home_e

        await goto(drone, cur_n, cur_e, target_d, yaw_deg=cur_yaw)

        result = fused_detect(cap, align)
        if result["detected"]:
            print(f"[SCAN] Line detected at N:{cur_n:.3f} E:{cur_e:.3f}")
            return True, cur_n, cur_e

        if leg_steps >= step_count:
            leg_steps = 0
            dir_idx  += 1
            legs_done += 1
            if legs_done % 2 == 0:
                step_count += 1


# ══════════════════════════════════════════════════════════════════
# CORNER DETECTION HELPER
# ══════════════════════════════════════════════════════════════════

def _is_corner_pattern(blocks):
    fwd   = blocks[BLOCK_FORWARD]
    back  = blocks[BLOCK_BACK]
    left  = blocks[BLOCK_LEFT]
    right = blocks[BLOCK_RIGHT]

    long_count = int(fwd) + int(back)
    lat_count  = int(left) + int(right)

    if long_count == 1 and lat_count == 1:
        long_dir = "F" if fwd else "B"
        lat_dir  = "R" if right else "L"
        return True, f"{long_dir}+{lat_dir}"
    return False, ""


# ══════════════════════════════════════════════════════════════════
# PHASE 3 — YAW-LOCKED LINE FOLLOWER
# ══════════════════════════════════════════════════════════════════

async def follow_line(drone, cap, align, start_n, start_e, target_d,
                      initial_yaw: float = 0.0):
    global LOCKED_YAW

    locked_yaw = initial_yaw
    LOCKED_YAW = locked_yaw
    fwd_n, fwd_e, rgt_n, rgt_e = yaw_to_unit_vectors(locked_yaw)

    print("\n[FOLLOW] YAW-LOCKED line follower starting...")
    print(f"[FOLLOW] Locked yaw={locked_yaw:.1f}° (captured at startup)  "
          f"fwd=({fwd_n:+.3f},{fwd_e:+.3f})  "
          f"rgt=({rgt_n:+.3f},{rgt_e:+.3f})")

    cur_n, cur_e = start_n, start_e
    waypoints        = [(cur_n, cur_e)]
    corner_waypoints = []
    loop_closed      = False
    lost_streak      = 0

    forward = True
    turn    = True
    x       = True

    for iteration in range(5000):

        if should_abort():
            print("[FOLLOW] Failsafe triggered — aborting line follow.")
            break

        result  = fused_detect(cap, align)
        blocks  = result["blocks"]
        fwd     = blocks[BLOCK_FORWARD]
        left    = blocks[BLOCK_LEFT]
        right   = blocks[BLOCK_RIGHT]
        back    = blocks[BLOCK_BACK]
        centre  = blocks[4]
        cx      = result["cx"]
        cent_ok = result["centroid_ok"]

        moved = False

        print(
            f"  [IT {iteration:04d}] N:{cur_n:.3f} E:{cur_e:.3f} | "
            f"F:{int(fwd)} C:{int(centre)} "
            f"L:{int(left)} R:{int(right)} B:{int(back)} | "
            f"cx:{cx:+.3f} cent:{'Y' if cent_ok else 'N'} "
            f"[fwd_flag={forward} turn_flag={turn} x={x}]"
        )

        if not result["detected"]:
            lost_streak += 1
            if lost_streak >= LOST_FRAME_LIMIT:
                print("[FOLLOW] Line completely lost — stopping.")
                break
            await asyncio.sleep(SETPOINT_DT)
            continue
        lost_streak = 0

        if cent_ok and (fwd or back) and not (left or right):
            cur_n, cur_e = await apply_lateral_correction(
                drone, cur_n, cur_e, target_d,
                locked_yaw, rgt_n, rgt_e, cx, source="pre-move")

        is_corner, corner_type = _is_corner_pattern(blocks)

        if fwd and not back and not centre and not (left or right):
            next_n = cur_n + fwd_n * FOLLOW_STEP
            next_e = cur_e + fwd_e * FOLLOW_STEP
            print(" → FORWARD (block F only)")
            await goto(drone, next_n, next_e, target_d, yaw_deg=locked_yaw)
            cur_n, cur_e = next_n, next_e
            waypoints.append((cur_n, cur_e))
            moved = True

        elif back and not fwd and not centre and not (left or right):
            next_n = cur_n - fwd_n * FOLLOW_STEP
            next_e = cur_e - fwd_e * FOLLOW_STEP
            print(" → BACKWARD (block B only)")
            await goto(drone, next_n, next_e, target_d, yaw_deg=locked_yaw)
            cur_n, cur_e = next_n, next_e
            waypoints.append((cur_n, cur_e))
            moved = True

        elif right and not left and not fwd and not back and not centre:
            next_n = cur_n + rgt_n * FOLLOW_STEP
            next_e = cur_e + rgt_e * FOLLOW_STEP
            print(" → Lateral RIGHT (block R only)")
            await goto(drone, next_n, next_e, target_d, yaw_deg=locked_yaw)
            cur_n, cur_e = next_n, next_e
            waypoints.append((cur_n, cur_e))
            moved = True

        elif left and not right and not fwd and not back and not centre:
            next_n = cur_n - rgt_n * FOLLOW_STEP
            next_e = cur_e - rgt_e * FOLLOW_STEP
            print(" → Lateral LEFT (block L only)")
            await goto(drone, next_n, next_e, target_d, yaw_deg=locked_yaw)
            cur_n, cur_e = next_n, next_e
            waypoints.append((cur_n, cur_e))
            moved = True

        elif fwd and back and not (left or right):
            if forward:
                next_n = cur_n + fwd_n * FOLLOW_STEP
                next_e = cur_e + fwd_e * FOLLOW_STEP
                print(" → FORWARD (F+B overlap, flag=fwd)")
            else:
                next_n = cur_n - fwd_n * FOLLOW_STEP
                next_e = cur_e - fwd_e * FOLLOW_STEP
                print(" → BACKWARD (F+B overlap, flag=bwd)")
            await goto(drone, next_n, next_e, target_d, yaw_deg=locked_yaw)
            cur_n, cur_e = next_n, next_e
            waypoints.append((cur_n, cur_e))
            x = True
            moved = True

        elif right and left and not (fwd or back):
            if turn:
                next_n = cur_n + rgt_n * FOLLOW_STEP
                next_e = cur_e + rgt_e * FOLLOW_STEP
                print(" → RIGHT (L+R overlap, flag=rgt)")
            else:
                next_n = cur_n - rgt_n * FOLLOW_STEP
                next_e = cur_e - rgt_e * FOLLOW_STEP
                print(" → LEFT (L+R overlap, flag=lft)")
            await goto(drone, next_n, next_e, target_d, yaw_deg=locked_yaw)
            cur_n, cur_e = next_n, next_e
            waypoints.append((cur_n, cur_e))
            x = False
            moved = True

        elif not fwd and back and (left or right) and x:
            if right and not left:
                turn = True
                print(" → CORNER (B+R): step RIGHT")
                next_n = cur_n + rgt_n * LATERAL_STEP
                next_e = cur_e + rgt_e * LATERAL_STEP
            elif left and not right:
                turn = False
                print(" → CORNER (B+L): step LEFT")
                next_n = cur_n - rgt_n * LATERAL_STEP
                next_e = cur_e - rgt_e * LATERAL_STEP
            else:
                print(" → CORNER (B+L+R): recovery")
                cur_n, cur_e = await hold_recovery(
                    drone,
                    cap,
                    align,
                    cur_n,
                    cur_e,
                    target_d,
                    locked_yaw,
                    fwd_n,
                    fwd_e,
                    rgt_n,
                    rgt_e,
                    forward,
                    turn,
                    x
                )

                moved = True
            if not moved:
                await goto(drone, next_n, next_e, target_d, yaw_deg=locked_yaw)
                cur_n, cur_e = next_n, next_e
                waypoints.append((cur_n, cur_e))
                if is_corner:
                    cwp_idx = len(waypoints) - 1
                    corner_waypoints.append((cwp_idx, cur_n, cur_e, corner_type))
                    print(f"  ★ CORNER WP #{len(corner_waypoints)} [{corner_type}]")
                moved = True

        elif not back and fwd and (left or right) and x:
            if right and not left:
                turn = True
                print(" → CORNER (F+R): step RIGHT")
                next_n = cur_n + rgt_n * LATERAL_STEP
                next_e = cur_e + rgt_e * LATERAL_STEP
            elif left and not right:
                turn = False
                print(" → CORNER (F+L): step LEFT")
                next_n = cur_n - rgt_n * LATERAL_STEP
                next_e = cur_e - rgt_e * LATERAL_STEP
            else:
                print(" → CORNER (F+L+R): recovery")

                cur_n, cur_e = await hold_recovery(
                    drone,
                    cap,
                    align,
                    cur_n,
                    cur_e,
                    target_d,
                    locked_yaw,
                    fwd_n,
                    fwd_e,
                    rgt_n,
                    rgt_e,
                    forward,
                    turn,
                    x
                )

                moved = True
            if not moved:
                await goto(drone, next_n, next_e, target_d, yaw_deg=locked_yaw)
                cur_n, cur_e = next_n, next_e
                waypoints.append((cur_n, cur_e))
                if is_corner:
                    cwp_idx = len(waypoints) - 1
                    corner_waypoints.append((cwp_idx, cur_n, cur_e, corner_type))
                    print(f"  ★ CORNER WP #{len(corner_waypoints)} [{corner_type}]")
                moved = True

        elif not left and right and (fwd or back) and not x:
            if fwd and not back:
                forward = True
                print(" → CORNER (R+F): step FORWARD")
                next_n = cur_n + fwd_n * LATERAL_STEP
                next_e = cur_e + fwd_e * LATERAL_STEP
            elif back and not fwd:
                forward = False
                print(" → CORNER (R+B): step BACKWARD")
                next_n = cur_n - fwd_n * LATERAL_STEP
                next_e = cur_e - fwd_e * LATERAL_STEP
            else:
                print(" → CORNER (R+F+B): recovery")
                cur_n, cur_e = await hold_recovery(
                    drone,
                    cap,
                    align,
                    cur_n,
                    cur_e,
                    target_d,
                    locked_yaw,
                    fwd_n,
                    fwd_e,
                    rgt_n,
                    rgt_e,
                    forward,
                    turn,
                    x
                )

                moved = True
                
            if not moved:
                await goto(drone, next_n, next_e, target_d, yaw_deg=locked_yaw)
                cur_n, cur_e = next_n, next_e
                waypoints.append((cur_n, cur_e))
                if is_corner:
                    cwp_idx = len(waypoints) - 1
                    corner_waypoints.append((cwp_idx, cur_n, cur_e, corner_type))
                    print(f"  ★ CORNER WP #{len(corner_waypoints)} [{corner_type}]")
                moved = True

        elif not right and left and (fwd or back) and not x:
            if fwd and not back:
                forward = True
                print(" → CORNER (L+F): step FORWARD")
                next_n = cur_n + fwd_n * LATERAL_STEP
                next_e = cur_e + fwd_e * LATERAL_STEP
            elif back and not fwd:
                forward = False
                print(" → CORNER (L+B): step BACKWARD")
                next_n = cur_n - fwd_n * LATERAL_STEP
                next_e = cur_e - fwd_e * LATERAL_STEP
            else:
                print(" → CORNER (L+F+B): recovery")
                cur_n, cur_e = await hold_recovery(
                    drone,
                    cap,
                    align,
                    cur_n,
                    cur_e,
                    target_d,
                    locked_yaw,
                    fwd_n,
                    fwd_e,
                    rgt_n,
                    rgt_e,
                    forward,
                    turn,
                    x
                )

                moved = True
            if not moved:
                await goto(drone, next_n, next_e, target_d, yaw_deg=locked_yaw)
                cur_n, cur_e = next_n, next_e
                waypoints.append((cur_n, cur_e))
                if is_corner:
                    cwp_idx = len(waypoints) - 1
                    corner_waypoints.append((cwp_idx, cur_n, cur_e, corner_type))
                    print(f"  ★ CORNER WP #{len(corner_waypoints)} [{corner_type}]")
                moved = True

        if not moved:
           print(" → HOLD RECOVERY")

           cur_n, cur_e = await hold_recovery(
               drone,
               cap,
               align,
               cur_n,
               cur_e,
               target_d,
               locked_yaw,
               fwd_n,
               fwd_e,
               rgt_n,
               rgt_e,
               forward,
               turn,
               x
           )
           moved = True

        if moved and cent_ok and (fwd or back) and not (left or right):
            post = fused_detect(cap, align)
            if post["centroid_ok"]:
                cur_n, cur_e = await apply_lateral_correction(
                    drone, cur_n, cur_e, target_d,
                    locked_yaw, rgt_n, rgt_e,
                    post["cx"], source="post-move")

        if len(waypoints) > 30:
            candidate_wps = waypoints[:-30]
            for cand_idx, (wn, we) in enumerate(candidate_wps):
                d_to_cand = dist2(cur_n, cur_e, wn, we)
                if d_to_cand <= LOOP_CLOSE_DIST:
                    print(f"\n[FOLLOW] Loop closed! "
                          f"(matched WP[{cand_idx:04d}], dist={d_to_cand:.3f} m, "
                          f"WP count={len(waypoints)})")
                    loop_closed = True
                    break
            if loop_closed:
                break

    if not loop_closed:
        print("[FOLLOW] Loop not closed — continuing to boustrophedon.")

    print(f"\n[CORNERS] Total corner waypoints: {len(corner_waypoints)}")
    for i, (wpi, cn, ce, ctype) in enumerate(corner_waypoints):
        print(f"  CORNER[{i+1}]  WP[{wpi:04d}]  type:{ctype}  "
              f"N:{cn:.4f}  E:{ce:.4f}")

    return waypoints, corner_waypoints, loop_closed, locked_yaw

# ══════════════════════════════════════════════════════════════════
# PHASE 4 — BOUSTROPHEDON COVERAGE  (drift-corrected)
# ══════════════════════════════════════════════════════════════════

def _print_boundary_waypoints(waypoints, fwd_n, fwd_e, rgt_n, rgt_e):
    print(f"\n[BOUNDARY] {len(waypoints)} line-follower waypoints define "
          f"the survey boundary:")
    print(f"  {'idx':>5}  {'N':>9}  {'E':>9}  {'fwd-proj':>10}  {'rgt-proj':>10}")
    for i, (n, e) in enumerate(waypoints):
        fp = n * fwd_n + e * fwd_e
        rp = n * rgt_n + e * rgt_e
        print(f"  {i:5d}  {n:9.3f}  {e:9.3f}  {fp:10.3f}  {rp:10.3f}")


def _build_row_points(f_cur, r_s, r_e, fwd_n, fwd_e, rgt_n, rgt_e,
                      min_wp_per_row: int = BOUSTROPHEDON_MIN_WP_PER_ROW,
                      step_m: float = SAFE_STEP_M):
    row_len = abs(r_e - r_s)

    natural_steps = max(1, int(np.ceil(row_len / step_m))) if row_len > 1e-6 else 1
    natural_points = natural_steps + 1

    n_points = max(natural_points, min_wp_per_row)
    if n_points < 2:
        n_points = 2

    points = []
    for i in range(n_points):
        frac = i / (n_points - 1)
        r_val = r_s + (r_e - r_s) * frac
        n_val = f_cur * fwd_n + r_val * rgt_n
        e_val = f_cur * fwd_e + r_val * rgt_e
        points.append((n_val, e_val))

    return points


def _print_full_mission_plan(rows_points):
    total_points = sum(len(r) for r in rows_points)
    print(f"\n[MISSION-PLAN] Full boustrophedon plan: "
          f"{len(rows_points)} rows, {total_points} total waypoints")
    print( "=" * 70)
    running_idx = 0
    for row_idx, row_pts in enumerate(rows_points):
        print(f"  ROW {row_idx + 1}/{len(rows_points)}  "
              f"({len(row_pts)} waypoints)")
        for p_idx, (n, e) in enumerate(row_pts):
            print(f"    [WP {running_idx:04d}]  row-pt {p_idx + 1}/{len(row_pts)}  "
                  f"N:{n:8.3f}  E:{e:8.3f}")
            running_idx += 1
    print("=" * 70)
    print(f"[MISSION-PLAN] Total waypoints to fly: {total_points}\n")


async def boustrophedon(drone, waypoints, target_d, locked_yaw: float,
                        cap=None, align=None,
                        drift_n: float = 0.0, drift_e: float = 0.0):
    if abs(drift_n) > 1e-6 or abs(drift_e) > 1e-6:
        print(f"\n[DRIFT-CORRECTION] Applying drift offset to boundary: "
              f"ΔN={drift_n:+.3f}  ΔE={drift_e:+.3f}")
        waypoints = [(n + drift_n, e + drift_e) for (n, e) in waypoints]

    print(f"\n[BOUSTROPHEDON] Coverage sweep using {len(waypoints)} boundary waypoints "
          f"(yaw={locked_yaw:.1f}°)...")

    fwd_n, fwd_e, rgt_n, rgt_e = yaw_to_unit_vectors(locked_yaw)

    _print_boundary_waypoints(waypoints, fwd_n, fwd_e, rgt_n, rgt_e)

    projs_fwd = [wp[0] * fwd_n + wp[1] * fwd_e for wp in waypoints]
    projs_rgt = [wp[0] * rgt_n + wp[1] * rgt_e for wp in waypoints]

    fwd_min, fwd_max = min(projs_fwd), max(projs_fwd)
    rgt_min, rgt_max = min(projs_rgt), max(projs_rgt)

    print(f"  Boundary box → fwd:[{fwd_min:.3f}, {fwd_max:.3f}]  "
          f"rgt:[{rgt_min:.3f}, {rgt_max:.3f}]")

    rows_meta = []
    f_cur   = fwd_min + 0.5
    row_idx = 0
    while f_cur <= fwd_max + BOUSTROPHEDON_ROW_SPACING_M * 0.5:
        r_s = rgt_min if row_idx % 2 == 0 else rgt_max
        r_e = rgt_max if row_idx % 2 == 0 else rgt_min

        row_len = abs(r_e - r_s)
        if row_len > 2 * BOUSTROPHEDON_ENDPOINT_INSET_M:
            if r_s < r_e:
                r_s_ins = r_s + BOUSTROPHEDON_ENDPOINT_INSET_M
                r_e_ins = r_e - BOUSTROPHEDON_ENDPOINT_INSET_M
            else:
                r_s_ins = r_s - BOUSTROPHEDON_ENDPOINT_INSET_M
                r_e_ins = r_e + BOUSTROPHEDON_ENDPOINT_INSET_M
            print(f"  [ROW-INSET] row {row_idx + 1}: r_s {r_s:.3f} → {r_s_ins:.3f}, "
                  f"r_e {r_e:.3f} → {r_e_ins:.3f} "
                  f"(inset={BOUSTROPHEDON_ENDPOINT_INSET_M} m each end)")
        else:
            print(f"  [ROW-INSET] row {row_idx + 1}: length {row_len:.3f} m too short "
                  f"to inset {BOUSTROPHEDON_ENDPOINT_INSET_M} m at each end — "
                  f"using original endpoints.")
            r_s_ins, r_e_ins = r_s, r_e

        rows_meta.append((f_cur, r_s_ins, r_e_ins))

        f_cur   += BOUSTROPHEDON_ROW_SPACING_M
        row_idx += 1

    print(f"  Rows computed: {len(rows_meta)}  (spacing={BOUSTROPHEDON_ROW_SPACING_M} m, "
          f"min {BOUSTROPHEDON_MIN_WP_PER_ROW} waypoints/row)")

    if BOUSTROPHEDON_SKIP_LAST_ROW:
        if len(rows_meta) > 1:
            skipped_row_num = len(rows_meta)
            rows_meta = rows_meta[:-1]
            print(f"  [ROW-SKIP] Dropping final row (row {skipped_row_num}) — "
                  f"will fly rows 1-{len(rows_meta)} only.")
        else:
            print("  [ROW-SKIP] Only one row computed — cannot skip the last "
                  "row without leaving zero rows; flying it as-is.")

    rows_points = [
        _build_row_points(f_cur, r_s, r_e, fwd_n, fwd_e, rgt_n, rgt_e)
        for (f_cur, r_s, r_e) in rows_meta
    ]

    _print_full_mission_plan(rows_points)

    cur_n, cur_e   = pos["n"], pos["e"]
    flown_count    = 0
    timeout_occurred = False
    image_count = 0

    # ── Yellow-coverage row-skip state ────────────────────────────
    # yellow_check_suppress counts down points (spanning a row jump)
    # for which the yellow pre-check is skipped, right after a row was
    # aborted for yellow coverage.
    yellow_check_suppress = 0
    row_idx         = 0
    start_point_idx  = 0
    total_rows_missed_points = 0

    while row_idx < len(rows_points):
        row_pts = rows_points[row_idx]

        # First row and the row-before-last are exempt from the
        # yellow-coverage skip check entirely (always flown in full).
        is_first_row       = (row_idx == 0)
        is_before_last_row = (row_idx == len(rows_points) - 2)
        yellow_check_applies_to_row = not (is_first_row or is_before_last_row)

        print(f"\n  --- Flying ROW {row_idx + 1}/{len(rows_points)} "
              f"({len(row_pts)} waypoints, starting at pt "
              f"{start_point_idx + 1}) "
              f"[yellow-skip check "
              f"{'ON' if yellow_check_applies_to_row else 'OFF (edge row)'}] ---")

        row_missed_points  = 0
        row_aborted_yellow = False
        next_row_start_idx = 0

        p_idx = start_point_idx
        while p_idx < len(row_pts):
            if should_abort():
                triggered, reason = failsafe_active()
                print(f"    ⚠ [BOUST-FAILSAFE] Failsafe triggered ({reason}) — "
                      f"aborting boustrophedon at row {row_idx + 1} "
                      f"pt {p_idx + 1}.")
                timeout_occurred = True
                break

            wp_n, wp_e = row_pts[p_idx]

            # ── Yellow re-detection pre-check ────────────────────
            do_check = (yellow_check_applies_to_row
                       and yellow_check_suppress <= 0
                       and cap is not None)
            if do_check:
                frame_bgr, _ = capture_frame(cap, align)
                if frame_bgr is not None:
                    yellow_pct, target_pct = compute_frame_coverage(frame_bgr)
                    print(f"    [BOUST-COLOR] row{row_idx + 1} "
                          f"pt{p_idx + 1}/{len(row_pts)}  "
                          f"yellow:{yellow_pct * 100:5.1f}%  "
                          f"target(#a48062):{target_pct * 100:5.1f}%")
                    if not (TARGET_COLOR_MIN_COVERAGE <= target_pct
                            <= TARGET_COLOR_MAX_COVERAGE):
                        print(f"    [BOUST-COLOR] ⚠ target-color coverage "
                              f"{target_pct * 100:.1f}% outside the "
                              f"{TARGET_COLOR_MIN_COVERAGE * 100:.0f}-"
                              f"{TARGET_COLOR_MAX_COVERAGE * 100:.0f}% "
                              f"window (informational only).")
                    if yellow_pct > YELLOW_ROW_SKIP_MAX_COVERAGE:
                        row_missed_points = len(row_pts) - p_idx
                        print(f"    [BOUST-SKIP] Yellow coverage "
                              f"{yellow_pct * 100:.1f}% > "
                              f"{YELLOW_ROW_SKIP_MAX_COVERAGE * 100:.0f}% "
                              f"at row {row_idx + 1} pt {p_idx + 1}/"
                              f"{len(row_pts)} — aborting the rest of this "
                              f"row ({row_missed_points} pt(s) missed). "
                              f"Jumping to the beside point (pt {p_idx + 1}) "
                              f"of the next row and continuing from there.")
                        row_aborted_yellow = True
                        next_row_start_idx = p_idx
                        yellow_check_suppress = YELLOW_CHECK_SUPPRESS_POINTS
                        break
            elif yellow_check_suppress > 0:
                yellow_check_suppress -= 1

            label = f"row{row_idx + 1}-pt{p_idx + 1}/{len(row_pts)}"
            visited, timed_out = await safe_stepped_move(
                drone, cur_n, cur_e, wp_n, wp_e, target_d, locked_yaw,
                step_m=SAFE_STEP_M, hold_s=SAFE_STEP_HOLD_S, label=label)

            if visited:
                cur_n, cur_e = visited[-1]

            if timed_out:
                print(f"    ⚠ [BOUST-TIMEOUT] Timeout en route to WP "
                      f"(row {row_idx + 1} pt {p_idx + 1}) — holding at "
                      f"current position N:{cur_n:.3f} E:{cur_e:.3f} "
                      f"(not proceeding to next waypoint).")
                set_phase("BOUST-TIMEOUT-HOLD")
                await hold(drone, cur_n, cur_e, target_d,
                           yaw_deg=locked_yaw, duration=SAFE_STEP_HOLD_S)
                timeout_occurred = True
                break

            flown_count += 1
            print(f"    ✓ Reached WP {flown_count} "
                  f"(row {row_idx + 1} pt {p_idx + 1}) "
                  f"N:{cur_n:.3f} E:{cur_e:.3f}")
           # Capture image while hovering
            image_count += 1
            save_boustrophedon_image(cap, image_count)
            p_idx += 1

        if timeout_occurred:
            break

        if row_aborted_yellow:
            total_rows_missed_points += row_missed_points
            print(f"  [BOUST-ROW-SUMMARY] Row {row_idx + 1} aborted early — "
                  f"{row_missed_points} of {len(row_pts)} point(s) missed "
                  f"due to yellow-coverage skip (running total missed: "
                  f"{total_rows_missed_points}).")
            row_idx += 1
            if row_idx < len(rows_points):
                start_point_idx = min(next_row_start_idx,
                                      len(rows_points[row_idx]) - 1)
            continue

        await hold(drone, cur_n, cur_e, target_d,
                   yaw_deg=locked_yaw, duration=BOUSTROPHEDON_ROW_PAUSE)
        row_idx += 1
        start_point_idx = 0

    if total_rows_missed_points > 0:
        print(f"\n[BOUST-COLOR-SUMMARY] Total waypoints missed across all "
              f"rows due to yellow-coverage row skips: "
              f"{total_rows_missed_points}")

    if timeout_occurred:
        print("\n[BOUSTROPHEDON] ⚠ Aborted early due to a navigation timeout or "
              f"failsafe — ({flown_count} waypoints flown before abort). "
              "Proceeding directly to return-home and the landing sequence.")
    else:
        print(f"\n[BOUSTROPHEDON] Done ✓  ({flown_count} waypoints flown)")

    return timeout_occurred


# ══════════════════════════════════════════════════════════════════
# PHASE 5 — FLY HOME  (drift-corrected, does NOT land)
# ══════════════════════════════════════════════════════════════════

async def fly_home(drone, home_n, home_e, target_d, locked_yaw,
                   drift_n: float = 0.0, drift_e: float = 0.0):
    corrected_home_n = home_n + drift_n
    corrected_home_e = home_e + drift_e

    if abs(drift_n) > 1e-6 or abs(drift_e) > 1e-6:
        print(f"\n[DRIFT-CORRECTION] Return-home target shifted by "
              f"ΔN={drift_n:+.3f}  ΔE={drift_e:+.3f} → "
              f"N:{corrected_home_n:.3f} E:{corrected_home_e:.3f}")

    set_phase("RETURN-HOME")
    print(f"\n[RTH] Flying home at survey altitude using safe stepped move...")
    cur_n, cur_e = pos["n"], pos["e"]
    visited, timed_out = await safe_stepped_move(
        drone, cur_n, cur_e, corrected_home_n, corrected_home_e, target_d,
        locked_yaw, step_m=SAFE_STEP_M, hold_s=SAFE_STEP_HOLD_S,
        label="return-home")
    if timed_out:
        print("[RTH] ⚠ Timeout during return-home leg — continuing to hold "
              "and proceeding with the landing sequence from wherever the "
              "drone currently is.")
    await hold(drone, corrected_home_n, corrected_home_e, target_d,
               yaw_deg=locked_yaw, duration=2.0)
    print("[RTH] Home position reached ✓")
    return corrected_home_n, corrected_home_e


# ══════════════════════════════════════════════════════════════════
# APRILTAG PRECISION LANDING — self-contained camera thread +
# approach + stepped descent + blind final land + disarm
# ══════════════════════════════════════════════════════════════════

def apriltag_camera_thread(stop_event, show_window=False):
    """
    Opens its own GStreamer capture on port 5005. Detects the target
    AprilTag, records an annotated video, and publishes results into the
    module-level `tag_state` dict (guarded by `tag_lock`).
    """
    if AprilTagDetector is None:
        print("[CAM-AT] ERROR: pupil_apriltags not installed - "
              "pip install pupil-apriltags")
        return

    os.makedirs(APRILTAG_VIDEO_DIR, exist_ok=True)
    ts = datetime.now().strftime("%Y%m%d_%H%M%S")
    video_path = os.path.join(APRILTAG_VIDEO_DIR, f"apriltag_{ts}.avi")
    fourcc       = cv2.VideoWriter_fourcc(*"XVID")
    video_writer = cv2.VideoWriter(video_path, fourcc, APRILTAG_VIDEO_FPS,
                                    (APRILTAG_VIDEO_W, APRILTAG_VIDEO_H))
    print(f"[CAM-AT] Recording to: {video_path}")

    print("[CAM-AT] Waiting for local GStreamer feed on port 5005...")
    cap_at = cv2.VideoCapture(GSTREAMER_RECEIVE_PIPELINE, cv2.CAP_GSTREAMER)

    if not cap_at.isOpened():
        print("[CAM-AT] ERROR: Could not open GStreamer feed for AprilTag detection.")
        video_writer.release()
        return

    print("[CAM-AT] Successfully connected to camera feed!")

    FX, FY = APRILTAG_CAM_FX, APRILTAG_CAM_FY
    CX, CY = APRILTAG_CAM_CX, APRILTAG_CAM_CY
    print(f"[CAM-AT] Intrinsics (fixed) FX:{FX:.2f} FY:{FY:.2f} CX:{CX:.2f} CY:{CY:.2f}")

    camera_params = [FX, FY, CX, CY]

    detector = AprilTagDetector(
        families     = TAG_FAMILY,
        nthreads     = 4,
        quad_decimate= 1.0,
        quad_sigma   = 0.0,
        refine_edges = 1,
    )
    print("[CAM-AT] AprilTag detector ready.")

    frame_count = 0
    rec_dot_on  = True

    try:
        while not stop_event.is_set():
            ret, frame = cap_at.read()
            if not ret or frame is None:
                continue

            gray  = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            frame_count += 1

            tags = detector.detect(
                gray,
                estimate_tag_pose=True,
                camera_params=camera_params,
                tag_size=TAG_SIZE_M,
            )

            h, w           = frame.shape[:2]
            img_cx, img_cy = w // 2, h // 2

            cv2.line(frame, (img_cx - 18, img_cy), (img_cx + 18, img_cy), (0, 0, 255), 1)
            cv2.line(frame, (img_cx, img_cy - 18), (img_cx, img_cy + 18), (0, 0, 255), 1)
            cv2.circle(frame, (img_cx, img_cy), 4, (0, 0, 255), -1)

            found = False
            for tag in tags:
                if tag.tag_id != TARGET_TAG_ID:
                    continue

                found  = True
                tc_x   = int(tag.center[0])
                tc_y   = int(tag.center[1])
                px_x   = tc_x - img_cx
                px_y   = tc_y - img_cy

                if tag.pose_t is not None:
                    Z = float(tag.pose_t[2])
                else:
                    side = float(np.linalg.norm(tag.corners[0] - tag.corners[1]))
                    Z    = (FX * TAG_SIZE_M) / max(side, 1.0)

                err_x_m =  px_x * Z / FX
                err_y_m = -px_y * Z / FY

                with tag_lock:
                    tag_state["detected"]  = True
                    tag_state["x_err"]     = err_x_m
                    tag_state["y_err"]     = err_y_m
                    tag_state["range_m"]   = Z
                    tag_state["timestamp"] = time.time()

                corners = tag.corners.astype(int)
                for i in range(4):
                    cv2.line(frame, tuple(corners[i]),
                             tuple(corners[(i + 1) % 4]), (0, 255, 0), 2)
                cv2.circle(frame, (tc_x, tc_y), 6, (255, 128, 0), -1)
                cv2.line(frame, (img_cx, img_cy), (tc_x, tc_y), (255, 255, 0), 1)
                cv2.putText(frame, f"ID:{tag.tag_id} Z:{Z:.2f}m",
                            (tc_x + 10, tc_y - 20),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
                cv2.putText(frame,
                            f"ErrX:{err_x_m:+.3f}m  ErrY:{err_y_m:+.3f}m",
                            (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2)
                break

            if not found:
                with tag_lock:
                    tag_state["detected"] = False
                cv2.putText(frame, "NO TAG DETECTED", (10, 30),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 255), 3)

            cv2.putText(frame, f"PHASE: {get_phase()}",
                        (10, h - 40), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (200, 200, 200), 1)

            if frame_count % 15 == 0:
                rec_dot_on = not rec_dot_on
            if rec_dot_on:
                cv2.circle(frame, (w - 20, 20), 8, (0, 0, 255), -1)
                cv2.putText(frame, "REC", (w - 55, 25),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 255), 1)

            cv2.putText(frame, f"F:{frame_count}",
                        (w - 85, h - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (150, 150, 150), 1)

            video_writer.write(frame)

    finally:
        video_writer.release()
        cap_at.release()
        print(f"[CAM-AT] Saved {video_path} ({frame_count} frames)")


def apply_yaw_correction_at(current_n, current_e, ex_m, ey_m, yaw_deg):
    fwd_n, fwd_e, rgt_n, rgt_e = yaw_to_unit_vectors(yaw_deg)
    corrected_n = current_n + LANDING_GAIN * ((ey_m * fwd_n) + (ex_m * rgt_n))
    corrected_e = current_e + LANDING_GAIN * ((ey_m * fwd_e) + (ex_m * rgt_e))
    return corrected_n, corrected_e


def errors_to_commands(ex_m, ey_m):
    cmds = []
    if ex_m > APPROACH_TOL_M:
        cmds.append("MOVE RIGHT")
    elif ex_m < -APPROACH_TOL_M:
        cmds.append("MOVE LEFT")
    if ey_m > APPROACH_TOL_M:
        cmds.append("MOVE FORWARD")
    elif ey_m < -APPROACH_TOL_M:
        cmds.append("MOVE BACK")
    if not cmds:
        cmds.append("CENTRED")
    return cmds


async def move_over_tag(drone):
    """Centre drone laterally over AprilTag at current hover altitude.
    Used once, right after the tag is first found, before the stepped
    descent loop begins."""
    set_phase("AT-APPROACH")
    print("\n[AT-APPROACH] Centering over AprilTag (yaw-aware)...")
    return await center_over_tag(drone, target_d=pos["d"], max_attempts=300,
                                 tag_lost_label="AT-APPROACH")


async def center_over_tag(drone, target_d, max_attempts=150,
                          tol=APPROACH_TOL_M, tag_lost_label="AT-CENTER"):
    """
    Centre the drone laterally over the AprilTag while HOLDING the given
    target altitude (target_d). Returns True once horizontal error is
    inside `tol`, False if the tag stays lost for the whole attempt budget.
    This is the "Center over AprilTag" / "Correct if Required" step of
    the descent loop.
    """
    for attempt in range(max_attempts):
        with tag_lock:
            detected = tag_state["detected"]
            ex       = tag_state["x_err"]
            ey       = tag_state["y_err"]
            Z        = tag_state["range_m"]

        cur_n   = pos["n"]
        cur_e   = pos["e"]
        cur_yaw = _yaw_deg

        if not detected:
            print(f"[{tag_lost_label} #{attempt:03d}] Tag LOST — holding at D:{target_d:.3f}...")
            await hold(drone, cur_n, cur_e, target_d, cur_yaw, duration=0.2)
            continue

        corr_n, corr_e = apply_yaw_correction_at(cur_n, cur_e, ex, ey, cur_yaw)
        horiz_err = (ex**2 + ey**2) ** 0.5
        cmds      = errors_to_commands(ex, ey)

        z_disp = Z if Z is not None else float("nan")
        print(f"[{tag_lost_label} #{attempt:03d}] Yaw:{cur_yaw:+6.1f}°  "
              f"ErrX:{ex:+.3f}m  ErrY:{ey:+.3f}m  "
              f"Z:{z_disp:.2f}m  HorizErr:{horiz_err:.3f}m  Cmd:{'+'.join(cmds)}")

        if horiz_err < tol:
            print(f"[{tag_lost_label} #{attempt:03d}] CENTRED (HorizErr={horiz_err:.3f}m)")
            return True

        await drone.offboard.set_position_ned(
            PositionNedYaw(corr_n, corr_e, target_d, cur_yaw))
        await asyncio.sleep(0.2)

    print(f"[{tag_lost_label}] FAILED to centre within {max_attempts} attempts.")
    return False


# ══════════════════════════════════════════════════════════════════
# LANDED-CONFIRM + DISARM HELPER
# ══════════════════════════════════════════════════════════════════

async def confirm_landed_and_disarm(drone, timeout=15.0, poll_interval=0.5):
    print("[AT-LAND] Waiting for FC to confirm on-ground state...")
    start = time.monotonic()
    landed_confirmed = False

    while time.monotonic() - start < timeout:
        try:
            async for landed_state in drone.telemetry.landed_state():
                print(f"[AT-LAND] landed_state = {landed_state}")
                if str(landed_state) == "LandedState.ON_GROUND":
                    landed_confirmed = True
                break  # only take the latest reading each poll
        except Exception as e:
            print(f"[AT-LAND] landed_state check failed: {e}")

        if landed_confirmed:
            break
        await asyncio.sleep(poll_interval)

    if wlanded_confirmed:
        print("[AT-LAND] Touchdown confirmed by FC ✓")
    else:
        print("[AT-LAND] Touchdown not explicitly confirmed within timeout — "
              "disarming anyway as a safety fallback.")

    try:
        await drone.action.disarm()
        print("[AT-LAND] Disarm command sent ✓")
    except Exception as e:
        print(f"[AT-LAND] Disarm command failed: {e}")


async def precision_landing(drone, home_n, home_e, home_d):
    """
    Stepped precision-descent loop, matching this exact sequence per cycle:

        Center over AprilTag
              ↓
        Descend by DESCENT_STEP_M (0.25 m)
              ↓
        Stabilize (hover)
              ↓
        Estimate position (read tag_state)
              ↓
        Correct if required
              ↓
        (repeat, looping back to "Descend" via the top of the loop)
              ↓
        ... until BLIND_LAND_ALT_M (1 m) above the tag/home ...
              ↓
        Final Blind Landing
    """
    set_phase("AT-LANDING")
    print("\n[AT-LAND] Precision descent starting (stepped loop)...")
    print(f"[AT-LAND] Home  N:{home_n:.2f}  E:{home_e:.2f}  D:{home_d:.2f}")

    # NED D increases downward, so ABOVE home (in the air) D is SMALLER
    # than home_d and grows toward home_d as the drone descends.
    # "BLIND_LAND_ALT_M above home" therefore means D has risen to
    # within BLIND_LAND_ALT_M of home_d, i.e.:
    #     blind_trigger_d = home_d - BLIND_LAND_ALT_M
    blind_trigger_d = home_d - BLIND_LAND_ALT_M
    print(f"[AT-LAND] Blind-land trigger: D > {blind_trigger_d:.3f} "
          f"({BLIND_LAND_ALT_M:.2f} m above home) → freeze + land()")

    current_alt_d = pos["d"]
    step_num      = 0

    while True:
        step_num += 1
        cur_n, cur_e, cur_d, cur_yaw = pos["n"], pos["e"], pos["d"], _yaw_deg

        # ── FINAL BLIND LANDING CHECK (evaluated first, every loop) ──
        if cur_d > blind_trigger_d:
            print(f"\n[AT-LAND] *** {BLIND_LAND_ALT_M:.2f} m above target reached "
                  f"(D={cur_d:.3f} > trigger={blind_trigger_d:.3f}) — "
                  f"FINAL BLIND LANDING ***")
            await hold(drone, cur_n, cur_e, cur_d, cur_yaw, duration=0.5)
            try:
                update_dashboard_status("Landing", line_length_m, line_width_m)
                await drone.action.land()
                print("[AT-LAND] LAND accepted")
            except Exception as e:
                print(f"[AT-LAND] LAND failed: {e}")
                return
            print("[AT-LAND] FC land() issued. Waiting for touchdown...")
            await confirm_landed_and_disarm(drone)
            return

        print(f"\n[AT-LAND] ===== Step {step_num}  (current D:{current_alt_d:.3f}, "
              f"{blind_trigger_d - cur_d:.3f} m of descent margin left) =====")

        # ── STEP 1: Center over AprilTag ─────────────────────────────
        print("[AT-LAND] → Center over AprilTag")
        centered = await center_over_tag(
            drone, target_d=current_alt_d, max_attempts=100,
            tol=LAND_TOL_M, tag_lost_label=f"AT-LAND s{step_num}-center")

        if not centered:
            print("[AT-LAND] → Tag not (re)acquired this step — holding and "
                  "retrying centering on the next loop.")
            await hold(drone, pos["n"], pos["e"], current_alt_d, _yaw_deg,
                       duration=0.5)
            continue

        # ── STEP 2: Descend by DESCENT_STEP_M ────────────────────────
        next_alt_d = current_alt_d + DESCENT_STEP_M
        cur_n, cur_e = pos["n"], pos["e"]
        print(f"[AT-LAND] → Descend by {DESCENT_STEP_M:.2f} m "
              f"(D:{current_alt_d:.3f} → D:{next_alt_d:.3f})")
        await goto(drone, cur_n, cur_e, next_alt_d, yaw_deg=_yaw_deg,
                   timeout=SAFE_STEP_GOTO_TIMEOUT_FALLBACK)
        current_alt_d = next_alt_d

        # ── STEP 3: Stabilize (hover) ────────────────────────────────
        print("[AT-LAND] → Stabilize (hover)")
        await hold(drone, pos["n"], pos["e"], current_alt_d, _yaw_deg,
                   duration=1.0)

        # ── STEP 4: Estimate position ────────────────────────────────
        with tag_lock:
            detected = tag_state["detected"]
            ex       = tag_state["x_err"]
            ey       = tag_state["y_err"]
            Z        = tag_state["range_m"]
        z_disp = Z if Z is not None else float("nan")
        print(f"[AT-LAND] → Estimate position: detected={detected}  "
              f"ErrX:{ex:+.3f}m  ErrY:{ey:+.3f}m  Z:{z_disp:.2f}m")

        # ── STEP 5: Correct if required ──────────────────────────────
        if detected:
            horiz_err = (ex**2 + ey**2) ** 0.5
            if horiz_err > LAND_TOL_M:
                cur_n, cur_e, cur_yaw = pos["n"], pos["e"], _yaw_deg
                corr_n, corr_e = apply_yaw_correction_at(
                    cur_n, cur_e, ex, ey, cur_yaw)
                print(f"[AT-LAND] → Correct: HorizErr={horiz_err:.3f}m > "
                      f"{LAND_TOL_M:.2f}m tol — nudging toward tag "
                      f"({'+'.join(errors_to_commands(ex, ey))})")
                await drone.offboard.set_position_ned(
                    PositionNedYaw(corr_n, corr_e, current_alt_d, cur_yaw))
                await asyncio.sleep(1.0 / CORRECTION_HZ)
            else:
                print(f"[AT-LAND] → Correct: HorizErr={horiz_err:.3f}m within "
                      f"{LAND_TOL_M:.2f}m tol — no correction needed.")
                update_dashboard_status("Landed", line_length_m, line_width_m)
                
        else:
            print("[AT-LAND] → Correct: tag currently lost — will re-attempt "
                  "centering at the top of the next step.")

        # loop repeats from the top — re-checks the blind-land altitude
        # trigger, then centers/descends/stabilizes/estimates/corrects again.


async def apriltag_landing_sequence(drone, home_n, home_e, home_d, locked_yaw):
    """
    1. Climb to HOVER_HEIGHT_APRILTAG_M above home for AprilTag scan.
    2. Start AprilTag camera thread (own capture on port 5005).
    3. Scan for the tag.
    4. Centre over the tag.
    5. Precision descent → blind-land → confirmed landed → explicit disarm.
    """
    print("\n" + "=" * 60)
    print("PHASE: Climb + AprilTag precision landing")

    set_phase("CLIMB")
    print(f"\n[CLIMB] Climbing to {HOVER_HEIGHT_APRILTAG_M} m for AprilTag scan...")
    target_d_hover = home_d - HOVER_HEIGHT_APRILTAG_M
    ok = await goto(drone, home_n, home_e, target_d_hover, yaw_deg=locked_yaw)
    if not ok:
        print("[CLIMB] ⚠ climb timeout — landing where we are.")
        try:
            await drone.action.land()
        except Exception as e:
            print(f"[CLIMB] LAND failed: {e}")
            return
        await confirm_landed_and_disarm(drone)
        return
    await hold(drone, home_n, home_e, target_d_hover,
               yaw_deg=locked_yaw, duration=2.0)
    print("[CLIMB] Reached hover altitude ✓")

    set_phase("AT-INIT")
    print("\n[AT] Starting AprilTag camera thread...")
    stop_cam_at = threading.Event()
    cam_at = threading.Thread(
        target=apriltag_camera_thread,
        args=(stop_cam_at, False),
        daemon=True,
    )
    cam_at.start()
    print("[AT] Camera thread started. Warming up 2 s...")
    await asyncio.sleep(2)

    set_phase("AT-SCAN")
    SCAN_TIMEOUT = 60
    t_scan = time.monotonic()
    tag_found = False
    scan_ticks = 0

    print("[AT] Scanning for AprilTag...")
    while time.monotonic() - t_scan < SCAN_TIMEOUT:
        scan_ticks += 1
        with tag_lock:
            detected = tag_state["detected"]
        if detected:
            print(f"[AT] Tag ID={TARGET_TAG_ID} found after "
                  f"{time.monotonic() - t_scan:.1f}s")
            tag_found = True
            break

        await drone.offboard.set_position_ned(
            PositionNedYaw(home_n, home_e, target_d_hover, locked_yaw))
        if scan_ticks % 10 == 0:
            print(f"[AT] Scanning... {time.monotonic() - t_scan:.0f}s / {SCAN_TIMEOUT}s")
        await asyncio.sleep(0.2)

    if not tag_found:
        print(f"[AT] Tag not found in {SCAN_TIMEOUT}s. Landing without AprilTag.")
        stop_cam_at.set()
        try:
            await drone.action.land()
        except Exception as e:
            print(f"[AT] LAND failed: {e}")
            return
        await confirm_landed_and_disarm(drone)
        return

    centred = await move_over_tag(drone)
    if not centred:
        print("[AT] Could not centre over tag. Landing.")
        stop_cam_at.set()
        try:
            await drone.action.land()
        except Exception as e:
            print(f"[AT] LAND failed: {e}")
            return
        await confirm_landed_and_disarm(drone)
        return

    # Precision descent → blind land → confirmed landed → explicit disarm
    await precision_landing(drone, home_n, home_e, home_d)

    stop_cam_at.set()
    set_phase("LANDED")
    print("\n[AT] Precision landing complete and drone disarmed. Waiting 3 s...")
    await asyncio.sleep(3)


# ══════════════════════════════════════════════════════════════════
# MAIN
# ══════════════════════════════════════════════════════════════════

async def main():
    global vw_color, vw_mask, cap, LOCKED_YAW, line_length_m, line_width_m

    print("Opening shared camera feed (port 5005)...")
    try:
        cap, align = open_camera()
    except RuntimeError as e:
        print(f"Camera error: {e}")
        return
    print("Camera OK ✓ (port 5005 feed, used for line-follow / boustrophedon)")

    vw_color, vw_mask = make_video_writers(out_dir="recordings")
    print("Video writers started ✓  (./recordings/)")

    drone = System()
    print("Connecting to drone...")
    await drone.connect(system_address=CONNECTION)
    async for state in drone.core.connection_state():
        if state.is_connected:
            print("Drone connected ✓")
            break

    asyncio.ensure_future(position_listener(drone))
    asyncio.ensure_future(_yaw_listener(drone))

    print("Waiting for position fix...")
    await asyncio.sleep(2)
    while abs(pos["n"]) < 0.01 and abs(pos["e"]) < 0.01:
        await asyncio.sleep(0.1)
    print(f"Fix OK: N:{pos['n']:.2f} E:{pos['e']:.2f} D:{pos['d']:.2f}")

    home_n   = pos["n"]
    home_e   = pos["e"]
    home_d   = pos["d"]
    target_d = home_d - FLIGHT_HEIGHT
    print(f"Home: N:{home_n:.2f} E:{home_e:.2f}  target D:{target_d:.2f}")

    LOCKED_YAW = await capture_stable_yaw(samples=20, interval=0.05)
    print(f"[YAW-LOCK] Mission yaw locked at {LOCKED_YAW:.2f}° (used everywhere)")
    update_dashboard_status("Idle")
    # ── Start the battery + TP-Link network failsafe watchdog ──────
    # Runs for the whole mission in the background: drains the
    # simulated battery, polls the TP-Link link every
    # NETWORK_CHECK_INTERVAL_S seconds, and raises the shared
    # failsafe flag (checked via should_abort()) the instant either
    # the battery drops below BATTERY_FAILSAFE_THRESHOLD_PCT or the
    # TP-Link stays disconnected for NETWORK_FAILSAFE_GRACE_S seconds.
    stop_watchdog = threading.Event()
    watchdog_thread = threading.Thread(
        target=failsafe_watchdog, args=(stop_watchdog,), daemon=True)
    watchdog_thread.start()
    print("[FAILSAFE] Battery + TP-Link network watchdog thread started ✓ "
          f"(battery threshold {BATTERY_FAILSAFE_THRESHOLD_PCT:.0f}%, "
          f"network grace {NETWORK_FAILSAFE_GRACE_S:.0f}s)")

    print("Arming...")
    await drone.action.arm()
    await asyncio.sleep(1)

    print("Pre-loading offboard setpoints...")
    for _ in range(30):
        await drone.offboard.set_position_ned(
            PositionNedYaw(home_n, home_e, target_d, LOCKED_YAW))
        await asyncio.sleep(0.1)

    try:
        await drone.offboard.start()
        print("Offboard started ✓")
    except OffboardError as e:
        print(f"Offboard failed: {e}")
        await drone.action.disarm()
        release_video_writers()
        cap.release()
        stop_watchdog.set()
        return

    print("\n" + "=" * 60)
    print(f"PHASE 1: Climbing to {FLIGHT_HEIGHT} m...")
    update_dashboard_status("Takeoff")
    ok = await goto(drone, home_n, home_e, target_d, yaw_deg=LOCKED_YAW)
    if not ok:
        await drone.offboard.stop()
        await drone.action.land()
        release_video_writers()
        cap.release()
        stop_watchdog.set()
        return
    await hold(drone, home_n, home_e, target_d, yaw_deg=LOCKED_YAW, duration=2.0)
    print("Climb complete ✓")

    print("=" * 60)
    
    found, detect_n, detect_e = await scan_for_line(
        drone, cap, align, home_n, home_e, target_d)

    if should_abort():
        triggered, reason = failsafe_active()
        print(f"\n[FAILSAFE] Triggered during line scan: {reason}")
        print("[FAILSAFE] Skipping remaining mission phases — proceeding "
              "directly to return-home + AprilTag landing.")
        release_video_writers()
        if cap is not None:
            cap.release()
            cap = None
        corrected_home_n, corrected_home_e = await fly_home(
            drone, home_n, home_e, target_d, LOCKED_YAW)
        await apriltag_landing_sequence(
            drone, corrected_home_n, corrected_home_e, home_d, LOCKED_YAW)
        stop_watchdog.set()
        print("\n✓ Mission complete (failsafe).")
        return

    if not found:
        print("Line not found — RTL.")
        await goto(drone, home_n, home_e, target_d, yaw_deg=LOCKED_YAW)
        await drone.offboard.stop()
        await drone.action.land()
        release_video_writers()
        cap.release()
        stop_watchdog.set()
        return

    print("=" * 60)
    update_dashboard_status("Line Follow")
    waypoints, corner_waypoints, loop_closed, locked_yaw = await follow_line(
        drone, cap, align, detect_n, detect_e, target_d,
        initial_yaw=LOCKED_YAW)

    print(f"\n[SUMMARY] {len(waypoints)} waypoints | "
          f"Loop: {loop_closed} | Locked yaw: {locked_yaw:.1f}°")
    # ══════════════════════════════════════════════════════════════════
    # ARENA LENGTH / WIDTH FROM DETECTED BOUNDARY WAYPOINTS
    # ══════════════════════════════════════════════════════════════════

    fwd_n, fwd_e, rgt_n, rgt_e = yaw_to_unit_vectors(locked_yaw)

    # Project every detected waypoint onto the forward axis and the
    # right (lateral) axis of the locked yaw frame.
    projs_fwd = [n * fwd_n + e * fwd_e for (n, e) in waypoints]
    projs_rgt = [n * rgt_n + e * rgt_e for (n, e) in waypoints]

    x_len = max(projs_fwd) - min(projs_fwd)   # length along direction of travel
    y_len = max(projs_rgt) - min(projs_rgt)   # width, lateral extent

    # Publish arena dimensions to the module-level globals so that
    # every subsequent update_dashboard_status(...) call (in this
    # function AND in precision_landing()) has real values instead of
    # referencing undefined names.
    line_length_m = x_len
    line_width_m  = y_len

    print(f"[ARENA] Detected {len(waypoints)} boundary waypoints")
    print(f"[ARENA] Length (x_len) = {x_len:.3f} m")
    print(f"[ARENA] Width  (y_len) = {y_len:.3f} m")
    update_dashboard_status(
        "Boundary Detection Complete", line_length_m, line_width_m
    )
    tracked_final_n, tracked_final_e = waypoints[-1]
    drift_n = pos["n"] - tracked_final_n
    drift_e = pos["e"] - tracked_final_e
    print(f"\n[DRIFT] Tracked final pos: N:{tracked_final_n:.3f} E:{tracked_final_e:.3f}")
    print(f"[DRIFT] Actual telemetry pos: N:{pos['n']:.3f} E:{pos['e']:.3f}")
    print(f"[DRIFT] Computed drift → ΔN:{drift_n:+.3f}  ΔE:{drift_e:+.3f} "
          f"(will be applied to boustrophedon + return-home)")

    if should_abort():
        triggered, reason = failsafe_active()
        print(f"\n[FAILSAFE] Triggered during line following: {reason}")
        print("[FAILSAFE] Skipping boustrophedon — proceeding directly to "
              "return-home + AprilTag landing.")
        release_video_writers()
        if cap is not None:
            cap.release()
            cap = None
        total_drift_n = drift_n + HOME_EMPIRICAL_OFFSET_N
        total_drift_e = drift_e + HOME_EMPIRICAL_OFFSET_E
        corrected_home_n, corrected_home_e = await fly_home(
            drone, home_n, home_e, target_d, locked_yaw,
            drift_n=total_drift_n, drift_e=total_drift_e)
        await apriltag_landing_sequence(
            drone, corrected_home_n, corrected_home_e, home_d, locked_yaw)
        stop_watchdog.set()
        print("\n✓ Mission complete (failsafe).")
        return

    print("=" * 60)
    boust_timeout_occurred = False
    if not loop_closed:
        print("[BOUST-GATE] ✗ Loop not closed — boustrophedon skipped.")
    elif len(waypoints) < MIN_WAYPOINTS:
        print(f"[BOUST-GATE] ✗ Too few waypoints ({len(waypoints)}) — skipped.")
    else:
        print(f"[BOUST-GATE] ✓ {len(waypoints)} waypoints — launching boustrophedon.")
        update_dashboard_status("Boustrophedon", line_length_m, line_width_m)
        boust_timeout_occurred = await boustrophedon(
            drone, waypoints, target_d, locked_yaw=locked_yaw,
            cap=cap, align=align,
            drift_n=drift_n, drift_e=drift_e)
        if boust_timeout_occurred:
            print("[BOUST-GATE] ⚠ Boustrophedon aborted early due to a "
                  "navigation timeout or failsafe — proceeding directly to "
                  "return-home and the landing sequence.")

    if should_abort():
        triggered, reason = failsafe_active()
        print(f"[FAILSAFE] Triggered during boustrophedon coverage: {reason}")

    release_video_writers()
    print("Line-follower video writers closed ✓")

    # Release the shared line-follower capture — the AprilTag landing
    # sequence opens its own capture on port 5005.
    if cap is not None:
        cap.release()
        cap = None
        print("Shared line-follower camera (port 5005) released ✓ "
              "(freed for the AprilTag camera thread).")

    print("=" * 60)
    total_drift_n = drift_n + HOME_EMPIRICAL_OFFSET_N
    total_drift_e = drift_e + HOME_EMPIRICAL_OFFSET_E
    print(f"[HOME-CORRECTION] line-follower drift ΔN:{drift_n:+.3f} ΔE:{drift_e:+.3f} "
          f"+ empirical offset ΔN:{HOME_EMPIRICAL_OFFSET_N:+.3f} "
          f"ΔE:{HOME_EMPIRICAL_OFFSET_E:+.3f} "
          f"= total ΔN:{total_drift_n:+.3f} ΔE:{total_drift_e:+.3f}")
    update_dashboard_status("Return Home", line_length_m, line_width_m)
    corrected_home_n, corrected_home_e = await fly_home(
        drone, home_n, home_e, target_d, locked_yaw,
        drift_n=total_drift_n, drift_e=total_drift_e)

    print("=" * 60)
    # Climb + AprilTag scan + centre + precision (blind-land) descent + disarm.
    update_dashboard_status("AprilTag Detection", line_length_m, line_width_m)
    await apriltag_landing_sequence(
        drone, corrected_home_n, corrected_home_e, home_d, locked_yaw)

    stop_watchdog.set()
    print("\n✓ Mission complete.")


if __name__ == "__main__":
    loop = asyncio.get_event_loop()
    loop.run_until_complete(main())


