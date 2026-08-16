# pyrefly: ignore [missing-import]
import cv2
import glob
import subprocess
import json
import time
import requests
import os
import sys
import threading
import queue
import atexit
import traceback
import numpy as np
from flask import Flask, Response, request  # CHANGED: added `request`

# Add project root to path for config module
sys.path.append(os.path.join(os.path.dirname(__file__), '..'))
from utils.config import get

app = Flask(__name__)

# --- PATHS ---
SHM_DIR = os.environ.get("ASCEND_SHM", "/dev/shm/ascend_data")
RECORDING_DIR = os.environ.get("ASCEND_RECORDINGS", os.path.join(os.path.dirname(os.path.abspath(__file__)), "recordings"))
MAV_API = "http://127.0.0.1:8088/v1/mavlink/vehicles/1/components/1/messages"

# CHANGED: new block — where phase updates from the drone get stored
DRONE_STATUS_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "full_drone_status.json")
drone_status_lock = threading.Lock()
latest_drone_status = {"status": None, "x": None, "y": None, "timestamp": None}

# --- PERFORMANCE TUNING (Jetson Nano) ---
STREAM_WIDTH      = 1280
STREAM_FPS        = 30
STREAM_JPEG_QUAL  = 65
AI_SAVE_INTERVAL  = 0.033
TELEMETRY_MAX_AGE = 1.0

GSTREAMER_PIPELINE = (
    "udpsrc port=5000 ! application/x-rtp, encoding-name=H264, payload=96 ! "
    "rtpjitterbuffer latency=0 ! rtph264depay ! h264parse ! "
    "nvv4l2decoder ! nvvidconv ! video/x-raw,format=BGRx ! "
    "videoconvert ! video/x-raw,format=BGR ! "
    "appsink sync=false drop=true max-buffers=1"
)

os.makedirs(RECORDING_DIR, exist_ok=True)
os.makedirs(SHM_DIR, exist_ok=True)

# --- GLOBAL STATE ---
latest_raw_frame = None
latest_raw_frame_ts = 0.0
frame_lock = threading.Lock()
current_frame_with_hud = None
current_stream_frame = None
hud_lock = threading.Lock()

latest_tel_str = "NO_LINK"
latest_position = {"x": 0.0, "y": 0.0, "z": 0.0}   # raw LOCAL_POSITION_NED, no GPS used anywhere
latest_is_armed = False
latest_waypoints = []
armed_origin = None     # position snapshot taken at the instant of arming; None when disarmed
tel_lock = threading.Lock()

ai_data = {"status": "Booting", "best_match": "None", "score": 0.0}
ai_lock = threading.Lock()

# --- ASYNC RECORDING ---
record_queue = queue.Queue(maxsize=60)
video_writer = None
writer_state_lock = threading.Lock()
recording_active = False


def video_writer_thread():
    global video_writer
    while True:
        frame = record_queue.get()
        if frame is None:
            with writer_state_lock:
                if video_writer is not None:
                    video_writer.release()
                    video_writer = None
                    print("[REC] Recording stopped and saved.")
            continue
        with writer_state_lock:
            if video_writer is not None:
                video_writer.write(frame)


threading.Thread(target=video_writer_thread, daemon=True).start()

# ===========================================================
# THREAD: Bitrate Monitor (interface-level rx bytes)
# ===========================================================
def get_video_port_bytes():
    if os.environ.get("ARES_DEMO_VIDEO"):
        return None
    try:
        out = subprocess.run(
            ['/sbin/iptables', '-L', 'INPUT', '-v', '-x', '-n'],
            stdout=subprocess.PIPE, stderr=subprocess.PIPE,
            universal_newlines=True, check=True
        ).stdout
        for line in out.splitlines():
            if 'udp' in line and 'dpt:5000' in line:
                return int(line.split()[1])   # bytes column
    except Exception as e:
        print(f"[BITRATE] iptables read error: {e}")
    return None


def bitrate_worker():
    bitrate_path = os.path.join(SHM_DIR, "bitrate.txt")
    prev_bytes = get_video_port_bytes()
    prev_time = time.time()
    while True:
        time.sleep(1.0)
        now = time.time()
        now_bytes = get_video_port_bytes()
        elapsed = now - prev_time
        if now_bytes is not None and prev_bytes is not None and elapsed > 0:
            mbps = ((now_bytes - prev_bytes) * 8) / (elapsed * 1_000_000)
        else:
            mbps = 0.0
        if now_bytes is not None:
            prev_bytes = now_bytes
        prev_time = now
        try:
            tmp = bitrate_path + ".tmp"
            with open(tmp, 'w') as f:
                f.write(f"{mbps:.1f} Mbps\n")
            os.rename(tmp, bitrate_path)
        except Exception as e:
            print(f"[BITRATE] write error: {e}")



def cleanup_video():
    record_queue.put(None)
    time.sleep(0.3)
    with writer_state_lock:
        if video_writer is not None:
            video_writer.release()
            print("\n[REC] Graceful Shutdown: Video file saved successfully!")

atexit.register(cleanup_video)


# ===========================================================
# ARM-STATE PARSING (robust to mavlink2rest format variations)
# ===========================================================
def parse_armed(heartbeat_msg):
    """
    Returns (is_armed, raw_value_for_debug).
    MAV_MODE_FLAG_SAFETY_ARMED = bit 128 (0x80) of base_mode.
    mavlink2rest has, across versions, returned base_mode as:
      - a plain int                      e.g. 209
      - {"bits": 209}
      - {"bits": 209, "flags": [...]}    some forks include decoded flag names
    We handle all three so arm/disarm detection works regardless of which
    triggered it (RC switch, external MAVLink command, or autoland disarm).
    """
    base_mode = heartbeat_msg.get('base_mode', None)

    if base_mode is None:
        return False, "missing"

    if isinstance(base_mode, dict):
        if 'flags' in base_mode and isinstance(base_mode['flags'], list):
            armed = any('ARMED' in str(flag).upper() for flag in base_mode['flags'])
            return armed, base_mode
        bits = base_mode.get('bits', 0)
        try:
            bits = int(bits)
        except (TypeError, ValueError):
            bits = 0
        return (bits & 128) == 128, bits

    try:
        bits = int(base_mode)
        return (bits & 128) == 128, bits
    except (TypeError, ValueError):
        return False, base_mode


# ===========================================================
# THREAD 1: Telemetry (position-only, no GPS used anywhere)
# ===========================================================
def telemetry_worker():
    global latest_tel_str, latest_is_armed, latest_waypoints, latest_position
    global armed_origin

    tel_json_path = os.path.join(SHM_DIR, "latest_telemetry.json")
    prev_armed = False

    while True:
        link_ok = True

        # Pull forward the previous states as safe defaults instead of resetting them to False/0
        with tel_lock:
            is_armed = latest_is_armed
            pos = dict(latest_position)
            waypoints = latest_waypoints[:]
            tel_str = latest_tel_str

        # 1. POLL POSITION (Optical Flow NED coordinates)
        try:
            resp_pos = requests.get(f"{MAV_API}/LOCAL_POSITION_NED", timeout=0.2)
            if resp_pos.status_code == 200:
                d = resp_pos.json().get('message', {})
                pos = {
                    "x": float(d.get('x', 0.0)),
                    "y": float(d.get('y', 0.0)),
                    "z": float(d.get('z', 0.0)),
                }
                tel_str = f"X:{pos['x']:.2f} Y:{pos['y']:.2f} Z:{pos['z']:.2f}"
            else:
                link_ok = False
        except Exception:
            link_ok = False

        # 2. POLL HEARTBEAT (Armed tracking)
        try:
            resp_hb = requests.get(f"{MAV_API}/HEARTBEAT", timeout=0.2)
            if resp_hb.status_code == 200:
                msg = resp_hb.json().get('message', {})
                is_armed, _raw = parse_armed(msg)
            else:
                link_ok = False
        except Exception:
            link_ok = False

        # 3. POLL WAYPOINTS (Isolated entirely so failures cannot corrupt armed states)
        try:
            resp_wp = requests.get(f"{MAV_API}/MISSION_ITEM_INT", timeout=0.1)
            if resp_wp.status_code == 200:
                wp_msg = resp_wp.json().get('message', {})
                lat = wp_msg.get('x', None)
                lon = wp_msg.get('y', None)
                if lat is not None and lon is not None:
                    waypoints = [{'lat': lat / 1e7, 'lon': lon / 1e7}]
            else:
                waypoints = []
        except Exception:
            waypoints = [] # Silently clear or keep empty if endpoint doesn't exist in PX4 Flow setup

        # 4. ARMING INSTANT TRANSITION HANDLING
        if is_armed and not prev_armed:
            armed_origin = dict(pos)
            print(f"[ARM] SUCCESS: Armed detected via Heartbeat! Origin captured: {armed_origin}")
        elif not is_armed and prev_armed:
            print("[ARM] DISARM: Disarmed detected.")

        prev_armed = is_armed
        origin_snapshot = dict(armed_origin) if armed_origin is not None else None

        # --- Publish to thread-safe states ---
        with tel_lock:
            latest_tel_str = tel_str if link_ok else "NO_LINK"
            latest_is_armed = is_armed
            latest_waypoints = waypoints
            latest_position = pos

        # --- Publish to Shared Memory for Edge_computing.py ---
        try:
            tmp_path = tel_json_path + ".tmp"
            with open(tmp_path, 'w') as f:
                json.dump({
                    "telemetry_string": latest_tel_str,
                    "x": pos["x"], "y": pos["y"], "z": pos["z"],
                    "armed": is_armed,
                    "armed_origin": origin_snapshot,
                    "link_ok": link_ok,
                    "timestamp": time.time(),
                }, f)
            os.rename(tmp_path, tel_json_path)
        except Exception as e:
            print(f"[TEL] SHM write error: {e}")

        time.sleep(0.1)
# ===========================================================
# THREAD 2: AI Results Reader
# ===========================================================
def ai_reader_worker():
    global ai_data
    results_path = os.path.join(SHM_DIR, "ai_results.json")
    while True:
        try:
            with open(results_path, "r") as f:
                data = json.load(f)
            with ai_lock:
                ai_data = data
        except Exception:
            pass
        time.sleep(0.2)


# ===========================================================
# THREAD 3: Camera Grabber
# ===========================================================
def camera_grabber_worker():
    global latest_raw_frame, latest_raw_frame_ts
    demo_video_path = os.environ.get("ARES_DEMO_VIDEO")
    
    while True:
        if demo_video_path and os.path.exists(demo_video_path):
            print(f"[CAM] DEMO MODE: Reading from {demo_video_path}")
            cap = cv2.VideoCapture(demo_video_path)
            fps = cap.get(cv2.CAP_PROP_FPS)
            frame_delay = 1.0 / fps if fps > 0 else 1.0 / 30.0
            is_demo = True
        else:
            cap = cv2.VideoCapture(GSTREAMER_PIPELINE, cv2.CAP_GSTREAMER)
            is_demo = False

        if not cap.isOpened():
            print("[CAM] Pipeline/Video failed to open. Retrying in 2s...")
            time.sleep(2)
            continue

        consecutive_fail = 0
        last_frame_time = time.time()
        
        while True:
            ret, frame = cap.read()
            if ret:
                ts = time.time()
                with frame_lock:
                    latest_raw_frame = frame
                    latest_raw_frame_ts = ts
                consecutive_fail = 0
                
                if is_demo:
                    elapsed = time.time() - last_frame_time
                    if elapsed < frame_delay:
                        time.sleep(frame_delay - elapsed)
                    last_frame_time = time.time()
                else:
                    time.sleep(0.001)
            else:
                if is_demo:
                    # Loop the demo video
                    cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                    continue

                consecutive_fail += 1
                if consecutive_fail > 30:
                    print("[CAM] Frame grab failed repeatedly. Reconnecting...")
                    break
                time.sleep(0.01)

        cap.release()
        time.sleep(1)


# ===========================================================
# THREAD 4: Data-Sync, HUD Drawing & Recording trigger
# ===========================================================
def data_sync_worker():
    global current_frame_with_hud, current_stream_frame
    global video_writer, recording_active
    drone_was_armed = False
    last_ai_save = 0.0

    while True:
        with frame_lock:
            frame = latest_raw_frame
            frame_ts = latest_raw_frame_ts

        if frame is None:
            time.sleep(0.01)
            continue

        now = time.time()

        with tel_lock:
            tel_str   = latest_tel_str
            is_armed  = latest_is_armed
            waypoints = latest_waypoints[:]
            pos       = dict(latest_position)
            origin_snapshot = dict(armed_origin) if armed_origin is not None else None

        if now - last_ai_save > AI_SAVE_INTERVAL:
            tmp = os.path.join(SHM_DIR, f"temp_{int(now*1000)}.jpg")
            dst = os.path.join(SHM_DIR, "latest_frame.jpg")
            cv2.imwrite(tmp, frame)
            os.rename(tmp, dst)

            # Write synchronized frame metadata and exact telemetry snapshot
            meta_data = {
                "frame_timestamp": frame_ts if frame_ts > 0 else now,
                "sync_timestamp": now,
                "x": pos["x"], "y": pos["y"], "z": pos["z"],
                "armed": is_armed,
                "armed_origin": origin_snapshot,
                "telemetry_string": tel_str
            }
            tmp_meta = os.path.join(SHM_DIR, "latest_frame_meta.json.tmp")
            dst_meta = os.path.join(SHM_DIR, "latest_frame_meta.json")
            try:
                with open(tmp_meta, "w") as f:
                    json.dump(meta_data, f)
                os.rename(tmp_meta, dst_meta)
            except Exception as e:
                print(f"[SYNC] Write meta error: {e}")

            last_ai_save = now

        with ai_lock:
            ai_snapshot = ai_data.copy()

        display = frame.copy()
        h, w = display.shape[:2]

        # Text overlays (POS, AI status, waypoints) removed per user request for a clean video feed.
        if is_armed:
            cv2.putText(display, "REC", (w - 120, 40),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 3)

        stream_frame = cv2.resize(display, (STREAM_WIDTH, int(STREAM_WIDTH * h / w)),
                                   interpolation=cv2.INTER_AREA)

        with hud_lock:
            current_frame_with_hud = display
            current_stream_frame = stream_frame

        # --- Recording: triggered purely off the armed-state EDGE, same
        # signal that captures armed_origin in telemetry_worker, so RC-switch
        # arm, external-command arm, and autoland disarm all behave
        # identically here. ---
        if is_armed and not drone_was_armed:
            ts = time.strftime("%Y%m%d_%H%M%S")
            out_path = os.path.join(RECORDING_DIR, f"MISSION_{ts}.avi")
            h_r, w_r = frame.shape[:2]
            fourcc = cv2.VideoWriter_fourcc(*'MJPG')
            with writer_state_lock:
                video_writer = cv2.VideoWriter(out_path, fourcc, 30.0, (w_r, h_r))
                if video_writer.isOpened():
                    print(f"[REC] Recording started -> {out_path}")
                    recording_active = True
                    drone_was_armed = True
                else:
                    print(f"[REC] ERROR: VideoWriter failed to open at {out_path}! "
                          f"Check that {RECORDING_DIR} exists and is writable.")
                    video_writer = None

        elif not is_armed and drone_was_armed:
            record_queue.put(None)
            recording_active = False
            drone_was_armed = False

        if recording_active:
            try:
                record_queue.put_nowait(display)
            except queue.Full:
                pass

        time.sleep(0.01)


# ===========================================================
# WEB SERVER
# ===========================================================
def generate_web_feed():
    frame_interval = 1.0 / STREAM_FPS
    last_sent = 0.0
    while True:
        now = time.time()
        if now - last_sent < frame_interval:
            time.sleep(0.005)
            continue

        frame_snapshot = None
        with hud_lock:
            if current_stream_frame is not None:
                frame_snapshot = current_stream_frame

        if frame_snapshot is None:
            time.sleep(0.03)
            continue

        ok, buf = cv2.imencode('.jpg', frame_snapshot,
                                [int(cv2.IMWRITE_JPEG_QUALITY), STREAM_JPEG_QUAL])
        if not ok:
            continue

        last_sent = now
        yield (b'--frame\r\n'
               b'Content-Type: image/jpeg\r\n\r\n' +
               buf.tobytes() + b'\r\n')


@app.route('/video_feed')
def video_feed():
    return Response(generate_web_feed(),
                     mimetype='multipart/x-mixed-replace; boundary=frame')


@app.route('/status')
def status():
    with tel_lock:
        tel = latest_tel_str
        armed = latest_is_armed
        origin = dict(armed_origin) if armed_origin is not None else None
    with ai_lock:
        ai = ai_data.copy()
    with drone_status_lock:  # CHANGED
        drone_status = dict(latest_drone_status)  # CHANGED
    return {"telemetry": tel, "armed": armed, "armed_origin": origin,
            "ai": ai, "recording": recording_active,
            "drone_status": drone_status}  # CHANGED


# CHANGED: new route — receives mission_status.json contents from the drone
@app.route('/phase_update', methods=['POST'])
def phase_update():
    global latest_drone_status
    data = request.get_json(force=True, silent=True)
    if not data:
        return {"error": "invalid or missing JSON"}, 400

    payload = {
        "status": data.get("status"),
        "x": data.get("x"),
        "y": data.get("y"),
        "timestamp": data.get("timestamp", time.time()),
    }

    with drone_status_lock:
        latest_drone_status = payload
        try:
            tmp = DRONE_STATUS_FILE + ".tmp"
            with open(tmp, "w") as f:
                json.dump(payload, f)
            os.rename(tmp, DRONE_STATUS_FILE)
        except Exception as e:
            print(f"[PHASE] write error: {e}")

    return {"result": "ok"}, 200


# ===========================================================
# ENTRY POINT
# ===========================================================
if __name__ == '__main__':
    print(f"[*] Using SHM_DIR={SHM_DIR}  RECORDING_DIR={RECORDING_DIR}")
    if not os.access(RECORDING_DIR, os.W_OK):
        print(f"[!] WARNING: {RECORDING_DIR} is not writable by this process!")

    threading.Thread(target=telemetry_worker,      daemon=True).start()
    threading.Thread(target=ai_reader_worker,       daemon=True).start()
    threading.Thread(target=camera_grabber_worker,  daemon=True).start()
    threading.Thread(target=data_sync_worker,       daemon=True).start()
    threading.Thread(target=bitrate_worker,         daemon=True).start()

    print("[*] All threads started. Web feed at http://0.0.0.0:5001/video_feed")
    print(f"[*] Streaming at {STREAM_WIDTH}px / {STREAM_FPS}fps / Q{STREAM_JPEG_QUAL}")

    app.run(host='0.0.0.0', port=5001, threaded=True)
