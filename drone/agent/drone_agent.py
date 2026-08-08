#!/usr/bin/env python3
"""
drone_agent.py

Small always-on HTTP agent that runs on the drone (Jetson) itself.
Listens for start/stop commands from the base station and launches
start_drone.sh accordingly.

Endpoints:
    POST /start  -> launches start_drone.sh (no-op if already running)
    POST /stop   -> kills start_drone.sh and its children
    GET  /status -> {"running": true/false, "pid": <pid or null>}

Run this as a systemd service (see drone-agent.service) so it's always
listening, even before you SSH in.
"""

import subprocess
import signal
import os
from flask import Flask, jsonify

app = Flask(__name__)

SCRIPT_PATH = "/home/raalab/ASCEND/temp.sh"
WORKDIR = "/home/raalab/ASCEND"

# Holds the Popen object for the running script, or None
proc = None


def is_running():
    global proc
    if proc is None:
        return False
    return proc.poll() is None  # None => still running


@app.route("/start", methods=["POST"])
def start():
    global proc
    if is_running():
        return jsonify({"status": "already_running", "pid": proc.pid}), 200

    # Start in its own process group so we can kill the whole tree cleanly
    proc = subprocess.Popen(
        ["bash", SCRIPT_PATH],
        cwd=WORKDIR,
        preexec_fn=os.setsid,
    )
    return jsonify({"status": "started", "pid": proc.pid}), 200


@app.route("/stop", methods=["POST"])
def stop():
    global proc
    if not is_running():
        return jsonify({"status": "not_running"}), 200

    # Kill the whole process group (script + mavproxy + gst-launch + python sender)
    os.killpg(os.getpgid(proc.pid), signal.SIGINT)
    try:
        proc.wait(timeout=5)
    except subprocess.TimeoutExpired:
        os.killpg(os.getpgid(proc.pid), signal.SIGKILL)

    status = {"status": "stopped"}
    proc = None
    return jsonify(status), 200


@app.route("/status", methods=["GET"])
def status():
    return jsonify({
        "running": is_running(),
        "pid": proc.pid if is_running() else None,
    }), 200


if __name__ == "__main__":
    # Bind on all interfaces so the base station can reach it
    app.run(host="0.0.0.0", port=8000)
