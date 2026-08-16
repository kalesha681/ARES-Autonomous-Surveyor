#!/usr/bin/env python3
"""
mission_status_sender.py

Watches mission_status.json (written by your drone-side mission code) and
forwards its contents to the base-station's /phase_update endpoint
(see communication.py on the host, which writes into full_drone_status.json
and expects {"status", "x", "y", "timestamp"}).
"""

import argparse
import json
import os
import time
import requests


def load_status(path):
    try:
        with open(path, "r") as f:
            return json.load(f)
    except (json.JSONDecodeError, FileNotFoundError, OSError):
        return None


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--file", default="mission_status.json")
    parser.add_argument("--host", default="10.42.0.1",
                        help="Base station IP (default: USB-tethered hotspot)")
    parser.add_argument("--port", type=int, default=5001)
    parser.add_argument("--interval", type=float, default=0.5)
    parser.add_argument("--send-only-on-change", action="store_true", default=True)
    args = parser.parse_args()

    url = f"http://{args.host}:{args.port}/api/drone-status"
    print(f"[*] Watching {args.file} -> POSTing to {url}")

    last_payload_str = None
    last_mtime = None

    while True:
        try:
            if not os.path.exists(args.file):
                time.sleep(args.interval)
                continue

            mtime = os.path.getmtime(args.file)
            if args.send_only_on_change and mtime == last_mtime:
                time.sleep(args.interval)
                continue
            last_mtime = mtime

            data = load_status(args.file)
            if data is None:
                time.sleep(args.interval)
                continue

            # Match the real keys written by drone_agent.py
            payload = {
                "status": data.get("status"),
                "x": data.get("x"),
                "y": data.get("y"),
                "timestamp": data.get("timestamp", time.time()),
            }

            payload_str = json.dumps(payload, sort_keys=True)
            if args.send_only_on_change and payload_str == last_payload_str:
                time.sleep(args.interval)
                continue

            resp = requests.post(url, json=payload, timeout=1.0)
            if resp.status_code == 200:
                last_payload_str = payload_str
                print(f"[SENT] {payload}")
            else:
                print(f"[WARN] Host responded {resp.status_code}: {resp.text}")

        except requests.exceptions.RequestException as e:
            print(f"[ERROR] Could not reach host {url}: {e}")
        except Exception as e:
            print(f"[ERROR] Unexpected: {e}")

        time.sleep(args.interval)


if __name__ == "__main__":
    main()
