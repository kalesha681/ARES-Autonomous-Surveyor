import json
import os
import subprocess
import csv
import threading
import time
import socketserver
from http.server import HTTPServer, SimpleHTTPRequestHandler

class ThreadingHTTPServer(socketserver.ThreadingMixIn, HTTPServer):
    daemon_threads = True

from pathlib import Path
from urllib.parse import urlparse

# Add project root to path for config module
import sys
sys.path.append(os.path.join(os.path.dirname(__file__), '..'))
from utils.config import get as cfg_get

WORKDIR = Path(__file__).resolve().parent

STATE = {
    'armed': False
}

PING_IP = cfg_get('network', 'ping_ip', '10.42.0.50')
SHM_DIR = Path(os.environ.get("ASCEND_SHM", "/dev/shm/ascend_data"))
BITRATE_FILE = SHM_DIR / "bitrate.txt"
DRONE_STATUS_FILE = WORKDIR / "drone_status.txt"
BATT_STATUS_FILE = WORKDIR / "battery_status.txt"

connection_status = {
    'connected': False,
    'bitrate': '0.0 Mbps',
    'drone_status': 'UNKNOWN',
    'battery_status': 'UNKNOWN',
    'target_ip': PING_IP
}

def bg_thread_loop():
    try:
        SHM_DIR.mkdir(exist_ok=True, parents=True)
    except Exception as e:
        print(f"Error creating SHM directory {SHM_DIR}: {e}")

    if not BITRATE_FILE.exists():
        try:
            BITRATE_FILE.write_text("24.5 Mbps\n", encoding='utf-8')
        except Exception as e:
            print(f"Error creating default bitrate.txt: {e}")
            
    if not DRONE_STATUS_FILE.exists():
        try:
            DRONE_STATUS_FILE.write_text("searching\n", encoding='utf-8')
        except Exception as e:
            print(f"Error creating default drone_status.txt: {e}")
            
    if not BATT_STATUS_FILE.exists():
        try:
            BATT_STATUS_FILE.write_text("discharging\n", encoding='utf-8')
        except Exception as e:
            print(f"Error creating default battery_status.txt: {e}")
            
    while True:
        try:
            res = subprocess.run(
                ['ping', '-c', '1', '-W', '1', PING_IP],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL
            )
            connection_status['connected'] = (res.returncode == 0)
        except Exception:
            connection_status['connected'] = False
            
        try:
            if BITRATE_FILE.exists():
                val = BITRATE_FILE.read_text(encoding='utf-8').strip()
                connection_status['bitrate'] = val if val else "0.0 Mbps"
            else:
                connection_status['bitrate'] = "0.0 Mbps"
        except Exception as e:
            connection_status['bitrate'] = "0.0 Mbps"
            
        try:
            if DRONE_STATUS_FILE.exists():
                val = DRONE_STATUS_FILE.read_text(encoding='utf-8').strip()
                connection_status['drone_status'] = val if val else "UNKNOWN"
            else:
                connection_status['drone_status'] = "UNKNOWN"
        except Exception:
            connection_status['drone_status'] = "UNKNOWN"
            
        try:
            if BATT_STATUS_FILE.exists():
                val = BATT_STATUS_FILE.read_text(encoding='utf-8').strip()
                connection_status['battery_status'] = val if val else "UNKNOWN"
            else:
                connection_status['battery_status'] = "UNKNOWN"
        except Exception:
            connection_status['battery_status'] = "UNKNOWN"
            
        time.sleep(1)

# Start connection monitor background thread
threading.Thread(target=bg_thread_loop, daemon=True).start()

def load_coordinates():
    csv_path = WORKDIR / "logs" / "mission_coordinates.csv"
    coords = {}
    if not csv_path.exists():
        return coords
            
    try:
        with open(csv_path, 'r', encoding='utf-8') as f:
            reader = csv.reader(f)
            header = next(reader, None) # skip header
            for row in reader:
                if len(row) >= 8:
                    cls_name = row[1].strip()
                    x_val = row[6].strip()
                    y_val = row[7].strip()
                    coords[cls_name] = f"{x_val}, {y_val}"
                elif len(row) >= 4:
                    cls_name = row[0].strip()
                    x_val = row[2].strip()
                    y_val = row[3].strip()
                    coords[cls_name] = f"{x_val}, {y_val}"
    except Exception as e:
        print(f"Error reading CSV: {e}")
    return coords

def create_sample_images():
    seed_dir = WORKDIR / "seed"
    detected_dir = WORKDIR / "detected"
    seed_dir.mkdir(exist_ok=True)
    detected_dir.mkdir(exist_ok=True)
    
    try:
        if not any(seed_dir.iterdir()):
            svgs = {
                "target1.svg": (
                    '<svg viewBox="0 0 200 200" xmlns="http://www.w3.org/2000/svg" style="background:#0f172a; font-family:sans-serif;">'
                    '<circle cx="100" cy="100" r="80" stroke="#334155" stroke-width="2" fill="none" />'
                    '<circle cx="100" cy="100" r="50" stroke="#334155" stroke-dasharray="4" fill="none" />'
                    '<line x1="100" y1="10" x2="100" y2="190" stroke="#334155" stroke-width="1" />'
                    '<line x1="10" y1="100" x2="190" y2="100" stroke="#334155" stroke-width="1" />'
                    '<circle cx="100" cy="100" r="8" fill="#38bdf8" opacity="0.7" />'
                    '<text x="15" y="30" fill="#94a3b8" font-size="10">REF_01_ALT_25m</text>'
                    '<text x="15" y="185" fill="#475569" font-size="8">GCS REF FRAME</text>'
                    '</svg>'
                ),
                "target2.svg": (
                    '<svg viewBox="0 0 200 200" xmlns="http://www.w3.org/2000/svg" style="background:#0f172a; font-family:sans-serif;">'
                    '<rect x="30" y="30" width="140" height="140" stroke="#334155" stroke-width="2" fill="none" />'
                    '<circle cx="100" cy="100" r="40" stroke="#334155" fill="none" />'
                    '<line x1="100" y1="10" x2="100" y2="190" stroke="#334155" stroke-width="1" />'
                    '<line x1="10" y1="100" x2="190" y2="100" stroke="#334155" stroke-width="1" />'
                    '<rect x="90" y="90" width="20" height="20" fill="#34d399" opacity="0.7" />'
                    '<text x="15" y="30" fill="#94a3b8" font-size="10">REF_02_ALT_20m</text>'
                    '<text x="15" y="185" fill="#475569" font-size="8">GCS REF FRAME</text>'
                    '</svg>'
                ),
                "target3.svg": (
                    '<svg viewBox="0 0 200 200" xmlns="http://www.w3.org/2000/svg" style="background:#0f172a; font-family:sans-serif;">'
                    '<polygon points="100,20 170,60 170,140 100,180 30,140 30,60" stroke="#334155" stroke-width="2" fill="none" />'
                    '<circle cx="100" cy="100" r="30" stroke="#334155" fill="none" />'
                    '<line x1="100" y1="10" x2="100" y2="190" stroke="#334155" stroke-width="1" />'
                    '<line x1="10" y1="100" x2="190" y2="100" stroke="#334155" stroke-width="1" />'
                    '<polygon points="90,90 110,90 100,110" fill="#a78bfa" opacity="0.7" />'
                    '<text x="15" y="30" fill="#94a3b8" font-size="10">REF_03_ALT_15m</text>'
                    '<text x="15" y="185" fill="#475569" font-size="8">GCS REF FRAME</text>'
                    '</svg>'
                ),
            }
            for name, content in svgs.items():
                with open(seed_dir / name, 'w', encoding='utf-8') as f:
                    f.write(content)
    except Exception as e:
        print(f"Error creating seed sample images: {e}")


class DashboardHandler(SimpleHTTPRequestHandler):
  

    def do_GET(self):
        parsed_path = urlparse(self.path).path
        if parsed_path == '/':
            self.path = '/index.html'
            return super().do_GET()
            

        elif parsed_path in ('/api/status', '/status'):
            payload = {
                'armed': STATE['armed'],
                'connected': connection_status['connected'],
                'bitrate': connection_status['bitrate'],
                'drone_status': connection_status['drone_status'],
                'battery_status': connection_status['battery_status'],
                'ping_ip': connection_status['target_ip']
            }
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.end_headers()
            self.wfile.write(json.dumps(payload).encode('utf-8'))
            return
            
        elif parsed_path == '/api/docking-data':
            seed_dir = WORKDIR / "seed"
            detected_dir = WORKDIR / "detected"
            
            # Ensure folder structures and default sample images
            create_sample_images()
            coords = load_coordinates()
            
            images = []
            valid_extensions = {'.png', '.jpg', '.jpeg', '.svg', '.webp', '.gif'}
            
            try:
                if seed_dir.exists():
                    for entry in sorted(seed_dir.iterdir()):
                        if entry.is_file() and entry.suffix.lower() in valid_extensions:
                            name = entry.name
                            stem = entry.stem
                            det_file = detected_dir / name
                            det_exists = det_file.exists()
                            coord = coords.get(stem, "N/A")
                            
                            images.append({
                                "name": name,
                                "seed_path": f"seed/{name}",
                                "detected_path": f"detected/{name}" if det_exists else None,
                                "coordinate": coord
                            })
            except Exception as e:
                print(f"Error scanning directories: {e}")
                
            payload = {"images": images}
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.end_headers()
            self.wfile.write(json.dumps(payload).encode('utf-8'))
            return
            
        elif parsed_path in ('/command-armed', '/api/command-armed'):
            STATE['armed'] = True
            payload = {'status': 'success', 'armed': True}
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.end_headers()
            self.wfile.write(json.dumps(payload).encode('utf-8'))
            return
            
        elif parsed_path in ('/reset-armed', '/api/reset-armed'):
            STATE['armed'] = False
            payload = {'status': 'success', 'armed': False}
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.end_headers()
            self.wfile.write(json.dumps(payload).encode('utf-8'))
            return
            
        return super().do_GET()

    def do_POST(self):
        parsed_path = urlparse(self.path).path
        if parsed_path == '/run-bash':
            try:
                result = subprocess.run(
                    ['/bin/bash', 'activate_drone.sh'],
                    cwd=str(WORKDIR),
                    capture_output=True,
                    text=True,
                    timeout=30,
                    check=False,
                )
                payload = {
                    'stdout': result.stdout,
                    'stderr': result.stderr,
                    'exitCode': result.returncode,
                }
                self.send_response(200)
                self.send_header('Content-Type', 'application/json')
                self.end_headers()
                self.wfile.write(json.dumps(payload).encode('utf-8'))
                return
            except subprocess.TimeoutExpired:
                payload = {'stdout': '', 'stderr': 'Script timed out after 30 seconds.', 'exitCode': 124}
                self.send_response(200)
                self.send_header('Content-Type', 'application/json')
                self.end_headers()
                self.wfile.write(json.dumps(payload).encode('utf-8'))
                return
        elif parsed_path in ('/command-armed', '/api/command-armed'):
            STATE['armed'] = True
            payload = {'status': 'success', 'armed': True}
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.end_headers()
            self.wfile.write(json.dumps(payload).encode('utf-8'))
            return
        elif parsed_path in ('/reset-armed', '/api/reset-armed'):
            STATE['armed'] = False
            payload = {'status': 'success', 'armed': False}
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.end_headers()
            self.wfile.write(json.dumps(payload).encode('utf-8'))
            return

        elif parsed_path in ('/drone-status', '/api/drone-status'):
            try:
                length = int(self.headers.get('Content-Length', 0))
                raw = self.rfile.read(length) if length > 0 else b'{}'
                data = json.loads(raw.decode('utf-8')) if raw else {}
                
                # Save the entire incoming payload to a JSON file
                full_json_path = str(WORKDIR / "full_drone_status.json")
                tmp_json_path = full_json_path + '.tmp'
                with open(tmp_json_path, 'w', encoding='utf-8') as f:
                    json.dump(data, f, indent=4)
                os.replace(tmp_json_path, full_json_path)

                status = str(data.get('status', '')).strip()
                if status:
                    tmp_path = str(DRONE_STATUS_FILE) + '.tmp'
                    with open(tmp_path, 'w', encoding='utf-8') as f:
                        f.write(status + '\n')
                    os.replace(tmp_path, str(DRONE_STATUS_FILE))
                    payload = {'status': 'success', 'drone_status': status}
                    self.send_response(200)
                else:
                    payload = {'status': 'error', 'message': 'missing status field'}
                    self.send_response(400)
            except Exception as e:
                payload = {'status': 'error', 'message': str(e)}
                self.send_response(500)
            self.send_header('Content-Type', 'application/json')
            self.end_headers()
            self.wfile.write(json.dumps(payload).encode('utf-8'))
            return

        self.send_response(404)
        self.end_headers()

    def log_message(self, format, *args):
        return


if __name__ == '__main__':
    os.chdir(str(WORKDIR))
    port = int(os.environ.get('PORT', '8000'))
    server = ThreadingHTTPServer(('0.0.0.0', port), DashboardHandler)
    print(f"Dashboard server running on http://127.0.0.1:{port}")
    server.serve_forever()
