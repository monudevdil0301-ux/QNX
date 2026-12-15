#!/usr/bin/env python3
"""
NeuroSurg-RT Research & Engineering Monitoring Server
- Binds strictly to 127.0.0.1:8080 (loopback-restricted)
- Separates read-only monitoring endpoints from token-authenticated control commands
- Connects to the C engine on 127.0.0.1:9876 using AUTH token handshake
- Records real telemetry into a ring-buffer flight recorder (no fabricated metrics)
"""

import http.server
import socketserver
import os
import json
import socket
import time
import math
import threading
import urllib.parse
from collections import deque

HOST = "127.0.0.1"
PORT = int(os.environ.get("NEUROSURG_HTTP_PORT", "8080"))
IPC_HOST = "127.0.0.1"
IPC_PORT = int(os.environ.get("NEUROSURG_IPC_PORT", "9876"))
CONTROL_TOKEN = os.environ.get("NEUROSURG_CONTROL_TOKEN", "")
CONTROL_ENABLED = len(CONTROL_TOKEN) >= 16
DIRECTORY = os.path.dirname(os.path.abspath(__file__))

g_state_lock = threading.Lock()
g_last_pos = None
g_flight_recorder = deque(maxlen=1500)
g_fault_history = deque(maxlen=100)
g_recovery_history = deque(maxlen=100)
g_last_fault_str = ""
g_last_recovery_count = 0


def _recv_line(sock):
    buf = b""
    while b"\n" not in buf:
        chunk = sock.recv(4096)
        if not chunk:
            break
        buf += chunk
        if len(buf) > 32768:
            break
    line = buf.split(b"\n", 1)[0].decode("utf-8", errors="replace")
    return json.loads(line) if line else None


def query_c_engine(command, timeout=0.3, privileged=False):
    """Communicate with the C engine on 127.0.0.1:9876 using newline framing."""
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        s.settimeout(timeout)
        s.connect((IPC_HOST, IPC_PORT))
        if privileged:
            if not CONTROL_ENABLED:
                s.close()
                return {"status": "error", "code": 503, "msg": "Control disabled: NEUROSURG_CONTROL_TOKEN not configured"}
            s.sendall(f"AUTH {CONTROL_TOKEN}\n".encode("utf-8"))
            auth_json = _recv_line(s)
            if not auth_json or auth_json.get("status") != "ok":
                s.close()
                return auth_json
        s.sendall((command.strip() + "\n").encode("utf-8"))
        resp = _recv_line(s)
        s.close()
        return resp
    except Exception:
        return None


def get_telemetry_payload():
    """Fetch live telemetry from C engine; never fabricates live metrics when offline."""
    global g_last_pos, g_last_fault_str, g_last_recovery_count
    data = query_c_engine("get_full_telemetry")
    if data:
        data["engine_connected"] = True
        pos = data.get("pos", {})
        x = float(pos.get("x", 0.0))
        y = float(pos.get("y", 0.0))
        z = float(pos.get("z", 120.0))
        with g_state_lock:
            g_last_pos = (x, y, z)
            if data.get("fault_latched") and data.get("fault_reason") != g_last_fault_str:
                g_last_fault_str = data.get("fault_reason", "")
                g_fault_history.append({
                    "ts": round(time.time(), 3),
                    "safety_state": data.get("safety_state"),
                    "reason": g_last_fault_str
                })
            rec_cnt = int(data.get("recovery_count", 0))
            if rec_cnt > g_last_recovery_count:
                g_last_recovery_count = rec_cnt
                g_recovery_history.append({
                    "ts": round(time.time(), 3),
                    "recovery_count": rec_cnt,
                    "ai_pid": data.get("ai", {}).get("pid", 0)
                })
            g_flight_recorder.append({
                "ts": round(time.time(), 3),
                "crtk_state": data.get("crtk_state", 0),
                "safety_state": data.get("safety_state", "UNKNOWN"),
                "x": round(x, 2),
                "y": round(y, 2),
                "z": round(z, 2),
                "vel": round(float(data.get("velocity", 0.0)), 2),
                "rcm_err": round(float(data.get("rcm_err", 0.0)), 3),
                "jitter_us": round(float(data.get("jitter_us", 0.0)), 2),
                "exec_time_us": round(float(data.get("exec_time_us", 0.0)), 2),
                "ai_dist_mm": round(float(data.get("ai", {}).get("dist_mm", 999.0)), 2)
            })
    else:
        data = {
            "engine_connected": False,
            "status": "offline",
            "crtk_state": 0,
            "safety_state": "UNAVAILABLE",
            "motion_authorized": False,
            "event": "C engine offline (127.0.0.1:9876 unreachable)"
        }
    return data


def get_system_config():
    """Return honest platform capabilities & verification status (no unverified claims)."""
    return {
        "platform_name": "NeuroSurg-RT Research & Engineering Validation Platform",
        "clinical_status": "RESEARCH_ONLY (Not certified for clinical use)",
        "host_os_mode": os.name,
        "qnx_target_ready": "QNX SDP 8.0 source & Makefile prepared (UNVERIFIED on QNX hardware)",
        "physical_robot_hardware": "UNAVAILABLE (7-DOF Software Plant Model active, labelled SIMULATED)",
        "ipc_binding": f"{IPC_HOST}:{IPC_PORT} (Token-Authenticated)",
        "http_binding": f"{HOST}:{PORT} (Loopback-Only)"
    }


def telemetry_collector_loop():
    while True:
        get_telemetry_payload()
        time.sleep(0.05)


class NeuroSurgHandler(http.server.SimpleHTTPRequestHandler):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=DIRECTORY, **kwargs)

    def _send_json(self, code, payload):
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.end_headers()
        self.wfile.write(json.dumps(payload).encode("utf-8"))

    def do_GET(self):
        parsed = urllib.parse.urlparse(self.path)

        if parsed.path == "/api/telemetry":
            self._send_json(200, get_telemetry_payload())

        elif parsed.path == "/api/stream":
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-cache")
            self.send_header("Connection", "keep-alive")
            self.end_headers()
            try:
                while True:
                    data = get_telemetry_payload()
                    self.wfile.write(f"data: {json.dumps(data)}\n\n".encode("utf-8"))
                    self.wfile.flush()
                    time.sleep(0.05)
            except Exception:
                return

        elif parsed.path == "/api/system_config":
            self._send_json(200, get_system_config())

        elif parsed.path == "/api/audit_logs":
            res = query_c_engine("get_audit_log")
            self._send_json(200, res if res else {"status": "offline", "events": []})

        elif parsed.path == "/api/history":
            with g_state_lock:
                self._send_json(200, {
                    "faults": list(g_fault_history),
                    "recoveries": list(g_recovery_history)
                })

        elif parsed.path == "/api/discover_hardware":
            res = query_c_engine("discover_hardware")
            self._send_json(200, res if res else {"devices": []})

        elif parsed.path == "/api/flight_recorder":
            with g_state_lock:
                frames = list(g_flight_recorder)
            self._send_json(200, {"count": len(frames), "frames": frames})

        elif parsed.path == "/api/flight_recorder.csv":
            self.send_response(200)
            self.send_header("Content-Type", "text/csv")
            self.send_header("Content-Disposition", 'attachment; filename="neurosurg_trace.csv"')
            self.end_headers()
            lines = ["timestamp,crtk_state,safety_state,x_mm,y_mm,z_mm,vel_mm_s,rcm_err_mm,jitter_us,exec_time_us,ai_dist_mm"]
            with g_state_lock:
                for f in g_flight_recorder:
                    lines.append(
                        f"{f['ts']},{f['crtk_state']},{f['safety_state']},"
                        f"{f['x']},{f['y']},{f['z']},{f['vel']},{f['rcm_err']},"
                        f"{f['jitter_us']},{f['exec_time_us']},{f['ai_dist_mm']}"
                    )
            self.wfile.write(("\n".join(lines) + "\n").encode("utf-8"))

        else:
            super().do_GET()

    def do_POST(self):
        if self.path == "/api/command":
            if not CONTROL_ENABLED:
                self._send_json(503, {"status": "error", "code": 503, "msg": "Control disabled: NEUROSURG_CONTROL_TOKEN not configured"})
                return
            token = self.headers.get("X-Auth-Token", "")
            if token != CONTROL_TOKEN:
                self._send_json(401, {"status": "error", "code": 401, "msg": "Unauthorized: valid X-Auth-Token required"})
                return

            content_len = int(self.headers.get("Content-Length", 0))
            if content_len <= 0 or content_len > 1024:
                self._send_json(400, {"status": "error", "msg": "Invalid request length"})
                return

            body = self.rfile.read(content_len).decode("utf-8")
            try:
                req = json.loads(body)
                cmd = str(req.get("cmd", "")).strip()
                if not cmd or len(cmd) > 256:
                    self._send_json(400, {"status": "error", "msg": "Invalid command"})
                    return
                res = query_c_engine(cmd, privileged=True)
                if not res:
                    self._send_json(503, {"status": "error", "msg": "C engine offline"})
                else:
                    self._send_json(200, res)
            except Exception as e:
                self._send_json(400, {"status": "error", "msg": str(e)})
        else:
            self._send_json(404, {"status": "error", "msg": "Not found"})


def run_server():
    print("==================================================", flush=True)
    print(f" NeuroSurg-RT Engineering Monitor: http://{HOST}:{PORT}", flush=True)
    print(f" IPC Bridge (Authenticated): {IPC_HOST}:{IPC_PORT}", flush=True)
    print(" Mode: Research & Engineering Validation (Non-Clinical)", flush=True)
    print("==================================================", flush=True)

    class ThreadedServer(socketserver.ThreadingMixIn, socketserver.TCPServer):
        daemon_threads = True
        allow_reuse_address = True

    collector = threading.Thread(target=telemetry_collector_loop, daemon=True)
    collector.start()

    with ThreadedServer((HOST, PORT), NeuroSurgHandler) as httpd:
        try:
            httpd.serve_forever()
        except KeyboardInterrupt:
            print("\nShutting down server.")


if __name__ == "__main__":
    run_server()
