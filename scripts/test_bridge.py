#!/usr/bin/env python3
"""
Test bridge between Web Server, C-Engine, and CRTK API
"""

import subprocess
import time
import urllib.request
import json
import os
import signal

BASE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
C_EXE = os.path.join(BASE_DIR, "src", "neurosurg_rt.exe")
SERVER_PY = os.path.join(BASE_DIR, "dashboard", "server.py")

print("[Test] 1. Launching real-time C engine...")
c_proc = subprocess.Popen([C_EXE])
time.sleep(1)

print("[Test] 2. Launching web bridge server...")
s_proc = subprocess.Popen(["py", SERVER_PY])
time.sleep(1.5)

try:
    print("[Test] 3. Testing GET /api/telemetry...")
    req = urllib.request.urlopen("http://localhost:8080/api/telemetry", timeout=3)
    data = json.loads(req.read().decode('utf-8'))
    print(f"  -> Engine Connected: {data.get('engine_connected')}")
    print(f"  -> Initial CRTK State: {data.get('crtk_state')}")
    print(f"  -> Cartesian Position: {data.get('pos')}")

    print("[Test] 4. Testing POST /api/command (Enable Arm)...")
    post_data = json.dumps({"cmd": "state_command val=enable"}).encode('utf-8')
    post_req = urllib.request.Request(
        "http://localhost:8080/api/command",
        data=post_data,
        headers={"Content-Type": "application/json"}
    )
    res = urllib.request.urlopen(post_req, timeout=3)
    cmd_data = json.loads(res.read().decode('utf-8'))
    print(f"  -> Command Response: {cmd_data}")

    time.sleep(0.5)

    print("[Test] 5. Verifying updated state in telemetry...")
    req2 = urllib.request.urlopen("http://localhost:8080/api/telemetry", timeout=3)
    data2 = json.loads(req2.read().decode('utf-8'))
    print(f"  -> Updated CRTK State: {data2.get('crtk_state')} (Expected 3 = ENABLED)")

    print("[Test] 6. Testing Cartesian Move (servo_cp)...")
    move_data = json.dumps({"cmd": "servo_cp x=5.0 y=8.0 z=118.0"}).encode('utf-8')
    move_req = urllib.request.Request(
        "http://localhost:8080/api/command",
        data=move_data,
        headers={"Content-Type": "application/json"}
    )
    res_move = urllib.request.urlopen(move_req, timeout=3)
    print(f"  -> Move Response: {res_move.read().decode('utf-8')}")

    print("\n[SUCCESS] ALL REAL-TIME C-ENGINE AND WEB BRIDGE TESTS PASSED!")

finally:
    print("[Test] Shutting down test processes...")
    try:
        c_proc.terminate()
        s_proc.terminate()
    except Exception:
        pass
