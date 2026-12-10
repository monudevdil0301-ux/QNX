#!/usr/bin/env python3
"""
NeuroSurg-RT Automated Integration, Security, AI, Process Recovery & QNX Check Suite
Runs cleanly on Windows host without requiring QNX SDP 8.0 or physical robot hardware.
"""

import json
import os
import socket
import subprocess
import time
import unittest
import urllib.error
import urllib.request

BASE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
C_EXE = os.path.join(BASE_DIR, "src", "neurosurg_rt.exe")
SERVER_PY = os.path.join(BASE_DIR, "dashboard", "server.py")
AI_WORKER = os.path.join(BASE_DIR, "scripts", "ai_vision_worker.py")
RESMGR_C = os.path.join(BASE_DIR, "src", "resmgr_actuator.c")
TOKEN = "NSRT-DEV-9876-SECURE"


def ipc_send(lines, port=9876):
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.settimeout(2.0)
    s.connect(("127.0.0.1", port))
    responses = []
    try:
        for line in lines:
            s.sendall((line + "\n").encode("utf-8"))
            data = s.recv(8192).decode("utf-8")
            responses.append(json.loads(data.splitlines()[0]))
    finally:
        s.close()
    return responses


def http_get(path):
    with urllib.request.urlopen(f"http://127.0.0.1:8080{path}", timeout=3.0) as r:
        return r.status, r.read().decode("utf-8")


def http_post(path, payload, token=None):
    headers = {"Content-Type": "application/json"}
    if token is not None:
        headers["X-Auth-Token"] = token
    req = urllib.request.Request(
        f"http://127.0.0.1:8080{path}",
        data=json.dumps(payload).encode("utf-8"),
        headers=headers,
    )
    try:
        with urllib.request.urlopen(req, timeout=3.0) as r:
            return r.status, json.loads(r.read().decode("utf-8"))
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read().decode("utf-8"))


class TestNeuroSurgPlatform(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.c_proc = subprocess.Popen(
            [C_EXE], cwd=BASE_DIR, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
        )
        time.sleep(1.5)
        cls.srv_proc = subprocess.Popen(
            ["py", SERVER_PY], cwd=BASE_DIR, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
        )
        time.sleep(1.5)

    @classmethod
    def tearDownClass(cls):
        for p in (cls.srv_proc, cls.c_proc):
            try:
                p.terminate()
                p.wait(timeout=3)
            except Exception:
                pass

    def test_01_default_non_actuating_research_mode(self):
        res = ipc_send(["get_full_telemetry"])[0]
        self.assertEqual(res["status"], "ok")
        self.assertEqual(res["crtk_state"], 1)  # CRTK_STATE_DISABLED
        self.assertFalse(res["motion_authorized"])
        self.assertEqual(res["safety_state"], "SAFE_IDLE")
        self.assertEqual(res["hw"]["availability"], "SIMULATED")

    def test_02_security_auth_and_role_separation(self):
        # Unauthenticated control command must be rejected (403)
        res = ipc_send(["authorize_motion val=1"])[0]
        self.assertEqual(res["status"], "error")
        self.assertEqual(res["code"], 403)

        # Wrong token must be rejected (401)
        res_bad = ipc_send(["AUTH WRONG-TOKEN"])[0]
        self.assertEqual(res_bad["code"], 401)

        # Oversized message (>512B) must be rejected (413)
        res_big = ipc_send(["A" * 520])[0]
        self.assertEqual(res_big["code"], 413)

        # Replay protection (seq=5 then seq=3)
        r1, r2, r3 = ipc_send([
            f"AUTH {TOKEN}",
            "set_freq hz=1000 seq=5",
            "set_freq hz=1000 seq=3"
        ])
        self.assertEqual(r1["status"], "ok")
        self.assertEqual(r2["status"], "ok")
        self.assertEqual(r3["code"], 409)

    def test_03_controller_timing_and_frequency_config(self):
        r_auth, r_freq, r_bad = ipc_send([
            f"AUTH {TOKEN}",
            "set_freq hz=500",
            "set_freq hz=9999"
        ])
        self.assertEqual(r_freq["status"], "ok")
        self.assertEqual(r_freq["freq_hz"], 500)
        self.assertEqual(r_bad["status"], "error")
        ipc_send([f"AUTH {TOKEN}", "set_freq hz=1000"])

    def test_04_ai_perception_real_test_images(self):
        for img_name, exp_det, exp_intr in [
            ("nominal_clear.png", True, False),
            ("intrusion_artery.png", True, True),
            ("corrupt_empty.png", False, False),
        ]:
            path = os.path.join(BASE_DIR, "test_data", img_name)
            out = subprocess.check_output(["py", AI_WORKER, "--oneshot", path], text=True)
            data = json.loads(out.strip())
            self.assertEqual(data["object_detected"], exp_det)
            self.assertEqual(data["restricted_zone_intrusion"], exp_intr)

    def test_05_real_process_crash_and_recovery(self):
        # Verify AI worker process is alive with real PID
        t0 = ipc_send(["get_full_telemetry"])[0]
        self.assertTrue(t0["ai"]["alive"])
        pid_before = t0["ai"]["pid"]
        self.assertGreater(pid_before, 0)

        # Kill actual worker process
        ipc_send([f"AUTH {TOKEN}", "chaos_segfault"])
        time.sleep(0.3)
        t1 = ipc_send(["get_full_telemetry"])[0]
        self.assertFalse(t1["ai"]["alive"])
        self.assertEqual(t1["ai"]["pid"], 0)

        # Recover & verify new OS PID
        ipc_send([f"AUTH {TOKEN}", "chaos_recover"])
        time.sleep(0.5)
        t2 = ipc_send(["get_full_telemetry"])[0]
        self.assertTrue(t2["ai"]["alive"])
        self.assertGreater(t2["ai"]["pid"], 0)
        self.assertNotEqual(t2["ai"]["pid"], pid_before)

    def test_06_fault_injection_queue_overflow_and_recovery(self):
        _, r_ovf = ipc_send([f"AUTH {TOKEN}", "chaos_queue_overflow"])
        self.assertGreaterEqual(r_ovf["rejected"], 10)

        # Inject NaN sensor -> latches safety fault -> ack -> recover
        ipc_send([f"AUTH {TOKEN}", "chaos_invalid_sensor"])
        time.sleep(0.1)
        t_fault = ipc_send(["get_full_telemetry"])[0]
        self.assertTrue(t_fault["fault_latched"])

        ipc_send([f"AUTH {TOKEN}", "chaos_recover", "ack_fault", "recover_safety"])
        t_rec = ipc_send(["get_full_telemetry"])[0]
        self.assertFalse(t_rec["fault_latched"])
        self.assertEqual(t_rec["safety_state"], "SAFE_IDLE")

    def test_07_http_backend_and_security(self):
        code, body = http_get("/api/telemetry")
        self.assertEqual(code, 200)
        self.assertTrue(json.loads(body)["engine_connected"])

        code_csv, csv_txt = http_get("/api/flight_recorder.csv")
        self.assertEqual(code_csv, 200)
        self.assertIn("timestamp,crtk_state,safety_state", csv_txt)

        # Unauthenticated POST must fail with 401
        st_unauth, _ = http_post("/api/command", {"cmd": "estop"}, token="BAD")
        self.assertEqual(st_unauth, 401)

        # Authenticated POST succeeds
        st_ok, resp_ok = http_post("/api/command", {"cmd": "ack_fault"}, token=TOKEN)
        self.assertEqual(st_ok, 200)
        self.assertEqual(resp_ok["status"], "ok")

    def test_08_qnx_resmgr_source_validation(self):
        with open(RESMGR_C, "r", encoding="utf-8") as f:
            src = f.read()
        for sym in [
            "#ifdef __QNX__", "io_open_handler", "io_close_handler",
            "io_read_handler", "io_write_handler", "io_devctl_handler",
            "dispatch_block", "resmgr_attach", "resmgr_detach"
        ]:
            self.assertIn(sym, src)


if __name__ == "__main__":
    unittest.main(verbosity=2)
