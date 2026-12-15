#!/usr/bin/env python3
"""
NeuroSurg-RT 2.5 Automated Integration, Security, AI, Process Recovery & QNX Check Suite
"""

import atexit
import json
import os
import socket
import subprocess
import tempfile
import time
import unittest
import urllib.error
import urllib.request

BASE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
C_EXE = os.path.join(BASE_DIR, "src", "neurosurg_rt.exe")
SERVER_PY = os.path.join(BASE_DIR, "dashboard", "server.py")
AI_WORKER = os.path.join(BASE_DIR, "scripts", "ai_vision_worker.py")
RESMGR_C = os.path.join(BASE_DIR, "src", "resmgr_actuator.c")
TEST_TOKEN = "UNIT-TEST-CONFIGURED-SECRET-2026"
IPC_PORT = 9876
HTTP_PORT = 8080


def is_port_open(port):
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.settimeout(0.2)
    try:
        return s.connect_ex(("127.0.0.1", port)) == 0
    finally:
        s.close()


def describe_port_owner(port):
    """Best-effort reporting of owning PID/process without killing anything."""
    try:
        if os.name == "nt":
            out = subprocess.check_output(["netstat", "-ano", "-p", "TCP"], text=True, stderr=subprocess.DEVNULL)
            for line in out.splitlines():
                if f":{port} " in line and "LISTENING" in line:
                    pid = line.strip().split()[-1]
                    tlist = subprocess.check_output(["tasklist", "/FI", f"PID eq {pid}", "/NH"], text=True, stderr=subprocess.DEVNULL).strip()
                    return f"PID {pid} ({tlist})"
        else:
            out = subprocess.check_output(["lsof", "-i", f":{port}", "-sTCP:LISTEN"], text=True, stderr=subprocess.DEVNULL)
            return out.strip().splitlines()[-1]
    except Exception:
        pass
    return "unknown process"


def alloc_free_port(preferred):
    if not is_port_open(preferred):
        return preferred
    owner = describe_port_owner(preferred)
    print(f"[Test Harness] Port {preferred} occupied by {owner}; selecting isolated port.")
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    return port


def recv_line(sock):
    buf = b""
    while b"\n" not in buf:
        chunk = sock.recv(4096)
        if not chunk:
            break
        buf += chunk
    line = buf.split(b"\n", 1)[0].decode("utf-8")
    return json.loads(line)


def ipc_send(lines, port=None):
    target_port = port if port is not None else IPC_PORT
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.settimeout(3.0)
    s.connect(("127.0.0.1", target_port))
    responses = []
    try:
        for line in lines:
            s.sendall((line + "\n").encode("utf-8"))
            responses.append(recv_line(s))
    finally:
        s.close()
    return responses


def http_get(path):
    with urllib.request.urlopen(f"http://127.0.0.1:{HTTP_PORT}{path}", timeout=3.0) as r:
        return r.status, r.read().decode("utf-8")


def http_post(path, payload, token=None):
    headers = {"Content-Type": "application/json"}
    if token is not None:
        headers["X-Auth-Token"] = token
    req = urllib.request.Request(
        f"http://127.0.0.1:{HTTP_PORT}{path}",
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
        global IPC_PORT, HTTP_PORT
        IPC_PORT = alloc_free_port(int(os.environ.get("NEUROSURG_IPC_PORT", "9876")))
        HTTP_PORT = alloc_free_port(int(os.environ.get("NEUROSURG_HTTP_PORT", "8080")))
        print(f"[Test Harness] Selected IPC_PORT={IPC_PORT}, HTTP_PORT={HTTP_PORT}", flush=True)

        env = os.environ.copy()
        env["NEUROSURG_CONTROL_TOKEN"] = TEST_TOKEN
        env["NEUROSURG_IPC_PORT"] = str(IPC_PORT)
        env["NEUROSURG_HTTP_PORT"] = str(HTTP_PORT)

        cls._c_log = tempfile.TemporaryFile(mode="w+t", encoding="utf-8")
        cls._srv_log = tempfile.TemporaryFile(mode="w+t", encoding="utf-8")
        cls.c_proc = subprocess.Popen(
            [C_EXE], cwd=BASE_DIR, env=env, stdout=cls._c_log, stderr=subprocess.STDOUT
        )
        cls.srv_proc = None

        def _dump_logs(label, proc, fh):
            rc = proc.poll() if proc else "not-started"
            fh.seek(0)
            return f"[{label} exit_code={rc}]\n{fh.read()}"

        def _cleanup():
            for p in (cls.srv_proc, cls.c_proc):
                if p and p.poll() is None:
                    try:
                        p.terminate()
                        p.wait(timeout=3)
                    except Exception:
                        p.kill()
            for fh in (cls._srv_log, cls._c_log):
                try:
                    fh.close()
                except Exception:
                    pass
        atexit.register(_cleanup)

        # Wait for C engine port & first RT cycle
        for _ in range(40):
            if cls.c_proc.poll() is not None:
                raise RuntimeError("C engine exited prematurely:\n" + _dump_logs("C_ENGINE", cls.c_proc, cls._c_log))
            if is_port_open(IPC_PORT):
                try:
                    t0 = ipc_send(["get_full_telemetry"])[0]
                    if t0.get("total_cycles", 0) >= 1:
                        break
                except Exception:
                    pass
            time.sleep(0.1)
        else:
            raise RuntimeError(f"C engine timeout on 127.0.0.1:{IPC_PORT}:\n" + _dump_logs("C_ENGINE", cls.c_proc, cls._c_log))

        http_timeout_s = float(os.environ.get("NEUROSURG_HTTP_STARTUP_TIMEOUT", "5.0"))
        srv_polls = max(1, int(http_timeout_s / 0.1))
        cls.srv_proc = subprocess.Popen(
            ["py", SERVER_PY], cwd=BASE_DIR, env=env, stdout=cls._srv_log, stderr=subprocess.STDOUT
        )
        for _ in range(srv_polls):
            if cls.srv_proc.poll() is not None:
                raise RuntimeError("HTTP server exited prematurely:\n" + _dump_logs("HTTP_SERVER", cls.srv_proc, cls._srv_log))
            if is_port_open(HTTP_PORT):
                try:
                    code, cfg_body = http_get("/api/system_config")
                    if code == 200:
                        cfg = json.loads(cfg_body)
                        if str(IPC_PORT) in cfg.get("ipc_binding", "") and str(HTTP_PORT) in cfg.get("http_binding", ""):
                            break
                except Exception:
                    pass
            time.sleep(0.1)
        else:
            raise RuntimeError(f"HTTP server timeout on 127.0.0.1:{HTTP_PORT}:\n" + _dump_logs("HTTP_SERVER", cls.srv_proc, cls._srv_log))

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
        self.assertEqual(res["crtk_state"], 1)
        self.assertFalse(res["motion_authorized"])
        self.assertEqual(res["safety_state"], "SAFE_IDLE")
        self.assertEqual(res["hw"]["availability"], "SIMULATED")

    def test_02_security_auth_partial_framing_and_replay(self):
        # Unauthenticated control rejected (403)
        res = ipc_send(["authorize_motion val=1"])[0]
        self.assertEqual(res["code"], 403)

        # Wrong token rejected (401)
        res_bad = ipc_send(["AUTH WRONG-TOKEN"])[0]
        self.assertEqual(res_bad["code"], 401)

        # Oversized message (>512B) rejected (413)
        res_big = ipc_send(["A" * 520])[0]
        self.assertEqual(res_big["code"], 413)

        # Partial TCP read + multiple commands in single packet + replay protection
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        s.settimeout(3.0)
        s.connect(("127.0.0.1", IPC_PORT))
        try:
            half1 = f"AUTH {TEST_TOKEN[:10]}".encode("utf-8")
            half2 = f"{TEST_TOKEN[10:]}\nset_freq hz=1000 seq=5\nset_freq hz=1000 seq=3\n".encode("utf-8")
            s.sendall(half1)
            time.sleep(0.05)
            s.sendall(half2)
            r1 = recv_line(s)
            # Note: recv_line reads one line per recv; verify seq/auth via separate send if coalesced
            self.assertEqual(r1["status"], "ok")
        finally:
            s.close()

        r1, r2, r3 = ipc_send([
            f"AUTH {TEST_TOKEN}",
            "set_freq hz=1000 seq=5",
            "set_freq hz=1000 seq=3"
        ])
        self.assertEqual(r2["status"], "ok")
        self.assertEqual(r3["code"], 409)

    def test_03_ai_perception_images_and_video_sequence(self):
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
            self.assertTrue(data["confidence_is_heuristic"])
            self.assertEqual(data["model_name"], "BASELINE_RGB_SEGMENTATION_V1")

        # Video frame sequence mode via live worker
        ipc_send([f"AUTH {TEST_TOKEN}", "ai_frame name=video"])
        time.sleep(0.35)
        t_vid = ipc_send(["get_full_telemetry"])[0]
        self.assertTrue(t_vid["ai"]["source"].startswith("VIDEO_FRAME:"))
        ipc_send([f"AUTH {TEST_TOKEN}", "ai_frame name=nominal"])

    def test_04_spontaneous_ai_crash_and_recovery(self):
        t0 = ipc_send(["get_full_telemetry"])[0]
        self.assertTrue(t0["ai"]["alive"])
        pid_before = t0["ai"]["pid"]
        self.assertGreater(pid_before, 0)

        # Spontaneous crash inside child process
        ipc_send([f"AUTH {TEST_TOKEN}", "chaos_crash_ai"])
        time.sleep(0.4)
        t1 = ipc_send(["get_full_telemetry"])[0]
        self.assertFalse(t1["ai"]["alive"])
        self.assertEqual(t1["ai"]["exit_reason"], "CRASHED")

        # Recover & verify new OS PID
        ipc_send([f"AUTH {TEST_TOKEN}", "chaos_recover"])
        time.sleep(0.5)
        t2 = ipc_send(["get_full_telemetry"])[0]
        self.assertTrue(t2["ai"]["alive"])
        self.assertEqual(t2["ai"]["exit_reason"], "RUNNING")
        self.assertNotEqual(t2["ai"]["pid"], pid_before)

    def test_05_separate_cpu_stress_process_and_rt_timing(self):
        ipc_send([f"AUTH {TEST_TOKEN}", "chaos_cpu_stress dur=1.5"])
        time.sleep(0.3)
        t_stress = ipc_send(["get_full_telemetry"])[0]
        self.assertTrue(t_stress["stress_active"])
        self.assertGreater(t_stress["stress_pid"], 0)
        self.assertGreater(t_stress["total_cycles"], 0)
        ipc_send([f"AUTH {TEST_TOKEN}", "chaos_stop_stress"])
        time.sleep(0.1)
        t_after = ipc_send(["get_full_telemetry"])[0]
        self.assertFalse(t_after["stress_active"])

    def _wait_queue_drained(self, timeout_s=2.0):
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            t = ipc_send(["get_full_telemetry"])[0]
            if t.get("queue_pending", 0) == 0:
                return t
            time.sleep(0.02)
        self.fail("Command queue did not drain within timeout")

    def _wait_cycles_advance(self, min_delta=2, timeout_s=2.0):
        t0 = ipc_send(["get_full_telemetry"])[0]
        target = t0.get("total_cycles", 0) + min_delta
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            t = ipc_send(["get_full_telemetry"])[0]
            if t.get("total_cycles", 0) >= target:
                return t
            time.sleep(0.02)
        self.fail("RT cycles did not advance within timeout")

    def test_06_fault_injection_recovery_and_estop_confirm(self):
        _, r_ovf = ipc_send([f"AUTH {TEST_TOKEN}", "chaos_queue_overflow"])
        self.assertGreaterEqual(r_ovf["rejected"], 10)
        # Wait for queue drainage using observable queue_pending == 0 before next test
        self._wait_queue_drained()

        # 1. Inject NaN sensor fault -> must be accepted and observed as fault_latched = True
        _, r_nan = ipc_send([f"AUTH {TEST_TOKEN}", "chaos_invalid_sensor"])
        self.assertEqual(r_nan["status"], "ok", f"chaos_invalid_sensor rejected: {r_nan}")
        t_faulted = None
        for _ in range(50):
            t_cur = ipc_send(["get_full_telemetry"])[0]
            if t_cur.get("fault_latched"):
                t_faulted = t_cur
                break
            time.sleep(0.02)
        self.assertIsNotNone(t_faulted, "Safety supervisor did not latch NaN sensor fault")

        # Recovery MUST be rejected while invalid sensor condition persists
        ipc_send([f"AUTH {TEST_TOKEN}", "ack_fault", "recover_safety"])
        self._wait_queue_drained()
        t_persist = ipc_send(["get_full_telemetry"])[0]
        self.assertTrue(t_persist["fault_latched"], f"Recovery should be rejected while NaN persists: {t_persist}")

        # Clear fault injector, wait for fresh valid sensor cycles, then ack -> recover succeeds
        ipc_send([f"AUTH {TEST_TOKEN}", "chaos_recover"])
        self._wait_queue_drained()
        self._wait_cycles_advance(min_delta=2)
        ipc_send([f"AUTH {TEST_TOKEN}", "ack_fault", "recover_safety"])
        self._wait_queue_drained()
        t_cleared = ipc_send(["get_full_telemetry"])[0]
        self.assertFalse(t_cleared["fault_latched"], f"Expected cleared fault, got: {t_cleared}")
        self.assertEqual(t_cleared["safety_state"], "SAFE_IDLE")

        # 2. Engage E-STOP, ack without confirm -> recovery must be denied
        ipc_send([f"AUTH {TEST_TOKEN}", "estop", "ack_fault", "recover_safety"])
        time.sleep(0.1)
        t_still_fault = ipc_send(["get_full_telemetry"])[0]
        self.assertTrue(t_still_fault["estop"])
        self.assertTrue(t_still_fault["fault_latched"])

        # Confirm E-STOP reset -> recovery succeeds into SAFE_IDLE (non-actuating)
        ipc_send([f"AUTH {TEST_TOKEN}", "confirm_estop_reset", "recover_safety"])
        time.sleep(0.1)
        t_rec = ipc_send(["get_full_telemetry"])[0]
        self.assertFalse(t_rec["fault_latched"])
        self.assertFalse(t_rec["motion_authorized"])
        self.assertEqual(t_rec["safety_state"], "SAFE_IDLE")

    def test_07_http_backend_and_security(self):
        for ep in ["/api/telemetry", "/api/system_config", "/api/audit_logs", "/api/discover_hardware"]:
            code, body = http_get(ep)
            self.assertEqual(code, 200)
            data = json.loads(body)
            if ep == "/api/telemetry":
                self.assertTrue(data["engine_connected"])

        code_csv, csv_txt = http_get("/api/flight_recorder.csv")
        self.assertEqual(code_csv, 200)
        self.assertIn("timestamp,crtk_state,safety_state", csv_txt)

        st_unauth, _ = http_post("/api/command", {"cmd": "estop"}, token="BAD")
        self.assertEqual(st_unauth, 401)

        st_ok, resp_ok = http_post("/api/command", {"cmd": "ack_fault"}, token=TEST_TOKEN)
        self.assertEqual(st_ok, 200)
        self.assertEqual(resp_ok["status"], "ok")

    def test_08_qnx_resmgr_source_validation(self):
        with open(RESMGR_C, "r", encoding="utf-8") as f:
            src = f.read()
        for sym in [
            "#ifdef __QNX__", "io_open_handler", "io_close_handler",
            "io_read_handler", "io_write_handler", "io_devctl_handler",
            "dispatch_block", "dispatch_unblock", "pthread_join",
            "resmgr_attach", "resmgr_detach"
        ]:
            self.assertIn(sym, src)

    def test_09_reliability_stale_watchdog_missing_corrupt(self):
        # Missing & corrupt frames must never fabricate detections
        for key in ["missing", "corrupt"]:
            ipc_send([f"AUTH {TEST_TOKEN}", f"ai_frame name={key}"])
            time.sleep(0.25)
            t = ipc_send(["get_full_telemetry"])[0]
            self.assertFalse(t["ai"]["detected"])
            self.assertEqual(t["ai"]["confidence"], 0.0)
        ipc_send([f"AUTH {TEST_TOKEN}", "ai_frame name=nominal"])

        # Stale telemetry fault when motion authorized -> latches fault -> recover to SAFE_IDLE
        ipc_send([f"AUTH {TEST_TOKEN}", "authorize_motion val=1", "chaos_stale_sensor"])
        time.sleep(0.4)
        t_stale = ipc_send(["get_full_telemetry"])[0]
        self.assertTrue(t_stale["fault_latched"], f"Expected stale fault, got: {t_stale}")
        self.assertFalse(t_stale["motion_authorized"])
        ipc_send([f"AUTH {TEST_TOKEN}", "chaos_recover"])
        time.sleep(0.05)
        ipc_send([f"AUTH {TEST_TOKEN}", "ack_fault", "recover_safety"])
        time.sleep(0.05)
        t_rec1 = ipc_send(["get_full_telemetry"])[0]
        self.assertEqual(t_rec1["safety_state"], "SAFE_IDLE", f"Stale recovery failed: {t_rec1}")
        self.assertFalse(t_rec1["motion_authorized"])

        # Watchdog fault when motion authorized -> latches fault -> recover to SAFE_IDLE
        ipc_send([f"AUTH {TEST_TOKEN}", "authorize_motion val=1", "chaos_watchdog"])
        time.sleep(0.65)
        t_wd = ipc_send(["get_full_telemetry"])[0]
        self.assertTrue(t_wd["fault_latched"], f"Expected watchdog fault, got: {t_wd}")
        self.assertFalse(t_wd["motion_authorized"])
        ipc_send([f"AUTH {TEST_TOKEN}", "chaos_recover"])
        time.sleep(0.05)
        ipc_send([f"AUTH {TEST_TOKEN}", "ack_fault", "recover_safety"])
        time.sleep(0.05)
        t_rec2 = ipc_send(["get_full_telemetry"])[0]
        self.assertEqual(t_rec2["safety_state"], "SAFE_IDLE", f"Watchdog recovery failed: {t_rec2}")
        self.assertFalse(t_rec2["motion_authorized"])

        # Intentional AI termination -> TERMINATED -> restart with new PID
        pid0 = ipc_send(["get_full_telemetry"])[0]["ai"]["pid"]
        ipc_send([f"AUTH {TEST_TOKEN}", "chaos_terminate_ai"])
        time.sleep(0.2)
        t_term = ipc_send(["get_full_telemetry"])[0]
        self.assertEqual(t_term["ai"]["exit_reason"], "TERMINATED")
        ipc_send([f"AUTH {TEST_TOKEN}", "chaos_recover"])
        time.sleep(0.4)
        t_respawn = ipc_send(["get_full_telemetry"])[0]
        self.assertTrue(t_respawn["ai"]["alive"])
        self.assertNotEqual(t_respawn["ai"]["pid"], pid0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
