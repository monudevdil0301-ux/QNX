# NeuroSurg-RT 2.5 — Engineering Demo Script

1. **Start with Configured Token:**
   ```powershell
   $env:NEUROSURG_CONTROL_TOKEN = "DEMO-SECRET-TOKEN-123456"
   .\src\neurosurg_rt.exe
   # In a second terminal:
   $env:NEUROSURG_CONTROL_TOKEN = "DEMO-SECRET-TOKEN-123456"
   py .\dashboard\server.py
   ```
2. **Verify Non-Actuating Default:** Open `http://127.0.0.1:8080`. Confirm `CRTK: DISABLED`, `Safety: SAFE_IDLE`, `Motion Authorization: NON-ACTUATING`, and `Hardware Status: SIMULATED`.
3. **Authenticate & Exercise Safety Supervisor:** Enter `NEUROSURG_CONTROL_TOKEN` in Tab 11 (*System Configuration*), then trigger **Engage E-STOP**, **Acknowledge Fault**, **Confirm E-STOP Reset**, and **Controlled Recovery**.
4. **Test Modular AI Perception (Baseline RGB + Video Sequence):** In Tab 4 (*AI Perception*), switch between `Nominal Clear`, `Artery Intrusion`, `Video Sequence`, and `Blank/Corrupt` test inputs. Observe heuristic confidence and zero fabricated detections on corrupt/missing frames.
5. **Test Process Crash & Separate CPU Stress:** In Tab 7 (*Fault Injection*), trigger `Spontaneous AI Crash` and observe `exit_reason: CRASHED`, then `Respawn AI` to verify a new OS PID. Run `CPU Stress Process (3s)` and observe measured host RT timing.
6. **Run Automated Tests:** Execute `.\tests\test_c_core.exe` and `py .\tests\test_suite.py`.
