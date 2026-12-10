# NeuroSurg-RT 2.4: Surgical Robotics Safety & Control Research Platform

**NeuroSurg-RT 2.4** is a modular, real-time robotic safety and control **research and engineering validation platform** designed with a QNX SDP 8.0 target architecture and a Windows host development/testing workflow.

> **Research Notice:** NeuroSurg-RT is **not certified for clinical use** (no IEC 62304, ISO 14971, SIL-3, or regulatory approval is claimed). The system defaults to a **non-actuating research mode** (`CRTK_STATE_DISABLED`, `motion_authorized = false`).

---

## Verification & Environment Separation

| Component / Capability | Status | Notes |
| :--- | :--- | :--- |
| **Independent Safety Supervisor** (`src/safety_supervisor.c`) | **Host-Tested (Windows)** | E-STOP, fault latching, explicit ack, controlled recovery, joint/vel/torque/workspace limits, watchdog, stale telemetry detection |
| **7-DOF Kinematics & RCM** (`src/rcm_kinematics.c`) | **Host-Tested (Windows)** | Geometric point-to-line RCM deviation, singularity handling, joint limits, tendon coupling |
| **Periodic Control Loop** (`src/rt_controller.c`) | **Host-Tested (Windows Best-Effort)** | Configurable 100–2000 Hz, bounded command queue, exec-time & jitter measurement. Windows scheduling is **not** hard real-time |
| **7-DOF Software Plant HAL** (`src/hal_robot.c`) | **SIMULATED (Host-Tested)** | First-order actuator model, noise, delays, E-STOP braking, sensor fault injection |
| **Physical Robot Arms** | **UNAVAILABLE** | No physical robot attached; stub reports `UNAVAILABLE` |
| **Modular AI Perception** (`scripts/ai_vision_worker.py`) | **Host-Tested (Test Images)** | Real Pillow/NumPy RGB segmentation on labelled test images (`test_data/`). No live camera connected |
| **Process Crash & Recovery** (`src/chaos_injector.c`) | **Host-Tested (Windows)** | Spawns/terminates/respawns real OS child worker process and verifies new PID |
| **Hardened IPC & HTTP** (`src/ipc_server.c`, `dashboard/server.py`) | **Host-Tested (Windows)** | `127.0.0.1` binding, `AUTH <token>` / `X-Auth-Token`, 512B limit, rate limiting, replay `seq` check, audit log |
| **QNX 8.0 Resource Manager** (`src/resmgr_actuator.c`) | **QNX-Target-Ready (UNVERIFIED)** | Complete `#ifdef __QNX__` open/close/read/write/devctl/dispatch implementation; not executed on QNX SDP 8.0 |

---

## Quick Start (Windows Host Workflow)

### Prerequisites
- MinGW `gcc` (C11) on `PATH`
- Python 3 with `numpy` and `Pillow` (`PIL`)

### Build
```powershell
cd src
gcc -O2 -Wall -Wextra -std=c11 -D_GNU_SOURCE main.c resmgr_actuator.c rt_controller.c ai_sentinel.c chaos_injector.c rcm_kinematics.c safety_filters.c safety_supervisor.c cia402.c state_table.c ipc_server.c hal_robot.c -lwinmm -lws2_32 -lpthread -lm -o neurosurg_rt.exe
```

### Run Automated Tests
```powershell
# 1. C Core Unit & Exclusive-Slot Stress Tests (6 tests, MinGW GCC on Windows Host)
gcc -O2 -Wall -Wextra -std=c11 tests/test_c_core.c src/rcm_kinematics.c src/safety_filters.c src/safety_supervisor.c src/hal_robot.c src/state_table.c -lpthread -lm -o tests/test_c_core.exe
.\tests\test_c_core.exe

# 2. Full Integration, Security, AI & Reliability Suite (9 tests, Python 3 on Windows Host)
py tests/test_suite.py
```

### Run Platform & Engineering Monitor
```powershell
# Configure a secure control token (>= 16 characters); if omitted, privileged control stays disabled (503)
$env:NEUROSURG_CONTROL_TOKEN = "<your-16+-char-secret-token>"

# Terminal 1 (from repo root)
.\src\neurosurg_rt.exe

# Terminal 2
py .\dashboard\server.py
```
Open `http://127.0.0.1:8080` in your browser and enter your configured `NEUROSURG_CONTROL_TOKEN` under **11. System Configuration** to authorize control commands.

---

## Known Limitations
1. **QNX Runtime Unverified:** QNX SDP 8.0 (`qcc`, `SCHED_FIFO`, `clock_nanosleep(TIMER_ABSTIME)`, `/dev/safe_actuator` `resmgr`) has been prepared by source inspection and conditional compilation, not executed on a live QNX target.
2. **Windows Host Timing:** Windows `CreateWaitableTimerExW` + `THREAD_PRIORITY_TIME_CRITICAL` is best-effort host scheduling, not deterministic hard real-time.
3. **No Physical Hardware:** All robot motion and forces come from the `SIMULATED` 7-DOF software plant model.
4. **Test-Image Perception:** AI perception runs on static labelled test images (`test_data/*.png`) rather than a live endoscopic camera feed.
