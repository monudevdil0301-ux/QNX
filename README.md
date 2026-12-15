# NeuroSurg-RT 2.5: Surgical Robotics Safety & Control Research Platform

**NeuroSurg-RT 2.5** is a modular, real-time robotic safety and control **research and engineering validation platform** designed with a QNX SDP 8.0 target architecture and a Windows host development/testing workflow.

> **Research Notice:** NeuroSurg-RT 2.5 is **not certified for clinical use** (no IEC 62304, ISO 14971, SIL-3, or regulatory approval is claimed). The system defaults to a **non-actuating research mode** (`CRTK_STATE_DISABLED`, `SAFETY_STATE_SAFE_IDLE`, `motion_authorized = false`).

---

## Verification & Environment Separation

| Component / Capability | Status | Notes |
| :--- | :--- | :--- |
| **Independent Safety Supervisor** (`src/safety_supervisor.c`) | **Windows-Tested** | E-STOP, fault latching, explicit ack, physical E-STOP reset confirm, controlled recovery, joint/vel/torque/workspace limits, watchdog, stale sensor/AI telemetry detection |
| **7-DOF Kinematics & RCM** (`src/rcm_kinematics.c`) | **Windows-Tested** | Geometric point-to-line RCM deviation, singularity handling, joint limits, tendon coupling |
| **Exclusive-Slot State Table** (`src/state_table.c`) | **Windows-Tested** | C11 atomic `FREE` / `WRITING` / `READING` slot reservation for 64-slot history, 32-slot telemetry, and 8-slot AI mailbox |
| **Periodic Control Loop** (`src/rt_controller.c`) | **Windows-Tested (Best-Effort)** | Configurable 100–2000 Hz, bounded command queue, exec-time & jitter measurement. Windows scheduling is **not** hard real-time |
| **7-DOF Software Plant HAL** (`src/hal_robot.c`) | **Simulated (Windows-Tested)** | First-order actuator model, noise, delays, E-STOP braking, sensor fault injection |
| **Modular AI Perception** (`scripts/ai_vision_worker.py`) | **Windows-Tested (Test Images)** | `BASELINE_RGB_SEGMENTATION_V1` (Pillow/NumPy) on labelled test images (`test_data/`) and video sequences. No live camera connected |
| **Process Crash & Recovery** (`src/chaos_injector.c`) | **Windows-Tested** | Spawns/terminates/respawns real OS child worker process and verifies new PID |
| **Hardened IPC & HTTP** (`src/ipc_server.c`, `dashboard/server.py`) | **Windows-Tested** | `127.0.0.1` binding, `AUTH <token>` / `X-Auth-Token`, 512B limit, rate limiting, replay `seq` check, audit log |
| **Linux GCC Build & Execution** | **Linux-Not-Tested (Host)** | POSIX code paths exist (`#ifndef _WIN32`), not compiled or run on this Windows host |
| **QNX 8.0 Resource Manager** (`src/resmgr_actuator.c`) | **QNX-Unverified** | `#ifdef __QNX__` `/dev/safe_actuator` (`resmgr_attach`, `io_open`, `io_read`, `io_write`, `io_devctl`, `dispatch_unblock` + `pthread_join`); not built with `qcc` or executed on QNX SDP 8.0 |
| **Physical Robot Arms & Live Camera** | **Unavailable** | No physical robot or endoscopic camera attached (`hardware_status: SIMULATED`) |

---

## Reproducibility Guide (Windows Host)

### 1. Prerequisites & Python Dependencies
- **C Compiler:** MinGW-w64 `gcc` supporting C11 (`-std=c11`) and `pthreads` on `PATH`
- **Python:** Python 3.10+ (`py`)
- **Required Python Packages:**
  ```powershell
  py -m pip install numpy pillow
  ```

### 2. Environment Variables
| Variable | Required? | Default | Purpose |
| :--- | :--- | :--- | :--- |
| `NEUROSURG_CONTROL_TOKEN` | **Required for privileged control** | *(unset)* | Shared secret (`>= 16` chars). If unset, privileged control commands are disabled (`503`). Set automatically by `tests/test_suite.py` for isolated test runs. |
| `NEUROSURG_IPC_PORT` | Optional | `9876` | Loopback TCP IPC port (`127.0.0.1`). |
| `NEUROSURG_HTTP_PORT` | Optional | `8080` | Loopback HTTP monitor port (`127.0.0.1`). |
| `NEUROSURG_HTTP_STARTUP_TIMEOUT` | Optional | `5.0` | Seconds `tests/test_suite.py` waits for `dashboard/server.py` to answer `/api/system_config`. |

### 3. Exact Build Commands
Run from the repository root (`neurosurg-qnx/`):
```powershell
# Build C real-time/control engine
gcc -O2 -Wall -Wextra -std=c11 -D_GNU_SOURCE `
  src/main.c src/resmgr_actuator.c src/rt_controller.c src/ai_sentinel.c `
  src/chaos_injector.c src/rcm_kinematics.c src/safety_filters.c `
  src/safety_supervisor.c src/cia402.c src/state_table.c `
  src/ipc_server.c src/hal_robot.c `
  -lwinmm -lws2_32 -lpthread -lm -o src/neurosurg_rt.exe

# Build C unit & multithreaded stress test binary
gcc -O2 -Wall -Wextra -std=c11 `
  tests/test_c_core.c src/rcm_kinematics.c src/safety_filters.c `
  src/safety_supervisor.c src/hal_robot.c src/state_table.c `
  -lpthread -lm -o tests/test_c_core.exe
```

### 4. Exact Test & Syntax Check Commands
```powershell
# 1. C Core Unit & Exclusive-Slot Stress Tests (6 tests)
.\tests\test_c_core.exe

# 2. Python Syntax Checks
py -m py_compile dashboard/server.py scripts/ai_vision_worker.py scripts/cpu_stress_worker.py tests/test_suite.py

# 3. Python Integration, Security, AI & Reliability Suite (9 tests)
py tests/test_suite.py
```

### 5. Expected Simulated Hardware Behavior & Interpreting Results
- **Startup State:** `neurosurg_rt.exe` starts in `CRTK_STATE_DISABLED` and `SAFETY_STATE_SAFE_IDLE` with `motion_authorized = false` and `hardware_status = "SIMULATED"`. Actuation requires explicit authentication (`NEUROSURG_CONTROL_TOKEN`), fault clearance, and explicit authorization.
- **Interpreting `tests/test_c_core.exe`:** Prints `ALL 6 C CORE & STRESS TESTS PASSED` and exits `0`. Covers RCM geometry/singularity, safety recovery rejection, HAL simulation, exclusive-slot concurrent stress + pinned-slot wrap-around, and safety filter invariants.
- **Interpreting `tests/test_suite.py`:** Automatically selects free isolated loopback ports if `9876`/`8080` are occupied, verifies `/api/system_config`, runs `test_01` through `test_09` (covering non-actuating default, security rejection/framing, AI worker baseline/corrupt frames, child-process crash/respawn PID change, separate CPU stress measurement, fault injection + queue-drain isolation + E-STOP reset confirm, HTTP backend auth, and QNX source inspection), and prints `Ran 9 tests ... OK` (`exit 0`).

---

## Run Platform & Engineering Monitor Manually
```powershell
# Configure a secure control token (>= 16 characters)
$env:NEUROSURG_CONTROL_TOKEN = "<your-16+-char-secret-token>"

# Terminal 1 (from repo root)
.\src\neurosurg_rt.exe

# Terminal 2 (from repo root)
py .\dashboard\server.py
```
Open `http://127.0.0.1:8080` in your browser and enter your configured `NEUROSURG_CONTROL_TOKEN` under **11. System Configuration** to authorize control commands.

---

## Known Limitations
1. **QNX Runtime Unverified:** QNX SDP 8.0 (`qcc`, `SCHED_FIFO`, `clock_nanosleep(TIMER_ABSTIME)`, `/dev/safe_actuator` `resmgr`) has been prepared by source inspection and conditional compilation (`#ifdef __QNX__`), not compiled with `qcc` or executed on a live QNX target.
2. **Windows Host Timing:** Windows `CreateWaitableTimerExW` + `THREAD_PRIORITY_TIME_CRITICAL` is best-effort host scheduling, not deterministic hard real-time.
3. **No Physical Hardware:** All robot motion and forces come from the `SIMULATED` 7-DOF software plant model.
4. **Test-Image Perception:** AI perception runs on static labelled test images (`test_data/*.png`) and synthetic video sequences rather than a live endoscopic camera feed.
