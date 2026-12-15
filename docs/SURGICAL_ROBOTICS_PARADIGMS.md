# NeuroSurg-RT 2.5: Surgical Robotics Design Influences

**NeuroSurg-RT 2.5** synthesizes architectural patterns from four open-source surgical and real-time robotics frameworks (`cisst`/dVRK, Raven-II, and `ros2_control`). This document separates **published third-party architecture patterns**, **theoretical QNX SDP 8.0 target design goals**, and **NeuroSurg-RT 2.5 Windows-host measurements**.

> **Benchmark & Verification Notice:** NeuroSurg-RT 2.5 has **not** been compiled with `qcc` or benchmarked on a live QNX SDP 8.0 target, nor has it been benchmarked side-by-side against dVRK, Raven-II, or `ros2_control` on identical hardware. No deterministic sub-15 µs QNX jitter figure is claimed as a measured result.

---

## 1. JHU-CISST (`jhu-cisst/cisst`)
### Architectural Pattern: Lock-Free State History (`mtsStateTable`)
* **Published Third-Party Pattern:** In `cisstMultiTask`, periodic components (`mtsTaskPeriodic`) avoid mutexes when sharing kinematic state with non-real-time threads (GUIs, loggers, bridges) by publishing into a circular history table (`mtsStateTable`).
* **NeuroSurg-RT 2.5 Implementation (`src/state_table.c`):**
  * Implements a 64-slot `qnx_state_table_t` circular history ring using a **C11 Exclusive-Slot Reservation Protocol** (`FREE = 0`, `SLOT_WRITING_BIT = 0x80000000u`, or active reader count `1..0x7FFFFFFF`).
  * The control thread reserves a `FREE` slot atomically without blocking; if all candidate slots are held by readers, the update is dropped rather than stalling the control loop.
  * **Status:** **Host-Tested (Windows)** via `tests/test_c_core.exe` (`test_multithreaded_exclusive_slot_stress`).

---

## 2. da Vinci Research Kit (`jhu-cisst/sawIntuitiveResearchKit` — dVRK)
### Architectural Pattern: CRTK Safety State Machine
* **Published Third-Party Pattern:** dVRK structures arm control around the **Collaborative Robotics Toolkit (CRTK)** finite state machine (`DISABLED`, `HOMING`, `ENABLED`, `PAUSED`, `FAULT`).
* **NeuroSurg-RT 2.5 Implementation (`src/safety_supervisor.c`, `src/resmgr_actuator.c`):**
  * Adopts CRTK operating states alongside an independent `safety_supervisor_t` that defaults to `CRTK_STATE_DISABLED` / `SAFETY_STATE_SAFE_IDLE` (`motion_authorized = false`).
  * Fault latching requires explicit acknowledgement, physical E-STOP reset confirmation, fresh sensor/AI telemetry, and healthy HAL communication before `safety_controlled_recovery()` transitions to `SAFE_IDLE` (never auto-authorizing motion).
  * **Status:** Safety state machine is **Host-Tested (Windows)**; QNX `/dev/safe_actuator` resource manager (`#ifdef __QNX__`) is **QNX-Target-Ready (Unverified)**.

---

## 3. UW Biorobotics RAVEN-II (`uw-biorobotics/raven2`)
### Architectural Pattern: Safety Interlock & Timing Budget
* **Published Third-Party Pattern:** Raven-II runs a 1,000 Hz sensor-actuator loop with watchdog monitoring, torque/limit checks, and fail-safe braking.
* **NeuroSurg-RT 2.5 Design Target vs. Measured Behavior:**
  * **Theoretical QNX Target Design (Unverified):** `#ifdef __QNX__` uses `SCHED_FIFO` and `clock_nanosleep(TIMER_ABSTIME)` for periodic scheduling on QNX SDP 8.0. Adaptive Partitioning Scheduler (APS) is **not** configured or verified in this codebase, and APS does not eliminate scheduling jitter entirely on any OS.
  * **Measured Windows Host Behavior (`WINDOWS_HOST_BEST_EFFORT`):** On Windows (`CreateWaitableTimerExW` + `THREAD_PRIORITY_TIME_CRITICAL`), the control loop measures actual execution time and wakeup jitter in `system_telemetry_t`, including under separate-process CPU stress (`scripts/cpu_stress_worker.py`). Windows host scheduling is best-effort and **not** hard real-time.

---

## 4. `ros2_control` & SOEM (`OpenEtherCATsociety/SOEM`)
### Architectural Pattern: `read() -> update() -> write()` & Zero Heap Allocation
* **Published Third-Party Pattern:** `ros2_control` enforces a `read() -> update() -> write()` cycle and avoids dynamic heap allocation in the real-time path.
* **NeuroSurg-RT 2.5 Implementation (`src/rt_controller.c`, `src/hal_robot.c`):**
  * Uses statically allocated state tables, snapshot pools, and a bounded lock-free command ring (`g_cmd_ring`) in the control loop.
  * Hardware I/O is currently backed by a **SIMULATED** 7-DOF software plant model (`src/hal_robot.c`); no physical EtherCAT or surgical hardware is connected.

---

## 5. Summary Matrix (Without Unverified Benchmarks)

| Aspect | Third-Party Reference Pattern | NeuroSurg-RT 2.5 Implementation | Verification Status |
| :--- | :--- | :--- | :--- |
| **State Sharing** | `cisst` `mtsStateTable` | 64-slot `qnx_state_table_t` (C11 exclusive-slot reservation) | **Host-Tested (Windows)** |
| **Safety Lifecycle** | CRTK (`DISABLED`/`ENABLED`/`FAULT`) | CRTK + independent `safety_supervisor` + E-STOP reset confirm | **Host-Tested (Windows)** |
| **Control Loop** | Periodic `read -> update -> write` | `rt_loop_thread` (zero mutexes, bounded command ring) | **Host-Tested (Windows Best-Effort)** |
| **Plant / Actuators** | Physical robots (dVRK / Raven-II) | 7-DOF Software Plant Model (`SIMULATED`) | **SIMULATED** |
| **QNX ResMgr & APS** | QNX microkernel IPC / APS theory | `#ifdef __QNX__` `/dev/safe_actuator` (`resmgr_attach`); no APS config | **QNX-Target-Ready (Unverified)** |
