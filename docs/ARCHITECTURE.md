# NeuroSurg-RT 2.4: System Architecture

## 1. Overview
**NeuroSurg-RT 2.4** is a modular robotic safety and control **research and engineering validation platform** with a QNX SDP 8.0 target design and a Windows host development/testing workflow.

- **Measured on Windows Host:** Periodic control loop timing (`WINDOWS_HOST_BEST_EFFORT`), lock-free seqlock snapshots, safety supervisor state transitions, IPC/HTTP security enforcement, and child-process crash/recovery.
- **Simulated:** 7-DOF Software Plant Model (`SIMULATED` joint dynamics, noise, communication delay, E-STOP braking, and fault injection).
- **QNX-Target-Ready (Unverified):** `#ifdef __QNX__` `SCHED_FIFO` + `clock_nanosleep(TIMER_ABSTIME)` scheduling, `/dev/safe_actuator` resource manager (`resmgr_attach`, `io_open`, `io_read`, `io_write`, `io_devctl`, `dispatch_unblock` + `pthread_join` shutdown), and POSIX `waitpid(WNOHANG)` worker supervision. Not compiled or executed on QNX SDP 8.0.
- **Unavailable:** Physical surgical robotic arms and live endoscopic camera hardware.

---

## 2. Concurrency & Memory-Model Architecture

```
+-------------------+     lock-free SPSC/MPSC ring      +------------------------+
| IPC / ResMgr /    | --------------------------------> | RT Control Thread      |
| Chaos Producers   |     (zero mutexes in RT loop)     | (Owns Safety + HAL)    |
+-------------------+                                   +-----------+------------+
                                                                    |
+-------------------+     C11 seqlock ai_mailbox_t                  | C11 seqlock
| AI Worker Process | ----------------------------------------------+ telemetry_snapshot
| (ai_vision_worker)|     (waitpid/GetExitCodeProcess)              v
+-------------------+                                   +------------------------+
                                                        | IPC / HTTP / ResMgr    |
                                                        | Snapshot Readers       |
                                                        +------------------------+
```

1. **Zero Mutexes in Control Cycle:** `rt_loop_thread` drains `g_cmd_ring` as a single consumer using `atomic_load_explicit(..., memory_order_acquire)` and `atomic_store_explicit(..., memory_order_release)`.
2. **C11 Seqlock Snapshots:** `state_table.c` implements per-slot seqlocks (`atomic_uint seq`) and a global `telemetry_snapshot_publish()` / `telemetry_snapshot_read()` seqlock so readers never observe torn telemetry.
3. **Independent Safety Supervisor:** `safety_supervisor.c` defaults to `CRTK_STATE_DISABLED` / `SAFETY_STATE_SAFE_IDLE` (`motion_authorized = false`). Controlled recovery requires fault acknowledgement, physical E-STOP reset confirmation, fresh sensors, healthy HAL comm, and cleared physical invariants, and never auto-authorizes motion.

---

## 3. Security Model
- **Loopback-Only Binding:** Both TCP IPC (`127.0.0.1:9876`) and HTTP monitor (`127.0.0.1:8080`) bind strictly to loopback.
- **Configured Secret:** Privileged control requires `NEUROSURG_CONTROL_TOKEN` (>= 16 chars). No hardcoded default production token exists; if unset, privileged control is disabled (`503`).
- **Framing & Bounds:** Newline-framed TCP parser handles partial reads/writes, 512-byte line limits (`413`), sliding-window rate limits (`429`), replay sequence checks (`409`), and `IPC_MAX_CLIENTS = 16` (`503`).
