# NeuroSurg-RT 2.5: System Architecture

## 1. Overview
**NeuroSurg-RT 2.5** is a modular robotic safety and control **research and engineering validation platform** with a QNX SDP 8.0 target design and a Windows host development/testing workflow.

- **Host-Tested (Windows):** Periodic control loop timing (`WINDOWS_HOST_BEST_EFFORT`), C11 exclusive-slot reservation snapshots, safety supervisor state transitions, IPC/HTTP security enforcement, and child-process crash/recovery.
- **Simulated:** 7-DOF Software Plant Model (`SIMULATED` joint dynamics, noise, communication delay, E-STOP braking, and fault injection).
- **QNX-Target-Ready (Unverified):** `#ifdef __QNX__` `SCHED_FIFO` + `clock_nanosleep(TIMER_ABSTIME)` scheduling, `/dev/safe_actuator` resource manager (`resmgr_attach`, `io_open`, `io_read`, `io_write`, `io_devctl`, `dispatch_unblock` + `pthread_join` shutdown), and POSIX `waitpid(WNOHANG)` worker supervision. Not compiled with `qcc` or executed on QNX SDP 8.0.
- **Unavailable:** Physical surgical robotic arms and live endoscopic camera hardware.

---

## 2. Concurrency & Memory-Model Architecture

```
+-------------------+     lock-free SPSC/MPSC ring      +------------------------+
| IPC / ResMgr /    | --------------------------------> | RT Control Thread      |
| Chaos Producers   |     (zero mutexes in RT loop)     | (Owns Safety + HAL)    |
+-------------------+                                   +-----------+------------+
                                                                    |
+-------------------+   Exclusive-Slot Pool (8 slots)               | Exclusive-Slot Pools:
| AI Worker Process | ----------------------------------------------+ - telemetry_snapshot (32 slots)
| (ai_vision_worker)|   (waitpid / GetExitCodeProcess)              | - qnx_state_table_t (64 slots)
+-------------------+                                               v
                                                        +------------------------+
                                                        | IPC / HTTP / ResMgr    |
                                                        | Snapshot Readers       |
                                                        +------------------------+
```

1. **Zero Mutexes in Control Cycle:** `rt_loop_thread` drains `g_cmd_ring` as a single consumer using `atomic_load_explicit(..., memory_order_acquire)` and `atomic_store_explicit(..., memory_order_release)`.
2. **Exclusive-Slot Reservation Protocol (`src/state_table.c`, `src/state_table.h`):**
   All three shared snapshot structures—the 64-slot `qnx_state_table_t` history ring, the 32-slot `telemetry_snapshot` pool, and the 8-slot `ai_mailbox` pool—use a C11-memory-model-safe **Exclusive-Slot Reservation Protocol** rather than per-slot seqlocks:
   - **Slot Control States (`atomic_uint ctrl`):**
     - `0` (`FREE`): Slot is unowned and eligible for writer reservation.
     - `SLOT_WRITING_BIT` (`0x80000000u`): Exclusive writer ownership.
     - `1..0x7FFFFFFF` (`READING`): Active reader reference count.
   - **Atomic Writer Reservation:** The writer scans candidate slots and atomically transitions `FREE (0) -> WRITING (SLOT_WRITING_BIT)` using `atomic_compare_exchange_strong_explicit(..., memory_order_acq_rel, memory_order_relaxed)`. While holding `WRITING`, the writer updates `slot->gen` and payload disjointly, clears `ctrl` to `0` (`memory_order_release`), and publishes `(gen, idx)` to `head_ref` / `g_snap_pub_ref` / `g_ai_pub_ref` (`memory_order_release`).
   - **Dropped Publication:** If every non-published candidate slot is currently `WRITING` or has an active reader count `> 0`, the writer never blocks the RT path and drops the update (`state_table_advance_entry()` returns `false`; `telemetry_snapshot_publish()` and `ai_mailbox_publish()` return without modifying any reserved slot).
   - **Reader Reservation & Generation Validation:** Readers atomically increment `ctrl` (`c -> c + 1`) using `atomic_compare_exchange_weak_explicit` only when `SLOT_WRITING_BIT` is clear, verify `slot->gen == expected_gen` (and publication identity where required), copy the payload, and decrement `ctrl` via `atomic_fetch_sub_explicit(..., 1, memory_order_release)` on every execution path.
   - **Bounded Retries:** Readers use bounded retry loops (`32` attempts for `state_table_get_latest()` and `telemetry_snapshot_read()`, `16` for `ai_mailbox_read()`, `8` for `state_table_get_history()`) and return `false` if no consistent snapshot is available.
   - **Historical Read Anchoring (`state_table_get_history()`):** Historical reads capture `head_ref` at the beginning of each attempt, compute `expected_gen = cur_gen - tics_ago`, search the ring from the nominal offset (handling writer slot-skipping around pinned slots), reserve the candidate slot, validate `slot->gen == expected_gen` before and after copying, and release the reader reservation on all paths.
3. **Independent Safety Supervisor:** `safety_supervisor.c` defaults to `CRTK_STATE_DISABLED` / `SAFETY_STATE_SAFE_IDLE` (`motion_authorized = false`). Controlled recovery requires fault acknowledgement, physical E-STOP reset confirmation, fresh sensors, fresh AI telemetry (when clearing AI faults), healthy HAL comm, and cleared physical invariants, and never auto-authorizes motion.

---

## 3. Security Model
- **Loopback-Only Binding:** Both TCP IPC (`127.0.0.1:9876` or configured `NEUROSURG_IPC_PORT`) and HTTP monitor (`127.0.0.1:8080` or configured `NEUROSURG_HTTP_PORT`) bind strictly to loopback.
- **Configured Secret:** Privileged control requires `NEUROSURG_CONTROL_TOKEN` (>= 16 chars). No hardcoded default production token exists; if unset, privileged control is disabled (`503`).
- **Framing & Bounds:** Newline-framed TCP parser handles partial reads/writes, 512-byte line limits (`413`), sliding-window rate limits (`429`), replay sequence checks (`409`), and `IPC_MAX_CLIENTS = 16` (`503`).
