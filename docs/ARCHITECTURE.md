# NeuroSurg-RT: Fault-Tolerant Surgical & Cobot Safety Engine on QNX SDP 8.0

## 1. Executive Summary
**NeuroSurg-RT** is a safety-critical robotic actuation and supervisory system designed for microsurgical assistance and collaborative robotics (cobots). Built natively on **QNX SDP 8.0**, it demonstrates how a modern microkernel architecture enables the safe convergence of **Edge AI Computer Vision** and **Sub-Millisecond Deterministic Kinematics**.

Unlike monolithic kernels (such as standard Linux or RT-PREEMPT) where driver faults, memory fragmentation, or runaway AI workloads can trigger priority inversion and kernel panics, **NeuroSurg-RT** guarantees:
1. **Sub-15 Microsecond Jitter:** Strict 1,000 Hz (1 ms) kinematic control loop determinism under heavy multi-core load.
2. **Zero-Downtime Crash Containment:** The Edge AI Vision process can experience complete segmentation faults, memory exhaustion, or infinite CPU loops without causing a single missed cycle in the actuator safety controller.
3. **Hardware-Enforced Resource Partitioning:** Using QNX's Adaptive Partitioning Scheduler (APS), safety-critical loops maintain a guaranteed CPU budget regardless of system stress.

---

## 2. System Architecture

```
                                  +-----------------------------------------------+
                                  |            Cloud / Supervisory Layer          |
                                  |     Google Gemini Multimodal Clinical Audit   |
                                  +-----------------------▲-----------------------+
                                                          │ HTTPS / REST (Asynchronous)
══════════════════════════════════════════════════════════╪═══════════════════════════════════════════════════════════
                                        QNX SDP 8.0 USER-SPACE PROCESSES
                                                          │
  +-------------------------------------+                 │                 +-------------------------------------+
  |   NON-CRITICAL AI & SENSING         |                 │                 |      SAFETY-CRITICAL REAL-TIME      |
  |   (Priority: 10, Sandboxed)         |                 │                 |      (Priority: 63, Hard RT)        |
  |                                     |                 │                 |                                     |
  |  • ai_sentinel                      |                 ▼                 |  • rt_controller                    |
  |    - Computer Vision / Workspace    |         [QNX IPC Pulses]          |    - 1000 Hz Kinematic Loop         |
  |      Intrusion Monitoring           | ──(Non-blocking Alerts)─────────► |    - Cycle-accurate Jitter Engine   |
  |    - Boundary Violation Detection   |   (Pulse Code: _PULSE_CODE_MINAVAIL)  - Dynamic Impedance Damping     |
  |                                     |                                   |                                     |
  |  • chaos_injector                   |                                   |  • resmgr_actuator                  |
  |    - Simulates SIGSEGV, CPU Hogs,   |                                   |    - Custom QNX Resource Manager    |
  |      Memory Leaks, Buffer Overflows |                                   |    - Exposes /dev/safe_actuator     |
  +-------------------------------------+                                   +------------------┬------------------+
                                                                                               │
                                                                                               ▼
                                                                            +-------------------------------------+
                                                                            |  Adaptive Partitioning Scheduler    |
                                                                            |  (APS) & Watchdog Pulse Heartbeat   |
                                                                            +------------------┬------------------+
══════════════════════════════════════════════════════════════════════════════════════════════╪═══════════════════════
                                           QNX 8.0 MICROKERNEL (procnto-smp)                   │
                                                                                               ▼
                                                                                   [Physical or QEMU Target]
                                                                                   (Raspberry Pi 5 / x86_64)
```

---

## 3. Core Software Modules

### Module 1: Custom QNX Resource Manager (`/dev/safe_actuator`)
* Uses QNX `resmgr_attach()` and dispatch loops.
* Implements standard POSIX file operations:
  * `read()`: Streams instantaneous kinematic telemetry (X/Y/Z position, velocity, joint torque, jitter, safety status).
  * `write()`: Accepts safety parameters, virtual boundary boundaries, and control targets.
* Manages synchronous and asynchronous QNX pulse channels for fault signaling.

### Module 2: Hard Real-Time Actuator Controller (`rt_controller.c`)
* High-priority real-time process (Priority 63).
* Driven by a POSIX periodic timer (`timer_create`) using `SIGEV_PULSE` at 1 kHz (1,000 µs interval).
* Computes dynamic impedance control:
  * **Normal State:** Smooth trajectory following.
  * **Proximity Warning:** Virtual repulsion force field.
  * **Safety Lock / Damped State:** Instant mechanical damping upon obstacle collision or loss of vision heartbeat.
* Cycle-accurate jitter measurement via `ClockCycles()` to generate empirical latency statistics (Min, Max, Avg, Standard Deviation).

### Module 3: Edge AI Vision Sentinel (`ai_sentinel.c`)
* Runs in user-space at unprivileged priority (Priority 10).
* Processes incoming visual frames (tracking surgical tools, patient tissue margins, or surgeon's hands).
* Transmits non-blocking QNX pulses (`MsgSendPulse`) to notify the actuator controller of zone violations without blocking either thread.

### Module 4: Chaos Fault-Injection Suite (`chaos_injector.c`)
* Evaluates system robustness by subjecting the AI process to:
  1. Instant crash (`raise(SIGSEGV)` or illegal memory access).
  2. CPU starvation (runaway `while(1)` threads consuming 100% of an assigned core).
  3. Memory leaks (unbounded allocations testing OOM handling).
* Proves that the microkernel completely insulates `/dev/safe_actuator` and the 1 kHz control loop from degradation.

### Module 5: Supervisory AI & Audit Trail Agent (`gemini_auditor.py`)
* Asynchronously consumes telemetry snapshots and safety triggers.
* Integrates with the Google Gemini REST API to produce clinical safety audits, incident post-mortems, and regulatory compliance logs.

### Module 6: Interactive Telemetry & 3D Kinematics Dashboard
* Modern browser-based control cockpit featuring:
  * Real-time 3D visualization of the surgical manipulator.
  * Real-time 1,000 Hz latency oscillogram and jitter histogram.
  * Interactive Chaos Buttons ("Crash Vision AI", "Trigger 100% CPU Load", "Violate Safety Boundary").
  * QNX vs. Linux comparative benchmark metrics.
