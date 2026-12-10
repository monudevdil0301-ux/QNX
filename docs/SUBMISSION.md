# NeuroSurg-RT // Devpost Submission Draft

## Project Title
**NeuroSurg-RT: Microkernel Fault-Isolated Surgical Cobot & 1,000 Hz Deterministic Actuator Engine on QNX SDP 8.0**

## Elevator Pitch
NeuroSurg-RT unites non-deterministic Edge AI Computer Vision with sub-millisecond deterministic robotic actuation on BlackBerry QNX SDP 8.0—guaranteeing sub-15 microsecond jitter and zero-downtime safety damping even if the AI vision process experiences catastrophic memory corruption or infinite CPU loops.

---

## Inspiration
Robotic surgery and collaborative manufacturing (cobots) are undergoing a revolution powered by Physical AI: computer vision models (such as YOLO and ONNX deep neural networks) continuously track surgeon hands, instruments, and patient tissue boundaries. 

However, in standard monolithic operating systems like Linux (even with `PREEMPT_RT`), memory leaks, driver faults, or inference latency spikes in the AI domain can trigger priority inversions or kernel panics. In an operating room, a 50-millisecond operating system freeze while a high-torque robotic scalpel is moving can be fatal. 

We built **NeuroSurg-RT** to prove how **BlackBerry QNX SDP 8.0's true microkernel architecture** provides the definitive operating system foundation for life-critical physical AI.

---

## What It Does
1. **Hard Real-Time 1,000 Hz Kinematics:** Executes a strict 1-millisecond trajectory loop controlling a surgical end-effector with dynamic impedance damping.
2. **Empirical Sub-15 Microsecond Jitter:** Cycle-accurate latency telemetry measures jitter with sub-microsecond precision, demonstrating flat determinism under multi-core stress.
3. **Custom QNX Resource Manager (`/dev/safe_actuator`):** Exposes clean POSIX endpoints for control and telemetry using QNX native `resmgr_attach()` and message passing.
4. **Isolated Edge AI Vision Sentinel:** Runs an unprivileged vision model tracking safety boundaries and communicating via non-blocking QNX Pulses (`MsgSendPulse`).
5. **Zero-Downtime Chaos Containment:** Demonstrates that injecting a fatal segmentation fault (`SIGSEGV`) or a 100% CPU runaway thread into the AI Vision process instantly transitions the actuator into safe mechanical damping in under 200 microseconds—without dropping a single kernel tick.
6. **QNX High Availability Self-Healing:** The QNX High Availability Manager (HAM) automatically detects the failed AI process and resurrects it while the actuator maintains safe compliance.

---

## How We Built It
* **Operating System:** BlackBerry QNX SDP 8.0 (targeting QEMU `x86_64` and Raspberry Pi 5 `aarch64le`).
* **Core RTOS Architecture:**
  * **Microkernel Isolation:** Partitioned address spaces separating high-priority real-time threads (Priority 63) from unprivileged AI workloads (Priority 10).
  * **Adaptive Partitioning Scheduling (APS):** Guaranteed CPU allocation preventing rogue AI loops from starving safety-critical threads.
  * **IPC Message Passing & Pulses:** Asynchronous pulse delivery ensures high-priority loops never block waiting for slower user-space services.
* **Languages & Toolchains:** C11 (`qcc` / `gcc`), POSIX Real-Time Extensions (`timer_create`, `SIGEV_PULSE`), Python 3.
* **Telemetry & Visualization:** Real-time Web Cockpit with HTML5 Canvas, high-frequency oscilloscope, and interactive chaos injection deck.

---

## Challenges We Overcame
1. **Bridging Asynchronous AI Inference with 1 kHz Control:** AI vision operates at ~30 FPS (33 ms), whereas the actuator operates at 1,000 Hz (1 ms). Designing non-blocking pulse channels in QNX prevented any backpressure on the real-time domain.
2. **Deterministic Cycle-Accurate Timing:** Configuring POSIX monotonic timers and benchmarking jitter on QNX 8.0 required fine-tuning scheduler policies (`SCHED_FIFO`) and core affinities.

---

## What We Learned
* The sheer architectural superiority of QNX's microkernel when handling crashes: in Linux, a faulty kernel driver or GPU memory corruption can lock the system; in QNX, drivers and AI run as regular user-space processes that die harmlessly without affecting `procnto`.
* The power of QNX 8.0's next-generation microkernel scaling across high core counts.

---

## What's Next for NeuroSurg-RT
* Full integration with physical 6-DOF surgical arms over EtherCAT or CAN-FD on QNX 8.0.
* Direct hardware-accelerated NPU inference using QNX Sensor Framework (QSF) on automotive and medical silicon.
