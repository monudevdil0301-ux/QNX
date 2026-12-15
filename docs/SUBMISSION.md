# NeuroSurg-RT 2.5 — Project Summary

## Overview
**NeuroSurg-RT** is a real-time robotic safety and control research platform designed for QNX SDP 8.0 portability and validated on a Windows host environment.

## Capability Classification
- **Host-Tested (Windows):**
  - Independent Safety Supervisor (E-STOP, fault latching, explicit acknowledgement, physical E-STOP reset confirmation, controlled recovery, joint/velocity/torque/workspace limits, watchdog, stale telemetry detection).
  - C11 exclusive-slot reservation telemetry snapshots and lock-free bounded command ring buffer (zero mutexes in control cycle).
  - True geometric RCM perpendicular deviation, singularity handling, and FK/IK roundtrip validation.
  - Isolated AI perception worker (`scripts/ai_vision_worker.py`) using a modular `DetectorModel` interface with `BASELINE_RGB_SEGMENTATION_V1` (labelled heuristic confidence), video-frame sequence support, and temporal tracking.
  - Real child-process supervision (`chaos_terminate_ai`, `chaos_crash_ai`, separate `cpu_stress_worker.py` process).
  - Hardened loopback IPC & HTTP server requiring configured `NEUROSURG_CONTROL_TOKEN`.
- **Simulated:** 7-DOF Software Plant Model (`SIMULATED`) with configurable noise, delay, mechanical limits, and E-STOP braking.
- **QNX-Target-Ready (Unverified):** `#ifdef __QNX__` resource manager (`/dev/safe_actuator`), `SCHED_FIFO` + `clock_nanosleep(TIMER_ABSTIME)`, and `waitpid(WNOHANG)` process supervision. Not built with `qcc` or run on QNX 8.0.
- **Unavailable:** Physical robotic arms and live camera feeds.
