# NeuroSurg-RT 2.5 — Research & Engineering Validation Brief

**NeuroSurg-RT** is an open research and engineering validation platform for studying deterministic robotic control loops, independent safety supervision, process-isolated perception, and QNX SDP 8.0 portability.

## Scope & Limitations
- **Not a Clinical Product:** NeuroSurg-RT has **no** IEC 62304, ISO 14971, SIL-3, ASIL-D, FDA, or CE certification and must not be used for clinical procedures.
- **No Unverified Hardware Claims:** All actuator responses and forces are produced by the `SIMULATED` 7-DOF software plant model; physical robot hardware is `UNAVAILABLE`.
- **QNX Target Code:** QNX 8.0 resource manager (`/dev/safe_actuator`) and `SCHED_FIFO` scheduling are implemented under `#ifdef __QNX__` for future native validation with `qcc`.
