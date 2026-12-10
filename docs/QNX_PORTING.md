# QNX SDP 8.0 Porting & Build Guide

NeuroSurg-RT isolates all QNX-specific kernel, scheduling, and resource-manager APIs behind `#ifdef __QNX__` while preserving a Windows host testing path.

## 1. QNX-Specific Implementations Ready in Source
- **`src/rt_controller.c`**:
  - Configures `SCHED_FIFO` priority `63` via `pthread_setschedparam()`.
  - Uses `clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next_ts, NULL)` for drift-free periodic wakeups.
  - Labels telemetry `timing_mode` as `QNX_SCHED_FIFO`.
- **`src/resmgr_actuator.c`**:
  - Attaches `/dev/safe_actuator` (`S_IFCHR | 0660`) via `dispatch_create()`, `resmgr_attach()`, and `dispatch_context_alloc()`.
  - Implements `io_open_handler`, `io_close_handler`, `io_read_handler`, `io_write_handler`, and `io_devctl_handler` (`DCMD_NEUROSURG_ESTOP`, `DCMD_NEUROSURG_GET_SAFETY`, `DCMD_NEUROSURG_ACK_FAULT`).
  - Runs `dispatch_block()` / `dispatch_handler()` in a dedicated thread with clean shutdown via `resmgr_detach()` and `dispatch_destroy()`.
- **`src/ai_sentinel.c`**:
  - Uses POSIX `fork()` + `execlp("python3", ...)` + `kill(pid, SIGKILL)` / `waitpid()` for isolated worker supervision on QNX/POSIX.

## 2. Building on a QNX SDP 8.0 Host
Source your QNX SDP 8.0 environment (`qnxsdp-env.sh`), then run:
```bash
cd src
make clean
make ARCH=x86_64   # or ARCH=aarch64le for ARM64 targets
```
The `Makefile` automatically detects `qcc` and links `-lsocket -lm`.

## 3. Verification Status
- **Source & API structure:** Verified by inspection and automated static checks (`test_08_qnx_resmgr_source_validation`).
- **Native QNX compilation & runtime execution:** **UNVERIFIED** (requires QNX SDP 8.0 toolchain/target, not present in this Windows environment).
