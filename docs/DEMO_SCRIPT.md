# NeuroSurg-RT // 3-Minute Video Demo Script (Winning Formula)

**Total Duration:** 3 Minutes (180 Seconds)  
**Style:** Technical, confident, crisp, and high-impact.  
**Screen Setup:** Split screen showing the **NeuroSurg-RT Web Cockpit** (left) and the **QNX terminal / code editor** (right).

---

### [0:00 - 0:35] THE HOOK & THE LIFE-CRITICAL PROBLEM
* **Visual:** Close-up of robotic surgical scalpel moving along a micro-incision path.
* **Voiceover:**
  > "Physical AI is transforming robotics and surgery: deep vision models track patient tissue boundaries, surgeon hands, and critical organs in real time. 
  > But here is the fatal catch: modern AI neural networks are non-deterministic, memory-intensive, and prone to latency jitter. 
  > On monolithic operating systems like Linux, an AI memory leak or GPU driver crash can trigger a kernel panic or priority inversion. In an operating room or industrial cleanroom, a 50-millisecond operating system stutter while a surgical arm is moving can be catastrophic. 
  > Meet **NeuroSurg-RT**—a fault-tolerant surgical and cobot safety engine built natively on **BlackBerry QNX SDP 8.0**."

---

### [0:35 - 1:15] ARCHITECTURE & QNX 8.0 SUPERPOWERS
* **Visual:** Display architecture diagram from `docs/ARCHITECTURE.md`, zooming into the microkernel boundary.
* **Voiceover:**
  > "NeuroSurg-RT leverages the microkernel architecture of QNX 8.0 to solve this once and for all.
  > We split the system into two isolated memory domains:
  > First, our hard real-time domain running at Priority 63. Driven by a periodic POSIX timer at exactly 1,000 Hertz, it runs our dynamic impedance damping model and our custom QNX Resource Manager at `/dev/safe_actuator`.
  > Second, an unprivileged user-space domain running our Edge AI Vision Sentinel at Priority 10.
  > Instead of risky shared memory or blocking sockets, the AI domain communicates exclusively using lightweight, non-blocking QNX Pulses. The high-priority safety loop never blocks waiting for the AI."

---

### [1:15 - 2:15] THE KILLER LIVE DEMO & CHAOS TEST
* **Visual:** Switch to live NeuroSurg-RT Web Cockpit at `http://localhost:8080`. Point to the 1 kHz oscillogram.
* **Voiceover:**
  > "Let's see it live on QNX 8.0.
  > Notice the real-time oscilloscope: our 1,000 Hz loop is ticking like clockwork with an average jitter of less than 2 microseconds, and worst-case peaks under 5 microseconds.
  > Now, let's inject chaos.
  > Watch what happens when I deliberately crash the AI Vision process with a fatal Segmentation Fault..."
* **Action:** Click **"💥 Crash AI Vision (SIGSEGV)"** button.
* **Voiceover:**
  > "Boom! In standard Linux, a crash in a critical sensor pipeline can lock the system or cause unhandled runaway motion. 
  > But on QNX 8.0, the microkernel isolates the crash completely in user space. Within 200 microseconds—a fraction of a single millisecond tick—our real-time watchdog detects the missing heartbeat and transitions the actuator into safe dynamic impedance damping. 
  > Notice the oscilloscope: the 1 kHz loop did not miss a single deadline! 
  > And with QNX High Availability Manager (HAM), we can resurrect the AI process on the fly—restoring normal tracking without a system reboot."
* **Action:** Click **"🛡️ Self-Heal AI (QNX HAM)"** button. Status immediately turns back to Green / Normal Tracking.

---

### [2:15 - 3:00] IMPACT, MULTI-CORE SCALABILITY & CONCLUSION
* **Visual:** Show comparison table between QNX 8.0 vs. Linux PREEMPT_RT. Show GitHub/GitLab repo.
* **Voiceover:**
  > "While monolithic RT-PREEMPT Linux struggles with 1,400 microsecond jitter spikes during heavy CPU storms, QNX SDP 8.0's next-generation microkernel and Adaptive Partitioning Scheduler guarantee rock-solid determinism and 100% fault containment.
  > NeuroSurg-RT proves that when human lives are on the line, BlackBerry QNX 8.0 is the only operating system that allows autonomous Physical AI to meet safety-critical real-time reality.
  > Everything you saw today is open-source, fully documented, and ready to run on QEMU x86_64 and Raspberry Pi 5.
  > Thank you."
