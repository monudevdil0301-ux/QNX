/**
 * @file main.c
 * @brief Entry point for NeuroSurg-RT surgical cobot safety controller on QNX 8.0.
 * Implements CRTK state transitions, 1 kHz real-time lifecycle, and IPC server.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <pthread.h>
#include <unistd.h>
#include "common.h"
#include "ipc_server.h"

#ifdef _WIN32
#include <conio.h>
#else
#include <sys/select.h>
#endif

/* External functions from modules */
int start_resource_manager(void);
void* rt_loop_thread(void* arg);
void* ai_sentinel_thread(void* arg);
void trigger_chaos_segfault(void);
void trigger_chaos_cpu_storm(void);
void trigger_chaos_recover(void);

extern system_telemetry_t g_telemetry;

static void print_banner(void) {
    printf("====================================================================\n");
    printf("      NeuroSurg-RT : QNX SDP 8.0 Surgical Cobot Safety Engine       \n");
    printf("      RCM Kinematics, Cable Coupling & 1 kHz cisst Lock-Free Tables \n");
    printf("====================================================================\n");
    printf("  Microkernel OS  : BlackBerry QNX SDP 8.0 / QEMU x86_64 / ARM64    \n");
    printf("  State Machine   : CRTK Standard (DISABLED/HOMING/ENABLED/FAULT)   \n");
    printf("  Resource Manager: /dev/safe_actuator (POSIX resmgr)                \n");
    printf("  Real-Time Loop  : 1,000 Hz, Priority 63 (SCHED_FIFO, Zero Alloc)  \n");
    printf("  CRTK TCP Socket : Port %d (dvrk_python & raven2 compatible)       \n", IPC_SERVER_PORT);
    printf("====================================================================\n\n");
}

int main(int argc, char* argv[]) {
    (void)argc;
    (void)argv;

    print_banner();

    /* 1. Initialize Resource Manager */
    if (start_resource_manager() != 0) {
        fprintf(stderr, "Failed to start Resource Manager!\n");
        return 1;
    }

    /* 2. Start TCP IPC Server for Python CRTK & ROS 2 connections */
    if (start_ipc_server() != 0) {
        fprintf(stderr, "Failed to start IPC Server!\n");
        return 1;
    }

    /* 3. Start Hard Real-Time 1 kHz Controller */
    pthread_t rt_tid;
    if (pthread_create(&rt_tid, NULL, rt_loop_thread, NULL) != 0) {
        perror("Failed to create RT thread");
        return 1;
    }

    /* 4. Start Isolated Edge AI Vision Sentinel */
    pthread_t ai_tid;
    if (pthread_create(&ai_tid, NULL, ai_sentinel_thread, NULL) != 0) {
        perror("Failed to create AI thread");
        return 1;
    }

    /* 5. Interactive CLI & Status Monitor */
    printf("\n[System Ready] Commands:\n");
    printf("  'e' -> CRTK Enable (enable motion)\n");
    printf("  'p' -> CRTK Pause (hold position)\n");
    printf("  'h' -> CRTK Home (joint homing routine)\n");
    printf("  'f' -> CRTK Clear Fault\n");
    printf("  'c' -> Crash AI Vision (Inject SIGSEGV)\n");
    printf("  's' -> Trigger 100%% CPU Storm on Non-Critical Partition\n");
    printf("  'r' -> Recover / Rejuvenate AI Vision (QNX HAM)\n");
    printf("  'q' -> Quit\n\n");

    while (1) {
        printf("[RT Status] Cycles: %lu | Jitter: %.2f us | State: %d | AI: %s | Obs: %.1f mm | Tool Z: %.2f mm\n",
               (unsigned long)g_telemetry.jitter.total_cycles,
               g_telemetry.jitter.jitter_us,
               g_telemetry.crtk_state,
               g_telemetry.ai_vision_alive ? "ONLINE" : "OFFLINE (CRASHED)",
               g_telemetry.obstacle_distance_mm,
               g_telemetry.cartesian.z);

#ifdef _WIN32
        if (_kbhit()) {
            char ch = _getch();
            switch (ch) {
                case 'e': case 'E':
                    g_telemetry.crtk_state = CRTK_STATE_ENABLED;
                    printf("\n[CRTK] Arm transitioned to ENABLED.\n");
                    break;
                case 'p': case 'P':
                    g_telemetry.crtk_state = CRTK_STATE_PAUSED;
                    printf("\n[CRTK] Arm transitioned to PAUSED.\n");
                    break;
                case 'h': case 'H':
                    g_telemetry.crtk_state = CRTK_STATE_HOMING;
                    g_telemetry.is_homed = false;
                    printf("\n[CRTK] Initiating joint homing sequence...\n");
                    break;
                case 'f': case 'F':
                    g_telemetry.crtk_state = CRTK_STATE_DISABLED;
                    printf("\n[CRTK] Fault cleared. State: DISABLED.\n");
                    break;
                case 'c': case 'C':
                    trigger_chaos_segfault();
                    break;
                case 's': case 'S':
                    trigger_chaos_cpu_storm();
                    break;
                case 'r': case 'R':
                    trigger_chaos_recover();
                    break;
                case 'q': case 'Q':
                    printf("Shutting down NeuroSurg-RT...\n");
                    return 0;
                default:
                    break;
            }
        }
        sleep(1);
#else
        fd_set fds;
        FD_ZERO(&fds);
        FD_SET(STDIN_FILENO, &fds);
        struct timeval tv = { .tv_sec = 1, .tv_usec = 0 };

        int sel = select(STDIN_FILENO + 1, &fds, NULL, NULL, &tv);
        if (sel > 0 && FD_ISSET(STDIN_FILENO, &fds)) {
            char input_buf[32];
            if (fgets(input_buf, sizeof(input_buf), stdin)) {
                switch (input_buf[0]) {
                    case 'e': case 'E':
                        g_telemetry.crtk_state = CRTK_STATE_ENABLED;
                        printf("\n[CRTK] Arm transitioned to ENABLED.\n");
                        break;
                    case 'p': case 'P':
                        g_telemetry.crtk_state = CRTK_STATE_PAUSED;
                        printf("\n[CRTK] Arm transitioned to PAUSED.\n");
                        break;
                    case 'h': case 'H':
                        g_telemetry.crtk_state = CRTK_STATE_HOMING;
                        g_telemetry.is_homed = false;
                        printf("\n[CRTK] Initiating joint homing sequence...\n");
                        break;
                    case 'f': case 'F':
                        g_telemetry.crtk_state = CRTK_STATE_DISABLED;
                        printf("\n[CRTK] Fault cleared. State: DISABLED.\n");
                        break;
                    case 'c': case 'C':
                        trigger_chaos_segfault();
                        break;
                    case 's': case 'S':
                        trigger_chaos_cpu_storm();
                        break;
                    case 'r': case 'R':
                        trigger_chaos_recover();
                        break;
                    case 'q': case 'Q':
                        printf("Shutting down NeuroSurg-RT...\n");
                        return 0;
                    default:
                        break;
                }
            }
        }
#endif
    }

    return 0;
}
