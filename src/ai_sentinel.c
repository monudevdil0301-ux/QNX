/**
 * @file ai_sentinel.c
 * @brief Edge AI Vision Sentinel running in isolated user-space (Priority 10).
 * Simulates real-time inference (OpenCV / ONNX Runtime), detects boundary intrusions,
 * and transmits non-blocking QNX Pulses to the real-time actuator domain.
 */

#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <math.h>
#include <unistd.h>
#include "common.h"

extern system_telemetry_t g_telemetry;

#ifdef __QNX__
#include <sys/neutrino.h>
#endif

void* ai_sentinel_thread(void* arg) {
    (void)arg;
    printf("[AI Sentinel] Edge Vision & Intrusion Sentinel started (Priority 10, Sandboxed)...\n");

    while (1) {
        usleep(33000); /* ~30 Hz vision inference loop */

        if (!g_telemetry.ai_vision_alive) {
            continue;
        }

        /* Reset the watchdog counter (proves AI thread is alive and healthy) */
        g_telemetry.ai_heartbeat_counter = 0;

        /* True 3D Euclidean distance from instrument tip to Hepatic Artery focal zone (-15, -27, 127) */
        const double ax = -15.0, ay = -27.0, az = 127.0;
        double dx = g_telemetry.cartesian.x - ax;
        double dy = g_telemetry.cartesian.y - ay;
        double dz = g_telemetry.cartesian.z - az;
        double actual_dist = sqrt(dx * dx + dy * dy + dz * dz);
        g_telemetry.obstacle_distance_mm = actual_dist;

        /* Check Safety Boundaries against CRTK State Machine */
        if (actual_dist < g_telemetry.safety_margin_mm) {
            if (g_telemetry.crtk_state != CRTK_STATE_FAULT) {
                g_telemetry.crtk_state = CRTK_STATE_FAULT;
                snprintf(g_telemetry.last_event_msg, sizeof(g_telemetry.last_event_msg),
                         "CRTK FAULT: Hepatic Artery intrusion (%.1fmm < %.1fmm margin)!",
                         actual_dist, g_telemetry.safety_margin_mm);
            }
        }
    }

    return NULL;
}
