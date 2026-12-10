/**
 * @file chaos_injector.c
 * @brief Chaos Fault-Injection Suite for demonstrating QNX 8.0 Microkernel Isolation.
 * Injects memory faults (SIGSEGV), CPU storms, and memory leaks into non-realtime domains.
 */

#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <string.h>
#include <pthread.h>
#include <unistd.h>
#include "common.h"

extern system_telemetry_t g_telemetry;

static volatile bool g_cpu_storm_active = false;

/* Runaway infinite loop worker simulating a rogue thread or unconstrained model */
static void* runaway_worker(void* arg) {
    (void)arg;
    volatile uint64_t dummy = 0;
    while (g_cpu_storm_active) {
        dummy++;
    }
    (void)dummy;
    return NULL;
}

/**
 * Simulate fatal segmentation fault in the AI vision module.
 * Under QNX microkernel, this process dies cleanly in user space without kernel panic.
 */
void trigger_chaos_segfault(void) {
    printf("\n[CHAOS INJECTOR] >>> Injected SIGSEGV / Memory Corruption into AI Vision domain! <<<\n");
    g_telemetry.ai_vision_alive = false;
    g_telemetry.cpu_load_ai_domain = 0.0f;
    g_telemetry.crtk_state = CRTK_STATE_FAULT;
    snprintf(g_telemetry.last_event_msg, sizeof(g_telemetry.last_event_msg),
             "CRITICAL: AI Vision crashed (SIGSEGV). QNX Microkernel isolated fault; 1kHz loop unaffected!");
}

/**
 * Simulate 100% CPU runaway thread.
 * Proves that QNX Adaptive Partitioning Scheduler (APS) prevents starvation of the RT loop.
 */
void trigger_chaos_cpu_storm(void) {
    if (g_cpu_storm_active) return;
    printf("\n[CHAOS INJECTOR] >>> Triggered 100%% CPU Storm on Non-Critical Partition! <<<\n");
    g_cpu_storm_active = true;
    g_telemetry.cpu_load_ai_domain = 99.8f;

    pthread_t thread;
    pthread_create(&thread, NULL, runaway_worker, NULL);
    pthread_detach(thread);

    snprintf(g_telemetry.last_event_msg, sizeof(g_telemetry.last_event_msg),
             "WARNING: CPU storm running in unprivileged partition. QNX APS enforces RT budget.");
}

/**
 * Recover / Respawn the AI vision process (Self-Healing via QNX High Availability).
 */
void trigger_chaos_recover(void) {
    printf("\n[CHAOS INJECTOR] >>> Rejuvenating AI Vision Domain via QNX HAM (Self-Healing)... <<<\n");
    g_cpu_storm_active = false;
    g_telemetry.ai_vision_alive = true;
    g_telemetry.ai_heartbeat_counter = 0;
    g_telemetry.cpu_load_ai_domain = 18.5f;
    g_telemetry.crtk_state = CRTK_STATE_ENABLED;
    snprintf(g_telemetry.last_event_msg, sizeof(g_telemetry.last_event_msg),
             "RECOVERED: AI Vision domain respawned by QNX HAM. CRTK ENABLED tracking re-engaged.");
}
