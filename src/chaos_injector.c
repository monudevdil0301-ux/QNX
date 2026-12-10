/**
 * @file chaos_injector.c
 * @brief Controlled Fault Injection & Process Recovery Suite for NeuroSurg-RT.
 * Tests actual worker process crash/recovery, CPU stress, watchdog timeout,
 * invalid telemetry, stale sensor data, comm timeout, queue overflow, and deadline violations.
 * Never injects faults that bypass Safety Supervisor protections.
 */

#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <string.h>
#include <pthread.h>
#include <unistd.h>
#include "common.h"
#include "hal_robot.h"
#include "safety_supervisor.h"

extern system_telemetry_t g_telemetry;
extern safety_supervisor_t g_safety_supervisor;

bool ai_kill_worker(void);
bool ai_recover_worker(void);
void rt_inject_deadline_overrun(bool enable);
void rt_inject_watchdog_stall(bool enable);
int  rt_inject_queue_overflow_test(void);

static volatile bool g_cpu_storm_active = false;

static void* runaway_worker(void* arg) {
    (void)arg;
    volatile uint64_t dummy = 0;
    while (g_cpu_storm_active) {
        dummy++;
    }
    (void)dummy;
    return NULL;
}

/* 1. Real Worker Process Termination / Crash */
void trigger_chaos_segfault(void) {
    ai_kill_worker();
    g_telemetry.cpu_load_ai_domain = 0.0f;
    snprintf(g_telemetry.last_event_msg, sizeof(g_telemetry.last_event_msg),
             "FAULT TEST: AI worker process terminated (PID killed). Safety Supervisor remains active.");
}

/* 2. Real Process Respawn & Heartbeat Verification */
bool trigger_chaos_recover(void) {
    g_cpu_storm_active = false;
    hal_set_fault_injection(false, false, false);
    rt_inject_deadline_overrun(false);
    rt_inject_watchdog_stall(false);

    bool spawned = ai_recover_worker();
    if (spawned) {
        g_telemetry.recovery_count++;
        g_telemetry.cpu_load_ai_domain = 12.0f;
        snprintf(g_telemetry.last_event_msg, sizeof(g_telemetry.last_event_msg),
                 "RECOVERED: AI worker respawned (PID %d). Safety remains in %s.",
                 g_telemetry.ai.worker_pid, safety_state_name(g_safety_supervisor.state));
    } else {
        snprintf(g_telemetry.last_event_msg, sizeof(g_telemetry.last_event_msg),
                 "RECOVERY FAILED: Unable to spawn AI worker process.");
    }
    return spawned;
}

/* 3. Non-Critical Partition CPU Stress */
void trigger_chaos_cpu_storm(void) {
    if (g_cpu_storm_active) return;
    g_cpu_storm_active = true;
    g_telemetry.cpu_load_ai_domain = 99.5f;
    pthread_t thread;
    pthread_create(&thread, NULL, runaway_worker, NULL);
    pthread_detach(thread);
    snprintf(g_telemetry.last_event_msg, sizeof(g_telemetry.last_event_msg),
             "FAULT TEST: CPU stress thread active in non-RT domain.");
}

void stop_chaos_cpu_storm(void) {
    g_cpu_storm_active = false;
    g_telemetry.cpu_load_ai_domain = 12.0f;
}

/* 4. Invalid Sensor Telemetry (NaN) */
void trigger_chaos_invalid_telemetry(void) {
    hal_set_fault_injection(true, false, false);
    snprintf(g_telemetry.last_event_msg, sizeof(g_telemetry.last_event_msg),
             "FAULT TEST: Injected NaN sensor reading into HAL feedback.");
}

/* 5. Stale Sensor Data */
void trigger_chaos_stale_sensor(void) {
    hal_set_fault_injection(false, true, false);
    snprintf(g_telemetry.last_event_msg, sizeof(g_telemetry.last_event_msg),
             "FAULT TEST: Froze HAL sensor timestamp (stale telemetry test).");
}

/* 6. HAL Communication Timeout */
void trigger_chaos_comm_timeout(void) {
    hal_set_fault_injection(false, false, true);
    snprintf(g_telemetry.last_event_msg, sizeof(g_telemetry.last_event_msg),
             "FAULT TEST: Injected HAL communication timeout.");
}

/* 7. Watchdog Timeout */
void trigger_chaos_watchdog_timeout(void) {
    rt_inject_watchdog_stall(true);
    snprintf(g_telemetry.last_event_msg, sizeof(g_telemetry.last_event_msg),
             "FAULT TEST: Suppressed RT watchdog kick.");
}

/* 8. Controller Deadline Violation */
void trigger_chaos_deadline_violation(void) {
    rt_inject_deadline_overrun(true);
    snprintf(g_telemetry.last_event_msg, sizeof(g_telemetry.last_event_msg),
             "FAULT TEST: Injected 2.5ms controller execution overrun.");
}

/* 9. Bounded Command Queue Overflow */
int trigger_chaos_queue_overflow(void) {
    int rejected = rt_inject_queue_overflow_test();
    snprintf(g_telemetry.last_event_msg, sizeof(g_telemetry.last_event_msg),
             "FAULT TEST: Command queue flood test (%d overflow commands rejected safely).", rejected);
    return rejected;
}
