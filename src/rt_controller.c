/**
 * @file rt_controller.c
 * @brief Periodic Control Loop for NeuroSurg-RT.
 * Uses QNX SCHED_FIFO + clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME) on QNX 8.0,
 * and Windows high-resolution QPC/waitable timer (HOST_BEST_EFFORT) on Windows.
 * Integrates bounded command queue, independent safety supervisor, and RCM kinematics.
 */

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include <time.h>
#include <unistd.h>
#include <pthread.h>
#include <string.h>
#include "common.h"
#include "rcm_kinematics.h"
#include "safety_filters.h"
#include "safety_supervisor.h"
#include "cia402.h"
#include "state_table.h"
#include "hal_robot.h"

#ifdef _WIN32
#include <windows.h>
#include <mmsystem.h>
#ifndef CREATE_WAITABLE_TIMER_HIGH_RESOLUTION
#define CREATE_WAITABLE_TIMER_HIGH_RESOLUTION 0x00000002
#endif
static LARGE_INTEGER g_qpc_freq;
static int g_qpc_init = 0;
#endif

#ifdef __QNX__
#include <sys/neutrino.h>
#include <sys/syspage.h>
#endif

extern system_telemetry_t g_telemetry;
extern qnx_state_table_t g_state_table;
extern volatile bool g_system_running;

/* Global Real-Time Robotic Subsystems */
safety_supervisor_t   g_safety_supervisor;
safety_filter_state_t g_safety_filter;
cable_coupling_t      g_coupling;
cia402_drive_t        g_drive;
trocar_rcm_t          g_trocar = {
    .position = { .x = 0.0, .y = 0.0, .z = 0.0 },
    .normal   = { .x = 0.0, .y = 0.0, .z = 1.0 },
    .max_rcm_error_mm = 3.0
};

/* Bounded Thread-Safe Command Queue */
typedef enum {
    CMD_NONE = 0,
    CMD_SERVO_CP,
    CMD_GRIPPER,
    CMD_SET_MODE,
    CMD_CRTK_STATE,
    CMD_AUTHORIZE_MOTION,
    CMD_ESTOP,
    CMD_ACK_FAULT,
    CMD_RECOVER
} rt_cmd_type_t;

typedef struct {
    rt_cmd_type_t type;
    double        x, y, z, grip;
    int           int_val;
    char          str_val[64];
} rt_cmd_t;

static rt_cmd_t        g_cmd_queue[CMD_QUEUE_CAPACITY];
static int             g_cmd_head = 0;
static int             g_cmd_tail = 0;
static int             g_cmd_count = 0;
static uint32_t        g_cmd_dropped_overflow = 0;
static pthread_mutex_t g_cmd_mutex = PTHREAD_MUTEX_INITIALIZER;

/* Controller Setpoints & Configuration */
static vec3_t   g_target_cartesian = { .x = 0.0, .y = 0.0, .z = 120.0 };
static double   g_target_gripper_rad = 0.35;
static int      g_surgical_mode = 0;
static double   g_mode_timer = 0.0;
static uint32_t g_target_freq_hz = 1000;
static volatile bool g_inject_deadline_overrun = false;
static volatile bool g_inject_watchdog_stall = false;
static vec3_t   g_prev_actual_tip = { .x = 0.0, .y = 0.0, .z = 120.0 };

uint64_t neurosurg_monotonic_ns(void) {
#ifdef _WIN32
    if (!g_qpc_init) {
        QueryPerformanceFrequency(&g_qpc_freq);
        g_qpc_init = 1;
    }
    LARGE_INTEGER now;
    QueryPerformanceCounter(&now);
    /* Avoid 64-bit overflow */
    return (uint64_t)(((double)now.QuadPart * 1e9) / (double)g_qpc_freq.QuadPart);
#else
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
#endif
}

static double get_time_us(void) {
    return (double)neurosurg_monotonic_ns() / 1000.0;
}

bool rt_enqueue_command(rt_cmd_type_t type, double x, double y, double z, double grip, int ival, const char *sval) {
    pthread_mutex_lock(&g_cmd_mutex);
    if (g_cmd_count >= CMD_QUEUE_CAPACITY) {
        g_cmd_dropped_overflow++;
        pthread_mutex_unlock(&g_cmd_mutex);
        return false;
    }
    rt_cmd_t *c = &g_cmd_queue[g_cmd_tail];
    c->type = type;
    c->x = x; c->y = y; c->z = z; c->grip = grip;
    c->int_val = ival;
    if (sval) snprintf(c->str_val, sizeof(c->str_val), "%s", sval);
    else c->str_val[0] = '\0';

    g_cmd_tail = (g_cmd_tail + 1) % CMD_QUEUE_CAPACITY;
    g_cmd_count++;
    pthread_mutex_unlock(&g_cmd_mutex);
    return true;
}

bool set_cartesian_target(double x, double y, double z) {
    vec3_t cand = { x, y, z };
    char err[128];
    if (!safety_validate_cartesian_cmd(&g_safety_supervisor, &cand, err, sizeof(err))) {
        snprintf(g_telemetry.last_event_msg, sizeof(g_telemetry.last_event_msg), "REJECTED: %s", err);
        return false;
    }
    return rt_enqueue_command(CMD_SERVO_CP, x, y, z, -1.0, 0, NULL);
}

void set_gripper_target(double grip_rad) {
    if (grip_rad >= 0.0 && grip_rad <= 1.0) {
        rt_enqueue_command(CMD_GRIPPER, 0, 0, 0, grip_rad, 0, NULL);
    }
}

void set_surgical_mode(int mode) {
    rt_enqueue_command(CMD_SET_MODE, 0, 0, 0, 0, mode, NULL);
}

bool rt_set_frequency_hz(uint32_t hz) {
    if (hz < 100 || hz > 2000) return false;
    g_target_freq_hz = hz;
    g_telemetry.jitter.target_freq_hz = hz;
    g_telemetry.jitter.expected_interval_us = 1000000.0 / (double)hz;
    return true;
}

uint32_t rt_get_queue_overflow_count(void) {
    return g_cmd_dropped_overflow;
}

void rt_inject_deadline_overrun(bool enable) {
    g_inject_deadline_overrun = enable;
}

void rt_inject_watchdog_stall(bool enable) {
    g_inject_watchdog_stall = enable;
}

int rt_inject_queue_overflow_test(void) {
    int rejected = 0;
    for (int i = 0; i < CMD_QUEUE_CAPACITY + 10; i++) {
        if (!rt_enqueue_command(CMD_GRIPPER, 0, 0, 0, 0.35, 0, NULL)) {
            rejected++;
        }
    }
    return rejected;
}

static void drain_command_queue(void) {
    pthread_mutex_lock(&g_cmd_mutex);
    while (g_cmd_count > 0) {
        rt_cmd_t cmd = g_cmd_queue[g_cmd_head];
        g_cmd_head = (g_cmd_head + 1) % CMD_QUEUE_CAPACITY;
        g_cmd_count--;

        switch (cmd.type) {
            case CMD_SERVO_CP:
                g_target_cartesian.x = cmd.x;
                g_target_cartesian.y = cmd.y;
                g_target_cartesian.z = cmd.z;
                g_surgical_mode = 0;
                break;
            case CMD_GRIPPER:
                g_target_gripper_rad = cmd.grip;
                break;
            case CMD_SET_MODE:
                g_surgical_mode = cmd.int_val;
                g_mode_timer = 0.0;
                break;
            default:
                break;
        }
    }
    pthread_mutex_unlock(&g_cmd_mutex);
}

static void controller_update(double dt_sec, uint64_t sensor_ts_ns, bool hal_rx_ok, uint64_t now_ns) {
    drain_command_queue();

    /* Step CiA 402 Drive State Machine */
    bool req_enable = (g_telemetry.crtk_state == CRTK_STATE_ENABLED && g_safety_supervisor.motion_authorized);
    bool req_stop   = (g_telemetry.crtk_state == CRTK_STATE_FAULT || g_safety_supervisor.estop_engaged);
    bool req_reset  = (!g_safety_supervisor.fault_latched && g_telemetry.crtk_state == CRTK_STATE_DISABLED);
    cia402_step_state_machine(&g_drive, req_enable, req_stop, req_reset);

    /* Compute current tip pose & RCM deviation from sensor feedback */
    vec3_t actual_tip = g_prev_actual_tip;
    compute_forward_kinematics_trocar(&g_trocar, g_telemetry.joints.q, &actual_tip, NULL);
    double rcm_err = compute_rcm_deviation(&g_trocar, g_telemetry.joints.q);

    /* Compute true Cartesian velocity BEFORE updating previous tip */
    double vx = (actual_tip.x - g_prev_actual_tip.x) / dt_sec;
    double vy = (actual_tip.y - g_prev_actual_tip.y) / dt_sec;
    double vz = (actual_tip.z - g_prev_actual_tip.z) / dt_sec;
    g_prev_actual_tip = actual_tip;

    g_telemetry.cartesian.x = actual_tip.x;
    g_telemetry.cartesian.y = actual_tip.y;
    g_telemetry.cartesian.z = actual_tip.z;
    g_telemetry.cartesian.velocity = sqrt(vx * vx + vy * vy + vz * vz);
    g_telemetry.cartesian.force_mag = (actual_tip.z > 123.0) ? (0.5 + (actual_tip.z - 123.0) * 0.45) : 0.05;

    /* Independent Safety Supervisor Step */
    if (!g_inject_watchdog_stall) {
        safety_watchdog_kick(&g_safety_supervisor, now_ns);
    }

    bool safety_ok = safety_supervisor_step(
        &g_safety_supervisor,
        &g_telemetry.joints,
        &g_telemetry.cartesian,
        rcm_err,
        g_trocar.max_rcm_error_mm,
        sensor_ts_ns,
        hal_rx_ok && hal_check_comm_health(now_ns),
        &g_telemetry.ai,
        now_ns
    );

    g_telemetry.motion_authorized = g_safety_supervisor.motion_authorized;

    if (!safety_ok) {
        g_telemetry.crtk_state = CRTK_STATE_FAULT;
        snprintf(g_telemetry.last_event_msg, sizeof(g_telemetry.last_event_msg),
                 "SAFETY FAULT: %.140s", g_safety_supervisor.fault_reason);
        return;
    }

    /* Non-actuating research mode: hold position when motion is not authorized or not ENABLED */
    if (!g_safety_supervisor.motion_authorized || g_telemetry.crtk_state != CRTK_STATE_ENABLED) {
        if (g_telemetry.crtk_state == CRTK_STATE_HOMING) {
            g_target_cartesian.x = 0.0;
            g_target_cartesian.y = 0.0;
            g_target_cartesian.z = 120.0;
            g_telemetry.is_homed = true;
            g_telemetry.crtk_state = CRTK_STATE_DISABLED;
            snprintf(g_telemetry.last_event_msg, sizeof(g_telemetry.last_event_msg),
                     "Homing complete. Returned to DISABLED (safe idle).");
        }
        return;
    }

    /* Motion Authorized & ENABLED: Trajectory & RCM IK */
    vec3_t cmd_pos = g_target_cartesian;
    if (g_surgical_mode == 1) {
        g_mode_timer += dt_sec;
        if (g_mode_timer < 1.0)      { cmd_pos = (vec3_t){ -25.0, -10.0, 112.0 }; g_target_gripper_rad = 0.05; }
        else if (g_mode_timer < 2.0) { cmd_pos = (vec3_t){ -25.0, -10.0, 125.0 }; }
        else if (g_mode_timer < 5.0) { cmd_pos = (vec3_t){ -25.0 + 50.0 * ((g_mode_timer - 2.0) / 3.0), -10.0, 125.0 }; }
        else if (g_mode_timer < 6.5) { cmd_pos = (vec3_t){ 25.0, -10.0, 110.0 }; }
        else { g_surgical_mode = 0; g_target_cartesian = cmd_pos; }
    } else if (g_surgical_mode == 2) {
        g_mode_timer += dt_sec;
        if (g_mode_timer < 1.0)      { cmd_pos = (vec3_t){ -20.0, 30.0, 108.0 }; g_target_gripper_rad = 0.40; }
        else if (g_mode_timer < 2.0) { cmd_pos = (vec3_t){ -20.0, 30.0, 125.0 }; g_target_gripper_rad = 0.40; }
        else if (g_mode_timer < 2.6) { cmd_pos = (vec3_t){ -20.0, 30.0, 125.0 }; g_target_gripper_rad = 0.04; }
        else if (g_mode_timer < 3.8) { cmd_pos = (vec3_t){ -20.0, 30.0,  95.0 }; g_target_gripper_rad = 0.04; }
        else if (g_mode_timer < 5.2) { cmd_pos = (vec3_t){ -20.0 + 40.0 * ((g_mode_timer - 3.8) / 1.4), 30.0, 95.0 }; g_target_gripper_rad = 0.04; }
        else if (g_mode_timer < 6.4) { cmd_pos = (vec3_t){  20.0, 30.0, 125.0 }; g_target_gripper_rad = 0.04; }
        else if (g_mode_timer < 7.0) { cmd_pos = (vec3_t){  20.0, 30.0, 125.0 }; g_target_gripper_rad = 0.40; }
        else if (g_mode_timer < 8.0) { cmd_pos = (vec3_t){  20.0, 30.0, 105.0 }; g_target_gripper_rad = 0.40; }
        else { g_surgical_mode = 0; g_target_cartesian = cmd_pos; }
    }

    vec3_t safe_pos;
    if (!filter_cartesian_step(&g_safety_filter, &cmd_pos, dt_sec, &safe_pos)) {
        safety_latch_fault(&g_safety_supervisor, FAULT_STEP_JUMP_EXCEEDED,
                           "Raven-II step-clipping jump limit (>75mm) exceeded");
        g_telemetry.crtk_state = CRTK_STATE_FAULT;
        return;
    }

    double q_cmd[ROBOT_NUM_JOINTS];
    memcpy(q_cmd, g_telemetry.joints.q, sizeof(q_cmd));
    if (!enforce_rcm_nullspace_ik(&g_trocar, &safe_pos, q_cmd)) {
        safety_latch_fault(&g_safety_supervisor, FAULT_WORKSPACE_BOUNDARY,
                           "RCM IK rejected target (singularity or joint limit)");
        g_telemetry.crtk_state = CRTK_STATE_FAULT;
        return;
    }
    q_cmd[6] = g_target_gripper_rad;
    memcpy(g_telemetry.joints.q, q_cmd, sizeof(q_cmd));
}

void rt_step(double expected_us, double actual_interval_us) {
    uint64_t step_start_ns = neurosurg_monotonic_ns();
    g_telemetry.timestamp_ns = step_start_ns;
    g_telemetry.jitter.total_cycles++;
    g_telemetry.jitter.current_interval_us = actual_interval_us;

    double jitter = fabs(actual_interval_us - expected_us);
    g_telemetry.jitter.jitter_us = jitter;

    if (g_telemetry.jitter.total_cycles == 1) {
        g_telemetry.jitter.min_interval_us = actual_interval_us;
        g_telemetry.jitter.max_interval_us = actual_interval_us;
        g_telemetry.jitter.avg_interval_us = actual_interval_us;
    } else {
        if (actual_interval_us < g_telemetry.jitter.min_interval_us)
            g_telemetry.jitter.min_interval_us = actual_interval_us;
        if (actual_interval_us > g_telemetry.jitter.max_interval_us)
            g_telemetry.jitter.max_interval_us = actual_interval_us;
        g_telemetry.jitter.avg_interval_us = (0.999 * g_telemetry.jitter.avg_interval_us) + (0.001 * actual_interval_us);
    }

    if (jitter > (expected_us * 0.25)) {
        g_telemetry.jitter.missed_deadlines++;
    }

    /* Fault test: simulated controller execution overrun */
    if (g_inject_deadline_overrun) {
        usleep(2500);
    }

    /* Read HAL Feedback (Software Plant Model or Unavailable Physical Hardware) */
    uint64_t sensor_ts_ns = 0;
    joint_state_t fb_joints = g_telemetry.joints;
    bool rx_ok = hal_read_feedback(&fb_joints, &sensor_ts_ns);
    if (rx_ok) {
        double theta[ROBOT_NUM_JOINTS];
        memcpy(theta, fb_joints.q, sizeof(theta));
        motor_to_joint_positions(&g_coupling, theta, fb_joints.q);
        g_telemetry.joints = fb_joints;
    }

    double dt_sec = expected_us / 1000000.0;
    controller_update(dt_sec, sensor_ts_ns, rx_ok, step_start_ns);

    /* Write Command to HAL */
    double tau_motor[ROBOT_NUM_JOINTS];
    joint_to_motor_torques(&g_coupling, g_telemetry.joints.tau, tau_motor);
    joint_state_t cmd = g_telemetry.joints;
    memcpy(cmd.tau, tau_motor, sizeof(tau_motor));
    hal_write_commands(&cmd, g_safety_supervisor.motion_authorized && (g_telemetry.crtk_state == CRTK_STATE_ENABLED),
                       g_safety_supervisor.estop_engaged, dt_sec);

    /* Measure Execution Time */
    uint64_t step_end_ns = neurosurg_monotonic_ns();
    double exec_us = (double)(step_end_ns - step_start_ns) / 1000.0;
    g_telemetry.jitter.exec_time_us = exec_us;
    if (exec_us > g_telemetry.jitter.max_exec_time_us) {
        g_telemetry.jitter.max_exec_time_us = exec_us;
    }

    /* Lock-Free State Table Advance */
    state_entry_t entry = {
        .tic_id = g_telemetry.jitter.total_cycles,
        .timestamp_ns = step_start_ns,
        .state = g_telemetry.crtk_state,
        .is_homed = g_telemetry.is_homed,
        .is_busy = g_telemetry.is_busy,
        .cartesian = g_telemetry.cartesian,
        .joints = g_telemetry.joints,
        .jitter_us = jitter,
        .exec_time_us = exec_us
    };
    state_table_advance_entry(&g_state_table, &entry);
}

void* rt_loop_thread(void* arg) {
    (void)arg;
    hal_init(HW_TYPE_SIMULATED_PLANT);
    init_cable_coupling(&g_coupling);
    cia402_init_drive(&g_drive);
    state_table_init(&g_state_table);
    safety_supervisor_init(&g_safety_supervisor);
    init_safety_filter(&g_safety_filter, &g_target_cartesian);

    g_telemetry.crtk_state = CRTK_STATE_DISABLED; /* Non-actuating default */
    g_telemetry.motion_authorized = false;
    g_telemetry.jitter.target_freq_hz = g_target_freq_hz;
    g_telemetry.jitter.expected_interval_us = 1000000.0 / (double)g_target_freq_hz;

#ifdef __QNX__
    snprintf(g_telemetry.jitter.timing_mode, sizeof(g_telemetry.jitter.timing_mode), "QNX_SCHED_FIFO");
    struct sched_param param;
    param.sched_priority = 63;
    pthread_setschedparam(pthread_self(), SCHED_FIFO, &param);
    struct timespec next_ts;
    clock_gettime(CLOCK_MONOTONIC, &next_ts);
#elif defined(_WIN32)
    snprintf(g_telemetry.jitter.timing_mode, sizeof(g_telemetry.jitter.timing_mode), "WINDOWS_HOST_BEST_EFFORT");
    timeBeginPeriod(1);
    HANDLE hTimer = CreateWaitableTimerExW(NULL, NULL, CREATE_WAITABLE_TIMER_HIGH_RESOLUTION, TIMER_ALL_ACCESS);
    SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_TIME_CRITICAL);
#else
    snprintf(g_telemetry.jitter.timing_mode, sizeof(g_telemetry.jitter.timing_mode), "POSIX_HOST_BEST_EFFORT");
#endif

    double prev_time = get_time_us();
    double next_tick_us = prev_time + g_telemetry.jitter.expected_interval_us;

    while (g_system_running) {
        double expected_us = g_telemetry.jitter.expected_interval_us;
        double now = get_time_us();
        double elapsed_us = now - prev_time;
        prev_time = now;

        rt_step(expected_us, elapsed_us);

#ifdef __QNX__
        uint64_t step_ns = (uint64_t)(expected_us * 1000.0);
        next_ts.tv_nsec += (long)(step_ns % 1000000000ULL);
        next_ts.tv_sec  += (time_t)(step_ns / 1000000000ULL);
        if (next_ts.tv_nsec >= 1000000000L) {
            next_ts.tv_sec++;
            next_ts.tv_nsec -= 1000000000L;
        }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next_ts, NULL);
#elif defined(_WIN32)
        double rem_us = next_tick_us - get_time_us();
        if (rem_us > 600.0 && hTimer != NULL) {
            LARGE_INTEGER due;
            due.QuadPart = -(LONGLONG)((rem_us - 300.0) * 10.0);
            SetWaitableTimer(hTimer, &due, 0, NULL, NULL, FALSE);
            WaitForSingleObject(hTimer, 2);
        }
        while (get_time_us() < next_tick_us && g_system_running) {
            if ((next_tick_us - get_time_us()) > 150.0) {
                SwitchToThread();
            }
        }
        next_tick_us += expected_us;
        double after = get_time_us();
        if (next_tick_us <= after) {
            next_tick_us = after + expected_us;
        }
#else
        double compute_time = get_time_us() - now;
        double sleep_time_us = expected_us - compute_time;
        if (sleep_time_us > 0) usleep((useconds_t)sleep_time_us);
        next_tick_us += expected_us;
#endif
    }

#ifdef _WIN32
    if (hTimer) CloseHandle(hTimer);
    timeEndPeriod(1);
#endif
    return NULL;
}
