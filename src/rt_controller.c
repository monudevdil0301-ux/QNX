/**
 * @file rt_controller.c
 * @brief Periodic Control Loop for NeuroSurg-RT.
 * - Zero mutexes inside the 1 kHz control cycle (lock-free SPSC/MPSC ring consumer)
 * - Exclusive ownership of Safety Supervisor, HAL Plant, and local telemetry
 * - Publishes C11 seqlock telemetry snapshots at the end of every cycle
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
#include <stdatomic.h>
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

extern qnx_state_table_t g_state_table;
extern volatile bool g_system_running;
bool chaos_is_stress_active(int *pid_out);

/* RT-Thread-Exclusive Subsystems (Zero Cross-Thread Data Races) */
static system_telemetry_t    g_rt_telemetry;
static safety_supervisor_t   g_safety_supervisor;
static safety_filter_state_t g_safety_filter;
static cable_coupling_t      g_coupling;
static cia402_drive_t        g_drive;
trocar_rcm_t                 g_trocar = {
    .position = { .x = 0.0, .y = 0.0, .z = 0.0 },
    .normal   = { .x = 0.0, .y = 0.0, .z = 1.0 },
    .max_rcm_error_mm = 3.0
};

/* Lock-Free Bounded Command Ring (RT Thread = Single Consumer, Zero Mutex in RT Loop) */
typedef enum {
    CMD_NONE = 0,
    CMD_SERVO_CP = 1,
    CMD_GRIPPER = 2,
    CMD_SET_MODE = 3,
    CMD_CRTK_STATE = 4,
    CMD_AUTHORIZE_MOTION = 5,
    CMD_ESTOP = 6,
    CMD_ACK_FAULT = 7,
    CMD_RECOVER = 8,
    CMD_CONFIRM_ESTOP_RESET = 9,
    CMD_CLEAR_INJECTORS = 10,
    CMD_INJECT_NAN = 11,
    CMD_INJECT_STALE = 12,
    CMD_INJECT_COMM_TIMEOUT = 13,
    CMD_INJECT_WATCHDOG = 14,
    CMD_INJECT_DEADLINE = 15,
    CMD_SET_FREQ = 16,
    CMD_SWITCH_HW = 17,
    CMD_HAL_RECONNECT = 18
} rt_cmd_type_t;

typedef struct {
    rt_cmd_type_t type;
    double        x, y, z, grip;
    int           int_val;
    char          str_val[64];
} rt_cmd_t;

static rt_cmd_t        g_cmd_ring[CMD_QUEUE_CAPACITY];
static atomic_uint     g_ring_head = 0; /* Consumer (RT thread) */
static atomic_uint     g_ring_tail = 0; /* Producer */
static atomic_uint     g_cmd_dropped_overflow = 0;
static atomic_bool     g_estop_fast_flag = false;
static pthread_mutex_t g_producer_mutex = PTHREAD_MUTEX_INITIALIZER; /* Only serializes non-RT producers */

/* RT-Exclusive Setpoints */
static vec3_t   g_target_cartesian = { .x = 0.0, .y = 0.0, .z = 120.0 };
static double   g_target_gripper_rad = 0.35;
static int      g_surgical_mode = 0;
static double   g_mode_timer = 0.0;
static uint32_t g_target_freq_hz = 1000;
static bool     g_inject_deadline_overrun = false;
static bool     g_inject_watchdog_stall = false;
static vec3_t   g_prev_actual_tip = { .x = 0.0, .y = 0.0, .z = 120.0 };
static uint64_t g_last_valid_sensor_ts = 0;
static bool     g_last_hal_rx_ok = true;
static double   g_last_rcm_err = 0.0;

uint64_t neurosurg_monotonic_ns(void) {
#ifdef _WIN32
    if (!g_qpc_init) {
        QueryPerformanceFrequency(&g_qpc_freq);
        g_qpc_init = 1;
    }
    LARGE_INTEGER now;
    QueryPerformanceCounter(&now);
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
    if (type == CMD_ESTOP) {
        atomic_store_explicit(&g_estop_fast_flag, true, memory_order_release);
    }
    pthread_mutex_lock(&g_producer_mutex);
    unsigned int tail = atomic_load_explicit(&g_ring_tail, memory_order_relaxed);
    unsigned int head = atomic_load_explicit(&g_ring_head, memory_order_acquire);
    unsigned int next_tail = (tail + 1) % CMD_QUEUE_CAPACITY;
    if (next_tail == head) {
        atomic_fetch_add_explicit(&g_cmd_dropped_overflow, 1, memory_order_relaxed);
        pthread_mutex_unlock(&g_producer_mutex);
        return false;
    }
    rt_cmd_t *c = &g_cmd_ring[tail];
    c->type = type;
    c->x = x; c->y = y; c->z = z; c->grip = grip;
    c->int_val = ival;
    if (sval) snprintf(c->str_val, sizeof(c->str_val), "%s", sval);
    else c->str_val[0] = '\0';

    atomic_store_explicit(&g_ring_tail, next_tail, memory_order_release);
    pthread_mutex_unlock(&g_producer_mutex);
    return true;
}

bool rt_submit_command_int(int cmd_type, int int_val, const char *str_val) {
    return rt_enqueue_command((rt_cmd_type_t)cmd_type, 0, 0, 0, 0, int_val, str_val);
}

bool set_cartesian_target(double x, double y, double z) {
    if (isnan(x) || isnan(y) || isnan(z) || isinf(x) || isinf(y) || isinf(z)) return false;
    if (x < -85.0 || x > 85.0 || y < -85.0 || y > 85.0 || z < 30.0 || z > 210.0) return false;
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

uint32_t rt_get_queue_pending_count(void) {
    unsigned int head = atomic_load_explicit(&g_ring_head, memory_order_acquire);
    unsigned int tail = atomic_load_explicit(&g_ring_tail, memory_order_acquire);
    return (tail >= head) ? (tail - head) : (CMD_QUEUE_CAPACITY - head + tail);
}

uint32_t rt_get_queue_overflow_count(void) {
    return atomic_load_explicit(&g_cmd_dropped_overflow, memory_order_relaxed);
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

/* Single-Consumer Lock-Free Drain (Called ONLY by RT Thread) */
static void drain_command_queue(uint64_t now_ns) {
    if (atomic_exchange_explicit(&g_estop_fast_flag, false, memory_order_acq_rel)) {
        safety_trigger_estop(&g_safety_supervisor, "Emergency Stop engaged");
        g_rt_telemetry.crtk_state = CRTK_STATE_FAULT;
        snprintf(g_rt_telemetry.last_event_msg, sizeof(g_rt_telemetry.last_event_msg),
                 "SAFETY: Emergency Stop engaged");
    }

    unsigned int head = atomic_load_explicit(&g_ring_head, memory_order_relaxed);
    unsigned int tail = atomic_load_explicit(&g_ring_tail, memory_order_acquire);

    while (head != tail) {
        rt_cmd_t cmd = g_cmd_ring[head];
        head = (head + 1) % CMD_QUEUE_CAPACITY;
        atomic_store_explicit(&g_ring_head, head, memory_order_release);

        char err[160] = {0};
        switch (cmd.type) {
            case CMD_SERVO_CP: {
                vec3_t cand = { cmd.x, cmd.y, cmd.z };
                if (safety_validate_cartesian_cmd(&g_safety_supervisor, &cand, err, sizeof(err))) {
                    g_target_cartesian = cand;
                    g_surgical_mode = 0;
                } else {
                    snprintf(g_rt_telemetry.last_event_msg, sizeof(g_rt_telemetry.last_event_msg), "REJECTED: %.145s", err);
                }
                break;
            }
            case CMD_GRIPPER:
                g_target_gripper_rad = cmd.grip;
                break;
            case CMD_SET_MODE:
                g_surgical_mode = cmd.int_val;
                g_mode_timer = 0.0;
                break;
            case CMD_CRTK_STATE:
                if (cmd.int_val == CRTK_STATE_ENABLED) {
                    if (!g_safety_supervisor.fault_latched && !g_safety_supervisor.estop_engaged &&
                        g_safety_supervisor.motion_authorized) {
                        g_rt_telemetry.crtk_state = CRTK_STATE_ENABLED;
                    }
                } else {
                    g_rt_telemetry.crtk_state = (crtk_state_t)cmd.int_val;
                }
                break;
            case CMD_AUTHORIZE_MOTION:
                if (!safety_authorize_motion(&g_safety_supervisor, cmd.int_val != 0, err, sizeof(err))) {
                    snprintf(g_rt_telemetry.last_event_msg, sizeof(g_rt_telemetry.last_event_msg), "AUTH DENIED: %.140s", err);
                }
                break;
            case CMD_ESTOP:
                safety_trigger_estop(&g_safety_supervisor, cmd.str_val[0] ? cmd.str_val : "Emergency Stop engaged");
                g_rt_telemetry.crtk_state = CRTK_STATE_FAULT;
                break;
            case CMD_ACK_FAULT:
                safety_acknowledge_fault(&g_safety_supervisor, cmd.str_val[0] ? cmd.str_val : "operator");
                break;
            case CMD_CONFIRM_ESTOP_RESET:
                safety_confirm_estop_reset(&g_safety_supervisor, cmd.str_val[0] ? cmd.str_val : "operator");
                break;
            case CMD_RECOVER:
                if (safety_controlled_recovery(
                        &g_safety_supervisor,
                        &g_rt_telemetry.joints,
                        &g_rt_telemetry.cartesian,
                        g_last_rcm_err,
                        g_trocar.max_rcm_error_mm,
                        g_last_valid_sensor_ts,
                        g_last_hal_rx_ok && hal_check_comm_health(now_ns),
                        &g_rt_telemetry.ai,
                        now_ns, err, sizeof(err))) {
                    g_rt_telemetry.crtk_state = CRTK_STATE_DISABLED;
                    g_rt_telemetry.recovery_count++;
                    snprintf(g_rt_telemetry.last_event_msg, sizeof(g_rt_telemetry.last_event_msg),
                             "RECOVERED: Returned to SAFE_IDLE (non-actuating)");
                } else {
                    snprintf(g_rt_telemetry.last_event_msg, sizeof(g_rt_telemetry.last_event_msg),
                             "RECOVERY DENIED: %.140s", err);
                }
                break;
            case CMD_CLEAR_INJECTORS:
                hal_set_fault_injection(false, false, false);
                g_inject_deadline_overrun = false;
                g_inject_watchdog_stall = false;
                break;
            case CMD_INJECT_NAN:
                hal_set_fault_injection(true, false, false);
                break;
            case CMD_INJECT_STALE:
                hal_set_fault_injection(false, true, false);
                break;
            case CMD_INJECT_COMM_TIMEOUT:
                hal_set_fault_injection(false, false, true);
                break;
            case CMD_INJECT_WATCHDOG:
                g_inject_watchdog_stall = (cmd.int_val != 0);
                break;
            case CMD_INJECT_DEADLINE:
                g_inject_deadline_overrun = (cmd.int_val != 0);
                break;
            case CMD_SET_FREQ:
                if (cmd.int_val >= 100 && cmd.int_val <= 2000) {
                    g_target_freq_hz = (uint32_t)cmd.int_val;
                    g_rt_telemetry.jitter.target_freq_hz = g_target_freq_hz;
                    g_rt_telemetry.jitter.expected_interval_us = 1000000.0 / (double)g_target_freq_hz;
                }
                break;
            case CMD_SWITCH_HW:
                hal_switch_hardware((hardware_type_t)cmd.int_val);
                break;
            case CMD_HAL_RECONNECT:
                hal_attempt_reconnect();
                break;
            default:
                break;
        }
    }
}

static void controller_update(double dt_sec, uint64_t sensor_ts_ns, bool hal_rx_ok, uint64_t now_ns) {
    /* Read latest AI perception snapshot (lock-free seqlock) */
    ai_mailbox_read(&g_rt_telemetry.ai);

    /* Compute current tip pose & RCM deviation from sensor feedback */
    vec3_t actual_tip = g_prev_actual_tip;
    compute_forward_kinematics_trocar(&g_trocar, g_rt_telemetry.joints.q, &actual_tip, NULL);
    g_last_rcm_err = compute_rcm_deviation(&g_trocar, g_rt_telemetry.joints.q);
    g_rt_telemetry.rcm_err_mm = g_last_rcm_err;

    double vx = (actual_tip.x - g_prev_actual_tip.x) / dt_sec;
    double vy = (actual_tip.y - g_prev_actual_tip.y) / dt_sec;
    double vz = (actual_tip.z - g_prev_actual_tip.z) / dt_sec;
    g_prev_actual_tip = actual_tip;

    g_rt_telemetry.cartesian.x = actual_tip.x;
    g_rt_telemetry.cartesian.y = actual_tip.y;
    g_rt_telemetry.cartesian.z = actual_tip.z;
    g_rt_telemetry.cartesian.velocity = sqrt(vx * vx + vy * vy + vz * vz);
    g_rt_telemetry.cartesian.force_mag = (actual_tip.z > 123.0) ? (0.5 + (actual_tip.z - 123.0) * 0.45) : 0.05;

    g_last_valid_sensor_ts = sensor_ts_ns;
    g_last_hal_rx_ok = hal_rx_ok;

    /* Process queued commands AFTER reading latest sensor state */
    drain_command_queue(now_ns);

    /* Step CiA 402 Drive State Machine */
    bool req_enable = (g_rt_telemetry.crtk_state == CRTK_STATE_ENABLED && g_safety_supervisor.motion_authorized);
    bool req_stop   = (g_rt_telemetry.crtk_state == CRTK_STATE_FAULT || g_safety_supervisor.estop_engaged);
    bool req_reset  = (!g_safety_supervisor.fault_latched && g_rt_telemetry.crtk_state == CRTK_STATE_DISABLED);
    cia402_step_state_machine(&g_drive, req_enable, req_stop, req_reset);

    if (!g_inject_watchdog_stall) {
        safety_watchdog_kick(&g_safety_supervisor, now_ns);
    }

    bool safety_ok = safety_supervisor_step(
        &g_safety_supervisor,
        &g_rt_telemetry.joints,
        &g_rt_telemetry.cartesian,
        g_last_rcm_err,
        g_trocar.max_rcm_error_mm,
        sensor_ts_ns,
        hal_rx_ok && hal_check_comm_health(now_ns),
        &g_rt_telemetry.ai,
        now_ns
    );

    g_rt_telemetry.motion_authorized = g_safety_supervisor.motion_authorized;
    g_rt_telemetry.safety_state = (int)g_safety_supervisor.state;
    g_rt_telemetry.fault_latched = g_safety_supervisor.fault_latched;
    g_rt_telemetry.fault_acknowledged = g_safety_supervisor.fault_acknowledged;
    g_rt_telemetry.estop_engaged = g_safety_supervisor.estop_engaged;
    g_rt_telemetry.estop_reset_confirmed = g_safety_supervisor.estop_reset_confirmed;
    g_rt_telemetry.latched_fault_mask = g_safety_supervisor.latched_fault_mask;
    snprintf(g_rt_telemetry.fault_reason, sizeof(g_rt_telemetry.fault_reason), "%.155s", g_safety_supervisor.fault_reason);

    if (!safety_ok) {
        g_rt_telemetry.crtk_state = CRTK_STATE_FAULT;
        snprintf(g_rt_telemetry.last_event_msg, sizeof(g_rt_telemetry.last_event_msg),
                 "SAFETY FAULT: %.140s", g_safety_supervisor.fault_reason);
        return;
    }

    if (!g_safety_supervisor.motion_authorized || g_rt_telemetry.crtk_state != CRTK_STATE_ENABLED) {
        if (g_rt_telemetry.crtk_state == CRTK_STATE_HOMING) {
            g_target_cartesian = (vec3_t){ 0.0, 0.0, 120.0 };
            g_rt_telemetry.is_homed = true;
            g_rt_telemetry.crtk_state = CRTK_STATE_DISABLED;
            snprintf(g_rt_telemetry.last_event_msg, sizeof(g_rt_telemetry.last_event_msg),
                     "Homing complete. Returned to DISABLED (safe idle).");
        }
        return;
    }

    /* Motion Authorized & ENABLED */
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
        g_rt_telemetry.crtk_state = CRTK_STATE_FAULT;
        return;
    }

    double q_cmd[ROBOT_NUM_JOINTS];
    memcpy(q_cmd, g_rt_telemetry.joints.q, sizeof(q_cmd));
    if (!enforce_rcm_nullspace_ik(&g_trocar, &safe_pos, q_cmd)) {
        safety_latch_fault(&g_safety_supervisor, FAULT_WORKSPACE_BOUNDARY,
                           "RCM IK rejected target (singularity or joint limit)");
        g_rt_telemetry.crtk_state = CRTK_STATE_FAULT;
        return;
    }
    q_cmd[6] = g_target_gripper_rad;
    memcpy(g_rt_telemetry.joints.q, q_cmd, sizeof(q_cmd));
}

static void sync_hal_to_snapshot(void) {
    const hardware_config_t *hw = hal_get_config();
    g_rt_telemetry.hw_type = (int)hw->hw_type;
    snprintf(g_rt_telemetry.hw_name, sizeof(g_rt_telemetry.hw_name), "%s", hw->hw_name);
    snprintf(g_rt_telemetry.hw_iface, sizeof(g_rt_telemetry.hw_iface), "%s", hw->interface_type);
    snprintf(g_rt_telemetry.hw_availability, sizeof(g_rt_telemetry.hw_availability), "%s", hw->availability_label);
    g_rt_telemetry.hw_connected = hw->is_connected;
    g_rt_telemetry.hw_comm_healthy = hw->comm_healthy;
    g_rt_telemetry.hw_rtt_us = hw->round_trip_latency_us;
    g_rt_telemetry.hw_bus_voltage = hw->bus_voltage_v;
    g_rt_telemetry.hw_packets_sent = hw->packets_sent;
    g_rt_telemetry.hw_packets_received = hw->packets_received;
    g_rt_telemetry.hw_comm_timeouts = hw->comm_timeouts;
    g_rt_telemetry.hw_reconnects = hw->reconnect_attempts;
    g_rt_telemetry.hw_noise_std = hw->fault_cfg.sensor_noise_std;
    memcpy(g_rt_telemetry.hw_temps, hw->motor_temps_c, sizeof(hw->motor_temps_c));
}

void rt_step(double expected_us, double actual_interval_us) {
    uint64_t step_start_ns = neurosurg_monotonic_ns();
    g_rt_telemetry.timestamp_ns = step_start_ns;
    g_rt_telemetry.jitter.total_cycles++;
    g_rt_telemetry.jitter.current_interval_us = actual_interval_us;

    double jitter = fabs(actual_interval_us - expected_us);
    g_rt_telemetry.jitter.jitter_us = jitter;

    if (g_rt_telemetry.jitter.total_cycles == 1) {
        g_rt_telemetry.jitter.min_interval_us = actual_interval_us;
        g_rt_telemetry.jitter.max_interval_us = actual_interval_us;
        g_rt_telemetry.jitter.avg_interval_us = actual_interval_us;
    } else {
        if (actual_interval_us < g_rt_telemetry.jitter.min_interval_us)
            g_rt_telemetry.jitter.min_interval_us = actual_interval_us;
        if (actual_interval_us > g_rt_telemetry.jitter.max_interval_us)
            g_rt_telemetry.jitter.max_interval_us = actual_interval_us;
        g_rt_telemetry.jitter.avg_interval_us = (0.999 * g_rt_telemetry.jitter.avg_interval_us) + (0.001 * actual_interval_us);
    }

    if (jitter > (expected_us * 0.25)) {
        g_rt_telemetry.jitter.missed_deadlines++;
    }

    if (g_inject_deadline_overrun) {
        usleep(2500);
    }

    uint64_t sensor_ts_ns = 0;
    joint_state_t fb_joints = g_rt_telemetry.joints;
    bool rx_ok = hal_read_feedback(&fb_joints, &sensor_ts_ns);
    if (rx_ok) {
        double theta[ROBOT_NUM_JOINTS];
        memcpy(theta, fb_joints.q, sizeof(theta));
        motor_to_joint_positions(&g_coupling, theta, fb_joints.q);
        g_rt_telemetry.joints = fb_joints;
    }

    double dt_sec = expected_us / 1000000.0;
    controller_update(dt_sec, sensor_ts_ns, rx_ok, step_start_ns);

    double tau_motor[ROBOT_NUM_JOINTS];
    joint_to_motor_torques(&g_coupling, g_rt_telemetry.joints.tau, tau_motor);
    joint_state_t cmd = g_rt_telemetry.joints;
    memcpy(cmd.tau, tau_motor, sizeof(tau_motor));
    hal_write_commands(&cmd, g_safety_supervisor.motion_authorized && (g_rt_telemetry.crtk_state == CRTK_STATE_ENABLED),
                       g_safety_supervisor.estop_engaged, dt_sec);

    uint64_t step_end_ns = neurosurg_monotonic_ns();
    double exec_us = (double)(step_end_ns - step_start_ns) / 1000.0;
    g_rt_telemetry.jitter.exec_time_us = exec_us;
    if (exec_us > g_rt_telemetry.jitter.max_exec_time_us) {
        g_rt_telemetry.jitter.max_exec_time_us = exec_us;
    }

    g_rt_telemetry.queue_pending = rt_get_queue_pending_count();
    g_rt_telemetry.queue_dropped = rt_get_queue_overflow_count();
    int stress_pid = 0;
    g_rt_telemetry.stress_active = chaos_is_stress_active(&stress_pid);
    g_rt_telemetry.stress_pid = stress_pid;
    sync_hal_to_snapshot();

    /* Publish C11 seqlock snapshot for IPC / ResMgr readers */
    telemetry_snapshot_publish(&g_rt_telemetry);

    /* Lock-Free State Table Advance */
    state_entry_t entry = {
        .tic_id = g_rt_telemetry.jitter.total_cycles,
        .timestamp_ns = step_start_ns,
        .state = g_rt_telemetry.crtk_state,
        .is_homed = g_rt_telemetry.is_homed,
        .is_busy = g_rt_telemetry.is_busy,
        .cartesian = g_rt_telemetry.cartesian,
        .joints = g_rt_telemetry.joints,
        .jitter_us = jitter,
        .exec_time_us = exec_us
    };
    state_table_advance_entry(&g_state_table, &entry);
}

void* rt_loop_thread(void* arg) {
    (void)arg;
    memset(&g_rt_telemetry, 0, sizeof(g_rt_telemetry));
    telemetry_snapshot_init();
    hal_init(HW_TYPE_SIMULATED_PLANT);
    init_cable_coupling(&g_coupling);
    cia402_init_drive(&g_drive);
    state_table_init(&g_state_table);
    safety_supervisor_init(&g_safety_supervisor);
    init_safety_filter(&g_safety_filter, &g_target_cartesian);

    g_rt_telemetry.crtk_state = CRTK_STATE_DISABLED;
    g_rt_telemetry.is_homed = true;
    g_rt_telemetry.cartesian = (cartesian_pose_t){ .x = 0.0, .y = 0.0, .z = 120.0, .force_mag = 0.05 };
    g_rt_telemetry.joints.q[1] = 1.570796;
    g_rt_telemetry.joints.q[2] = 120.0;
    g_rt_telemetry.joints.q[6] = 0.35;
    g_rt_telemetry.safety_margin_mm = 12.0;
    g_rt_telemetry.jitter.target_freq_hz = g_target_freq_hz;
    g_rt_telemetry.jitter.expected_interval_us = 1000000.0 / (double)g_target_freq_hz;
    snprintf(g_rt_telemetry.last_event_msg, sizeof(g_rt_telemetry.last_event_msg),
             "Initialized in CRTK DISABLED (non-actuating research mode).");

#ifdef __QNX__
    snprintf(g_rt_telemetry.jitter.timing_mode, sizeof(g_rt_telemetry.jitter.timing_mode), "QNX_SCHED_FIFO");
    struct sched_param param;
    param.sched_priority = 63;
    pthread_setschedparam(pthread_self(), SCHED_FIFO, &param);
    struct timespec next_ts;
    clock_gettime(CLOCK_MONOTONIC, &next_ts);
#elif defined(_WIN32)
    snprintf(g_rt_telemetry.jitter.timing_mode, sizeof(g_rt_telemetry.jitter.timing_mode), "WINDOWS_HOST_BEST_EFFORT");
    timeBeginPeriod(1);
    HANDLE hTimer = CreateWaitableTimerExW(NULL, NULL, CREATE_WAITABLE_TIMER_HIGH_RESOLUTION, TIMER_ALL_ACCESS);
    SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_TIME_CRITICAL);
#else
    snprintf(g_rt_telemetry.jitter.timing_mode, sizeof(g_rt_telemetry.jitter.timing_mode), "POSIX_HOST_BEST_EFFORT");
#endif

    double prev_time = get_time_us();
    double next_tick_us = prev_time + g_rt_telemetry.jitter.expected_interval_us;

    while (g_system_running) {
        double expected_us = g_rt_telemetry.jitter.expected_interval_us;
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
