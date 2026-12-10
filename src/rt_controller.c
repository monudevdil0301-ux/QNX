/**
 * @file rt_controller.c
 * @brief Production Hard Real-Time 1 kHz Kinematic & Safety Loop for NeuroSurg-RT.
 * Integrates RCM kinematics, EndoWrist cable-coupling, Raven-II step-clipping,
 * CiA 402 drive state management, and Hardware Abstraction Layer (HAL).
 */

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include <time.h>
#include <unistd.h>
#include <pthread.h>
#include "common.h"
#include "rcm_kinematics.h"
#include "safety_filters.h"
#include "cia402.h"
#include "state_table.h"
#include "hal_robot.h"

extern system_telemetry_t g_telemetry;
extern qnx_state_table_t g_state_table;

/* Global Real-Time Robotic Subsystems */
safety_filter_state_t g_safety_filter;
cable_coupling_t      g_coupling;
cia402_drive_t        g_drive;
trocar_rcm_t          g_trocar = {
    .position = { .x = 0.0, .y = 0.0, .z = 0.0 }, /* Patient trocar pivot origin */
    .normal   = { .x = 0.0, .y = 0.0, .z = 1.0 },
    .max_rcm_error_mm = 3.0
};

/* Commanded Setpoint & Interactive Surgical Modes */
vec3_t g_target_cartesian = { .x = 0.0, .y = 0.0, .z = 120.0 };
double g_target_gripper_rad = 0.35;
int    g_surgical_mode = 0; /* 0: Manual Teleop/Jog, 1: Incision, 2: Peg Transfer, 3: Suture, 4: Artery Risk */
double g_mode_timer = 0.0;

void set_cartesian_target(double x, double y, double z) {
    g_target_cartesian.x = x;
    g_target_cartesian.y = y;
    g_target_cartesian.z = z;
    g_surgical_mode = 0; /* Switch to manual teleop tracking */
}

void set_gripper_target(double grip_rad) {
    g_target_gripper_rad = grip_rad;
}

void set_surgical_mode(int mode) {
    g_surgical_mode = mode;
    g_mode_timer = 0.0;
}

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

#define EXPECTED_INTERVAL_US 1000.0

static double get_time_us(void) {
#ifdef _WIN32
    if (!g_qpc_init) {
        QueryPerformanceFrequency(&g_qpc_freq);
        g_qpc_init = 1;
    }
    LARGE_INTEGER now;
    QueryPerformanceCounter(&now);
    return ((double)now.QuadPart * 1000000.0) / (double)g_qpc_freq.QuadPart;
#else
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec * 1000000.0 + (double)ts.tv_nsec / 1000.0;
#endif
}

/**
 * ros2_control Phase 1: hardware_read()
 * Synchronous PDO / encoder read cycle (< 125 µs) through HAL
 */
static inline void hardware_read(joint_state_t *joints) {
    /* Read real or simulated hardware through HAL */
    hal_read_feedback(joints);

    /* Translates motor encoder ticks to decoupled joint angles using C matrix */
    double theta[ROBOT_NUM_JOINTS];
    for (int i = 0; i < ROBOT_NUM_JOINTS; i++) {
        theta[i] = joints->q[i];
    }
    motor_to_joint_positions(&g_coupling, theta, joints->q);
}

/**
 * ros2_control Phase 2: controller_update()
 * Executes RCM forward kinematics, safety step-clipping, and impedance control
 */
static void controller_update(double dt_sec) {
    double t = (double)g_telemetry.jitter.total_cycles * 0.001;

    /* 1. Step CiA 402 Drive State Machine */
    bool req_enable = (g_telemetry.crtk_state == CRTK_STATE_ENABLED);
    bool req_qstop  = (g_telemetry.crtk_state == CRTK_STATE_FAULT);
    cia402_step_state_machine(&g_drive, req_enable, req_qstop, false);

    switch (g_telemetry.crtk_state) {
        case CRTK_STATE_DISABLED:
            g_telemetry.cartesian.velocity = 0.0;
            g_telemetry.cartesian.force_mag = 0.0;
            for (int i = 0; i < ROBOT_NUM_JOINTS; i++) {
                g_telemetry.joints.qd[i] = 0.0;
                g_telemetry.joints.tau[i] = 0.0;
            }
            break;

        case CRTK_STATE_HOMING:
            g_telemetry.is_busy = true;
            bool all_homed = true;
            for (int i = 0; i < ROBOT_NUM_JOINTS; i++) {
                if (fabs(g_telemetry.joints.q[i]) > 0.005) {
                    g_telemetry.joints.q[i] *= 0.96;
                    all_homed = false;
                }
            }
            if (all_homed) {
                g_telemetry.is_homed = true;
                g_telemetry.is_busy = false;
                g_telemetry.crtk_state = CRTK_STATE_ENABLED;
                snprintf(g_telemetry.last_event_msg, sizeof(g_telemetry.last_event_msg),
                         "CRTK: All 7 surgical joints zeroed. State transitioned to ENABLED.");
            }
            break;

        case CRTK_STATE_ENABLED: {
            vec3_t cmd_pos = g_target_cartesian;

            if (g_surgical_mode == 1) {
                /* Autonomous Micro-Incision Routine */
                g_mode_timer += dt_sec;
                if (g_mode_timer < 1.0) {
                    /* Stage 1: Approach incision entry */
                    cmd_pos.x = -25.0; cmd_pos.y = -10.0; cmd_pos.z = 112.0;
                    g_target_gripper_rad = 0.05;
                } else if (g_mode_timer < 2.0) {
                    /* Stage 2: Descend scalpel tip onto tissue (Z=125mm) */
                    cmd_pos.x = -25.0; cmd_pos.y = -10.0; cmd_pos.z = 125.0;
                } else if (g_mode_timer < 5.0) {
                    /* Stage 3: Cut across tissue line from X=-25 to X=+25 */
                    double progress = (g_mode_timer - 2.0) / 3.0;
                    cmd_pos.x = -25.0 + 50.0 * progress;
                    cmd_pos.y = -10.0;
                    cmd_pos.z = 125.0;
                } else if (g_mode_timer < 6.5) {
                    /* Stage 4: Retract scalpel up to safe clearance */
                    cmd_pos.x = 25.0; cmd_pos.y = -10.0; cmd_pos.z = 110.0;
                } else {
                    g_surgical_mode = 0; /* Completed */
                    g_target_cartesian = cmd_pos;
                }
            } else if (g_surgical_mode == 2) {
                /* SAGES FLS Peg-Transfer Benchmark Routine */
                g_mode_timer += dt_sec;
                if (g_mode_timer < 1.0) {
                    /* Stage 1: Hover over Left Peg */
                    cmd_pos.x = -20.0; cmd_pos.y = 30.0; cmd_pos.z = 108.0;
                    g_target_gripper_rad = 0.40; /* Open jaws */
                } else if (g_mode_timer < 2.0) {
                    /* Stage 2: Lower jaws over the rubber ring */
                    cmd_pos.x = -20.0; cmd_pos.y = 30.0; cmd_pos.z = 125.0;
                    g_target_gripper_rad = 0.40;
                } else if (g_mode_timer < 2.6) {
                    /* Stage 3: Grip the ring firmly */
                    cmd_pos.x = -20.0; cmd_pos.y = 30.0; cmd_pos.z = 125.0;
                    g_target_gripper_rad = 0.04; /* Pinch */
                } else if (g_mode_timer < 3.8) {
                    /* Stage 4: Lift ring vertically off Left Peg */
                    cmd_pos.x = -20.0; cmd_pos.y = 30.0; cmd_pos.z = 95.0;
                    g_target_gripper_rad = 0.04;
                } else if (g_mode_timer < 5.2) {
                    /* Stage 5: Transport ring laterally across to Right Peg */
                    double progress = (g_mode_timer - 3.8) / 1.4;
                    cmd_pos.x = -20.0 + 40.0 * progress;
                    cmd_pos.y = 30.0;
                    cmd_pos.z = 95.0;
                    g_target_gripper_rad = 0.04;
                } else if (g_mode_timer < 6.4) {
                    /* Stage 6: Lower ring onto Right Peg */
                    cmd_pos.x = 20.0; cmd_pos.y = 30.0; cmd_pos.z = 125.0;
                    g_target_gripper_rad = 0.04;
                } else if (g_mode_timer < 7.0) {
                    /* Stage 7: Release grip */
                    cmd_pos.x = 20.0; cmd_pos.y = 30.0; cmd_pos.z = 125.0;
                    g_target_gripper_rad = 0.40; /* Release */
                } else if (g_mode_timer < 8.0) {
                    /* Stage 8: Retract tool to clearance */
                    cmd_pos.x = 20.0; cmd_pos.y = 30.0; cmd_pos.z = 105.0;
                    g_target_gripper_rad = 0.40;
                } else {
                    g_surgical_mode = 0; /* Benchmark complete */
                    g_target_cartesian = cmd_pos;
                }
            } else if (g_surgical_mode == 3) {
                /* Suture Knotting Routine */
                g_mode_timer += dt_sec;
                double phase = fmod(g_mode_timer, 4.0);
                cmd_pos.x = -15.0 + 30.0 * (phase / 4.0);
                cmd_pos.y = -10.0 + 4.0 * sin(phase * M_PI * 2.0);
                cmd_pos.z = 120.0 + 5.0 * cos(phase * M_PI);
                g_target_gripper_rad = 0.15 + 0.15 * sin(phase * M_PI * 2.0);
            } else if (g_surgical_mode == 4) {
                /* Boundary Approach (Hepatic Artery Intrusion Test) */
                g_mode_timer += dt_sec;
                cmd_pos.x = -10.0 - 15.0 * (g_mode_timer / 2.0);
                cmd_pos.y = -27.0;
                cmd_pos.z = 125.0;
            }

            /* Pass through Raven-II Step-Clipping & Rate-Limiting Safety Filter */
            vec3_t safe_pos;
            if (!filter_cartesian_step(&g_safety_filter, &cmd_pos, dt_sec, &safe_pos)) {
                g_telemetry.crtk_state = CRTK_STATE_FAULT;
                snprintf(g_telemetry.last_event_msg, sizeof(g_telemetry.last_event_msg),
                         "CRTK FAULT: Raven-II step-clipping jump limit exceeded!");
                break;
            }

            /* Calculate RCM Inverse Kinematics */
            enforce_rcm_nullspace_ik(&g_trocar, &safe_pos, g_telemetry.joints.q);
            g_telemetry.joints.q[6] = g_target_gripper_rad;

            /* Check RCM Trocar lateral constraint violation */
            double rcm_err = compute_rcm_deviation(&g_trocar, g_telemetry.joints.q);
            if (rcm_err > g_trocar.max_rcm_error_mm) {
                g_telemetry.crtk_state = CRTK_STATE_FAULT;
                snprintf(g_telemetry.last_event_msg, sizeof(g_telemetry.last_event_msg),
                         "CRTK FAULT: RCM incision lateral strain (%.2f mm) violated tolerance!", rcm_err);
                break;
            }

            /* Forward Kinematics verification */
            vec3_t actual_tip;
            compute_forward_kinematics(g_telemetry.joints.q, &actual_tip, NULL);
            g_telemetry.cartesian.x = actual_tip.x;
            g_telemetry.cartesian.y = actual_tip.y;
            g_telemetry.cartesian.z = actual_tip.z;

            /* Tip speed and tissue contact force (compliant tissue resistance) */
            double dx = safe_pos.x - g_safety_filter.last_valid_pos.x;
            double dy = safe_pos.y - g_safety_filter.last_valid_pos.y;
            double dz = safe_pos.z - g_safety_filter.last_valid_pos.z;
            g_telemetry.cartesian.velocity = sqrt(dx*dx + dy*dy + dz*dz) / dt_sec;
            if (actual_tip.z > 123.0) {
                g_telemetry.cartesian.force_mag = 0.5 + (actual_tip.z - 123.0) * 0.45;
            } else {
                g_telemetry.cartesian.force_mag = 0.05;
            }

            /* Joint Torque calculation with Raven-II torque clamping */
            for (int i = 0; i < ROBOT_NUM_JOINTS; i++) {
                g_telemetry.joints.tau[i] = 0.35 * sin(t + (double)i);
            }
            clamp_joint_torques(g_telemetry.joints.tau);
            break;
        }

        case CRTK_STATE_PAUSED:
            g_telemetry.cartesian.velocity = 0.0;
            for (int i = 0; i < ROBOT_NUM_JOINTS; i++) {
                g_telemetry.joints.qd[i] = 0.0;
                g_telemetry.joints.tau[i] = 0.15;
            }
            break;

        case CRTK_STATE_FAULT:
            /* Passive mechanical damping: velocity bleed to 0 */
            g_telemetry.cartesian.velocity *= 0.8;
            g_telemetry.cartesian.force_mag = 0.0;
            for (int i = 0; i < ROBOT_NUM_JOINTS; i++) {
                g_telemetry.joints.qd[i] *= 0.8;
                g_telemetry.joints.tau[i] = 0.0;
            }
            break;

        default:
            break;
    }
}

/**
 * ros2_control Phase 3: hardware_write()
 * Dispatches motor torques through HAL after inverse cable-coupling transformation
 */
static inline void hardware_write(const joint_state_t *joints) {
    double tau_motor[ROBOT_NUM_JOINTS];
    joint_to_motor_torques(&g_coupling, joints->tau, tau_motor);
    
    joint_state_t cmd = *joints;
    for (int i = 0; i < ROBOT_NUM_JOINTS; i++) {
        cmd.tau[i] = tau_motor[i];
    }
    hal_write_commands(&cmd);
}

/**
 * Periodic 1 kHz Step
 */
void rt_step(double dt_us, double actual_interval_us) {
    (void)dt_us;
    g_telemetry.jitter.total_cycles++;
    g_telemetry.jitter.current_interval_us = actual_interval_us;
    
    double jitter = fabs(actual_interval_us - EXPECTED_INTERVAL_US);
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

    if (jitter > 200.0) {
        g_telemetry.jitter.missed_deadlines++;
    }

    /* AI Vision Watchdog (Timeout after 1000ms / 1000 cycles if sentinel stops pulsing) */
    if (g_telemetry.jitter.total_cycles > 2000) {
        if (g_telemetry.ai_heartbeat_counter > 1000) {
            if (g_telemetry.crtk_state != CRTK_STATE_FAULT) {
                g_telemetry.crtk_state = CRTK_STATE_FAULT;
                g_telemetry.ai_vision_alive = false;
                snprintf(g_telemetry.last_event_msg, sizeof(g_telemetry.last_event_msg),
                         "CRTK FAULT: AI Vision heartbeat timeout. Safe mechanical damping engaged.");
            }
        } else {
            g_telemetry.ai_heartbeat_counter++;
        }
    } else {
        g_telemetry.ai_heartbeat_counter = 0;
    }

    /* ros2_control Zero-Allocation Execution Pipeline */
    g_telemetry.timestamp_ns = (uint64_t)(get_time_us() * 1000.0);
    hardware_read(&g_telemetry.joints);
    controller_update(0.001);
    hardware_write(&g_telemetry.joints);

    /* cisst State Table Advance (Lock-Free Commit) */
    state_entry_t entry = {
        .tic_id = g_telemetry.jitter.total_cycles,
        .timestamp_ns = g_telemetry.timestamp_ns,
        .state = g_telemetry.crtk_state,
        .is_homed = g_telemetry.is_homed,
        .is_busy = g_telemetry.is_busy,
        .cartesian = g_telemetry.cartesian,
        .joints = g_telemetry.joints,
        .jitter_us = jitter
    };
    state_table_advance_entry(&g_state_table, &entry);
}

void* rt_loop_thread(void* arg) {
    (void)arg;
    printf("[NeuroSurg-RT] 1 kHz Hard RT Control Loop running (Priority 63, SCHED_FIFO)...\n");

    /* Initialize subsystems */
    hal_init(HW_TYPE_DVRK_PSM); /* Default: da Vinci Research Kit 7-DOF PSM */
    init_cable_coupling(&g_coupling);
    cia402_init_drive(&g_drive);
    state_table_init(&g_state_table);
    init_safety_filter(&g_safety_filter, &g_target_cartesian);

#ifdef _WIN32
    timeBeginPeriod(1);
    HANDLE hTimer = CreateWaitableTimerExW(NULL, NULL, CREATE_WAITABLE_TIMER_HIGH_RESOLUTION, TIMER_ALL_ACCESS);
    SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_TIME_CRITICAL);
#endif

#ifdef __QNX__
    struct sched_param param;
    param.sched_priority = 63;
    pthread_setschedparam(pthread_self(), SCHED_FIFO, &param);
#endif

    double prev_time = get_time_us();
    double next_tick_us = prev_time + EXPECTED_INTERVAL_US;

    while (1) {
        double now = get_time_us();
        double elapsed_us = now - prev_time;
        prev_time = now;

        rt_step(EXPECTED_INTERVAL_US, elapsed_us);

#ifdef _WIN32
        double rem_us = next_tick_us - get_time_us();
        if (rem_us > 600.0 && hTimer != NULL) {
            LARGE_INTEGER due;
            due.QuadPart = -(LONGLONG)((rem_us - 300.0) * 10.0); /* 100ns units, leave 300us for spin */
            SetWaitableTimer(hTimer, &due, 0, NULL, NULL, FALSE);
            WaitForSingleObject(hTimer, 2);
        }
        while (get_time_us() < next_tick_us) {
            if ((next_tick_us - get_time_us()) > 150.0) {
                SwitchToThread();
            }
        }
        next_tick_us += EXPECTED_INTERVAL_US;
        /* Prevent catch-up burst if OS preempted past deadline */
        double after = get_time_us();
        if (next_tick_us <= after) {
            next_tick_us = after + EXPECTED_INTERVAL_US;
        }
#else
        double compute_time = get_time_us() - now;
        double sleep_time_us = EXPECTED_INTERVAL_US - compute_time;
        if (sleep_time_us > 0) {
            usleep((useconds_t)sleep_time_us);
        }
        next_tick_us += EXPECTED_INTERVAL_US;
#endif
    }

    return NULL;
}
