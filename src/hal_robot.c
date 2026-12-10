/**
 * @file hal_robot.c
 * @brief Hardware Abstraction Layer with 7-DOF Software Plant Model (SIMULATED).
 * No physical robot hardware is claimed as connected unless explicitly verified.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "hal_robot.h"

static hardware_config_t g_hw_config;
static joint_state_t     g_plant_state;
static uint32_t          g_rng_state = 0x12345678u;

/* Mechanical Joint Limits for Software Plant */
static const double PLANT_Q_MIN[ROBOT_NUM_JOINTS] = { -3.1416, 0.10,   20.0, -3.1416, -1.5708, -1.5708, 0.0 };
static const double PLANT_Q_MAX[ROBOT_NUM_JOINTS] = {  3.1416, 3.0416, 260.0,  3.1416,  1.5708,  1.5708, 1.0 };

static double fast_gaussian_noise(double std_dev) {
    if (std_dev <= 0.0) return 0.0;
    /* Box-Muller approximation using LCG */
    g_rng_state = g_rng_state * 1664525u + 1013904223u;
    double u1 = ((g_rng_state >> 8) & 0xFFFFFF) / (double)0x1000000;
    g_rng_state = g_rng_state * 1664525u + 1013904223u;
    double u2 = ((g_rng_state >> 8) & 0xFFFFFF) / (double)0x1000000;
    if (u1 < 1e-7) u1 = 1e-7;
    double z0 = sqrt(-2.0 * log(u1)) * cos(6.28318530718 * u2);
    return z0 * std_dev;
}

void hal_init(hardware_type_t default_type) {
    memset(&g_plant_state, 0, sizeof(g_plant_state));
    /* Initial safe home pose: (0, 0, 120mm) -> q0=0, q1=pi/2, q2=120, q6=0.35 */
    g_plant_state.q[0] = 0.0;
    g_plant_state.q[1] = 1.57079632679;
    g_plant_state.q[2] = 120.0;
    g_plant_state.q[6] = 0.35;

    hal_switch_hardware(default_type);
}

bool hal_switch_hardware(hardware_type_t new_type) {
    memset(&g_hw_config, 0, sizeof(g_hw_config));
    g_hw_config.hw_type = new_type;

    if (new_type == HW_TYPE_SIMULATED_PLANT) {
        g_hw_config.availability = HW_AVAIL_SIMULATED;
        snprintf(g_hw_config.hw_name, sizeof(g_hw_config.hw_name), "7-DOF Software Plant Model (SIMULATED)");
        snprintf(g_hw_config.interface_type, sizeof(g_hw_config.interface_type), "In-Process 1 kHz Dynamics Model");
        snprintf(g_hw_config.availability_label, sizeof(g_hw_config.availability_label), "SIMULATED");
        g_hw_config.is_connected = true;
        g_hw_config.comm_healthy = true;
        g_hw_config.round_trip_latency_us = 12.0;
        g_hw_config.bus_voltage_v = 48.0f;
    } else {
        g_hw_config.availability = HW_AVAIL_UNAVAILABLE;
        snprintf(g_hw_config.hw_name, sizeof(g_hw_config.hw_name), "Physical Robot Interface (UNAVAILABLE)");
        snprintf(g_hw_config.interface_type, sizeof(g_hw_config.interface_type), "No Physical Arm Attached");
        snprintf(g_hw_config.availability_label, sizeof(g_hw_config.availability_label), "UNAVAILABLE");
        g_hw_config.is_connected = false;
        g_hw_config.comm_healthy = false;
        g_hw_config.round_trip_latency_us = 0.0;
        g_hw_config.bus_voltage_v = 0.0f;
    }

    for (int i = 0; i < ROBOT_NUM_JOINTS; i++) {
        g_hw_config.motor_temps_c[i] = (new_type == HW_TYPE_SIMULATED_PLANT) ? (30.0f + 0.3f * i) : 0.0f;
    }
    g_hw_config.last_rx_ts_ns = neurosurg_monotonic_ns();
    g_hw_config.fault_cfg.sensor_noise_std = 0.0002;
    g_hw_config.fault_cfg.comm_delay_ms = 0.1;
    return true;
}

bool hal_discover_hardware(char *report_buf, size_t buf_len) {
    if (!report_buf || buf_len == 0) return false;
    snprintf(report_buf, buf_len,
             "{\"devices\":[{\"id\":0,\"name\":\"7-DOF Software Plant Model\",\"status\":\"SIMULATED\"},"
             "{\"id\":1,\"name\":\"Physical Fieldbus Arm\",\"status\":\"UNAVAILABLE\"}]}");
    return true;
}

bool hal_check_comm_health(uint64_t now_ns) {
    if (g_hw_config.availability == HW_AVAIL_UNAVAILABLE) {
        g_hw_config.comm_healthy = false;
        return false;
    }
    if (g_hw_config.fault_cfg.inject_comm_timeout) {
        g_hw_config.comm_healthy = false;
        g_hw_config.comm_timeouts++;
        return false;
    }
    if (now_ns > g_hw_config.last_rx_ts_ns && (now_ns - g_hw_config.last_rx_ts_ns) > 250000000ULL) {
        g_hw_config.comm_healthy = false;
        g_hw_config.comm_timeouts++;
        return false;
    }
    g_hw_config.comm_healthy = true;
    return true;
}

bool hal_attempt_reconnect(void) {
    g_hw_config.reconnect_attempts++;
    if (g_hw_config.hw_type == HW_TYPE_SIMULATED_PLANT) {
        g_hw_config.fault_cfg.inject_comm_timeout = false;
        g_hw_config.is_connected = true;
        g_hw_config.comm_healthy = true;
        g_hw_config.last_rx_ts_ns = neurosurg_monotonic_ns();
        return true;
    }
    /* Physical hardware remains UNAVAILABLE on this host */
    return false;
}

bool hal_read_feedback(joint_state_t *feedback, uint64_t *sensor_ts_out) {
    if (!feedback) return false;
    if (g_hw_config.availability == HW_AVAIL_UNAVAILABLE || g_hw_config.fault_cfg.inject_comm_timeout) {
        return false;
    }

    uint64_t now = neurosurg_monotonic_ns();
    if (!g_hw_config.fault_cfg.inject_stale_sensor) {
        g_hw_config.last_rx_ts_ns = now;
    }
    if (sensor_ts_out) {
        *sensor_ts_out = g_hw_config.last_rx_ts_ns;
    }

    for (int i = 0; i < ROBOT_NUM_JOINTS; i++) {
        double noise = fast_gaussian_noise(g_hw_config.fault_cfg.sensor_noise_std);
        feedback->q[i]   = g_plant_state.q[i] + noise;
        feedback->qd[i]  = g_plant_state.qd[i];
        feedback->tau[i] = g_plant_state.tau[i];
    }

    if (g_hw_config.fault_cfg.inject_sensor_nan) {
        feedback->q[0] = NAN;
    }

    g_hw_config.packets_received++;
    g_hw_config.round_trip_latency_us = 12.0 + g_hw_config.fault_cfg.comm_delay_ms * 1000.0;
    return true;
}

bool hal_write_commands(const joint_state_t *cmd, bool motion_authorized, bool estop_engaged, double dt_sec) {
    if (!cmd) return false;
    if (g_hw_config.availability == HW_AVAIL_UNAVAILABLE || g_hw_config.fault_cfg.inject_comm_timeout) {
        return false;
    }

    if (dt_sec <= 0.0 || dt_sec > 0.05) dt_sec = 0.001;

    /* Validate finite command values */
    for (int i = 0; i < ROBOT_NUM_JOINTS; i++) {
        if (isnan(cmd->q[i]) || isinf(cmd->q[i])) {
            return false;
        }
    }

    if (estop_engaged || !motion_authorized) {
        /* E-STOP / Non-actuating mode: brake velocities to 0, hold position */
        for (int i = 0; i < ROBOT_NUM_JOINTS; i++) {
            g_plant_state.qd[i] *= 0.5;
            if (fabs(g_plant_state.qd[i]) < 1e-4) g_plant_state.qd[i] = 0.0;
            g_plant_state.tau[i] = 0.0;
        }
        g_hw_config.packets_sent++;
        return true;
    }

    /* First-order actuator + PD torque plant dynamics with mechanical stops */
    const double kp = 12.0;
    const double kd = 1.8;
    for (int i = 0; i < ROBOT_NUM_JOINTS; i++) {
        double target = cmd->q[i];
        if (target < PLANT_Q_MIN[i]) target = PLANT_Q_MIN[i];
        if (target > PLANT_Q_MAX[i]) target = PLANT_Q_MAX[i];

        double err = target - g_plant_state.q[i];
        double desired_vel = err / dt_sec;
        double max_vel = (i == 2) ? 150.0 : 2.0;
        if (desired_vel > max_vel) desired_vel = max_vel;
        if (desired_vel < -max_vel) desired_vel = -max_vel;

        /* Smooth actuator lag (tau_act = 8ms) */
        double alpha = dt_sec / (0.008 + dt_sec);
        g_plant_state.qd[i] = g_plant_state.qd[i] + alpha * (desired_vel - g_plant_state.qd[i]);
        g_plant_state.q[i] += g_plant_state.qd[i] * dt_sec;

        if (g_plant_state.q[i] < PLANT_Q_MIN[i]) { g_plant_state.q[i] = PLANT_Q_MIN[i]; g_plant_state.qd[i] = 0.0; }
        if (g_plant_state.q[i] > PLANT_Q_MAX[i]) { g_plant_state.q[i] = PLANT_Q_MAX[i]; g_plant_state.qd[i] = 0.0; }

        g_plant_state.tau[i] = kp * err - kd * g_plant_state.qd[i];
        if (g_plant_state.tau[i] > 2.0) g_plant_state.tau[i] = 2.0;
        if (g_plant_state.tau[i] < -2.0) g_plant_state.tau[i] = -2.0;

        /* Subtle thermal rise under load */
        g_hw_config.motor_temps_c[i] = 30.0f + (float)fabs(g_plant_state.tau[i]) * 1.5f;
    }

    g_hw_config.packets_sent++;
    return true;
}

void hal_set_noise_and_delay(double noise_std, double delay_ms) {
    if (noise_std >= 0.0 && noise_std <= 0.1) g_hw_config.fault_cfg.sensor_noise_std = noise_std;
    if (delay_ms >= 0.0 && delay_ms <= 100.0) g_hw_config.fault_cfg.comm_delay_ms = delay_ms;
}

void hal_set_fault_injection(bool inject_nan, bool inject_stale, bool inject_comm_timeout) {
    g_hw_config.fault_cfg.inject_sensor_nan = inject_nan;
    g_hw_config.fault_cfg.inject_stale_sensor = inject_stale;
    g_hw_config.fault_cfg.inject_comm_timeout = inject_comm_timeout;
}

const hardware_config_t* hal_get_config(void) {
    return &g_hw_config;
}
