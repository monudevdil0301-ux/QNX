/**
 * @file hal_robot.h
 * @brief Hardware Abstraction Layer (HAL) for NeuroSurg-RT.
 * Explicitly separates unavailable physical robot interfaces from the verified
 * 7-DOF Software Plant Model (labelled SIMULATED).
 */

#ifndef NEUROSURG_HAL_ROBOT_H
#define NEUROSURG_HAL_ROBOT_H

#include <stdint.h>
#include <stdbool.h>
#include "common.h"

typedef enum {
    HW_TYPE_SIMULATED_PLANT  = 0, /* 7-DOF Software Plant Model (SIMULATED) */
    HW_TYPE_PHYSICAL_STUB    = 1  /* Unverified physical hardware placeholder (UNAVAILABLE) */
} hardware_type_t;

typedef enum {
    HW_AVAIL_SIMULATED   = 0,
    HW_AVAIL_UNAVAILABLE = 1,
    HW_AVAIL_CONNECTED   = 2
} hardware_availability_t;

typedef struct {
    bool   inject_sensor_nan;
    bool   inject_stale_sensor;
    bool   inject_comm_timeout;
    double sensor_noise_std;   /* Gaussian noise std dev (rad / mm) */
    double comm_delay_ms;      /* Simulated bus delay (ms) */
} hal_fault_config_t;

typedef struct {
    hardware_type_t         hw_type;
    hardware_availability_t availability;
    char                    hw_name[64];
    char                    interface_type[48];
    char                    availability_label[24]; /* "SIMULATED" or "UNAVAILABLE" */
    bool                    is_connected;
    bool                    comm_healthy;
    double                  round_trip_latency_us;
    float                   bus_voltage_v;
    float                   motor_temps_c[ROBOT_NUM_JOINTS];
    uint32_t                packets_sent;
    uint32_t                packets_received;
    uint32_t                comm_timeouts;
    uint32_t                reconnect_attempts;
    uint64_t                last_rx_ts_ns;
    hal_fault_config_t      fault_cfg;
} hardware_config_t;

/* HAL Lifecycle & Discovery */
void hal_init(hardware_type_t default_type);
bool hal_switch_hardware(hardware_type_t new_type);
bool hal_discover_hardware(char *report_buf, size_t buf_len);
bool hal_check_comm_health(uint64_t now_ns);
bool hal_attempt_reconnect(void);

/* Real-Time Plant I/O */
bool hal_read_feedback(joint_state_t *feedback, uint64_t *sensor_ts_out);
bool hal_write_commands(const joint_state_t *cmd, bool motion_authorized, bool estop_engaged, double dt_sec);

/* Fault & Noise Configuration (for testing) */
void hal_set_noise_and_delay(double noise_std, double delay_ms);
void hal_set_fault_injection(bool inject_nan, bool inject_stale, bool inject_comm_timeout);
const hardware_config_t* hal_get_config(void);

#endif /* NEUROSURG_HAL_ROBOT_H */
