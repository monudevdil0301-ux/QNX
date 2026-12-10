/**
 * @file safety_supervisor.h
 * @brief Independent Safety Supervisor for NeuroSurg-RT.
 * Enforces E-STOP, fault latching, explicit acknowledgement, joint/workspace/torque limits,
 * stale telemetry detection, and watchdog supervision independently of AI perception.
 */

#ifndef NEUROSURG_SAFETY_SUPERVISOR_H
#define NEUROSURG_SAFETY_SUPERVISOR_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "common.h"
#include "rcm_kinematics.h"

typedef enum {
    SAFETY_STATE_SAFE_IDLE      = 0, /* Non-actuating research default */
    SAFETY_STATE_MONITORING     = 1, /* Motion authorized, all invariants nominal */
    SAFETY_STATE_FAULT_LATCHED  = 2, /* Fault detected & latched; requires explicit ack */
    SAFETY_STATE_ESTOP          = 3  /* Hard emergency stop engaged; requires reset + ack */
} safety_state_t;

typedef enum {
    FAULT_NONE                  = 0,
    FAULT_ESTOP_TRIGGERED       = (1 << 0),
    FAULT_JOINT_POS_LIMIT       = (1 << 1),
    FAULT_JOINT_VEL_LIMIT       = (1 << 2),
    FAULT_TORQUE_LIMIT          = (1 << 3),
    FAULT_WORKSPACE_BOUNDARY    = (1 << 4),
    FAULT_RCM_DEVIATION         = (1 << 5),
    FAULT_INVALID_SENSOR        = (1 << 6),
    FAULT_STALE_TELEMETRY       = (1 << 7),
    FAULT_WATCHDOG_TIMEOUT      = (1 << 8),
    FAULT_STEP_JUMP_EXCEEDED    = (1 << 9),
    FAULT_AI_HAZARD_INTRUSION   = (1 << 10),
    FAULT_AI_WORKER_UNAVAILABLE = (1 << 11),
    FAULT_HAL_COMM_TIMEOUT      = (1 << 12)
} safety_fault_code_t;

typedef struct {
    safety_state_t state;
    uint32_t       active_fault_mask;
    uint32_t       latched_fault_mask;
    bool           fault_latched;
    bool           fault_acknowledged;
    bool           estop_engaged;
    bool           motion_authorized;
    uint64_t       last_sensor_ts_ns;
    uint64_t       last_watchdog_kick_ns;
    uint32_t       fault_event_count;
    uint32_t       recovery_count;
    char           fault_reason[160];
} safety_supervisor_t;

void safety_supervisor_init(safety_supervisor_t *sup);

/* Command & Motion Authorization */
bool safety_validate_cartesian_cmd(const safety_supervisor_t *sup, const vec3_t *cmd, char *err_buf, size_t err_len);
bool safety_authorize_motion(safety_supervisor_t *sup, bool authorize, char *err_buf, size_t err_len);

/* Independent 1 kHz Supervision Step */
bool safety_supervisor_step(
    safety_supervisor_t *sup,
    const joint_state_t *joints,
    const cartesian_pose_t *pose,
    double rcm_err_mm,
    double max_rcm_err_mm,
    uint64_t sensor_ts_ns,
    bool hal_healthy,
    const ai_perception_state_t *ai_state,
    uint64_t now_ns
);

/* Emergency Stop, Latching & Controlled Recovery */
void safety_trigger_estop(safety_supervisor_t *sup, const char *reason);
void safety_latch_fault(safety_supervisor_t *sup, uint32_t fault_bit, const char *reason);
bool safety_acknowledge_fault(safety_supervisor_t *sup, const char *operator_id);
bool safety_controlled_recovery(safety_supervisor_t *sup, char *err_buf, size_t err_len);
void safety_watchdog_kick(safety_supervisor_t *sup, uint64_t now_ns);

const char* safety_state_name(safety_state_t s);

#endif /* NEUROSURG_SAFETY_SUPERVISOR_H */
