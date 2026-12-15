/**
 * @file safety_supervisor.c
 * @brief Independent Safety Supervisor implementation.
 * Verifies active fault clearance, sensor freshness, comm health, and E-STOP reset
 * confirmation before permitting controlled recovery to SAFE_IDLE.
 */

#include <stdio.h>
#include <string.h>
#include <math.h>
#include "safety_supervisor.h"

static const double JOINT_POS_MIN[ROBOT_NUM_JOINTS] = { -3.1416,  0.10,   20.0, -3.1416, -1.5708, -1.5708, 0.0 };
static const double JOINT_POS_MAX[ROBOT_NUM_JOINTS] = {  3.1416,  3.0416, 260.0,  3.1416,  1.5708,  1.5708, 1.0 };
static const double JOINT_VEL_MAX[ROBOT_NUM_JOINTS] = { 2.5, 2.5, 180.0, 6.0, 6.0, 6.0, 4.0 };
static const double JOINT_TORQUE_MAX[ROBOT_NUM_JOINTS] = { 3.0, 3.0, 15.0, 1.5, 1.5, 1.0, 0.8 };

#define WS_MIN_X -85.0
#define WS_MAX_X  85.0
#define WS_MIN_Y -85.0
#define WS_MAX_Y  85.0
#define WS_MIN_Z  30.0
#define WS_MAX_Z 210.0

#define STALE_SENSOR_NS     250000000ULL /* 250 ms */
#define WATCHDOG_TIMEOUT_NS 500000000ULL /* 500 ms */

void safety_supervisor_init(safety_supervisor_t *sup) {
    memset(sup, 0, sizeof(safety_supervisor_t));
    sup->state = SAFETY_STATE_SAFE_IDLE;
    sup->motion_authorized = false;
    uint64_t now = neurosurg_monotonic_ns();
    sup->last_sensor_ts_ns = now;
    sup->last_watchdog_kick_ns = now;
    snprintf(sup->fault_reason, sizeof(sup->fault_reason), "Nominal safe idle (motion un-authorized)");
}

const char* safety_state_name(safety_state_t s) {
    switch (s) {
        case SAFETY_STATE_SAFE_IDLE:     return "SAFE_IDLE";
        case SAFETY_STATE_MONITORING:    return "MONITORING";
        case SAFETY_STATE_FAULT_LATCHED: return "FAULT_LATCHED";
        case SAFETY_STATE_ESTOP:         return "ESTOP";
        default:                         return "UNKNOWN";
    }
}

void safety_latch_fault(safety_supervisor_t *sup, uint32_t fault_bit, const char *reason) {
    sup->active_fault_mask |= fault_bit;
    sup->latched_fault_mask |= fault_bit;
    sup->fault_latched = true;
    sup->fault_acknowledged = false;
    sup->motion_authorized = false;
    if (sup->state != SAFETY_STATE_ESTOP) {
        sup->state = SAFETY_STATE_FAULT_LATCHED;
    }
    sup->fault_event_count++;
    if (reason && reason[0] != '\0') {
        snprintf(sup->fault_reason, sizeof(sup->fault_reason), "%s", reason);
    }
}

void safety_trigger_estop(safety_supervisor_t *sup, const char *reason) {
    sup->estop_engaged = true;
    sup->estop_reset_confirmed = false;
    sup->state = SAFETY_STATE_ESTOP;
    safety_latch_fault(sup, FAULT_ESTOP_TRIGGERED, reason ? reason : "Emergency stop engaged");
}

bool safety_acknowledge_fault(safety_supervisor_t *sup, const char *operator_id) {
    if (!sup->fault_latched && !sup->estop_engaged) {
        return true;
    }
    sup->fault_acknowledged = true;
    snprintf(sup->fault_reason, sizeof(sup->fault_reason),
             "Fault acknowledged by %s",
             (operator_id && operator_id[0]) ? operator_id : "operator");
    return true;
}

bool safety_confirm_estop_reset(safety_supervisor_t *sup, const char *operator_id) {
    if (!sup->estop_engaged) {
        sup->estop_reset_confirmed = true;
        return true;
    }
    sup->estop_reset_confirmed = true;
    snprintf(sup->fault_reason, sizeof(sup->fault_reason),
             "Physical E-STOP reset confirmed by %s",
             (operator_id && operator_id[0]) ? operator_id : "operator");
    return true;
}

static bool check_physical_invariants(
    const joint_state_t *joints,
    const cartesian_pose_t *pose,
    double rcm_err_mm,
    double max_rcm_err_mm,
    uint32_t *fault_bit_out,
    char *reason_out,
    size_t reason_len
) {
    if (!joints || !pose ||
        isnan(pose->x) || isnan(pose->y) || isnan(pose->z) ||
        isinf(pose->x) || isinf(pose->y) || isinf(pose->z) ||
        isnan(rcm_err_mm) || isinf(rcm_err_mm)) {
        *fault_bit_out = FAULT_INVALID_SENSOR;
        snprintf(reason_out, reason_len, "Invalid sensor telemetry (NaN/Inf)");
        return false;
    }

    for (int i = 0; i < ROBOT_NUM_JOINTS; i++) {
        if (isnan(joints->q[i]) || isinf(joints->q[i]) ||
            isnan(joints->qd[i]) || isinf(joints->qd[i]) ||
            isnan(joints->tau[i]) || isinf(joints->tau[i])) {
            *fault_bit_out = FAULT_INVALID_SENSOR;
            snprintf(reason_out, reason_len, "Non-finite joint sensor reading (NaN/Inf)");
            return false;
        }
        if (joints->q[i] < JOINT_POS_MIN[i] || joints->q[i] > JOINT_POS_MAX[i]) {
            *fault_bit_out = FAULT_JOINT_POS_LIMIT;
            snprintf(reason_out, reason_len, "Joint J%d position %.3f outside [%.2f, %.2f]",
                     i + 1, joints->q[i], JOINT_POS_MIN[i], JOINT_POS_MAX[i]);
            return false;
        }
        if (fabs(joints->qd[i]) > JOINT_VEL_MAX[i]) {
            *fault_bit_out = FAULT_JOINT_VEL_LIMIT;
            snprintf(reason_out, reason_len, "Joint J%d velocity %.2f exceeds limit %.2f",
                     i + 1, joints->qd[i], JOINT_VEL_MAX[i]);
            return false;
        }
        if (fabs(joints->tau[i]) > JOINT_TORQUE_MAX[i]) {
            *fault_bit_out = FAULT_TORQUE_LIMIT;
            snprintf(reason_out, reason_len, "Joint J%d torque %.2f exceeds limit %.2f",
                     i + 1, joints->tau[i], JOINT_TORQUE_MAX[i]);
            return false;
        }
    }

    if (pose->x < WS_MIN_X || pose->x > WS_MAX_X ||
        pose->y < WS_MIN_Y || pose->y > WS_MAX_Y ||
        pose->z < WS_MIN_Z || pose->z > WS_MAX_Z) {
        *fault_bit_out = FAULT_WORKSPACE_BOUNDARY;
        snprintf(reason_out, reason_len, "End-effector exceeded surgical cavity workspace");
        return false;
    }
    if (rcm_err_mm > max_rcm_err_mm) {
        *fault_bit_out = FAULT_RCM_DEVIATION;
        snprintf(reason_out, reason_len, "RCM lateral deviation %.2f mm exceeded %.2f mm", rcm_err_mm, max_rcm_err_mm);
        return false;
    }
    return true;
}

bool safety_controlled_recovery(
    safety_supervisor_t *sup,
    const joint_state_t *joints,
    const cartesian_pose_t *pose,
    double rcm_err_mm,
    double max_rcm_err_mm,
    uint64_t sensor_ts_ns,
    bool hal_healthy,
    const ai_perception_state_t *ai_state,
    uint64_t now_ns,
    char *err_buf,
    size_t err_len
) {
    /* 1. Explicit fault acknowledgement required */
    if (sup->fault_latched && !sup->fault_acknowledged) {
        if (err_buf) snprintf(err_buf, err_len, "Recovery denied: fault must be explicitly acknowledged first");
        return false;
    }

    /* 2. Physical E-STOP reset confirmation required */
    if (sup->estop_engaged && !sup->estop_reset_confirmed) {
        if (err_buf) snprintf(err_buf, err_len, "Recovery denied: physical E-STOP reset confirmation required");
        return false;
    }

    /* 3. Verify communication health & sensor freshness */
    if (!hal_healthy) {
        if (err_buf) snprintf(err_buf, err_len, "Recovery denied: HAL communication unhealthy");
        return false;
    }
    if (sensor_ts_ns == 0 || (now_ns > sensor_ts_ns && (now_ns - sensor_ts_ns) > STALE_SENSOR_NS)) {
        if (err_buf) snprintf(err_buf, err_len, "Recovery denied: sensor telemetry is stale");
        return false;
    }

    /* 4. Verify controller watchdog recovery */
    if (now_ns > sup->last_watchdog_kick_ns && (now_ns - sup->last_watchdog_kick_ns) > WATCHDOG_TIMEOUT_NS) {
        if (err_buf) snprintf(err_buf, err_len, "Recovery denied: controller watchdog timeout active");
        return false;
    }

    /* 5. Verify AI hazard clearance & AI freshness when clearing an AI fault */
    if (sup->latched_fault_mask & (FAULT_AI_HAZARD_INTRUSION | FAULT_AI_WORKER_UNAVAILABLE)) {
        if (!ai_state || !ai_state->worker_alive) {
            if (err_buf) snprintf(err_buf, err_len, "Recovery denied: AI worker unavailable; cannot clear AI fault");
            return false;
        }
        if (!ai_state->perception_valid) {
            if (err_buf) snprintf(err_buf, err_len, "Recovery denied: AI perception %s; missing/corrupt input cannot clear AI hazard",
                                  ai_state->status_kind[0] ? ai_state->status_kind : "INVALID");
            return false;
        }
        if (ai_state->last_valid_ts_ns == 0 ||
            (now_ns > ai_state->last_valid_ts_ns && (now_ns - ai_state->last_valid_ts_ns) > 1000000000ULL)) {
            if (err_buf) snprintf(err_buf, err_len, "Recovery denied: AI perception is stale (>1000ms)");
            return false;
        }
    }
    if (ai_state && ai_state->restricted_zone_intrusion && ai_state->confidence >= 0.5) {
        if (err_buf) snprintf(err_buf, err_len, "Recovery denied: active AI restricted-zone hazard");
        return false;
    }

    /* 6. Verify active physical fault conditions are cleared */
    uint32_t fbit = FAULT_NONE;
    char freason[160] = {0};
    if (!check_physical_invariants(joints, pose, rcm_err_mm, max_rcm_err_mm, &fbit, freason, sizeof(freason))) {
        if (err_buf) snprintf(err_buf, err_len, "Recovery denied (active fault persists): %s", freason);
        return false;
    }

    /* 7. Clear latched faults into SAFE_IDLE; NEVER restore motion authorization automatically */
    sup->estop_engaged = false;
    sup->estop_reset_confirmed = false;
    sup->fault_latched = false;
    sup->fault_acknowledged = false;
    sup->active_fault_mask = FAULT_NONE;
    sup->latched_fault_mask = FAULT_NONE;
    sup->motion_authorized = false;
    sup->state = SAFETY_STATE_SAFE_IDLE;
    sup->recovery_count++;
    sup->last_watchdog_kick_ns = now_ns;
    sup->last_sensor_ts_ns = sensor_ts_ns;
    snprintf(sup->fault_reason, sizeof(sup->fault_reason), "Controlled recovery to SAFE_IDLE complete (motion remains un-authorized)");
    return true;
}

void safety_watchdog_kick(safety_supervisor_t *sup, uint64_t now_ns) {
    sup->last_watchdog_kick_ns = now_ns;
}

bool safety_validate_cartesian_cmd(const safety_supervisor_t *sup, const vec3_t *cmd, char *err_buf, size_t err_len) {
    if (!cmd) {
        if (err_buf) snprintf(err_buf, err_len, "Null Cartesian command");
        return false;
    }
    if (isnan(cmd->x) || isnan(cmd->y) || isnan(cmd->z) ||
        isinf(cmd->x) || isinf(cmd->y) || isinf(cmd->z)) {
        if (err_buf) snprintf(err_buf, err_len, "Non-finite Cartesian command (NaN/Inf)");
        return false;
    }
    if (cmd->x < WS_MIN_X || cmd->x > WS_MAX_X ||
        cmd->y < WS_MIN_Y || cmd->y > WS_MAX_Y ||
        cmd->z < WS_MIN_Z || cmd->z > WS_MAX_Z) {
        if (err_buf) snprintf(err_buf, err_len, "Command (%.1f, %.1f, %.1f) outside workspace bounds",
                              cmd->x, cmd->y, cmd->z);
        return false;
    }
    if (sup->estop_engaged || sup->fault_latched) {
        if (err_buf) snprintf(err_buf, err_len, "Command rejected: safety fault latched or E-STOP active");
        return false;
    }
    return true;
}

bool safety_authorize_motion(safety_supervisor_t *sup, bool authorize, char *err_buf, size_t err_len) {
    if (authorize) {
        if (sup->estop_engaged || sup->fault_latched) {
            if (err_buf) snprintf(err_buf, err_len, "Cannot authorize motion while fault is latched or E-STOP active");
            return false;
        }
        sup->motion_authorized = true;
        sup->state = SAFETY_STATE_MONITORING;
        return true;
    } else {
        sup->motion_authorized = false;
        if (!sup->fault_latched && !sup->estop_engaged) {
            sup->state = SAFETY_STATE_SAFE_IDLE;
        }
        return true;
    }
}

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
) {
    sup->active_fault_mask = FAULT_NONE;

    if (sup->estop_engaged) {
        sup->active_fault_mask |= FAULT_ESTOP_TRIGGERED;
        return false;
    }

    uint32_t fbit = FAULT_NONE;
    char freason[160] = {0};
    if (!check_physical_invariants(joints, pose, rcm_err_mm, max_rcm_err_mm, &fbit, freason, sizeof(freason))) {
        safety_latch_fault(sup, fbit, freason);
        return false;
    }

    if (sensor_ts_ns > 0) {
        sup->last_sensor_ts_ns = sensor_ts_ns;
    }
    if (sup->motion_authorized) {
        if (now_ns > sup->last_sensor_ts_ns && (now_ns - sup->last_sensor_ts_ns) > STALE_SENSOR_NS) {
            safety_latch_fault(sup, FAULT_STALE_TELEMETRY, "Stale sensor telemetry (>250ms)");
            return false;
        }
        if (now_ns > sup->last_watchdog_kick_ns && (now_ns - sup->last_watchdog_kick_ns) > WATCHDOG_TIMEOUT_NS) {
            safety_latch_fault(sup, FAULT_WATCHDOG_TIMEOUT, "Controller watchdog timeout (>500ms)");
            return false;
        }
        if (!hal_healthy) {
            safety_latch_fault(sup, FAULT_HAL_COMM_TIMEOUT, "HAL communication health check failed");
            return false;
        }
    }

    if (ai_state && sup->motion_authorized) {
        if (ai_state->restricted_zone_intrusion && ai_state->confidence >= 0.5) {
            char msg[160];
            snprintf(msg, sizeof(msg), "AI Perception hazard: restricted zone intrusion (conf %.2f, dist %.1fmm)",
                     ai_state->confidence, ai_state->obstacle_distance_mm);
            safety_latch_fault(sup, FAULT_AI_HAZARD_INTRUSION, msg);
            return false;
        }
    }

    return !sup->fault_latched;
}
