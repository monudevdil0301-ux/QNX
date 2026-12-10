/**
 * @file safety_filters.c
 * @brief Safety filters implementation implementing Raven-II step-clipping and fault detection.
 */

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>
#include "safety_filters.h"

/* Max continuous joint torques for surgical actuators (N*m or N for insertion) */
static const double JOINT_TORQUE_LIMITS[ROBOT_NUM_JOINTS] = {
    2.5,  /* J1: Base Yaw (N*m) */
    2.5,  /* J2: Shoulder Pitch (N*m) */
    12.0, /* J3: Tool Insertion (N linear force) */
    1.2,  /* J4: Shaft Roll (N*m) */
    1.2,  /* J5: Wrist Pitch (N*m) */
    0.8,  /* J6: Wrist Yaw (N*m) */
    0.5   /* J7: Gripper (N*m) */
};

void init_safety_filter(safety_filter_state_t *filter, const vec3_t *initial_pos) {
    memset(filter, 0, sizeof(safety_filter_state_t));
    if (initial_pos) {
        filter->last_valid_pos = *initial_pos;
    }
}

/**
 * Raven-II Step-Clipping & Rate Limiting Filter
 * Returns true if step is safe or clipped, false if FATAL FAULT (> 75mm jump or NaN/Inf)
 */
bool filter_cartesian_step(safety_filter_state_t *filter, const vec3_t *cmd_pos, double dt_sec, vec3_t *safe_pos_out) {
    /* 1. Sanity check for numerical corruption (NaN or Inf) */
    if (isnan(cmd_pos->x) || isnan(cmd_pos->y) || isnan(cmd_pos->z) ||
        isinf(cmd_pos->x) || isinf(cmd_pos->y) || isinf(cmd_pos->z)) {
        filter->fault_count++;
        return false; /* Numerical fault */
    }

    /* 2. Compute commanded Cartesian delta */
    double dx = cmd_pos->x - filter->last_valid_pos.x;
    double dy = cmd_pos->y - filter->last_valid_pos.y;
    double dz = cmd_pos->z - filter->last_valid_pos.z;
    double step_magnitude = sqrt(dx*dx + dy*dy + dz*dz);

    /* 3. Check for Fatal Jump Fault (> 75 mm jump in 1 ms) */
    if (step_magnitude > RAVEN_MAX_CARTESIAN_FAULT_JUMP_MM) {
        filter->fault_count++;
        return false; /* Immediate FATAL FAULT */
    }

    /* 4. Raven-II Step-Clipping (Clamps jump to 15 mm) */
    double max_allowed_step = RAVEN_MAX_CARTESIAN_STEP_CLIP_MM;

    /* Velocity rate limiting (e.g. 100 mm/s) */
    double vel_limit_step = MAX_CARTESIAN_VELOCITY_MM_S * dt_sec;
    if (vel_limit_step < max_allowed_step) {
        max_allowed_step = vel_limit_step;
    }

    if (step_magnitude > max_allowed_step) {
        double scale = max_allowed_step / step_magnitude;
        dx *= scale;
        dy *= scale;
        dz *= scale;
        filter->clipped_step_count++;
    }

    /* 5. Update output position and state */
    safe_pos_out->x = filter->last_valid_pos.x + dx;
    safe_pos_out->y = filter->last_valid_pos.y + dy;
    safe_pos_out->z = filter->last_valid_pos.z + dz;

    filter->last_valid_vel.x = dx / dt_sec;
    filter->last_valid_vel.y = dy / dt_sec;
    filter->last_valid_vel.z = dz / dt_sec;
    filter->last_valid_pos = *safe_pos_out;

    return true;
}

/**
 * Check if tool shaft respects patient trocar RCM constraint
 */
bool check_rcm_safety(const trocar_rcm_t *trocar, const double q[ROBOT_NUM_JOINTS]) {
    double deviation = compute_rcm_deviation(trocar, q);
    return (deviation <= MAX_ALLOWABLE_RCM_ERROR_MM);
}

/**
 * Clamp joint torques to drive safety limits
 */
void clamp_joint_torques(double tau[ROBOT_NUM_JOINTS]) {
    for (int i = 0; i < ROBOT_NUM_JOINTS; i++) {
        if (tau[i] > JOINT_TORQUE_LIMITS[i]) {
            tau[i] = JOINT_TORQUE_LIMITS[i];
        } else if (tau[i] < -JOINT_TORQUE_LIMITS[i]) {
            tau[i] = -JOINT_TORQUE_LIMITS[i];
        }
    }
}
