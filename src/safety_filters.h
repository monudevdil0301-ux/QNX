/**
 * @file safety_filters.h
 * @brief Safety filters, step-clipping, and torque saturation.
 * Directly based on uw-biorobotics/raven2 and dVRK safety layers.
 */

#ifndef NEUROSURG_SAFETY_FILTERS_H
#define NEUROSURG_SAFETY_FILTERS_H

#include <stdbool.h>
#include "rcm_kinematics.h"

/* Raven-II Safety Constants */
#define RAVEN_MAX_CARTESIAN_STEP_CLIP_MM   15.0  /* Jumps larger than this are clamped to 15 mm */
#define RAVEN_MAX_CARTESIAN_FAULT_JUMP_MM  75.0  /* Jumps larger than 75 mm trigger immediate FATAL FAULT */
#define MAX_CARTESIAN_VELOCITY_MM_S       100.0  /* 100 mm/s max speed in patient cavity */
#define MAX_CARTESIAN_ACCEL_MM_S2         500.0  /* 500 mm/s^2 max acceleration */
#define MAX_ALLOWABLE_RCM_ERROR_MM          3.0  /* 3 mm max lateral deviation at incision */

typedef struct {
    vec3_t last_valid_pos;
    vec3_t last_valid_vel;
    uint32_t clipped_step_count;
    uint32_t fault_count;
} safety_filter_state_t;

void init_safety_filter(safety_filter_state_t *filter, const vec3_t *initial_pos);
bool filter_cartesian_step(safety_filter_state_t *filter, const vec3_t *cmd_pos, double dt_sec, vec3_t *safe_pos_out);
bool check_rcm_safety(const trocar_rcm_t *trocar, const double q[ROBOT_NUM_JOINTS]);
void clamp_joint_torques(double tau[ROBOT_NUM_JOINTS]);

#endif /* NEUROSURG_SAFETY_FILTERS_H */
