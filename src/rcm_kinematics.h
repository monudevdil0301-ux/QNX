/**
 * @file rcm_kinematics.h
 * @brief Remote Center of Motion (RCM) trocar constraints, joint/workspace validation,
 *        singularity handling, and cable-coupling matrices.
 */

#ifndef NEUROSURG_RCM_KINEMATICS_H
#define NEUROSURG_RCM_KINEMATICS_H

#include <stdint.h>
#include <stdbool.h>

#define ROBOT_NUM_JOINTS 7

typedef struct {
    double x, y, z;
} vec3_t;

typedef struct {
    double data[3][3];
} mat3_t;

typedef struct {
    vec3_t position;         /* Coordinates of insertion hole (mm) */
    vec3_t normal;           /* Normal vector of trocar wall */
    double max_rcm_error_mm; /* Maximum allowed lateral deviation (mm) */
} trocar_rcm_t;

typedef struct {
    double C[ROBOT_NUM_JOINTS][ROBOT_NUM_JOINTS];     /* Motor to Joint: q = C * theta */
    double C_inv[ROBOT_NUM_JOINTS][ROBOT_NUM_JOINTS]; /* Joint to Motor: theta = C_inv * q */
} cable_coupling_t;

void init_cable_coupling(cable_coupling_t *cc);
void motor_to_joint_positions(const cable_coupling_t *cc, const double theta[ROBOT_NUM_JOINTS], double q[ROBOT_NUM_JOINTS]);
void joint_to_motor_torques(const cable_coupling_t *cc, const double tau_joint[ROBOT_NUM_JOINTS], double tau_motor[ROBOT_NUM_JOINTS]);

bool compute_forward_kinematics_trocar(const trocar_rcm_t *trocar, const double q[ROBOT_NUM_JOINTS], vec3_t *end_effector_pos, mat3_t *end_effector_rot);
void compute_forward_kinematics(const double q[ROBOT_NUM_JOINTS], vec3_t *end_effector_pos, mat3_t *end_effector_rot);
double compute_rcm_deviation(const trocar_rcm_t *trocar, const double q[ROBOT_NUM_JOINTS]);
bool enforce_rcm_nullspace_ik(const trocar_rcm_t *trocar, const vec3_t *target_pos, double q_in_out[ROBOT_NUM_JOINTS]);
bool validate_joint_limits(const double q[ROBOT_NUM_JOINTS]);

#endif /* NEUROSURG_RCM_KINEMATICS_H */
