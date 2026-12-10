/**
 * @file rcm_kinematics.h
 * @brief Remote Center of Motion (RCM) trocar constraints and cable-coupling matrices.
 * Derived from jhu-dvrk/sawIntuitiveResearchKit and uw-biorobotics/raven2.
 */

#ifndef NEUROSURG_RCM_KINEMATICS_H
#define NEUROSURG_RCM_KINEMATICS_H

#include <stdint.h>
#include <stdbool.h>

#define ROBOT_NUM_JOINTS 7

/* 3D Vector & Transform */
typedef struct {
    double x, y, z;
} vec3_t;

typedef struct {
    double data[3][3];
} mat3_t;

/* Trocar Incision Point in Robot Base Frame */
typedef struct {
    vec3_t position;        /* Coordinates of insertion hole (mm) */
    vec3_t normal;          /* Normal vector of patient abdominal wall */
    double max_rcm_error_mm;/* Maximum allowed lateral deviation before safety trip (e.g. 3.0 mm) */
} trocar_rcm_t;

/* Cable Coupling Decoupling Matrix (Raven-II & dVRK EndoWrist) */
typedef struct {
    double C[ROBOT_NUM_JOINTS][ROBOT_NUM_JOINTS];     /* Motor to Joint: q = C * theta */
    double C_inv[ROBOT_NUM_JOINTS][ROBOT_NUM_JOINTS]; /* Joint to Motor: theta = C_inv * q */
} cable_coupling_t;

/* Kinematic Functions */
void init_cable_coupling(cable_coupling_t *cc);
void motor_to_joint_positions(const cable_coupling_t *cc, const double theta[ROBOT_NUM_JOINTS], double q[ROBOT_NUM_JOINTS]);
void joint_to_motor_torques(const cable_coupling_t *cc, const double tau_joint[ROBOT_NUM_JOINTS], double tau_motor[ROBOT_NUM_JOINTS]);

/* RCM Kinematics */
void compute_forward_kinematics(const double q[ROBOT_NUM_JOINTS], vec3_t *end_effector_pos, mat3_t *end_effector_rot);
double compute_rcm_deviation(const trocar_rcm_t *trocar, const double q[ROBOT_NUM_JOINTS]);
bool enforce_rcm_nullspace_ik(const trocar_rcm_t *trocar, const vec3_t *target_pos, double q_in_out[ROBOT_NUM_JOINTS]);

#endif /* NEUROSURG_RCM_KINEMATICS_H */
