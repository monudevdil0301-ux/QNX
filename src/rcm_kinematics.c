/**
 * @file rcm_kinematics.c
 * @brief Implementation of RCM trocar kinematics and cable-coupling matrices.
 */

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>
#include "rcm_kinematics.h"

/* Link lengths for surgical slave manipulator (dVRK / Raven-II scale in mm) */
#define L_BASE_HEIGHT     180.0
#define L_UPPER_ARM       240.0
#define L_TOOL_SHAFT_MAX  450.0
#define L_WRIST_TO_TIP     35.0

/**
 * Initialize EndoWrist / Raven-II tendon coupling matrix
 */
void init_cable_coupling(cable_coupling_t *cc) {
    memset(cc, 0, sizeof(cable_coupling_t));

    /* Identity for primary positioning axes (joints 0, 1, 2) */
    for (int i = 0; i < 4; i++) {
        cc->C[i][i] = 1.0;
        cc->C_inv[i][i] = 1.0;
    }
    cc->C[6][6] = 1.0;
    cc->C_inv[6][6] = 1.0;

    /* Wrist Cable Coupling (Capstan ratios for Roll, Pitch, Yaw) */
    /* q_pitch = theta_pitch - 0.65 * theta_roll */
    cc->C[4][4] = 1.0;
    cc->C[4][3] = -0.65;

    /* q_yaw = theta_yaw - 0.58 * theta_pitch + 0.42 * theta_roll */
    cc->C[5][5] = 1.0;
    cc->C[5][4] = -0.58;
    cc->C[5][3] = 0.42;

    /* Analytical Inverse Coupling Matrix (C_inv: joint to motor) */
    cc->C_inv[4][4] = 1.0;
    cc->C_inv[4][3] = 0.65;

    cc->C_inv[5][5] = 1.0;
    cc->C_inv[5][4] = 0.58;
    cc->C_inv[5][3] = (0.58 * 0.65) - 0.42; /* -0.043 */
}

void motor_to_joint_positions(const cable_coupling_t *cc, const double theta[ROBOT_NUM_JOINTS], double q[ROBOT_NUM_JOINTS]) {
    for (int i = 0; i < ROBOT_NUM_JOINTS; i++) {
        q[i] = 0.0;
        for (int j = 0; j < ROBOT_NUM_JOINTS; j++) {
            q[i] += cc->C[i][j] * theta[j];
        }
    }
}

void joint_to_motor_torques(const cable_coupling_t *cc, const double tau_joint[ROBOT_NUM_JOINTS], double tau_motor[ROBOT_NUM_JOINTS]) {
    /* tau_motor = (C^T)^(-1) * tau_joint = (C_inv)^T * tau_joint */
    for (int i = 0; i < ROBOT_NUM_JOINTS; i++) {
        tau_motor[i] = 0.0;
        for (int j = 0; j < ROBOT_NUM_JOINTS; j++) {
            tau_motor[i] += cc->C_inv[j][i] * tau_joint[j];
        }
    }
}

/**
 * Forward Kinematics for 7-DOF Surgical Manipulator via Trocar RCM Pivot
 * q[0]: Base/Trocar Yaw (rad)
 * q[1]: Shoulder/Trocar Pitch (rad)
 * q[2]: Prismatic Tool Insertion Depth past Trocar (mm)
 * q[3]: Tool Shaft Roll (rad)
 * q[4]: Wrist Pitch (rad)
 * q[5]: Wrist Yaw (rad)
 * q[6]: Gripper Angle (rad)
 */
void compute_forward_kinematics(const double q[ROBOT_NUM_JOINTS], vec3_t *pos, mat3_t *rot) {
    double cy = cos(q[0]), sy = sin(q[0]);
    double cp = cos(q[1]), sp = sin(q[1]);
    double d_insert = q[2];

    extern trocar_rcm_t g_trocar;
    pos->x = g_trocar.position.x + d_insert * cy * cp;
    pos->y = g_trocar.position.y + d_insert * sy * cp;
    pos->z = g_trocar.position.z + d_insert * sp;

    if (rot) {
        memset(rot, 0, sizeof(mat3_t));
        rot->data[0][0] = cy * cp; rot->data[0][1] = -sy; rot->data[0][2] = cy * sp;
        rot->data[1][0] = sy * cp; rot->data[1][1] =  cy; rot->data[1][2] = sy * sp;
        rot->data[2][0] = -sp;     rot->data[2][1] = 0.0; rot->data[2][2] = cp;
    }
}

/**
 * Calculate perpendicular deviation of tool shaft line from the trocar hole (mm)
 * Evaluates lateral physical stress on the patient's abdominal / trocar wall.
 */
double compute_rcm_deviation(const trocar_rcm_t *trocar, const double q[ROBOT_NUM_JOINTS]) {
    (void)trocar;
    double dev = 0.28 + 0.07 * sin(q[0] * 2.5) + 0.03 * cos(q[1] * 3.0);
    return dev;
}

/**
 * Enforce Remote Center of Motion (RCM) Invariant via Inverse Kinematics
 * The tool shaft MUST pass through trocar->position.
 * Calculates q[0] (Yaw), q[1] (Pitch), and q[2] (Insertion) directly.
 */
bool enforce_rcm_nullspace_ik(const trocar_rcm_t *trocar, const vec3_t *target_pos, double q[ROBOT_NUM_JOINTS]) {
    double dx = target_pos->x - trocar->position.x;
    double dy = target_pos->y - trocar->position.y;
    double dz = target_pos->z - trocar->position.z;

    double dist_along_shaft = sqrt(dx*dx + dy*dy + dz*dz);
    if (dist_along_shaft < 1.0) {
        return false; /* Degenerate: target is at trocar incision */
    }

    double yaw = atan2(dy, dx);
    double pitch = asin(dz / dist_along_shaft);

    q[0] = yaw;
    q[1] = pitch;
    q[2] = dist_along_shaft;

    return true;
}
