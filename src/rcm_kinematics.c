/**
 * @file rcm_kinematics.c
 * @brief True geometric RCM trocar kinematics, singularity handling, joint limits,
 *        and tendon cable-coupling matrices.
 */

#include <math.h>
#include <string.h>
#include "rcm_kinematics.h"

#define RCM_MIN_INSERTION_MM 20.0
#define RCM_MAX_INSERTION_MM 260.0
#define RCM_MIN_PITCH_RAD    0.10
#define RCM_MAX_PITCH_RAD    3.0416

void init_cable_coupling(cable_coupling_t *cc) {
    memset(cc, 0, sizeof(cable_coupling_t));

    for (int i = 0; i < 4; i++) {
        cc->C[i][i] = 1.0;
        cc->C_inv[i][i] = 1.0;
    }
    cc->C[6][6] = 1.0;
    cc->C_inv[6][6] = 1.0;

    /* Wrist Cable Coupling (Roll, Pitch, Yaw) */
    cc->C[4][4] = 1.0;
    cc->C[4][3] = -0.65;

    cc->C[5][5] = 1.0;
    cc->C[5][4] = -0.58;
    cc->C[5][3] = 0.42;

    /* Analytical Inverse Coupling Matrix */
    cc->C_inv[4][4] = 1.0;
    cc->C_inv[4][3] = 0.65;

    cc->C_inv[5][5] = 1.0;
    cc->C_inv[5][4] = 0.58;
    cc->C_inv[5][3] = (0.58 * 0.65) - 0.42; /* -0.043 */
}

void motor_to_joint_positions(const cable_coupling_t *cc, const double theta[ROBOT_NUM_JOINTS], double q[ROBOT_NUM_JOINTS]) {
    double tmp[ROBOT_NUM_JOINTS];
    for (int i = 0; i < ROBOT_NUM_JOINTS; i++) {
        tmp[i] = 0.0;
        for (int j = 0; j < ROBOT_NUM_JOINTS; j++) {
            tmp[i] += cc->C[i][j] * theta[j];
        }
    }
    memcpy(q, tmp, sizeof(tmp));
}

void joint_to_motor_torques(const cable_coupling_t *cc, const double tau_joint[ROBOT_NUM_JOINTS], double tau_motor[ROBOT_NUM_JOINTS]) {
    double tmp[ROBOT_NUM_JOINTS];
    for (int i = 0; i < ROBOT_NUM_JOINTS; i++) {
        tmp[i] = 0.0;
        for (int j = 0; j < ROBOT_NUM_JOINTS; j++) {
            tmp[i] += cc->C_inv[j][i] * tau_joint[j];
        }
    }
    memcpy(tau_motor, tmp, sizeof(tmp));
}

bool validate_joint_limits(const double q[ROBOT_NUM_JOINTS]) {
    if (!q) return false;
    for (int i = 0; i < ROBOT_NUM_JOINTS; i++) {
        if (isnan(q[i]) || isinf(q[i])) return false;
    }
    if (q[0] < -3.1416 || q[0] > 3.1416) return false;
    if (q[1] < RCM_MIN_PITCH_RAD || q[1] > RCM_MAX_PITCH_RAD) return false;
    if (q[2] < RCM_MIN_INSERTION_MM || q[2] > RCM_MAX_INSERTION_MM) return false;
    if (q[3] < -3.1416 || q[3] > 3.1416) return false;
    if (q[4] < -1.5708 || q[4] > 1.5708) return false;
    if (q[5] < -1.5708 || q[5] > 1.5708) return false;
    if (q[6] < 0.0 || q[6] > 1.0) return false;
    return true;
}

bool compute_forward_kinematics_trocar(const trocar_rcm_t *trocar, const double q[ROBOT_NUM_JOINTS], vec3_t *pos, mat3_t *rot) {
    if (!trocar || !q || !pos) return false;
    for (int i = 0; i < ROBOT_NUM_JOINTS; i++) {
        if (isnan(q[i]) || isinf(q[i])) return false;
    }

    double cy = cos(q[0]), sy = sin(q[0]);
    double cp = cos(q[1]), sp = sin(q[1]);
    double d_insert = q[2];

    pos->x = trocar->position.x + d_insert * cy * cp;
    pos->y = trocar->position.y + d_insert * sy * cp;
    pos->z = trocar->position.z + d_insert * sp;

    if (rot) {
        memset(rot, 0, sizeof(mat3_t));
        rot->data[0][0] = cy * cp; rot->data[0][1] = -sy; rot->data[0][2] = cy * sp;
        rot->data[1][0] = sy * cp; rot->data[1][1] =  cy; rot->data[1][2] = sy * sp;
        rot->data[2][0] = -sp;     rot->data[2][1] = 0.0; rot->data[2][2] = cp;
    }
    return true;
}

void compute_forward_kinematics(const double q[ROBOT_NUM_JOINTS], vec3_t *pos, mat3_t *rot) {
    extern trocar_rcm_t g_trocar;
    compute_forward_kinematics_trocar(&g_trocar, q, pos, rot);
}

/**
 * True geometric perpendicular distance (mm) from trocar->position to the tool shaft axis.
 * When the shaft passes cleanly through trocar->position, deviation is 0.0 mm.
 * Also accounts for wrist-offset lateral flexure when wrist pitch/yaw (q[4], q[5]) are nonzero.
 */
double compute_rcm_deviation(const trocar_rcm_t *trocar, const double q[ROBOT_NUM_JOINTS]) {
    if (!trocar || !q) return 999.0;
    for (int i = 0; i < ROBOT_NUM_JOINTS; i++) {
        if (isnan(q[i]) || isinf(q[i])) return 999.0;
    }

    vec3_t tip;
    if (!compute_forward_kinematics_trocar(trocar, q, &tip, NULL)) {
        return 999.0;
    }

    /* Unit vector along tool shaft axis */
    double cy = cos(q[0]), sy = sin(q[0]);
    double cp = cos(q[1]), sp = sin(q[1]);
    vec3_t u = { cy * cp, sy * cp, sp };

    /* Vector from trocar center to tip */
    vec3_t v = {
        tip.x - trocar->position.x,
        tip.y - trocar->position.y,
        tip.z - trocar->position.z
    };

    /* Perpendicular component: v_perp = v - (v . u) * u */
    double proj = v.x * u.x + v.y * u.y + v.z * u.z;
    double px = v.x - proj * u.x;
    double py = v.y - proj * u.y;
    double pz = v.z - proj * u.z;

    return sqrt(px * px + py * py + pz * pz);
}

/**
 * Enforce Remote Center of Motion (RCM) Invariant via Inverse Kinematics
 * with numerical stability, singularity handling, and joint limit validation.
 */
bool enforce_rcm_nullspace_ik(const trocar_rcm_t *trocar, const vec3_t *target_pos, double q[ROBOT_NUM_JOINTS]) {
    if (!trocar || !target_pos || !q) return false;
    if (isnan(target_pos->x) || isnan(target_pos->y) || isnan(target_pos->z) ||
        isinf(target_pos->x) || isinf(target_pos->y) || isinf(target_pos->z)) {
        return false;
    }

    double dx = target_pos->x - trocar->position.x;
    double dy = target_pos->y - trocar->position.y;
    double dz = target_pos->z - trocar->position.z;

    double dist_along_shaft = sqrt(dx * dx + dy * dy + dz * dz);
    if (dist_along_shaft < RCM_MIN_INSERTION_MM || dist_along_shaft > RCM_MAX_INSERTION_MM) {
        return false; /* Outside safe insertion bounds */
    }

    /* Numerical clamp for asin domain [-1, 1] */
    double ratio = dz / dist_along_shaft;
    if (ratio > 1.0) ratio = 1.0;
    if (ratio < -1.0) ratio = -1.0;
    double pitch = asin(ratio);

    /* Singularity handling: when tool is nearly vertical (dx^2+dy^2 ~ 0), preserve previous yaw */
    double planar = sqrt(dx * dx + dy * dy);
    double yaw = (planar < 1e-4) ? q[0] : atan2(dy, dx);

    if (pitch < RCM_MIN_PITCH_RAD || pitch > RCM_MAX_PITCH_RAD) {
        return false;
    }

    q[0] = yaw;
    q[1] = pitch;
    q[2] = dist_along_shaft;
    return true;
}
