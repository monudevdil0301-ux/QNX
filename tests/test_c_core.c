/**
 * @file test_c_core.c
 * @brief Automated C Unit Tests for Kinematics, Safety Filters, Safety Supervisor,
 *        HAL Software Plant, and Lock-Free State Table.
 */

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <assert.h>
#include <string.h>
#include "../src/common.h"
#include "../src/rcm_kinematics.h"
#include "../src/safety_filters.h"
#include "../src/safety_supervisor.h"
#include "../src/hal_robot.h"
#include "../src/state_table.h"

#ifdef _WIN32
#include <windows.h>
uint64_t neurosurg_monotonic_ns(void) {
    static LARGE_INTEGER freq;
    static int init = 0;
    if (!init) { QueryPerformanceFrequency(&freq); init = 1; }
    LARGE_INTEGER now;
    QueryPerformanceCounter(&now);
    return (uint64_t)(((double)now.QuadPart * 1e9) / (double)freq.QuadPart);
}
#else
uint64_t neurosurg_monotonic_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}
#endif

trocar_rcm_t g_trocar = {
    .position = { 0.0, 0.0, 0.0 },
    .normal = { 0.0, 0.0, 1.0 },
    .max_rcm_error_mm = 3.0
};

static int g_tests_passed = 0;

#define RUN_TEST(fn) do { \
    printf("  [TEST] %-45s ... ", #fn); \
    fn(); \
    printf("PASS\n"); \
    g_tests_passed++; \
} while (0)

static void test_kinematics_fk_ik_roundtrip(void) {
    double q[ROBOT_NUM_JOINTS] = { 0.0, 1.5708, 120.0, 0.0, 0.0, 0.0, 0.35 };
    vec3_t target = { 18.5, -22.0, 132.0 };
    assert(enforce_rcm_nullspace_ik(&g_trocar, &target, q) == true);

    /* Independent reference calculation */
    double ref_dist = sqrt(18.5 * 18.5 + (-22.0) * (-22.0) + 132.0 * 132.0);
    double ref_yaw  = atan2(-22.0, 18.5);
    double ref_pitch = asin(132.0 / ref_dist);
    assert(fabs(q[0] - ref_yaw) < 1e-9);
    assert(fabs(q[1] - ref_pitch) < 1e-9);
    assert(fabs(q[2] - ref_dist) < 1e-9);

    vec3_t fk_pos;
    assert(compute_forward_kinematics_trocar(&g_trocar, q, &fk_pos, NULL) == true);
    assert(fabs(fk_pos.x - target.x) < 1e-6);
    assert(fabs(fk_pos.y - target.y) < 1e-6);
    assert(fabs(fk_pos.z - target.z) < 1e-6);

    /* Geometric RCM deviation should be ~0.0 mm */
    double rcm_dev = compute_rcm_deviation(&g_trocar, q);
    assert(rcm_dev < 1e-6);
}

static void test_kinematics_singularity_and_invalid(void) {
    double q[ROBOT_NUM_JOINTS] = { 0.75, 1.57, 100.0, 0, 0, 0, 0.35 };
    /* Vertical singularity (dx=0, dy=0) preserves prior yaw q[0] */
    vec3_t vert = { 0.0, 0.0, 120.0 };
    assert(enforce_rcm_nullspace_ik(&g_trocar, &vert, q) == true);
    assert(fabs(q[0] - 0.75) < 1e-9);

    /* Degenerate near-trocar (<20mm) rejected */
    vec3_t too_close = { 1.0, 1.0, 5.0 };
    assert(enforce_rcm_nullspace_ik(&g_trocar, &too_close, q) == false);

    /* Beyond max insertion (>260mm) rejected */
    vec3_t too_far = { 0.0, 0.0, 300.0 };
    assert(enforce_rcm_nullspace_ik(&g_trocar, &too_far, q) == false);

    /* NaN rejected */
    vec3_t bad = { NAN, 0.0, 120.0 };
    assert(enforce_rcm_nullspace_ik(&g_trocar, &bad, q) == false);
    assert(enforce_rcm_nullspace_ik(&g_trocar, NULL, q) == false);
}

static void test_safety_filters_step_clipping(void) {
    safety_filter_state_t f;
    vec3_t init = { 0.0, 0.0, 120.0 };
    init_safety_filter(&f, &init);

    /* Safe small step */
    vec3_t cmd1 = { 0.05, 0.0, 120.0 }, out1;
    assert(filter_cartesian_step(&f, &cmd1, 0.001, &out1) == true);
    assert(fabs(out1.x - 0.05) < 1e-6);

    /* Rate-limited step (20mm jump < 75mm fault -> clipped) */
    vec3_t cmd2 = { 20.0, 0.0, 120.0 }, out2;
    assert(filter_cartesian_step(&f, &cmd2, 0.001, &out2) == true);
    assert(out2.x < 1.0);
    assert(f.clipped_step_count == 1);

    /* Fatal jump (>75mm) -> false */
    vec3_t cmd3 = { 100.0, 0.0, 120.0 }, out3;
    assert(filter_cartesian_step(&f, &cmd3, 0.001, &out3) == false);
    assert(f.fault_count == 1);
}

static void test_safety_supervisor_latching_and_ai_independence(void) {
    safety_supervisor_t sup;
    safety_supervisor_init(&sup);
    assert(sup.state == SAFETY_STATE_SAFE_IDLE);
    assert(sup.motion_authorized == false);

    char err[128] = {0};
    assert(safety_authorize_motion(&sup, true, err, sizeof(err)) == true);
    assert(sup.state == SAFETY_STATE_MONITORING);

    joint_state_t j = { .q = {0, 1.57, 120, 0, 0, 0, 0.35}, .qd = {0}, .tau = {0} };
    cartesian_pose_t p = { .x = 0, .y = 0, .z = 120 };
    ai_perception_state_t ai = { .worker_alive = false, .restricted_zone_intrusion = false, .confidence = 0.0 };
    uint64_t now = neurosurg_monotonic_ns();

    /* Even with AI worker offline, deterministic safety remains operational */
    assert(safety_supervisor_step(&sup, &j, &p, 0.0, 3.0, now, true, &ai, now) == true);

    /* Torque limit violation latches fault & revokes motion authorization */
    j.tau[0] = 9.5;
    assert(safety_supervisor_step(&sup, &j, &p, 0.0, 3.0, now, true, &ai, now) == false);
    assert(sup.fault_latched == true);
    assert(sup.motion_authorized == false);

    /* Cannot recover without explicit acknowledgement */
    assert(safety_controlled_recovery(&sup, err, sizeof(err)) == false);
    assert(safety_acknowledge_fault(&sup, "unit_test") == true);
    assert(safety_controlled_recovery(&sup, err, sizeof(err)) == true);
    assert(sup.state == SAFETY_STATE_SAFE_IDLE);
}

static void test_hal_software_plant_and_unavailable_stub(void) {
    hal_init(HW_TYPE_SIMULATED_PLANT);
    const hardware_config_t *cfg = hal_get_config();
    assert(strcmp(cfg->availability_label, "SIMULATED") == 0);
    assert(cfg->is_connected == true);

    joint_state_t fb;
    uint64_t ts = 0;
    assert(hal_read_feedback(&fb, &ts) == true);
    assert(ts > 0);

    /* Inject NaN sensor fault */
    hal_set_fault_injection(true, false, false);
    assert(hal_read_feedback(&fb, &ts) == true);
    assert(isnan(fb.q[0]));
    hal_set_fault_injection(false, false, false);

    /* Physical arm stub must report UNAVAILABLE */
    hal_switch_hardware(HW_TYPE_PHYSICAL_STUB);
    cfg = hal_get_config();
    assert(strcmp(cfg->availability_label, "UNAVAILABLE") == 0);
    assert(cfg->is_connected == false);
    assert(hal_read_feedback(&fb, &ts) == false);
}

static void test_state_table_lock_free(void) {
    qnx_state_table_t tbl;
    state_table_init(&tbl);
    state_entry_t e1 = { .tic_id = 42, .jitter_us = 12.5 };
    state_table_advance_entry(&tbl, &e1);
    state_entry_t out;
    assert(state_table_get_latest(&tbl, &out) == true);
    assert(out.tic_id == 42);
    assert(fabs(out.jitter_us - 12.5) < 1e-9);
}

int main(void) {
    printf("=== NeuroSurg-RT C Core Automated Unit Tests ===\n");
    RUN_TEST(test_kinematics_fk_ik_roundtrip);
    RUN_TEST(test_kinematics_singularity_and_invalid);
    RUN_TEST(test_safety_filters_step_clipping);
    RUN_TEST(test_safety_supervisor_latching_and_ai_independence);
    RUN_TEST(test_hal_software_plant_and_unavailable_stub);
    RUN_TEST(test_state_table_lock_free);
    printf("ALL %d C UNIT TESTS PASSED!\n", g_tests_passed);
    return 0;
}
