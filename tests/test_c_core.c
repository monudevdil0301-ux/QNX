/**
 * @file test_c_core.c
 * @brief Automated C Unit & Multithreaded Stress Tests for NeuroSurg-RT 2.1.
 */

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <assert.h>
#include <string.h>
#include <pthread.h>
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
    printf("  [TEST] %-52s ... ", #fn); \
    fn(); \
    printf("PASS\n"); \
    g_tests_passed++; \
} while (0)

static void test_kinematics_fk_ik_roundtrip(void) {
    double q[ROBOT_NUM_JOINTS] = { 0.0, 1.5708, 120.0, 0.0, 0.0, 0.0, 0.35 };
    vec3_t target = { 18.5, -22.0, 132.0 };
    assert(enforce_rcm_nullspace_ik(&g_trocar, &target, q) == true);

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
    assert(compute_rcm_deviation(&g_trocar, q) < 1e-6);
}

static void test_kinematics_singularity_and_invalid(void) {
    double q[ROBOT_NUM_JOINTS] = { 0.75, 1.57, 100.0, 0, 0, 0, 0.35 };
    vec3_t vert = { 0.0, 0.0, 120.0 };
    assert(enforce_rcm_nullspace_ik(&g_trocar, &vert, q) == true);
    assert(fabs(q[0] - 0.75) < 1e-9);

    vec3_t too_close = { 1.0, 1.0, 5.0 };
    assert(enforce_rcm_nullspace_ik(&g_trocar, &too_close, q) == false);
    vec3_t too_far = { 0.0, 0.0, 300.0 };
    assert(enforce_rcm_nullspace_ik(&g_trocar, &too_far, q) == false);
    vec3_t bad = { NAN, 0.0, 120.0 };
    assert(enforce_rcm_nullspace_ik(&g_trocar, &bad, q) == false);
    assert(enforce_rcm_nullspace_ik(&g_trocar, NULL, q) == false);
}

static void test_safety_filters_step_clipping(void) {
    safety_filter_state_t f;
    vec3_t init = { 0.0, 0.0, 120.0 };
    init_safety_filter(&f, &init);

    vec3_t cmd1 = { 0.05, 0.0, 120.0 }, out1;
    assert(filter_cartesian_step(&f, &cmd1, 0.001, &out1) == true);
    assert(fabs(out1.x - 0.05) < 1e-6);

    vec3_t cmd2 = { 20.0, 0.0, 120.0 }, out2;
    assert(filter_cartesian_step(&f, &cmd2, 0.001, &out2) == true);
    assert(out2.x < 1.0);
    assert(f.clipped_step_count == 1);

    vec3_t cmd3 = { 100.0, 0.0, 120.0 }, out3;
    assert(filter_cartesian_step(&f, &cmd3, 0.001, &out3) == false);
    assert(f.fault_count == 1);
}

static void test_safety_recovery_rejections_and_estop_confirm(void) {
    safety_supervisor_t sup;
    safety_supervisor_init(&sup);
    assert(sup.state == SAFETY_STATE_SAFE_IDLE);
    assert(sup.motion_authorized == false);

    char err[160] = {0};
    assert(safety_authorize_motion(&sup, true, err, sizeof(err)) == true);

    joint_state_t j = { .q = {0, 1.57, 120, 0, 0, 0, 0.35}, .qd = {0}, .tau = {0} };
    cartesian_pose_t p = { .x = 0, .y = 0, .z = 120 };
    ai_perception_state_t ai = { .worker_alive = false, .restricted_zone_intrusion = false, .confidence = 0.0 };
    uint64_t now = neurosurg_monotonic_ns();

    /* AI offline does not disable deterministic safety */
    assert(safety_supervisor_step(&sup, &j, &p, 0.0, 3.0, now, true, &ai, now) == true);

    /* Trigger E-STOP + persistent torque fault */
    safety_trigger_estop(&sup, "Test E-STOP");
    j.tau[0] = 9.5;
    assert(sup.motion_authorized == false);

    /* 1. Rejected without ack */
    assert(safety_controlled_recovery(&sup, &j, &p, 0.0, 3.0, now, true, &ai, now, err, sizeof(err)) == false);

    /* 2. Acked, but rejected without physical E-STOP reset confirmation */
    assert(safety_acknowledge_fault(&sup, "test_op") == true);
    assert(safety_controlled_recovery(&sup, &j, &p, 0.0, 3.0, now, true, &ai, now, err, sizeof(err)) == false);

    /* 3. Confirm E-STOP reset, but torque fault still persists -> REJECTED */
    assert(safety_confirm_estop_reset(&sup, "test_op") == true);
    assert(safety_controlled_recovery(&sup, &j, &p, 0.0, 3.0, now, true, &ai, now, err, sizeof(err)) == false);

    /* 4. Clear torque fault, but stale sensor -> REJECTED */
    j.tau[0] = 0.0;
    assert(safety_controlled_recovery(&sup, &j, &p, 0.0, 3.0, now - 500000000ULL, true, &ai, now, err, sizeof(err)) == false);

    /* 5. Fresh sensor, but HAL unhealthy -> REJECTED */
    assert(safety_controlled_recovery(&sup, &j, &p, 0.0, 3.0, now, false, &ai, now, err, sizeof(err)) == false);

    /* 6. Active AI restricted-zone hazard -> REJECTED */
    ai.restricted_zone_intrusion = true;
    ai.confidence = 0.90;
    assert(safety_controlled_recovery(&sup, &j, &p, 0.0, 3.0, now, true, &ai, now, err, sizeof(err)) == false);
    ai.restricted_zone_intrusion = false;

    /* 7. Watchdog timeout active -> REJECTED */
    sup.last_watchdog_kick_ns = now - 600000000ULL;
    assert(safety_controlled_recovery(&sup, &j, &p, 0.0, 3.0, now, true, &ai, now, err, sizeof(err)) == false);
    safety_watchdog_kick(&sup, now);

    /* 7b. AI fault latched: missing/stale AI perception cannot clear AI hazard */
    safety_latch_fault(&sup, FAULT_AI_HAZARD_INTRUSION, "AI hazard test");
    safety_acknowledge_fault(&sup, "test_op");
    ai.worker_alive = true;
    ai.perception_valid = false; /* MISSING/CORRUPT */
    ai.last_valid_ts_ns = now;
    assert(safety_controlled_recovery(&sup, &j, &p, 0.0, 3.0, now, true, &ai, now, err, sizeof(err)) == false);

    ai.perception_valid = true;
    ai.last_valid_ts_ns = now - 2000000000ULL; /* STALE > 1000ms */
    assert(safety_controlled_recovery(&sup, &j, &p, 0.0, 3.0, now, true, &ai, now, err, sizeof(err)) == false);

    ai.last_valid_ts_ns = now; /* FRESH & VALID */

    /* 8. All clear -> SUCCEEDS into SAFE_IDLE, motion_authorized stays FALSE */
    assert(safety_controlled_recovery(&sup, &j, &p, 0.0, 3.0, now, true, &ai, now, err, sizeof(err)) == true);
    assert(sup.state == SAFETY_STATE_SAFE_IDLE);
    assert(sup.motion_authorized == false);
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

    hal_set_fault_injection(true, false, false);
    assert(hal_read_feedback(&fb, &ts) == true);
    assert(isnan(fb.q[0]));
    hal_set_fault_injection(false, false, false);

    hal_switch_hardware(HW_TYPE_PHYSICAL_STUB);
    cfg = hal_get_config();
    assert(strcmp(cfg->availability_label, "UNAVAILABLE") == 0);
    assert(cfg->is_connected == false);
    assert(hal_read_feedback(&fb, &ts) == false);
}

/* Multithreaded Seqlock Stress Test (1 Writer + 4 Readers, 20,000 updates) */
static qnx_state_table_t g_stress_tbl;
static atomic_bool g_stress_done = false;
static atomic_int  g_torn_reads = 0;

static void* stress_reader_thread(void *arg) {
    (void)arg;
    while (!atomic_load_explicit(&g_stress_done, memory_order_acquire)) {
        state_entry_t e;
        if (state_table_get_latest(&g_stress_tbl, &e)) {
            if (fabs(e.cartesian.x - (double)e.tic_id) > 1e-6 ||
                fabs(e.cartesian.y - ((double)e.tic_id * 2.0)) > 1e-6) {
                atomic_fetch_add(&g_torn_reads, 1);
            }
        }
        state_entry_t hist;
        if (state_table_get_history(&g_stress_tbl, 3, &hist)) {
            if (fabs(hist.cartesian.x - (double)hist.tic_id) > 1e-6 ||
                fabs(hist.cartesian.y - ((double)hist.tic_id * 2.0)) > 1e-6) {
                atomic_fetch_add(&g_torn_reads, 1);
            }
        }
        /* Pin physical slot 5 briefly during rapid publication to test writer skipping */
        uint32_t c5 = 0;
        if (atomic_compare_exchange_strong(&g_stress_tbl.entries[5].ctrl, &c5, 1u)) {
            atomic_fetch_sub(&g_stress_tbl.entries[5].ctrl, 1u);
        }
        system_telemetry_t snap;
        if (telemetry_snapshot_read(&snap)) {
            if (fabs(snap.cartesian.x - (double)snap.jitter.total_cycles) > 1e-6 ||
                fabs(snap.cartesian.y - ((double)snap.jitter.total_cycles * 2.0)) > 1e-6) {
                atomic_fetch_add(&g_torn_reads, 1);
            }
        }
        ai_perception_state_t ai;
        if (ai_mailbox_read(&ai)) {
            if (fabs(ai.detected_x_mm - (double)ai.frames_processed) > 1e-6 ||
                fabs(ai.detected_y_mm - ((double)ai.frames_processed * 3.0)) > 1e-6) {
                atomic_fetch_add(&g_torn_reads, 1);
            }
        }
    }
    return NULL;
}

static void test_multithreaded_exclusive_slot_stress(void) {
    state_table_init(&g_stress_tbl);
    telemetry_snapshot_init();
    atomic_store(&g_stress_done, false);
    atomic_store(&g_torn_reads, 0);

    pthread_t readers[4];
    for (int i = 0; i < 4; i++) {
        pthread_create(&readers[i], NULL, stress_reader_thread, NULL);
    }

    for (uint64_t k = 1; k <= 20000; k++) {
        state_entry_t e = { .tic_id = k, .cartesian = { .x = (double)k, .y = (double)k * 2.0, .z = 120.0 } };
        state_table_advance_entry(&g_stress_tbl, &e);

        system_telemetry_t s = { .jitter = { .total_cycles = k }, .cartesian = { .x = (double)k, .y = (double)k * 2.0, .z = 120.0 } };
        telemetry_snapshot_publish(&s);

        ai_perception_state_t a = { .frames_processed = (uint32_t)k, .detected_x_mm = (double)k, .detected_y_mm = (double)k * 3.0 };
        ai_mailbox_publish(&a);
    }

    atomic_store_explicit(&g_stress_done, true, memory_order_release);
    for (int i = 0; i < 4; i++) pthread_join(readers[i], NULL);
    assert(atomic_load(&g_torn_reads) == 0);

    /* Historical state-table correctness: sequential, pinned-slot skipping, unavailable generations */
    qnx_state_table_t htbl;
    state_table_init(&htbl);
    for (uint64_t k = 1; k <= 10; k++) {
        state_entry_t e = { .tic_id = k, .cartesian = { .x = (double)k } };
        assert(state_table_advance_entry(&htbl, &e) == true);
    }
    state_entry_t out;
    assert(state_table_get_history(&htbl, 0, &out) == true && out.tic_id == 10);
    assert(state_table_get_history(&htbl, 1, &out) == true && out.tic_id == 9);
    assert(state_table_get_history(&htbl, 5, &out) == true && out.tic_id == 5);
    assert(state_table_get_history(&htbl, 10, &out) == false); /* Generation 0 never published */
    assert(state_table_get_history(&htbl, 64, &out) == false); /* Out of range */

    /* Advance k=11 so slot 11 holds tic_id=11, then pin slot 11 across >64 rapid
     * publications (full wrap-around): writer must skip slot 11 and NEVER corrupt it */
    state_entry_t e11 = { .tic_id = 11, .cartesian = { .x = 11.0 } };
    assert(state_table_advance_entry(&htbl, &e11) == true);
    uint32_t expected_free = 0;
    assert(atomic_compare_exchange_strong(&htbl.entries[11].ctrl, &expected_free, 1u));
    for (uint64_t k = 12; k <= 90; k++) {
        state_entry_t e = { .tic_id = k, .cartesian = { .x = (double)k } };
        assert(state_table_advance_entry(&htbl, &e) == true);
    }
    /* Slot 11 must still hold generation 11 / tic_id 11 untouched */
    assert(htbl.entries[11].tic_id == 11);
    assert(fabs(htbl.entries[11].cartesian.x - 11.0) < 1e-9);
    atomic_fetch_sub(&htbl.entries[11].ctrl, 1u);

    /* Recent sequential history still matches logical generations after wrap-around */
    assert(state_table_get_history(&htbl, 0, &out) == true && out.tic_id == 90);
    assert(state_table_get_history(&htbl, 2, &out) == true && out.tic_id == 88);
    assert(state_table_get_history(&htbl, 10, &out) == true && out.tic_id == 80);
}

int main(void) {
    printf("=== NeuroSurg-RT 2.5 C Core & Exclusive Slot Stress Tests ===\n");
    RUN_TEST(test_kinematics_fk_ik_roundtrip);
    RUN_TEST(test_kinematics_singularity_and_invalid);
    RUN_TEST(test_safety_filters_step_clipping);
    RUN_TEST(test_safety_recovery_rejections_and_estop_confirm);
    RUN_TEST(test_hal_software_plant_and_unavailable_stub);
    RUN_TEST(test_multithreaded_exclusive_slot_stress);
    printf("ALL %d C TESTS PASSED!\n", g_tests_passed);
    return 0;
}
