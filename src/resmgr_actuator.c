/**
 * @file resmgr_actuator.c
 * @brief Custom QNX SDP 8.0 Resource Manager exposing /dev/safe_actuator.
 * Supports CRTK state commands and lock-free state table queries.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <unistd.h>
#include <fcntl.h>
#include "common.h"

#ifdef __QNX__
#include <sys/iofunc.h>
#include <sys/dispatch.h>
#include <sys/neutrino.h>
#include <sys/syspage.h>

static resmgr_connect_funcs_t  connect_funcs;
static resmgr_io_funcs_t       io_funcs;
static iofunc_attr_t           attr;
static dispatch_t              *dpp = NULL;
static resmgr_context_t        *ctp = NULL;
static int                     resmgr_id = -1;
#endif

/* Global In-Memory Shared Telemetry */
system_telemetry_t g_telemetry = {
    .timestamp_ns = 0,
    .crtk_state = CRTK_STATE_ENABLED,
    .is_homed = true,
    .is_busy = false,
    .cartesian = { .x = 0.0, .y = 0.0, .z = 120.0, .roll = 0.0, .pitch = 0.0, .yaw = 0.0, .velocity = 0.0, .force_mag = 0.05 },
    .joints = {
        .q = { 0.0, 0.0, 0.15, 0.0, 0.0, 0.0, 0.0 },
        .qd = { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 },
        .tau = { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 }
    },
    .jitter = {
        .total_cycles = 0,
        .current_interval_us = 1000.0,
        .min_interval_us = 998.2,
        .max_interval_us = 1002.4,
        .avg_interval_us = 1000.05,
        .jitter_us = 1.84,
        .missed_deadlines = 0
    },
    .ai_vision_alive = true,
    .ai_heartbeat_counter = 0,
    .obstacle_distance_mm = 85.0,
    .safety_margin_mm = 12.0,
    .cpu_load_rt_domain = 4.2f,
    .cpu_load_ai_domain = 18.5f,
    .active_processes = 4,
    .last_event_msg = "QNX 8.0 microkernel initialized. CRTK state: ENABLED."
};

/* Global Lock-Free cisst State Table */
qnx_state_table_t g_state_table = {
    .head_idx = 0,
    .table_size = STATE_TABLE_HISTORY_SIZE
};

#ifdef __QNX__

/**
 * Handle POSIX read() on /dev/safe_actuator
 * Formats instantaneous telemetry and CRTK state as JSON
 */
int io_read_handler(resmgr_context_t *ctp, io_read_t *msg, RESMGR_OCB_T *ocb) {
    int nbytes = 0;
    char buffer[2048];

    if ((msg->i.xtype & _IO_XFLAG_MASK) != _IO_XFLAG_NONE) {
        return ENOSYS;
    }

    snprintf(buffer, sizeof(buffer),
        "{\n"
        "  \"crtk_state\": %d,\n"
        "  \"is_homed\": %s,\n"
        "  \"is_busy\": %s,\n"
        "  \"pos\": {\"x\": %.2f, \"y\": %.2f, \"z\": %.2f},\n"
        "  \"velocity\": %.2f,\n"
        "  \"force\": %.2f,\n"
        "  \"jitter_us\": %.2f,\n"
        "  \"missed_deadlines\": %u,\n"
        "  \"ai_alive\": %s,\n"
        "  \"obstacle_dist_mm\": %.2f,\n"
        "  \"joints\": [%.2f, %.2f, %.2f, %.2f, %.2f, %.2f, %.2f],\n"
        "  \"event\": \"%s\"\n"
        "}\n",
        g_telemetry.crtk_state,
        g_telemetry.is_homed ? "true" : "false",
        g_telemetry.is_busy ? "true" : "false",
        g_telemetry.cartesian.x, g_telemetry.cartesian.y, g_telemetry.cartesian.z,
        g_telemetry.cartesian.velocity,
        g_telemetry.cartesian.force_mag,
        g_telemetry.jitter.jitter_us,
        g_telemetry.jitter.missed_deadlines,
        g_telemetry.ai_vision_alive ? "true" : "false",
        g_telemetry.obstacle_distance_mm,
        g_telemetry.joints.q[0], g_telemetry.joints.q[1], g_telemetry.joints.q[2],
        g_telemetry.joints.q[3], g_telemetry.joints.q[4], g_telemetry.joints.q[5],
        g_telemetry.joints.q[6],
        g_telemetry.last_event_msg
    );

    nbytes = strlen(buffer);
    if (ocb->offset >= nbytes) {
        _IO_SET_READ_NBYTES(ctp, 0);
        return _RESMGR_PTR(ctp, NULL, 0);
    }

    nbytes -= ocb->offset;
    _IO_SET_READ_NBYTES(ctp, nbytes);
    ocb->offset += nbytes;

    return _RESMGR_PTR(ctp, buffer + ocb->offset - nbytes, nbytes);
}

/**
 * Handle POSIX write() on /dev/safe_actuator
 * Accepts standard CRTK state commands: enable, disable, pause, resume, home, clear_fault
 */
int io_write_handler(resmgr_context_t *ctp, io_write_t *msg, RESMGR_OCB_T *ocb) {
    char cmd[128];
    int nbytes = msg->i.nbytes;
    if (nbytes >= sizeof(cmd)) nbytes = sizeof(cmd) - 1;

    resmgr_msgget(ctp, cmd, nbytes, sizeof(msg->i));
    cmd[nbytes] = '\0';

    if (strncmp(cmd, "enable", 6) == 0) {
        g_telemetry.crtk_state = CRTK_STATE_ENABLED;
        snprintf(g_telemetry.last_event_msg, sizeof(g_telemetry.last_event_msg),
                 "CRTK: Arm transitioned to ENABLED");
    } else if (strncmp(cmd, "disable", 7) == 0) {
        g_telemetry.crtk_state = CRTK_STATE_DISABLED;
        snprintf(g_telemetry.last_event_msg, sizeof(g_telemetry.last_event_msg),
                 "CRTK: Arm transitioned to DISABLED");
    } else if (strncmp(cmd, "pause", 5) == 0) {
        g_telemetry.crtk_state = CRTK_STATE_PAUSED;
        snprintf(g_telemetry.last_event_msg, sizeof(g_telemetry.last_event_msg),
                 "CRTK: Arm transitioned to PAUSED");
    } else if (strncmp(cmd, "resume", 6) == 0) {
        g_telemetry.crtk_state = CRTK_STATE_ENABLED;
        snprintf(g_telemetry.last_event_msg, sizeof(g_telemetry.last_event_msg),
                 "CRTK: Arm resumed to ENABLED");
    } else if (strncmp(cmd, "home", 4) == 0) {
        g_telemetry.crtk_state = CRTK_STATE_HOMING;
        g_telemetry.is_homed = false;
        snprintf(g_telemetry.last_event_msg, sizeof(g_telemetry.last_event_msg),
                 "CRTK: Initiated joint homing sequence");
    } else if (strncmp(cmd, "clear_fault", 11) == 0) {
        g_telemetry.crtk_state = CRTK_STATE_DISABLED;
        snprintf(g_telemetry.last_event_msg, sizeof(g_telemetry.last_event_msg),
                 "CRTK: Cleared fault, transitioned to DISABLED");
    }

    _IO_SET_WRITE_NBYTES(ctp, nbytes);
    return _RESMGR_STATUS(ctp, 0);
}

#endif /* __QNX__ */

int start_resource_manager(void) {
#ifdef __QNX__
    dpp = dispatch_create();
    if (!dpp) {
        perror("dispatch_create failed");
        return -1;
    }

    iofunc_func_init(_RESMGR_CONNECT_NFUNCS, &connect_funcs,
                     _RESMGR_IO_NFUNCS, &io_funcs);
    io_funcs.read = io_read_handler;
    io_funcs.write = io_write_handler;

    iofunc_attr_init(&attr, S_IFCHR | 0666, NULL, NULL);

    resmgr_id = resmgr_attach(dpp, NULL, RESMGR_DEVICE_NAME, _FTYPE_ANY, 0,
                              &connect_funcs, &io_funcs, &attr);
    if (resmgr_id == -1) {
        perror("resmgr_attach failed");
        return -1;
    }

    ctp = dispatch_context_alloc(dpp);
    printf("[QNX ResMgr] %s attached with CRTK state machine.\n", RESMGR_DEVICE_NAME);
    return 0;
#else
    printf("[ResMgr Emulation] Initialized virtual device at %s with CRTK state machine.\n", RESMGR_DEVICE_NAME);
    return 0;
#endif
}
