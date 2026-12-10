/**
 * @file resmgr_actuator.c
 * @brief QNX SDP 8.0 Resource Manager exposing /dev/safe_actuator.
 * Implements open, close, read, write, devctl, dispatch loop, and clean shutdown
 * using documented QNX 8.0 APIs (#ifdef __QNX__).
 * On non-QNX hosts, clearly reports HOST_STUB_UNATTACHED without faking QNX APIs.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <unistd.h>
#include <fcntl.h>
#include <pthread.h>
#include "common.h"
#include "safety_supervisor.h"

extern safety_supervisor_t g_safety_supervisor;
extern volatile bool g_system_running;

/* Global In-Memory Shared Telemetry (Defaults to Non-Actuating Research Mode) */
system_telemetry_t g_telemetry = {
    .timestamp_ns = 0,
    .crtk_state = CRTK_STATE_DISABLED,
    .is_homed = true,
    .is_busy = false,
    .motion_authorized = false,
    .cartesian = { .x = 0.0, .y = 0.0, .z = 120.0, .roll = 0.0, .pitch = 0.0, .yaw = 0.0, .velocity = 0.0, .force_mag = 0.05 },
    .joints = {
        .q = { 0.0, 1.570796, 120.0, 0.0, 0.0, 0.0, 0.35 },
        .qd = { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 },
        .tau = { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 }
    },
    .jitter = {
        .total_cycles = 0,
        .target_freq_hz = 1000,
        .expected_interval_us = 1000.0,
        .current_interval_us = 1000.0,
        .min_interval_us = 0.0,
        .max_interval_us = 0.0,
        .avg_interval_us = 1000.0,
        .jitter_us = 0.0,
        .exec_time_us = 0.0,
        .max_exec_time_us = 0.0,
        .missed_deadlines = 0,
        .timing_mode = "INITIALIZING"
    },
    .ai = {
        .worker_alive = false,
        .worker_pid = 0,
        .last_frame_ts_ns = 0,
        .heartbeat_age_ms = 0,
        .frames_processed = 0,
        .object_detected = false,
        .confidence = 0.0,
        .restricted_zone_intrusion = false,
        .obstacle_distance_mm = 999.0,
        .source_label = "INITIALIZING",
        .last_hazard_event = "Awaiting AI perception worker"
    },
    .safety_margin_mm = 12.0,
    .cpu_load_rt_domain = 0.0f,
    .cpu_load_ai_domain = 0.0f,
    .active_processes = 1,
    .recovery_count = 0,
    .last_event_msg = "System initialized in CRTK DISABLED (non-actuating research mode)."
};

qnx_state_table_t g_state_table = {
    .head_idx = 0,
    .table_size = STATE_TABLE_HISTORY_SIZE
};

#ifdef __QNX__
#include <sys/iofunc.h>
#include <sys/dispatch.h>
#include <sys/neutrino.h>
#include <sys/resmgr.h>
#include <devctl.h>

/* Custom QNX devctl command codes for /dev/safe_actuator */
#define DCMD_NEUROSURG_ESTOP        __DIOF(_DCMD_MISC, 1, int)
#define DCMD_NEUROSURG_GET_SAFETY   __DIOF(_DCMD_MISC, 2, int)
#define DCMD_NEUROSURG_ACK_FAULT    __DION(_DCMD_MISC, 3)

static resmgr_connect_funcs_t  connect_funcs;
static resmgr_io_funcs_t       io_funcs;
static iofunc_attr_t           attr;
static dispatch_t              *dpp = NULL;
static dispatch_context_t      *ctp = NULL;
static int                     resmgr_id = -1;
static pthread_t               g_resmgr_tid;
static volatile bool           g_resmgr_running = false;

int io_open_handler(resmgr_context_t *ctp, io_open_t *msg, RESMGR_HANDLE_T *handle, void *extra) {
    return iofunc_open_default(ctp, msg, handle, extra);
}

int io_close_handler(resmgr_context_t *ctp, void *reserved, RESMGR_OCB_T *ocb) {
    return iofunc_close_ocb_default(ctp, reserved, ocb);
}

int io_read_handler(resmgr_context_t *ctp, io_read_t *msg, RESMGR_OCB_T *ocb) {
    int status = iofunc_read_verify(ctp, msg, ocb, NULL);
    if (status != EOK) return status;

    if ((msg->i.xtype & _IO_XFLAG_MASK) != _IO_XFLAG_NONE) {
        return ENOSYS;
    }

    char buffer[1024];
    snprintf(buffer, sizeof(buffer),
        "{\"crtk_state\":%d,\"safety_state\":\"%s\",\"motion_authorized\":%s,"
        "\"pos\":{\"x\":%.2f,\"y\":%.2f,\"z\":%.2f},\"jitter_us\":%.2f,\"missed_deadlines\":%u}\n",
        g_telemetry.crtk_state,
        safety_state_name(g_safety_supervisor.state),
        g_telemetry.motion_authorized ? "true" : "false",
        g_telemetry.cartesian.x, g_telemetry.cartesian.y, g_telemetry.cartesian.z,
        g_telemetry.jitter.jitter_us,
        g_telemetry.jitter.missed_deadlines
    );

    size_t len = strlen(buffer);
    if (ocb->offset >= (off_t)len) {
        _IO_SET_READ_NBYTES(ctp, 0);
        return _RESMGR_PTR(ctp, NULL, 0);
    }

    size_t nbytes = len - (size_t)ocb->offset;
    if (nbytes > msg->i.nbytes) nbytes = msg->i.nbytes;

    MsgReply(ctp->rcvid, nbytes, buffer + ocb->offset, nbytes);
    ocb->offset += nbytes;
    return _RESMGR_NOREPLY;
}

int io_write_handler(resmgr_context_t *ctp, io_write_t *msg, RESMGR_OCB_T *ocb) {
    int status = iofunc_write_verify(ctp, msg, ocb, NULL);
    if (status != EOK) return status;

    if ((msg->i.xtype & _IO_XFLAG_MASK) != _IO_XFLAG_NONE) {
        return ENOSYS;
    }

    char cmd[64];
    size_t nbytes = msg->i.nbytes;
    if (nbytes == 0 || nbytes >= sizeof(cmd)) {
        return EINVAL;
    }

    if (resmgr_msgread(ctp, cmd, nbytes, sizeof(msg->i)) != (ssize_t)nbytes) {
        return errno;
    }
    cmd[nbytes] = '\0';

    if (strncmp(cmd, "estop", 5) == 0) {
        safety_trigger_estop(&g_safety_supervisor, "QNX resmgr E-STOP");
        g_telemetry.crtk_state = CRTK_STATE_FAULT;
    } else if (strncmp(cmd, "disable", 7) == 0) {
        safety_authorize_motion(&g_safety_supervisor, false, NULL, 0);
        g_telemetry.crtk_state = CRTK_STATE_DISABLED;
    } else if (strncmp(cmd, "ack_fault", 9) == 0) {
        safety_acknowledge_fault(&g_safety_supervisor, "qnx_resmgr");
    } else {
        return EINVAL;
    }

    _IO_SET_WRITE_NBYTES(ctp, nbytes);
    return EOK;
}

int io_devctl_handler(resmgr_context_t *ctp, io_devctl_t *msg, RESMGR_OCB_T *ocb) {
    int status = iofunc_devctl_default(ctp, msg, ocb);
    if (status != _RESMGR_DEFAULT) return status;

    switch (msg->i.dcmd) {
        case DCMD_NEUROSURG_ESTOP:
            safety_trigger_estop(&g_safety_supervisor, "QNX devctl E-STOP");
            g_telemetry.crtk_state = CRTK_STATE_FAULT;
            return EOK;
        case DCMD_NEUROSURG_GET_SAFETY: {
            int s = (int)g_safety_supervisor.state;
            memcpy(_DEVCTL_DATA(msg->o), &s, sizeof(s));
            msg->o.ret_val = 0;
            return _RESMGR_PTR(ctp, &msg->o, sizeof(msg->o) + sizeof(s));
        }
        case DCMD_NEUROSURG_ACK_FAULT:
            safety_acknowledge_fault(&g_safety_supervisor, "qnx_devctl");
            return EOK;
        default:
            return ENOTTY;
    }
}

static void* resmgr_dispatch_thread(void *arg) {
    (void)arg;
    while (g_resmgr_running && g_system_running) {
        ctp = dispatch_block(ctp);
        if (ctp == NULL) {
            if (errno == EINTR) continue;
            break;
        }
        dispatch_handler(ctp);
    }
    return NULL;
}

int start_resource_manager(void) {
    dpp = dispatch_create();
    if (!dpp) {
        perror("dispatch_create failed");
        return -1;
    }

    iofunc_func_init(_RESMGR_CONNECT_NFUNCS, &connect_funcs, _RESMGR_IO_NFUNCS, &io_funcs);
    connect_funcs.open = io_open_handler;
    io_funcs.close_ocb = io_close_handler;
    io_funcs.read = io_read_handler;
    io_funcs.write = io_write_handler;
    io_funcs.devctl = io_devctl_handler;

    iofunc_attr_init(&attr, S_IFCHR | 0660, NULL, NULL);

    resmgr_id = resmgr_attach(dpp, NULL, RESMGR_DEVICE_NAME, _FTYPE_ANY, 0,
                              &connect_funcs, &io_funcs, &attr);
    if (resmgr_id == -1) {
        perror("resmgr_attach failed");
        dispatch_destroy(dpp);
        dpp = NULL;
        return -1;
    }

    ctp = dispatch_context_alloc(dpp);
    if (!ctp) {
        perror("dispatch_context_alloc failed");
        resmgr_detach(dpp, resmgr_id, _RESMGR_DETACH_ALL);
        dispatch_destroy(dpp);
        dpp = NULL;
        return -1;
    }

    g_resmgr_running = true;
    if (pthread_create(&g_resmgr_tid, NULL, resmgr_dispatch_thread, NULL) != 0) {
        perror("resmgr dispatch thread failed");
        g_resmgr_running = false;
        return -1;
    }

    printf("[QNX ResMgr] Attached %s (mode 0660, dispatch loop active).\n", RESMGR_DEVICE_NAME);
    return 0;
}

void stop_resource_manager(void) {
    g_resmgr_running = false;
    if (dpp && resmgr_id != -1) {
        resmgr_detach(dpp, resmgr_id, _RESMGR_DETACH_ALL);
        resmgr_id = -1;
    }
    if (ctp) {
        dispatch_context_free(ctp);
        ctp = NULL;
    }
    if (dpp) {
        dispatch_destroy(dpp);
        dpp = NULL;
    }
}

#else /* Non-QNX Host (Windows/Linux build) */

int start_resource_manager(void) {
    printf("[ResMgr Host] %s is QNX-only (not attached on Windows host).\n", RESMGR_DEVICE_NAME);
    return 0;
}

void stop_resource_manager(void) {
    /* No-op on non-QNX host */
}

#endif /* __QNX__ */
