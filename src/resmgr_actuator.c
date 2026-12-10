/**
 * @file resmgr_actuator.c
 * @brief QNX SDP 8.0 Resource Manager exposing /dev/safe_actuator.
 * Implements documented QNX 8.0 callbacks, lock-free snapshot reads,
 * and safe unblock + join shutdown sequence (#ifdef __QNX__).
 * QNX compilation/execution requires qcc on a QNX SDP 8.0 host (UNVERIFIED on Windows).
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

extern volatile bool g_system_running;
bool rt_submit_command_int(int cmd_type, int int_val, const char *str_val);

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

#define DCMD_NEUROSURG_ESTOP        __DION(_DCMD_MISC, 1)
#define DCMD_NEUROSURG_GET_SAFETY   __DIOF(_DCMD_MISC, 2, int)
#define DCMD_NEUROSURG_ACK_FAULT    __DION(_DCMD_MISC, 3)

static resmgr_connect_funcs_t  connect_funcs;
static resmgr_io_funcs_t       io_funcs;
static iofunc_attr_t           attr;
static dispatch_t              *g_dpp = NULL;
static dispatch_context_t      *g_dispatch_ctp = NULL;
static int                     g_resmgr_id = -1;
static pthread_t               g_resmgr_tid;
static volatile bool           g_resmgr_running = false;
static bool                    g_resmgr_thread_started = false;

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

    system_telemetry_t snap;
    if (!telemetry_snapshot_read(&snap)) {
        return EAGAIN;
    }

    char buffer[1024];
    snprintf(buffer, sizeof(buffer),
        "{\"crtk_state\":%d,\"safety_state\":%d,\"motion_authorized\":%s,"
        "\"pos\":{\"x\":%.2f,\"y\":%.2f,\"z\":%.2f},\"jitter_us\":%.2f,\"missed_deadlines\":%u}\n",
        snap.crtk_state,
        snap.safety_state,
        snap.motion_authorized ? "true" : "false",
        snap.cartesian.x, snap.cartesian.y, snap.cartesian.z,
        snap.jitter.jitter_us,
        snap.jitter.missed_deadlines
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
        rt_submit_command_int(6 /* CMD_ESTOP */, 0, "qnx_resmgr");
    } else if (strncmp(cmd, "disable", 7) == 0) {
        rt_submit_command_int(4 /* CMD_CRTK_STATE */, CRTK_STATE_DISABLED, "disable");
    } else if (strncmp(cmd, "ack_fault", 9) == 0) {
        rt_submit_command_int(7 /* CMD_ACK_FAULT */, 0, "qnx_resmgr");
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
            rt_submit_command_int(6 /* CMD_ESTOP */, 0, "qnx_devctl");
            return EOK;
        case DCMD_NEUROSURG_GET_SAFETY: {
            system_telemetry_t snap;
            if (!telemetry_snapshot_read(&snap)) return EAGAIN;
            int s = snap.safety_state;
            memcpy(_DEVCTL_DATA(msg->o), &s, sizeof(s));
            msg->o.ret_val = 0;
            return _RESMGR_PTR(ctp, &msg->o, sizeof(msg->o) + sizeof(s));
        }
        case DCMD_NEUROSURG_ACK_FAULT:
            rt_submit_command_int(7 /* CMD_ACK_FAULT */, 0, "qnx_devctl");
            return EOK;
        default:
            return ENOTTY;
    }
}

static void* resmgr_dispatch_thread(void *arg) {
    (void)arg;
    dispatch_context_t *ctx = g_dispatch_ctp;
    while (g_resmgr_running && g_system_running) {
        dispatch_context_t *ready = dispatch_block(ctx);
        if (ready == NULL) {
            if (errno == EINTR && g_resmgr_running) continue;
            break;
        }
        ctx = ready;
        dispatch_handler(ctx);
    }
    return NULL;
}

int start_resource_manager(void) {
    g_dpp = dispatch_create();
    if (!g_dpp) {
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

    g_resmgr_id = resmgr_attach(g_dpp, NULL, RESMGR_DEVICE_NAME, _FTYPE_ANY, 0,
                                &connect_funcs, &io_funcs, &attr);
    if (g_resmgr_id == -1) {
        perror("resmgr_attach failed");
        dispatch_destroy(g_dpp);
        g_dpp = NULL;
        return -1;
    }

    g_dispatch_ctp = dispatch_context_alloc(g_dpp);
    if (!g_dispatch_ctp) {
        perror("dispatch_context_alloc failed");
        resmgr_detach(g_dpp, g_resmgr_id, _RESMGR_DETACH_ALL);
        g_resmgr_id = -1;
        dispatch_destroy(g_dpp);
        g_dpp = NULL;
        return -1;
    }

    g_resmgr_running = true;
    if (pthread_create(&g_resmgr_tid, NULL, resmgr_dispatch_thread, NULL) != 0) {
        perror("resmgr dispatch thread failed");
        g_resmgr_running = false;
        dispatch_context_free(g_dispatch_ctp);
        g_dispatch_ctp = NULL;
        resmgr_detach(g_dpp, g_resmgr_id, _RESMGR_DETACH_ALL);
        g_resmgr_id = -1;
        dispatch_destroy(g_dpp);
        g_dpp = NULL;
        return -1;
    }
    g_resmgr_thread_started = true;
    printf("[QNX ResMgr] Attached %s (mode 0660, dispatch loop active).\n", RESMGR_DEVICE_NAME);
    return 0;
}

void stop_resource_manager(void) {
    g_resmgr_running = false;
    if (g_dispatch_ctp) {
        /* Unblock dispatch_block() safely before joining */
        dispatch_unblock(g_dispatch_ctp);
    }
    if (g_resmgr_thread_started) {
        pthread_join(g_resmgr_tid, NULL);
        g_resmgr_thread_started = false;
    }
    if (g_dpp && g_resmgr_id != -1) {
        resmgr_detach(g_dpp, g_resmgr_id, _RESMGR_DETACH_ALL);
        g_resmgr_id = -1;
    }
    if (g_dispatch_ctp) {
        dispatch_context_free(g_dispatch_ctp);
        g_dispatch_ctp = NULL;
    }
    if (g_dpp) {
        dispatch_destroy(g_dpp);
        g_dpp = NULL;
    }
}

#else /* Non-QNX Host */

int start_resource_manager(void) {
    printf("[ResMgr Host] %s is QNX-only (not attached on Windows host).\n", RESMGR_DEVICE_NAME);
    return 0;
}

void stop_resource_manager(void) {
}

#endif /* __QNX__ */
