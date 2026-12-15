/**
 * @file ipc_server.c
 * @brief Hardened TCP IPC Server on 127.0.0.1:9876.
 * - No hardcoded default tokens; requires NEUROSURG_CONTROL_TOKEN (>=16 chars)
 * - Proper TCP newline framing & partial read/write handling (send_all)
 * - Bounded concurrent client connections (IPC_MAX_CLIENTS = 16) + SO_RCVTIMEO
 * - Reads telemetry strictly via C11 seqlock telemetry_snapshot_read()
 * - Dispatches control commands strictly via lock-free RT command queue
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include <ctype.h>
#include <math.h>
#include <stdatomic.h>
#include <pthread.h>
#include <unistd.h>
#include "common.h"
#include "hal_robot.h"
#include "ipc_server.h"
#include "safety_supervisor.h"

#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
typedef int socklen_t;
#else
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#define closesocket close
#endif

void trigger_chaos_terminate_ai_worker(void);
bool trigger_chaos_spontaneous_ai_crash(void);
bool trigger_chaos_cpu_stress(double duration_sec);
void stop_chaos_cpu_stress(void);
bool trigger_chaos_recover(void);
bool trigger_chaos_invalid_telemetry(void);
bool trigger_chaos_stale_sensor(void);
bool trigger_chaos_comm_timeout(void);
bool trigger_chaos_watchdog_timeout(void);
bool trigger_chaos_deadline_violation(void);
int  trigger_chaos_queue_overflow(void);
bool ai_set_test_frame(const char *frame_key);
bool set_cartesian_target(double x, double y, double z);
void set_gripper_target(double grip_rad);
void set_surgical_mode(int mode);
bool rt_submit_command_int(int cmd_type, int int_val, const char *str_val);

static volatile bool g_ipc_running = false;
static pthread_t g_ipc_thread;
static int g_server_fd = -1;
static uint16_t g_ipc_port = IPC_SERVER_PORT;
static atomic_int g_active_clients = 0;

static char g_control_token[128] = {0};
static bool g_control_enabled = false;

#define AUDIT_LOG_CAP 64
typedef struct {
    uint64_t ts_ns;
    char category[16];
    char actor[24];
    char detail[128];
} audit_entry_t;

static audit_entry_t g_audit_ring[AUDIT_LOG_CAP];
static size_t g_audit_head = 0;
static size_t g_audit_count = 0;
static pthread_mutex_t g_audit_mutex = PTHREAD_MUTEX_INITIALIZER;

static void sanitize_str(const char *in, char *out, size_t max_len) {
    size_t j = 0;
    for (size_t i = 0; in && in[i] != '\0' && j < max_len - 1; i++) {
        unsigned char c = (unsigned char)in[i];
        if (c >= 32 && c < 127 && c != '"' && c != '\\') {
            out[j++] = (char)c;
        }
    }
    out[j] = '\0';
}

void audit_log_event(const char *category, const char *actor, const char *detail) {
    pthread_mutex_lock(&g_audit_mutex);
    audit_entry_t *e = &g_audit_ring[g_audit_head];
    e->ts_ns = neurosurg_monotonic_ns();
    sanitize_str(category ? category : "INFO", e->category, sizeof(e->category));
    sanitize_str(actor ? actor : "system", e->actor, sizeof(e->actor));
    sanitize_str(detail ? detail : "", e->detail, sizeof(e->detail));

    g_audit_head = (g_audit_head + 1) % AUDIT_LOG_CAP;
    if (g_audit_count < AUDIT_LOG_CAP) g_audit_count++;

    FILE *fp = fopen("neurosurg_audit.log", "a");
    if (fp) {
        fprintf(fp, "[%llu] [%s] (%s) %s\n",
                (unsigned long long)e->ts_ns, e->category, e->actor, e->detail);
        fclose(fp);
    }
    pthread_mutex_unlock(&g_audit_mutex);
}

size_t get_audit_log_json(char *out_buf, size_t out_len) {
    pthread_mutex_lock(&g_audit_mutex);
    size_t pos = 0;
    pos += (size_t)snprintf(out_buf + pos, out_len - pos, "{\"status\":\"ok\",\"events\":[");
    size_t start = (g_audit_count == AUDIT_LOG_CAP) ? g_audit_head : 0;
    for (size_t i = 0; i < g_audit_count && pos + 256 < out_len; i++) {
        size_t idx = (start + i) % AUDIT_LOG_CAP;
        const audit_entry_t *e = &g_audit_ring[idx];
        pos += (size_t)snprintf(out_buf + pos, out_len - pos,
            "%s{\"ts_ns\":%llu,\"cat\":\"%s\",\"actor\":\"%s\",\"detail\":\"%s\"}",
            (i > 0) ? "," : "",
            (unsigned long long)e->ts_ns, e->category, e->actor, e->detail);
    }
    pos += (size_t)snprintf(out_buf + pos, out_len - pos, "]}\n");
    pthread_mutex_unlock(&g_audit_mutex);
    return pos;
}

static bool constant_time_eq(const char *a, const char *b) {
    size_t la = strlen(a), lb = strlen(b);
    if (la != lb || la == 0) return false;
    volatile unsigned char diff = 0;
    for (size_t i = 0; i < la; i++) diff |= (unsigned char)(a[i] ^ b[i]);
    return diff == 0;
}

static inline double json_safe_d(double v) {
    return isfinite(v) ? v : 0.0;
}

/* Partial-write safe sender */
static bool send_all(int fd, const char *buf, size_t len) {
    size_t sent = 0;
    while (sent < len) {
        int n = send(fd, buf + sent, (int)(len - sent), 0);
        if (n <= 0) return false;
        sent += (size_t)n;
    }
    return true;
}

static void send_json(int fd, const char *json) {
    send_all(fd, json, strlen(json));
}

typedef struct {
    bool     is_authenticated;
    uint64_t last_seq;
    uint64_t window_start_ns;
    int      window_cmds;
} client_session_t;

static void process_command_line(int client_fd, client_session_t *sess, const char *rx_buf) {
    char tx_buf[4096];

    uint64_t now_ns = neurosurg_monotonic_ns();
    if (now_ns - sess->window_start_ns > 1000000000ULL) {
        sess->window_start_ns = now_ns;
        sess->window_cmds = 0;
    }
    if (++sess->window_cmds > 120) {
        audit_log_event("SECURITY", "ipc_client", "Rate limit exceeded (>120 cmd/s)");
        send_json(client_fd, "{\"status\":\"error\",\"code\":429,\"msg\":\"Rate limit exceeded\"}\n");
        return;
    }

    if (strncmp(rx_buf, "AUTH ", 5) == 0) {
        if (!g_control_enabled) {
            send_json(client_fd, "{\"status\":\"error\",\"code\":503,\"msg\":\"Control disabled: NEUROSURG_CONTROL_TOKEN not configured\"}\n");
            return;
        }
        if (constant_time_eq(rx_buf + 5, g_control_token)) {
            sess->is_authenticated = true;
            audit_log_event("AUTH", "ipc_client", "Control session authenticated");
            send_json(client_fd, "{\"status\":\"ok\",\"role\":\"CONTROL\"}\n");
        } else {
            audit_log_event("SECURITY", "ipc_client", "Invalid AUTH token attempt");
            send_json(client_fd, "{\"status\":\"error\",\"code\":401,\"msg\":\"Invalid control token\"}\n");
        }
        return;
    }

    bool line_authed = sess->is_authenticated;
    const char *tok_ptr = strstr(rx_buf, "token=");
    if (tok_ptr && g_control_enabled) {
        char tok_val[128] = {0};
        if (sscanf(tok_ptr, "token=%127s", tok_val) == 1 && constant_time_eq(tok_val, g_control_token)) {
            line_authed = true;
        }
    }

    const char *seq_ptr = strstr(rx_buf, "seq=");
    if (seq_ptr) {
        unsigned long long seq_val = 0;
        if (sscanf(seq_ptr, "seq=%llu", &seq_val) == 1) {
            if (seq_val <= sess->last_seq) {
                audit_log_event("SECURITY", "ipc_client", "Replay sequence rejected");
                send_json(client_fd, "{\"status\":\"error\",\"code\":409,\"msg\":\"Stale/replayed sequence number\"}\n");
                return;
            }
            sess->last_seq = seq_val;
        }
    }

    /* READ-ONLY MONITORING ENDPOINTS */
    if (strcmp(rx_buf, "get_full_telemetry") == 0) {
        system_telemetry_t snap;
        if (!telemetry_snapshot_read(&snap)) {
            send_json(client_fd, "{\"status\":\"error\",\"code\":503,\"msg\":\"Telemetry snapshot unavailable\"}\n");
            return;
        }
        snprintf(tx_buf, sizeof(tx_buf),
            "{"
            "\"status\":\"ok\","
            "\"crtk_state\":%d,"
            "\"safety_state\":\"%s\","
            "\"fault_latched\":%s,"
            "\"fault_acknowledged\":%s,"
            "\"estop\":%s,"
            "\"estop_reset_confirmed\":%s,"
            "\"motion_authorized\":%s,"
            "\"fault_mask\":%u,"
            "\"fault_reason\":\"%s\","
            "\"is_homed\":%s,"
            "\"hw\":{"
              "\"type\":%d,\"name\":\"%s\",\"iface\":\"%s\",\"availability\":\"%s\","
              "\"connected\":%s,\"comm_healthy\":%s,\"rtt_us\":%.1f,\"bus_voltage\":%.1f,"
              "\"packets_sent\":%u,\"packets_received\":%u,\"timeouts\":%u,\"reconnects\":%u,"
              "\"noise_std\":%.5f,"
              "\"temps\":[%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f]"
            "},"
            "\"pos\":{\"x\":%.2f,\"y\":%.2f,\"z\":%.2f},"
            "\"velocity\":%.2f,\"force\":%.2f,\"rcm_err\":%.3f,"
            "\"jitter_us\":%.2f,\"max_jitter_us\":%.2f,\"exec_time_us\":%.2f,\"max_exec_us\":%.2f,"
            "\"freq_hz\":%u,\"timing_mode\":\"%s\","
            "\"total_cycles\":%llu,\"missed_deadlines\":%u,\"queue_pending\":%u,\"queue_dropped\":%u,"
            "\"stress_active\":%s,\"stress_pid\":%d,"
            "\"ai\":{"
              "\"alive\":%s,\"pid\":%d,\"heartbeat_age_ms\":%u,\"frames\":%u,"
              "\"perception_valid\":%s,\"status_kind\":\"%s\","
              "\"detected\":%s,\"x_mm\":%.2f,\"y_mm\":%.2f,\"confidence\":%.3f,"
              "\"confidence_is_heuristic\":%s,\"model_name\":\"%s\","
              "\"intrusion\":%s,\"dist_mm\":%.2f,\"exit_reason\":\"%s\",\"source\":\"%s\",\"event\":\"%s\""
            "},"
            "\"joints\":[%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f],"
            "\"torques\":[%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f],"
            "\"recovery_count\":%u,"
            "\"event\":\"%s\""
            "}\n",
            snap.crtk_state,
            safety_state_name((safety_state_t)snap.safety_state),
            snap.fault_latched ? "true" : "false",
            snap.fault_acknowledged ? "true" : "false",
            snap.estop_engaged ? "true" : "false",
            snap.estop_reset_confirmed ? "true" : "false",
            snap.motion_authorized ? "true" : "false",
            snap.latched_fault_mask,
            snap.fault_reason,
            snap.is_homed ? "true" : "false",
            snap.hw_type, snap.hw_name, snap.hw_iface, snap.hw_availability,
            snap.hw_connected ? "true" : "false",
            snap.hw_comm_healthy ? "true" : "false",
            json_safe_d(snap.hw_rtt_us), json_safe_d(snap.hw_bus_voltage),
            snap.hw_packets_sent, snap.hw_packets_received, snap.hw_comm_timeouts, snap.hw_reconnects,
            json_safe_d(snap.hw_noise_std),
            snap.hw_temps[0], snap.hw_temps[1], snap.hw_temps[2],
            snap.hw_temps[3], snap.hw_temps[4], snap.hw_temps[5], snap.hw_temps[6],
            json_safe_d(snap.cartesian.x), json_safe_d(snap.cartesian.y), json_safe_d(snap.cartesian.z),
            json_safe_d(snap.cartesian.velocity), json_safe_d(snap.cartesian.force_mag), json_safe_d(snap.rcm_err_mm),
            json_safe_d(snap.jitter.jitter_us),
            (snap.jitter.max_interval_us > 0) ? json_safe_d(fabs(snap.jitter.max_interval_us - snap.jitter.expected_interval_us)) : 0.0,
            json_safe_d(snap.jitter.exec_time_us), json_safe_d(snap.jitter.max_exec_time_us),
            snap.jitter.target_freq_hz, snap.jitter.timing_mode,
            (unsigned long long)snap.jitter.total_cycles,
            snap.jitter.missed_deadlines,
            snap.queue_pending,
            snap.queue_dropped,
            snap.stress_active ? "true" : "false",
            snap.stress_pid,
            snap.ai.worker_alive ? "true" : "false",
            snap.ai.worker_pid,
            snap.ai.heartbeat_age_ms,
            snap.ai.frames_processed,
            snap.ai.perception_valid ? "true" : "false",
            snap.ai.status_kind,
            snap.ai.object_detected ? "true" : "false",
            json_safe_d(snap.ai.detected_x_mm), json_safe_d(snap.ai.detected_y_mm),
            json_safe_d(snap.ai.confidence),
            snap.ai.confidence_is_heuristic ? "true" : "false",
            snap.ai.model_name,
            snap.ai.restricted_zone_intrusion ? "true" : "false",
            json_safe_d(snap.ai.obstacle_distance_mm),
            snap.ai.exit_reason,
            snap.ai.source_label,
            snap.ai.last_hazard_event,
            json_safe_d(snap.joints.q[0]), json_safe_d(snap.joints.q[1]), json_safe_d(snap.joints.q[2]),
            json_safe_d(snap.joints.q[3]), json_safe_d(snap.joints.q[4]), json_safe_d(snap.joints.q[5]), json_safe_d(snap.joints.q[6]),
            json_safe_d(snap.joints.tau[0]), json_safe_d(snap.joints.tau[1]), json_safe_d(snap.joints.tau[2]),
            json_safe_d(snap.joints.tau[3]), json_safe_d(snap.joints.tau[4]), json_safe_d(snap.joints.tau[5]), json_safe_d(snap.joints.tau[6]),
            snap.recovery_count,
            snap.last_event_msg
        );
        send_json(client_fd, tx_buf);
        return;
    }
    else if (strcmp(rx_buf, "get_measured_cp") == 0) {
        system_telemetry_t snap;
        if (!telemetry_snapshot_read(&snap)) { send_json(client_fd, "{\"status\":\"error\"}\n"); return; }
        snprintf(tx_buf, sizeof(tx_buf),
                 "{\"status\":\"ok\",\"x\":%.2f,\"y\":%.2f,\"z\":%.2f,\"vel\":%.2f,\"force\":%.2f,\"rcm_err\":%.3f}\n",
                 json_safe_d(snap.cartesian.x), json_safe_d(snap.cartesian.y), json_safe_d(snap.cartesian.z),
                 json_safe_d(snap.cartesian.velocity), json_safe_d(snap.cartesian.force_mag), json_safe_d(snap.rcm_err_mm));
        send_json(client_fd, tx_buf);
        return;
    }
    else if (strcmp(rx_buf, "get_measured_js") == 0) {
        system_telemetry_t snap;
        if (!telemetry_snapshot_read(&snap)) { send_json(client_fd, "{\"status\":\"error\"}\n"); return; }
        snprintf(tx_buf, sizeof(tx_buf),
                 "{\"status\":\"ok\",\"q\":[%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f],\"tau\":[%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f]}\n",
                 json_safe_d(snap.joints.q[0]), json_safe_d(snap.joints.q[1]), json_safe_d(snap.joints.q[2]),
                 json_safe_d(snap.joints.q[3]), json_safe_d(snap.joints.q[4]), json_safe_d(snap.joints.q[5]), json_safe_d(snap.joints.q[6]),
                 json_safe_d(snap.joints.tau[0]), json_safe_d(snap.joints.tau[1]), json_safe_d(snap.joints.tau[2]),
                 json_safe_d(snap.joints.tau[3]), json_safe_d(snap.joints.tau[4]), json_safe_d(snap.joints.tau[5]), json_safe_d(snap.joints.tau[6]));
        send_json(client_fd, tx_buf);
        return;
    }
    else if (strcmp(rx_buf, "get_audit_log") == 0) {
        get_audit_log_json(tx_buf, sizeof(tx_buf));
        send_json(client_fd, tx_buf);
        return;
    }
    else if (strcmp(rx_buf, "discover_hardware") == 0) {
        hal_discover_hardware(tx_buf, sizeof(tx_buf));
        strncat(tx_buf, "\n", sizeof(tx_buf) - strlen(tx_buf) - 1);
        send_json(client_fd, tx_buf);
        return;
    }

    /* PRIVILEGED CONTROL COMMANDS */
    if (!g_control_enabled) {
        send_json(client_fd, "{\"status\":\"error\",\"code\":503,\"msg\":\"Control disabled: NEUROSURG_CONTROL_TOKEN not configured\"}\n");
        return;
    }
    if (!line_authed) {
        audit_log_event("SECURITY", "ipc_client", rx_buf);
        send_json(client_fd, "{\"status\":\"error\",\"code\":403,\"msg\":\"Authorization required for control command\"}\n");
        return;
    }

    if (strncmp(rx_buf, "authorize_motion", 16) == 0) {
        int val = 0;
        if (sscanf(rx_buf, "authorize_motion val=%d", &val) == 1) {
            rt_submit_command_int(5 /* CMD_AUTHORIZE_MOTION */, val != 0 ? 1 : 0, NULL);
            audit_log_event("CONTROL", "operator", val ? "Motion authorize requested" : "Motion revoke requested");
            send_json(client_fd, "{\"status\":\"ok\",\"queued\":true}\n");
        } else {
            send_json(client_fd, "{\"status\":\"error\",\"msg\":\"Invalid authorize_motion syntax\"}\n");
        }
    }
    else if (strcmp(rx_buf, "estop") == 0) {
        rt_submit_command_int(6 /* CMD_ESTOP */, 0, "Operator E-STOP");
        audit_log_event("SAFETY", "operator", "Emergency Stop engaged");
        send_json(client_fd, "{\"status\":\"ok\",\"estop\":true}\n");
    }
    else if (strcmp(rx_buf, "ack_fault") == 0) {
        rt_submit_command_int(7 /* CMD_ACK_FAULT */, 0, "operator");
        audit_log_event("SAFETY", "operator", "Fault acknowledged");
        send_json(client_fd, "{\"status\":\"ok\",\"acknowledged\":true}\n");
    }
    else if (strcmp(rx_buf, "confirm_estop_reset") == 0) {
        rt_submit_command_int(9 /* CMD_CONFIRM_ESTOP_RESET */, 0, "operator");
        audit_log_event("SAFETY", "operator", "Physical E-STOP reset confirmed");
        send_json(client_fd, "{\"status\":\"ok\",\"estop_reset_confirmed\":true}\n");
    }
    else if (strcmp(rx_buf, "recover_safety") == 0) {
        rt_submit_command_int(8 /* CMD_RECOVER */, 0, NULL);
        audit_log_event("SAFETY", "operator", "Controlled recovery requested");
        send_json(client_fd, "{\"status\":\"ok\",\"queued\":true}\n");
    }
    else if (strncmp(rx_buf, "servo_cp", 8) == 0) {
        double x = 0, y = 0, z = 0, grip = -1.0;
        int n = sscanf(rx_buf, "servo_cp x=%lf y=%lf z=%lf grip=%lf", &x, &y, &z, &grip);
        if (n >= 3) {
            bool ok = set_cartesian_target(x, y, z);
            if (ok && n == 4 && grip >= 0.0) set_gripper_target(grip * (3.141592653589793 / 180.0));
            snprintf(tx_buf, sizeof(tx_buf), "{\"status\":\"%s\",\"target\":[%.2f,%.2f,%.2f]}\n",
                     ok ? "accepted" : "rejected", x, y, z);
        } else {
            snprintf(tx_buf, sizeof(tx_buf), "{\"status\":\"error\",\"msg\":\"Invalid servo_cp format\"}\n");
        }
        send_json(client_fd, tx_buf);
    }
    else if (strncmp(rx_buf, "set_task", 8) == 0) {
        int task_id = 0;
        if (sscanf(rx_buf, "set_task id=%d", &task_id) == 1) {
            set_surgical_mode(task_id);
            audit_log_event("CONTROL", "operator", rx_buf);
            snprintf(tx_buf, sizeof(tx_buf), "{\"status\":\"ok\",\"task_id\":%d}\n", task_id);
        } else {
            snprintf(tx_buf, sizeof(tx_buf), "{\"status\":\"error\"}\n");
        }
        send_json(client_fd, tx_buf);
    }
    else if (strncmp(rx_buf, "state_command", 13) == 0) {
        char val[32];
        if (sscanf(rx_buf, "state_command val=%31s", val) == 1) {
            int st = CRTK_STATE_DISABLED;
            if (strcmp(val, "enable") == 0) st = CRTK_STATE_ENABLED;
            else if (strcmp(val, "pause") == 0) st = CRTK_STATE_PAUSED;
            else if (strcmp(val, "home") == 0) st = CRTK_STATE_HOMING;
            rt_submit_command_int(4 /* CMD_CRTK_STATE */, st, val);
            audit_log_event("CRTK", "operator", val);
            snprintf(tx_buf, sizeof(tx_buf), "{\"status\":\"ok\",\"queued_state\":%d}\n", st);
        } else {
            snprintf(tx_buf, sizeof(tx_buf), "{\"status\":\"error\"}\n");
        }
        send_json(client_fd, tx_buf);
    }
    else if (strncmp(rx_buf, "set_freq", 8) == 0) {
        unsigned int hz = 1000;
        if (sscanf(rx_buf, "set_freq hz=%u", &hz) == 1 && hz >= 100 && hz <= 2000) {
            rt_submit_command_int(16 /* CMD_SET_FREQ */, (int)hz, NULL);
            audit_log_event("CONFIG", "operator", rx_buf);
            snprintf(tx_buf, sizeof(tx_buf), "{\"status\":\"ok\",\"freq_hz\":%u}\n", hz);
        } else {
            snprintf(tx_buf, sizeof(tx_buf), "{\"status\":\"error\",\"msg\":\"Freq must be 100..2000 Hz\"}\n");
        }
        send_json(client_fd, tx_buf);
    }
    else if (strncmp(rx_buf, "switch_hardware", 15) == 0) {
        int hw_type = 0;
        if (sscanf(rx_buf, "switch_hardware type=%d", &hw_type) == 1 && hw_type >= 0 && hw_type <= 1) {
            rt_submit_command_int(17 /* CMD_SWITCH_HW */, hw_type, NULL);
            audit_log_event("HAL", "operator", rx_buf);
            snprintf(tx_buf, sizeof(tx_buf), "{\"status\":\"ok\",\"hw_type\":%d}\n", hw_type);
        } else {
            snprintf(tx_buf, sizeof(tx_buf), "{\"status\":\"error\",\"msg\":\"Invalid hardware type\"}\n");
        }
        send_json(client_fd, tx_buf);
    }
    else if (strcmp(rx_buf, "hal_reconnect") == 0) {
        rt_submit_command_int(18 /* CMD_HAL_RECONNECT */, 0, NULL);
        audit_log_event("HAL", "operator", "Reconnect requested");
        send_json(client_fd, "{\"status\":\"ok\"}\n");
    }
    else if (strncmp(rx_buf, "ai_frame", 8) == 0) {
        char key[32] = {0};
        if (sscanf(rx_buf, "ai_frame name=%31s", key) == 1 && ai_set_test_frame(key)) {
            audit_log_event("AI", "operator", rx_buf);
            send_json(client_fd, "{\"status\":\"ok\"}\n");
        } else {
            send_json(client_fd, "{\"status\":\"error\"}\n");
        }
    }
    else if (strcmp(rx_buf, "chaos_terminate_ai") == 0 || strcmp(rx_buf, "chaos_segfault") == 0) {
        trigger_chaos_terminate_ai_worker();
        audit_log_event("CHAOS", "operator", "Terminated AI worker process");
        send_json(client_fd, "{\"status\":\"ok\",\"chaos\":\"ai_terminated\"}\n");
    }
    else if (strcmp(rx_buf, "chaos_crash_ai") == 0) {
        bool ok = trigger_chaos_spontaneous_ai_crash();
        audit_log_event("CHAOS", "operator", "Triggered spontaneous AI child crash");
        send_json(client_fd, ok ? "{\"status\":\"ok\",\"chaos\":\"ai_crashed\"}\n" : "{\"status\":\"error\"}\n");
    }
    else if (strncmp(rx_buf, "chaos_cpu_stress", 16) == 0 || strcmp(rx_buf, "chaos_cpu_storm") == 0) {
        double dur = 3.0;
        sscanf(rx_buf, "chaos_cpu_stress dur=%lf", &dur);
        bool ok = trigger_chaos_cpu_stress(dur);
        audit_log_event("CHAOS", "operator", "Started separate CPU stress process");
        send_json(client_fd, ok ? "{\"status\":\"ok\",\"chaos\":\"cpu_stress\"}\n" : "{\"status\":\"error\"}\n");
    }
    else if (strcmp(rx_buf, "chaos_stop_stress") == 0) {
        stop_chaos_cpu_stress();
        send_json(client_fd, "{\"status\":\"ok\",\"chaos\":\"stress_stopped\"}\n");
    }
    else if (strcmp(rx_buf, "chaos_invalid_sensor") == 0) {
        bool ok = trigger_chaos_invalid_telemetry();
        audit_log_event("CHAOS", "operator", ok ? "Injected NaN sensor reading" : "Rejected NaN injection (queue full)");
        send_json(client_fd, ok ? "{\"status\":\"ok\",\"chaos\":\"invalid_sensor\"}\n" : "{\"status\":\"error\",\"code\":503,\"msg\":\"Command queue full\"}\n");
    }
    else if (strcmp(rx_buf, "chaos_stale_sensor") == 0) {
        bool ok = trigger_chaos_stale_sensor();
        audit_log_event("CHAOS", "operator", ok ? "Injected stale sensor timestamp" : "Rejected stale injection (queue full)");
        send_json(client_fd, ok ? "{\"status\":\"ok\",\"chaos\":\"stale_sensor\"}\n" : "{\"status\":\"error\",\"code\":503,\"msg\":\"Command queue full\"}\n");
    }
    else if (strcmp(rx_buf, "chaos_comm_timeout") == 0) {
        bool ok = trigger_chaos_comm_timeout();
        audit_log_event("CHAOS", "operator", ok ? "Injected HAL comm timeout" : "Rejected comm timeout injection (queue full)");
        send_json(client_fd, ok ? "{\"status\":\"ok\",\"chaos\":\"comm_timeout\"}\n" : "{\"status\":\"error\",\"code\":503,\"msg\":\"Command queue full\"}\n");
    }
    else if (strcmp(rx_buf, "chaos_watchdog") == 0) {
        bool ok = trigger_chaos_watchdog_timeout();
        audit_log_event("CHAOS", "operator", ok ? "Injected watchdog timeout" : "Rejected watchdog injection (queue full)");
        send_json(client_fd, ok ? "{\"status\":\"ok\",\"chaos\":\"watchdog\"}\n" : "{\"status\":\"error\",\"code\":503,\"msg\":\"Command queue full\"}\n");
    }
    else if (strcmp(rx_buf, "chaos_deadline") == 0) {
        bool ok = trigger_chaos_deadline_violation();
        audit_log_event("CHAOS", "operator", ok ? "Injected deadline overrun" : "Rejected deadline injection (queue full)");
        send_json(client_fd, ok ? "{\"status\":\"ok\",\"chaos\":\"deadline\"}\n" : "{\"status\":\"error\",\"code\":503,\"msg\":\"Command queue full\"}\n");
    }
    else if (strcmp(rx_buf, "chaos_queue_overflow") == 0) {
        int dropped = trigger_chaos_queue_overflow();
        audit_log_event("CHAOS", "operator", "Executed queue overflow test");
        snprintf(tx_buf, sizeof(tx_buf), "{\"status\":\"ok\",\"rejected\":%d}\n", dropped);
        send_json(client_fd, tx_buf);
    }
    else if (strcmp(rx_buf, "chaos_recover") == 0) {
        bool ok = trigger_chaos_recover();
        audit_log_event("CHAOS", "operator", ok ? "AI worker respawned" : "Recovery failed");
        snprintf(tx_buf, sizeof(tx_buf), "{\"status\":\"%s\"}\n", ok ? "ok" : "error");
        send_json(client_fd, tx_buf);
    }
    else {
        send_json(client_fd, "{\"status\":\"error\",\"code\":400,\"msg\":\"Unknown command\"}\n");
    }
}

/* Proper TCP Newline Framing & Partial Read Handling */
static void handle_client(int client_fd) {
    char line_buf[IPC_MAX_MSG_LEN + 2];
    size_t line_len = 0;
    bool oversized = false;

    client_session_t sess;
    memset(&sess, 0, sizeof(sess));
    sess.window_start_ns = neurosurg_monotonic_ns();

#ifdef _WIN32
    DWORD rcv_to = 5000;
    setsockopt(client_fd, SOL_SOCKET, SO_RCVTIMEO, (const char*)&rcv_to, sizeof(rcv_to));
#else
    struct timeval tv = { .tv_sec = 5, .tv_usec = 0 };
    setsockopt(client_fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
#endif

    char chunk[256];
    while (g_ipc_running) {
        int n = recv(client_fd, chunk, sizeof(chunk), 0);
        if (n <= 0) break;

        for (int i = 0; i < n; i++) {
            char c = chunk[i];
            if (c == '\n') {
                if (oversized) {
                    audit_log_event("SECURITY", "ipc_client", "Rejected oversized message (>512B)");
                    send_json(client_fd, "{\"status\":\"error\",\"code\":413,\"msg\":\"Message exceeds 512B limit\"}\n");
                    line_len = 0;
                    oversized = false;
                    continue;
                }
                while (line_len > 0 && line_buf[line_len - 1] == '\r') {
                    line_len--;
                }
                line_buf[line_len] = '\0';
                if (line_len > 0) {
                    process_command_line(client_fd, &sess, line_buf);
                }
                line_len = 0;
            } else {
                if (!oversized) {
                    if (line_len < IPC_MAX_MSG_LEN) {
                        line_buf[line_len++] = c;
                    } else {
                        oversized = true;
                    }
                }
            }
        }
    }
    closesocket(client_fd);
}

static void* client_worker_thread(void *arg) {
    int fd = *(int*)arg;
    free(arg);
    handle_client(fd);
    atomic_fetch_sub(&g_active_clients, 1);
    return NULL;
}

static void* ipc_server_thread(void* arg) {
    (void)arg;
#ifdef _WIN32
    WSADATA wsa;
    if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) return NULL;
#endif

    g_server_fd = (int)socket(AF_INET, SOCK_STREAM, 0);
    if (g_server_fd < 0) return NULL;

    int opt = 1;
    setsockopt(g_server_fd, SOL_SOCKET, SO_REUSEADDR, (const char*)&opt, sizeof(opt));

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = inet_addr("127.0.0.1");
    addr.sin_port = htons(g_ipc_port);

    if (bind(g_server_fd, (struct sockaddr*)&addr, sizeof(addr)) < 0 ||
        listen(g_server_fd, 16) < 0) {
        closesocket(g_server_fd);
        g_server_fd = -1;
        return NULL;
    }

    printf("[IPC Server] 127.0.0.1:%u | Max Clients: %d | Control Auth: %s\n",
           g_ipc_port, IPC_MAX_CLIENTS, g_control_enabled ? "CONFIGURED" : "DISABLED (no NEUROSURG_CONTROL_TOKEN)");

    while (g_ipc_running) {
        struct sockaddr_in client_addr;
        socklen_t client_len = sizeof(client_addr);
        int client_fd = (int)accept(g_server_fd, (struct sockaddr*)&client_addr, &client_len);
        if (client_fd < 0) continue;

        if (atomic_load(&g_active_clients) >= IPC_MAX_CLIENTS) {
            send_json(client_fd, "{\"status\":\"error\",\"code\":503,\"msg\":\"Max client connections reached\"}\n");
            closesocket(client_fd);
            continue;
        }

        int *fd_arg = malloc(sizeof(int));
        if (fd_arg) {
            *fd_arg = client_fd;
            atomic_fetch_add(&g_active_clients, 1);
            pthread_t ctid;
            if (pthread_create(&ctid, NULL, client_worker_thread, fd_arg) == 0) {
                pthread_detach(ctid);
            } else {
                atomic_fetch_sub(&g_active_clients, 1);
                free(fd_arg);
                closesocket(client_fd);
            }
        } else {
            closesocket(client_fd);
        }
    }

    if (g_server_fd >= 0) {
        closesocket(g_server_fd);
        g_server_fd = -1;
    }
#ifdef _WIN32
    WSACleanup();
#endif
    return NULL;
}

int start_ipc_server(void) {
    const char *env_port = getenv("NEUROSURG_IPC_PORT");
    if (env_port) {
        long p = strtol(env_port, NULL, 10);
        if (p >= 1024 && p <= 65535) {
            g_ipc_port = (uint16_t)p;
        }
    }
    const char *env_tok = getenv("NEUROSURG_CONTROL_TOKEN");
    if (env_tok && strlen(env_tok) >= IPC_MIN_TOKEN_LEN && strlen(env_tok) < sizeof(g_control_token)) {
        snprintf(g_control_token, sizeof(g_control_token), "%s", env_tok);
        g_control_enabled = true;
    } else {
        g_control_enabled = false;
        g_control_token[0] = '\0';
        fprintf(stderr, "[SECURITY] NEUROSURG_CONTROL_TOKEN not configured (>=16 chars). Privileged control disabled.\n");
    }
    audit_log_event("SYSTEM", "ipc_server", g_control_enabled ? "IPC started (token configured)" : "IPC started (monitoring-only)");
    g_ipc_running = true;
    return pthread_create(&g_ipc_thread, NULL, ipc_server_thread, NULL);
}

void stop_ipc_server(void) {
    g_ipc_running = false;
    if (g_server_fd >= 0) {
        closesocket(g_server_fd);
        g_server_fd = -1;
    }
    pthread_join(g_ipc_thread, NULL);
}
