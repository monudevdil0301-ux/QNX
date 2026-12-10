/**
 * @file ipc_server.c
 * @brief Hardened TCP IPC Server on 127.0.0.1:9876.
 * Features:
 *  - Loopback-only binding (127.0.0.1)
 *  - Token authentication separating read-only monitoring vs privileged control
 *  - Message-size limits (512 bytes) and safe parsing
 *  - Sliding-window rate limiting
 *  - Monotonic sequence replay protection (optional seq=<n>)
 *  - Append-only security & safety audit log
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include <ctype.h>
#include <math.h>
#include <pthread.h>
#include <unistd.h>
#include "common.h"
#include "rcm_kinematics.h"
#include "safety_filters.h"
#include "safety_supervisor.h"
#include "state_table.h"
#include "hal_robot.h"
#include "ipc_server.h"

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

extern system_telemetry_t g_telemetry;
extern qnx_state_table_t g_state_table;
extern safety_filter_state_t g_safety_filter;
extern safety_supervisor_t g_safety_supervisor;
extern trocar_rcm_t g_trocar;

void trigger_chaos_segfault(void);
void trigger_chaos_cpu_storm(void);
void stop_chaos_cpu_storm(void);
bool trigger_chaos_recover(void);
void trigger_chaos_invalid_telemetry(void);
void trigger_chaos_stale_sensor(void);
void trigger_chaos_comm_timeout(void);
void trigger_chaos_watchdog_timeout(void);
void trigger_chaos_deadline_violation(void);
int  trigger_chaos_queue_overflow(void);
bool ai_set_test_frame(const char *frame_key);
bool set_cartesian_target(double x, double y, double z);
void set_gripper_target(double grip_rad);
void set_surgical_mode(int mode);
bool rt_set_frequency_hz(uint32_t hz);
uint32_t rt_get_queue_overflow_count(void);

static volatile bool g_ipc_running = false;
static pthread_t g_ipc_thread;
static int g_server_fd = -1;
static char g_control_token[64] = IPC_DEFAULT_TOKEN;

/* Audit Log Ring Buffer */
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
    if (la != lb) return false;
    volatile unsigned char diff = 0;
    for (size_t i = 0; i < la; i++) diff |= (unsigned char)(a[i] ^ b[i]);
    return diff == 0;
}

static inline double json_safe_d(double v) {
    return isfinite(v) ? v : 0.0;
}

static void send_json(int fd, const char *json) {
    send(fd, json, (int)strlen(json), 0);
}

static void handle_client(int client_fd) {
    char rx_buf[IPC_MAX_MSG_LEN + 2];
    char tx_buf[4096];
    bool is_authenticated = false;
    uint64_t last_seq = 0;
    uint64_t window_start_ns = neurosurg_monotonic_ns();
    int window_cmds = 0;

    while (g_ipc_running) {
        int bytes = recv(client_fd, rx_buf, IPC_MAX_MSG_LEN + 1, 0);
        if (bytes <= 0) break;

        if (bytes > IPC_MAX_MSG_LEN) {
            audit_log_event("SECURITY", "ipc_client", "Rejected oversized message (>512B)");
            send_json(client_fd, "{\"status\":\"error\",\"code\":413,\"msg\":\"Message exceeds 512B limit\"}\n");
#ifdef _WIN32
            shutdown(client_fd, SD_SEND);
#else
            shutdown(client_fd, SHUT_WR);
#endif
            break;
        }
        rx_buf[bytes] = '\0';
        /* Strip trailing CR/LF */
        while (bytes > 0 && (rx_buf[bytes - 1] == '\n' || rx_buf[bytes - 1] == '\r')) {
            rx_buf[--bytes] = '\0';
        }
        if (bytes == 0) continue;

        /* Sliding-window rate limiting: max 120 msgs/sec per connection */
        uint64_t now_ns = neurosurg_monotonic_ns();
        if (now_ns - window_start_ns > 1000000000ULL) {
            window_start_ns = now_ns;
            window_cmds = 0;
        }
        if (++window_cmds > 120) {
            audit_log_event("SECURITY", "ipc_client", "Rate limit exceeded (>120 cmd/s)");
            send_json(client_fd, "{\"status\":\"error\",\"code\":429,\"msg\":\"Rate limit exceeded\"}\n");
            continue;
        }

        /* Authentication Handshake */
        if (strncmp(rx_buf, "AUTH ", 5) == 0) {
            if (constant_time_eq(rx_buf + 5, g_control_token)) {
                is_authenticated = true;
                audit_log_event("AUTH", "ipc_client", "Control session authenticated");
                send_json(client_fd, "{\"status\":\"ok\",\"role\":\"CONTROL\"}\n");
            } else {
                audit_log_event("SECURITY", "ipc_client", "Invalid AUTH token attempt");
                send_json(client_fd, "{\"status\":\"error\",\"code\":401,\"msg\":\"Invalid control token\"}\n");
            }
            continue;
        }

        /* Optional inline token=<tok> check */
        bool line_authed = is_authenticated;
        const char *tok_ptr = strstr(rx_buf, "token=");
        if (tok_ptr) {
            char tok_val[64] = {0};
            if (sscanf(tok_ptr, "token=%63s", tok_val) == 1 && constant_time_eq(tok_val, g_control_token)) {
                line_authed = true;
            }
        }

        /* Optional replay protection: seq=<n> must be strictly increasing */
        const char *seq_ptr = strstr(rx_buf, "seq=");
        if (seq_ptr) {
            unsigned long long seq_val = 0;
            if (sscanf(seq_ptr, "seq=%llu", &seq_val) == 1) {
                if (seq_val <= last_seq) {
                    audit_log_event("SECURITY", "ipc_client", "Replay sequence rejected");
                    send_json(client_fd, "{\"status\":\"error\",\"code\":409,\"msg\":\"Stale/replayed sequence number\"}\n");
                    continue;
                }
                last_seq = seq_val;
            }
        }

        /* =================================================================
         * READ-ONLY MONITORING ENDPOINTS (No control token required)
         * ================================================================= */
        if (strcmp(rx_buf, "get_full_telemetry") == 0) {
            const hardware_config_t *hw = hal_get_config();
            double rcm_err = compute_rcm_deviation(&g_trocar, g_telemetry.joints.q);
            snprintf(tx_buf, sizeof(tx_buf),
                "{"
                "\"status\":\"ok\","
                "\"crtk_state\":%d,"
                "\"safety_state\":\"%s\","
                "\"fault_latched\":%s,"
                "\"fault_acknowledged\":%s,"
                "\"estop\":%s,"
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
                "\"total_cycles\":%llu,\"missed_deadlines\":%u,\"queue_dropped\":%u,"
                "\"ai\":{"
                  "\"alive\":%s,\"pid\":%d,\"heartbeat_age_ms\":%u,\"frames\":%u,"
                  "\"detected\":%s,\"x_mm\":%.2f,\"y_mm\":%.2f,\"confidence\":%.3f,"
                  "\"intrusion\":%s,\"dist_mm\":%.2f,\"source\":\"%s\",\"event\":\"%s\""
                "},"
                "\"joints\":[%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f],"
                "\"torques\":[%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f],"
                "\"recovery_count\":%u,"
                "\"event\":\"%s\""
                "}\n",
                g_telemetry.crtk_state,
                safety_state_name(g_safety_supervisor.state),
                g_safety_supervisor.fault_latched ? "true" : "false",
                g_safety_supervisor.fault_acknowledged ? "true" : "false",
                g_safety_supervisor.estop_engaged ? "true" : "false",
                g_telemetry.motion_authorized ? "true" : "false",
                g_safety_supervisor.latched_fault_mask,
                g_safety_supervisor.fault_reason,
                g_telemetry.is_homed ? "true" : "false",
                hw->hw_type, hw->hw_name, hw->interface_type, hw->availability_label,
                hw->is_connected ? "true" : "false",
                hw->comm_healthy ? "true" : "false",
                hw->round_trip_latency_us, hw->bus_voltage_v,
                hw->packets_sent, hw->packets_received, hw->comm_timeouts, hw->reconnect_attempts,
                hw->fault_cfg.sensor_noise_std,
                hw->motor_temps_c[0], hw->motor_temps_c[1], hw->motor_temps_c[2],
                hw->motor_temps_c[3], hw->motor_temps_c[4], hw->motor_temps_c[5], hw->motor_temps_c[6],
                json_safe_d(g_telemetry.cartesian.x), json_safe_d(g_telemetry.cartesian.y), json_safe_d(g_telemetry.cartesian.z),
                json_safe_d(g_telemetry.cartesian.velocity), json_safe_d(g_telemetry.cartesian.force_mag), json_safe_d(rcm_err),
                json_safe_d(g_telemetry.jitter.jitter_us),
                (g_telemetry.jitter.max_interval_us > 0) ? json_safe_d(fabs(g_telemetry.jitter.max_interval_us - g_telemetry.jitter.expected_interval_us)) : 0.0,
                json_safe_d(g_telemetry.jitter.exec_time_us), json_safe_d(g_telemetry.jitter.max_exec_time_us),
                g_telemetry.jitter.target_freq_hz, g_telemetry.jitter.timing_mode,
                (unsigned long long)g_telemetry.jitter.total_cycles,
                g_telemetry.jitter.missed_deadlines,
                rt_get_queue_overflow_count(),
                g_telemetry.ai.worker_alive ? "true" : "false",
                g_telemetry.ai.worker_pid,
                g_telemetry.ai.heartbeat_age_ms,
                g_telemetry.ai.frames_processed,
                g_telemetry.ai.object_detected ? "true" : "false",
                json_safe_d(g_telemetry.ai.detected_x_mm), json_safe_d(g_telemetry.ai.detected_y_mm),
                json_safe_d(g_telemetry.ai.confidence),
                g_telemetry.ai.restricted_zone_intrusion ? "true" : "false",
                json_safe_d(g_telemetry.ai.obstacle_distance_mm),
                g_telemetry.ai.source_label,
                g_telemetry.ai.last_hazard_event,
                json_safe_d(g_telemetry.joints.q[0]), json_safe_d(g_telemetry.joints.q[1]), json_safe_d(g_telemetry.joints.q[2]),
                json_safe_d(g_telemetry.joints.q[3]), json_safe_d(g_telemetry.joints.q[4]), json_safe_d(g_telemetry.joints.q[5]), json_safe_d(g_telemetry.joints.q[6]),
                json_safe_d(g_telemetry.joints.tau[0]), json_safe_d(g_telemetry.joints.tau[1]), json_safe_d(g_telemetry.joints.tau[2]),
                json_safe_d(g_telemetry.joints.tau[3]), json_safe_d(g_telemetry.joints.tau[4]), json_safe_d(g_telemetry.joints.tau[5]), json_safe_d(g_telemetry.joints.tau[6]),
                g_telemetry.recovery_count,
                g_telemetry.last_event_msg
            );
            send_json(client_fd, tx_buf);
            continue;
        }
        else if (strcmp(rx_buf, "get_measured_cp") == 0) {
            snprintf(tx_buf, sizeof(tx_buf),
                     "{\"status\":\"ok\",\"x\":%.2f,\"y\":%.2f,\"z\":%.2f,\"vel\":%.2f,\"force\":%.2f,\"rcm_err\":%.3f}\n",
                     g_telemetry.cartesian.x, g_telemetry.cartesian.y, g_telemetry.cartesian.z,
                     g_telemetry.cartesian.velocity, g_telemetry.cartesian.force_mag,
                     compute_rcm_deviation(&g_trocar, g_telemetry.joints.q));
            send_json(client_fd, tx_buf);
            continue;
        }
        else if (strcmp(rx_buf, "get_measured_js") == 0) {
            snprintf(tx_buf, sizeof(tx_buf),
                     "{\"status\":\"ok\",\"q\":[%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f],\"tau\":[%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f]}\n",
                     g_telemetry.joints.q[0], g_telemetry.joints.q[1], g_telemetry.joints.q[2],
                     g_telemetry.joints.q[3], g_telemetry.joints.q[4], g_telemetry.joints.q[5], g_telemetry.joints.q[6],
                     g_telemetry.joints.tau[0], g_telemetry.joints.tau[1], g_telemetry.joints.tau[2],
                     g_telemetry.joints.tau[3], g_telemetry.joints.tau[4], g_telemetry.joints.tau[5], g_telemetry.joints.tau[6]);
            send_json(client_fd, tx_buf);
            continue;
        }
        else if (strcmp(rx_buf, "get_audit_log") == 0) {
            get_audit_log_json(tx_buf, sizeof(tx_buf));
            send_json(client_fd, tx_buf);
            continue;
        }
        else if (strcmp(rx_buf, "discover_hardware") == 0) {
            hal_discover_hardware(tx_buf, sizeof(tx_buf));
            strncat(tx_buf, "\n", sizeof(tx_buf) - strlen(tx_buf) - 1);
            send_json(client_fd, tx_buf);
            continue;
        }

        /* =================================================================
         * PRIVILEGED CONTROL & FAULT-INJECTION COMMANDS (Auth Required!)
         * ================================================================= */
        if (!line_authed) {
            audit_log_event("SECURITY", "ipc_client", rx_buf);
            send_json(client_fd, "{\"status\":\"error\",\"code\":403,\"msg\":\"Authorization required for control command\"}\n");
            continue;
        }

        if (strncmp(rx_buf, "authorize_motion", 16) == 0) {
            int val = 0;
            if (sscanf(rx_buf, "authorize_motion val=%d", &val) == 1) {
                char err[128] = {0};
                bool ok = safety_authorize_motion(&g_safety_supervisor, val != 0, err, sizeof(err));
                audit_log_event("CONTROL", "operator", val ? "Motion authorized" : "Motion de-authorized");
                snprintf(tx_buf, sizeof(tx_buf), "{\"status\":\"%s\",\"authorized\":%s,\"msg\":\"%s\"}\n",
                         ok ? "ok" : "error", g_safety_supervisor.motion_authorized ? "true" : "false", err);
            } else {
                snprintf(tx_buf, sizeof(tx_buf), "{\"status\":\"error\",\"msg\":\"Invalid authorize_motion syntax\"}\n");
            }
            send_json(client_fd, tx_buf);
        }
        else if (strncmp(rx_buf, "estop", 5) == 0) {
            safety_trigger_estop(&g_safety_supervisor, "Operator triggered Emergency Stop");
            g_telemetry.crtk_state = CRTK_STATE_FAULT;
            audit_log_event("SAFETY", "operator", "Emergency Stop engaged");
            send_json(client_fd, "{\"status\":\"ok\",\"estop\":true}\n");
        }
        else if (strncmp(rx_buf, "ack_fault", 9) == 0) {
            safety_acknowledge_fault(&g_safety_supervisor, "operator");
            audit_log_event("SAFETY", "operator", "Fault acknowledged");
            send_json(client_fd, "{\"status\":\"ok\",\"acknowledged\":true}\n");
        }
        else if (strncmp(rx_buf, "recover_safety", 14) == 0) {
            char err[128] = {0};
            bool ok = safety_controlled_recovery(&g_safety_supervisor, err, sizeof(err));
            if (ok) {
                g_telemetry.crtk_state = CRTK_STATE_DISABLED;
                audit_log_event("SAFETY", "operator", "Controlled recovery to SAFE_IDLE");
            }
            snprintf(tx_buf, sizeof(tx_buf), "{\"status\":\"%s\",\"msg\":\"%s\"}\n", ok ? "ok" : "error", err);
            send_json(client_fd, tx_buf);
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
                if (strcmp(val, "enable") == 0) {
                    if (g_safety_supervisor.fault_latched || g_safety_supervisor.estop_engaged) {
                        send_json(client_fd, "{\"status\":\"error\",\"msg\":\"Fault latched; ack & recover first\"}\n");
                        continue;
                    }
                    if (!g_safety_supervisor.motion_authorized) {
                        send_json(client_fd, "{\"status\":\"error\",\"msg\":\"Motion not authorized\"}\n");
                        continue;
                    }
                    g_telemetry.crtk_state = CRTK_STATE_ENABLED;
                } else if (strcmp(val, "disable") == 0) {
                    g_telemetry.crtk_state = CRTK_STATE_DISABLED;
                } else if (strcmp(val, "pause") == 0) {
                    g_telemetry.crtk_state = CRTK_STATE_PAUSED;
                } else if (strcmp(val, "home") == 0) {
                    g_telemetry.crtk_state = CRTK_STATE_HOMING;
                }
                audit_log_event("CRTK", "operator", val);
                snprintf(tx_buf, sizeof(tx_buf), "{\"status\":\"ok\",\"state\":%d}\n", g_telemetry.crtk_state);
            } else {
                snprintf(tx_buf, sizeof(tx_buf), "{\"status\":\"error\"}\n");
            }
            send_json(client_fd, tx_buf);
        }
        else if (strncmp(rx_buf, "set_freq", 8) == 0) {
            unsigned int hz = 1000;
            if (sscanf(rx_buf, "set_freq hz=%u", &hz) == 1 && rt_set_frequency_hz(hz)) {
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
                hal_switch_hardware((hardware_type_t)hw_type);
                audit_log_event("HAL", "operator", rx_buf);
                snprintf(tx_buf, sizeof(tx_buf), "{\"status\":\"ok\",\"hw_type\":%d}\n", hw_type);
            } else {
                snprintf(tx_buf, sizeof(tx_buf), "{\"status\":\"error\",\"msg\":\"Invalid hardware type\"}\n");
            }
            send_json(client_fd, tx_buf);
        }
        else if (strncmp(rx_buf, "hal_reconnect", 13) == 0) {
            bool ok = hal_attempt_reconnect();
            audit_log_event("HAL", "operator", ok ? "Reconnected" : "Reconnect failed (UNAVAILABLE)");
            snprintf(tx_buf, sizeof(tx_buf), "{\"status\":\"%s\"}\n", ok ? "ok" : "error");
            send_json(client_fd, tx_buf);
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
        else if (strcmp(rx_buf, "chaos_segfault") == 0) {
            trigger_chaos_segfault();
            audit_log_event("CHAOS", "operator", "Terminated AI worker process");
            send_json(client_fd, "{\"status\":\"ok\",\"chaos\":\"ai_killed\"}\n");
        }
        else if (strcmp(rx_buf, "chaos_cpu_storm") == 0) {
            trigger_chaos_cpu_storm();
            audit_log_event("CHAOS", "operator", "Started CPU stress thread");
            send_json(client_fd, "{\"status\":\"ok\",\"chaos\":\"cpu_storm\"}\n");
        }
        else if (strcmp(rx_buf, "chaos_invalid_sensor") == 0) {
            trigger_chaos_invalid_telemetry();
            audit_log_event("CHAOS", "operator", "Injected NaN sensor reading");
            send_json(client_fd, "{\"status\":\"ok\",\"chaos\":\"invalid_sensor\"}\n");
        }
        else if (strcmp(rx_buf, "chaos_stale_sensor") == 0) {
            trigger_chaos_stale_sensor();
            audit_log_event("CHAOS", "operator", "Injected stale sensor timestamp");
            send_json(client_fd, "{\"status\":\"ok\",\"chaos\":\"stale_sensor\"}\n");
        }
        else if (strcmp(rx_buf, "chaos_comm_timeout") == 0) {
            trigger_chaos_comm_timeout();
            audit_log_event("CHAOS", "operator", "Injected HAL comm timeout");
            send_json(client_fd, "{\"status\":\"ok\",\"chaos\":\"comm_timeout\"}\n");
        }
        else if (strcmp(rx_buf, "chaos_watchdog") == 0) {
            trigger_chaos_watchdog_timeout();
            audit_log_event("CHAOS", "operator", "Injected watchdog timeout");
            send_json(client_fd, "{\"status\":\"ok\",\"chaos\":\"watchdog\"}\n");
        }
        else if (strcmp(rx_buf, "chaos_deadline") == 0) {
            trigger_chaos_deadline_violation();
            audit_log_event("CHAOS", "operator", "Injected deadline overrun");
            send_json(client_fd, "{\"status\":\"ok\",\"chaos\":\"deadline\"}\n");
        }
        else if (strcmp(rx_buf, "chaos_queue_overflow") == 0) {
            int dropped = trigger_chaos_queue_overflow();
            audit_log_event("CHAOS", "operator", "Executed queue overflow test");
            snprintf(tx_buf, sizeof(tx_buf), "{\"status\":\"ok\",\"rejected\":%d}\n", dropped);
            send_json(client_fd, tx_buf);
        }
        else if (strcmp(rx_buf, "chaos_recover") == 0) {
            bool ok = trigger_chaos_recover();
            audit_log_event("CHAOS", "operator", ok ? "Process & fault recovery succeeded" : "Recovery failed");
            snprintf(tx_buf, sizeof(tx_buf), "{\"status\":\"%s\",\"pid\":%d}\n",
                     ok ? "ok" : "error", g_telemetry.ai.worker_pid);
            send_json(client_fd, tx_buf);
        }
        else {
            send_json(client_fd, "{\"status\":\"error\",\"code\":400,\"msg\":\"Unknown command\"}\n");
        }
    }
    closesocket(client_fd);
}

static void* client_worker_thread(void *arg) {
    int fd = *(int*)arg;
    free(arg);
    handle_client(fd);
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

    /* Restrict binding to loopback 127.0.0.1 */
    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = inet_addr("127.0.0.1");
    addr.sin_port = htons(IPC_SERVER_PORT);

    if (bind(g_server_fd, (struct sockaddr*)&addr, sizeof(addr)) < 0) {
        perror("[IPC Server] bind(127.0.0.1) failed");
        closesocket(g_server_fd);
        g_server_fd = -1;
        return NULL;
    }

    if (listen(g_server_fd, 16) < 0) {
        closesocket(g_server_fd);
        g_server_fd = -1;
        return NULL;
    }

    printf("[IPC Server] Listening on 127.0.0.1:%d (Token Auth + Rate Limit Active)\n", IPC_SERVER_PORT);

    while (g_ipc_running) {
        struct sockaddr_in client_addr;
        socklen_t client_len = sizeof(client_addr);
        int client_fd = (int)accept(g_server_fd, (struct sockaddr*)&client_addr, &client_len);
        if (client_fd < 0) continue;
        int *fd_arg = malloc(sizeof(int));
        if (fd_arg) {
            *fd_arg = client_fd;
            pthread_t ctid;
            if (pthread_create(&ctid, NULL, client_worker_thread, fd_arg) == 0) {
                pthread_detach(ctid);
            } else {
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
    const char *env_tok = getenv("NEUROSURG_CONTROL_TOKEN");
    if (env_tok && strlen(env_tok) >= 8 && strlen(env_tok) < sizeof(g_control_token)) {
        snprintf(g_control_token, sizeof(g_control_token), "%s", env_tok);
    }
    audit_log_event("SYSTEM", "ipc_server", "Starting loopback IPC server with token auth");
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
