/**
 * @file ipc_server.c
 * @brief High-speed TCP Server for CRTK commands, HAL hardware switching, and 1 kHz telemetry streaming.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include <pthread.h>
#include <unistd.h>
#include "common.h"
#include "rcm_kinematics.h"
#include "safety_filters.h"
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
extern trocar_rcm_t g_trocar;

void trigger_chaos_segfault(void);
void trigger_chaos_cpu_storm(void);
void trigger_chaos_recover(void);
void set_cartesian_target(double x, double y, double z);
void set_gripper_target(double grip_rad);
void set_surgical_mode(int mode);

static volatile bool g_ipc_running = false;
static pthread_t g_ipc_thread;

static void handle_client(int client_fd) {
    char rx_buf[1024];
    char tx_buf[2500];

    while (g_ipc_running) {
        int bytes = recv(client_fd, rx_buf, sizeof(rx_buf) - 1, 0);
        if (bytes <= 0) break;
        rx_buf[bytes] = '\0';

        /* 1. Full Telemetry Query with HAL Hardware Diagnostics */
        if (strncmp(rx_buf, "get_full_telemetry", 18) == 0) {
            const hardware_config_t *hw = hal_get_config();

            snprintf(tx_buf, sizeof(tx_buf),
                "{\n"
                "  \"status\": \"ok\",\n"
                "  \"crtk_state\": %d,\n"
                "  \"is_homed\": %s,\n"
                "  \"is_busy\": %s,\n"
                "  \"hw\": {\n"
                "    \"type\": %d,\n"
                "    \"name\": \"%s\",\n"
                "    \"iface\": \"%s\",\n"
                "    \"ip\": \"%s\",\n"
                "    \"port\": %u,\n"
                "    \"connected\": %s,\n"
                "    \"active\": %s,\n"
                "    \"rtt_us\": %.1f,\n"
                "    \"bus_voltage\": %.1f,\n"
                "    \"packets_sent\": %u,\n"
                "    \"packets_received\": %u,\n"
                "    \"bytes_tx\": %llu,\n"
                "    \"bytes_rx\": %llu,\n"
                "    \"temps\": [%.1f, %.1f, %.1f, %.1f, %.1f, %.1f, %.1f]\n"
                "  },\n"
                "  \"pos\": {\"x\": %.2f, \"y\": %.2f, \"z\": %.2f},\n"
                "  \"velocity\": %.2f,\n"
                "  \"force\": %.2f,\n"
                "  \"rcm_err\": %.3f,\n"
                "  \"jitter_us\": %.2f,\n"
                "  \"max_jitter_us\": %.2f,\n"
                "  \"total_cycles\": %llu,\n"
                "  \"missed_deadlines\": %u,\n"
                "  \"clipped_steps\": %u,\n"
                "  \"ai_alive\": %s,\n"
                "  \"obstacle_dist_mm\": %.2f,\n"
                "  \"joints\": [%.4f, %.4f, %.4f, %.4f, %.4f, %.4f, %.4f],\n"
                "  \"torques\": [%.3f, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f],\n"
                "  \"event\": \"%s\"\n"
                "}\n",
                g_telemetry.crtk_state,
                g_telemetry.is_homed ? "true" : "false",
                g_telemetry.is_busy ? "true" : "false",
                hw->hw_type, hw->hw_name, hw->interface_type, hw->ip_address, hw->port,
                hw->is_connected ? "true" : "false",
                hw->is_hardware_active ? "true" : "false",
                hw->round_trip_latency_us, hw->bus_voltage_v,
                hw->packets_sent, hw->packets_received,
                (unsigned long long)hw->bytes_transmitted, (unsigned long long)hw->bytes_received,
                hw->motor_temps_c[0], hw->motor_temps_c[1], hw->motor_temps_c[2],
                hw->motor_temps_c[3], hw->motor_temps_c[4], hw->motor_temps_c[5], hw->motor_temps_c[6],
                g_telemetry.cartesian.x, g_telemetry.cartesian.y, g_telemetry.cartesian.z,
                g_telemetry.cartesian.velocity,
                g_telemetry.cartesian.force_mag,
                compute_rcm_deviation(&g_trocar, g_telemetry.joints.q),
                g_telemetry.jitter.jitter_us,
                g_telemetry.jitter.max_interval_us - 1000.0,
                (unsigned long long)g_telemetry.jitter.total_cycles,
                g_telemetry.jitter.missed_deadlines,
                g_safety_filter.clipped_step_count,
                g_telemetry.ai_vision_alive ? "true" : "false",
                g_telemetry.obstacle_distance_mm,
                g_telemetry.joints.q[0], g_telemetry.joints.q[1], g_telemetry.joints.q[2],
                g_telemetry.joints.q[3], g_telemetry.joints.q[4], g_telemetry.joints.q[5],
                g_telemetry.joints.q[6],
                g_telemetry.joints.tau[0], g_telemetry.joints.tau[1], g_telemetry.joints.tau[2],
                g_telemetry.joints.tau[3], g_telemetry.joints.tau[4], g_telemetry.joints.tau[5],
                g_telemetry.joints.tau[6],
                g_telemetry.last_event_msg
            );
            send(client_fd, tx_buf, strlen(tx_buf), 0);
        }
        /* 2. Switch Target Hardware */
        else if (strncmp(rx_buf, "switch_hardware", 15) == 0) {
            int hw_type = 0;
            if (sscanf(rx_buf, "switch_hardware type=%d", &hw_type) == 1) {
                bool ok = hal_switch_hardware((hardware_type_t)hw_type);
                snprintf(tx_buf, sizeof(tx_buf), "{\"status\":\"%s\",\"hw_type\":%d}\n", ok ? "ok" : "error", hw_type);
            } else {
                snprintf(tx_buf, sizeof(tx_buf), "{\"status\":\"error\",\"msg\":\"Invalid hardware type\"}\n");
            }
            send(client_fd, tx_buf, strlen(tx_buf), 0);
        }
        /* 2b. Retarget Hardware Fieldbus Endpoint IP/Port */
        else if (strncmp(rx_buf, "set_hw_endpoint", 15) == 0) {
            char ip[32] = {0};
            unsigned int port = 0;
            int n = sscanf(rx_buf, "set_hw_endpoint ip=%31s port=%u", ip, &port);
            if (n >= 1) {
                bool ok = hal_set_endpoint(ip, (uint16_t)port);
                snprintf(tx_buf, sizeof(tx_buf), "{\"status\":\"%s\",\"ip\":\"%s\",\"port\":%u}\n", ok ? "ok" : "error", ip, port);
            } else {
                snprintf(tx_buf, sizeof(tx_buf), "{\"status\":\"error\",\"msg\":\"Invalid endpoint\"}\n");
            }
            send(client_fd, tx_buf, strlen(tx_buf), 0);
        }
        /* 3. Measured Cartesian Pose Query */
        else if (strncmp(rx_buf, "get_measured_cp", 15) == 0) {
            snprintf(tx_buf, sizeof(tx_buf),
                     "{\"status\":\"ok\",\"x\":%.2f,\"y\":%.2f,\"z\":%.2f,\"vel\":%.2f,\"force\":%.2f,\"rcm_err\":%.3f}\n",
                     g_telemetry.cartesian.x, g_telemetry.cartesian.y, g_telemetry.cartesian.z,
                     g_telemetry.cartesian.velocity, g_telemetry.cartesian.force_mag,
                     compute_rcm_deviation(&g_trocar, g_telemetry.joints.q));
            send(client_fd, tx_buf, strlen(tx_buf), 0);
        }
        /* 4. Measured Joint State Query */
        else if (strncmp(rx_buf, "get_measured_js", 15) == 0) {
            snprintf(tx_buf, sizeof(tx_buf),
                     "{\"status\":\"ok\",\"q\":[%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f],\"tau\":[%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f]}\n",
                     g_telemetry.joints.q[0], g_telemetry.joints.q[1], g_telemetry.joints.q[2],
                     g_telemetry.joints.q[3], g_telemetry.joints.q[4], g_telemetry.joints.q[5],
                     g_telemetry.joints.q[6],
                     g_telemetry.joints.tau[0], g_telemetry.joints.tau[1], g_telemetry.joints.tau[2],
                     g_telemetry.joints.tau[3], g_telemetry.joints.tau[4], g_telemetry.joints.tau[5],
                     g_telemetry.joints.tau[6]);
            send(client_fd, tx_buf, strlen(tx_buf), 0);
        }
        /* 5. Cartesian Streaming Command (servo_cp) */
        else if (strncmp(rx_buf, "servo_cp", 8) == 0) {
            double x = 0, y = 0, z = 0, grip = -1.0;
            int n = sscanf(rx_buf, "servo_cp x=%lf y=%lf z=%lf grip=%lf", &x, &y, &z, &grip);
            if (n >= 3) {
                set_cartesian_target(x, y, z);
                if (n == 4 && grip >= 0.0) {
                    set_gripper_target(grip * (3.141592653589793 / 180.0));
                }
                snprintf(tx_buf, sizeof(tx_buf), "{\"status\":\"accepted\",\"target\":[%.2f,%.2f,%.2f]}\n", x, y, z);
            } else {
                snprintf(tx_buf, sizeof(tx_buf), "{\"status\":\"error\",\"msg\":\"Invalid servo_cp format\"}\n");
            }
            send(client_fd, tx_buf, strlen(tx_buf), 0);
        }
        /* 5b. Surgical Procedure / Benchmark Task Selection */
        else if (strncmp(rx_buf, "set_task", 8) == 0) {
            int task_id = 0;
            if (sscanf(rx_buf, "set_task id=%d", &task_id) == 1) {
                set_surgical_mode(task_id);
                snprintf(tx_buf, sizeof(tx_buf), "{\"status\":\"ok\",\"task_id\":%d}\n", task_id);
            } else {
                snprintf(tx_buf, sizeof(tx_buf), "{\"status\":\"error\"}\n");
            }
            send(client_fd, tx_buf, strlen(tx_buf), 0);
        }
        /* 6. CRTK State Machine Commands */
        else if (strncmp(rx_buf, "state_command", 13) == 0) {
            char val[32];
            if (sscanf(rx_buf, "state_command val=%31s", val) == 1) {
                if (strcmp(val, "enable") == 0) {
                    g_telemetry.crtk_state = CRTK_STATE_ENABLED;
                    g_telemetry.ai_heartbeat_counter = 0;
                    g_telemetry.ai_vision_alive = true;
                } else if (strcmp(val, "pause") == 0) {
                    g_telemetry.crtk_state = CRTK_STATE_PAUSED;
                } else if (strcmp(val, "home") == 0) {
                    vec3_t cur = { g_telemetry.cartesian.x, g_telemetry.cartesian.y, g_telemetry.cartesian.z };
                    set_surgical_mode(0);
                    set_cartesian_target(0.0, 0.0, 120.0);
                    init_safety_filter(&g_safety_filter, &cur);
                    g_telemetry.crtk_state = CRTK_STATE_HOMING;
                    g_telemetry.is_homed = false;
                    g_telemetry.ai_heartbeat_counter = 0;
                } else if (strcmp(val, "clear_fault") == 0) {
                    vec3_t cur = { g_telemetry.cartesian.x, g_telemetry.cartesian.y, g_telemetry.cartesian.z };
                    set_surgical_mode(0);
                    set_cartesian_target(0.0, 0.0, 120.0);
                    init_safety_filter(&g_safety_filter, &cur);
                    g_telemetry.crtk_state = CRTK_STATE_DISABLED;
                    g_telemetry.ai_heartbeat_counter = 0;
                    g_telemetry.ai_vision_alive = true;
                }
                snprintf(tx_buf, sizeof(tx_buf), "{\"status\":\"ok\",\"state\":%d}\n", g_telemetry.crtk_state);
            } else {
                snprintf(tx_buf, sizeof(tx_buf), "{\"status\":\"error\"}\n");
            }
            send(client_fd, tx_buf, strlen(tx_buf), 0);
        }
        /* 7. Chaos Fault-Injection Commands */
        else if (strncmp(rx_buf, "chaos_segfault", 14) == 0) {
            trigger_chaos_segfault();
            snprintf(tx_buf, sizeof(tx_buf), "{\"status\":\"ok\",\"msg\":\"SIGSEGV injected\"}\n");
            send(client_fd, tx_buf, strlen(tx_buf), 0);
        }
        else if (strncmp(rx_buf, "chaos_cpu", 9) == 0) {
            trigger_chaos_cpu_storm();
            snprintf(tx_buf, sizeof(tx_buf), "{\"status\":\"ok\",\"msg\":\"CPU storm active\"}\n");
            send(client_fd, tx_buf, strlen(tx_buf), 0);
        }
        else if (strncmp(rx_buf, "chaos_recover", 13) == 0) {
            trigger_chaos_recover();
            snprintf(tx_buf, sizeof(tx_buf), "{\"status\":\"ok\",\"msg\":\"AI recovered by QNX HAM\"}\n");
            send(client_fd, tx_buf, strlen(tx_buf), 0);
        }
        else {
            snprintf(tx_buf, sizeof(tx_buf), "{\"status\":\"unknown_cmd\"}\n");
            send(client_fd, tx_buf, strlen(tx_buf), 0);
        }
    }

    closesocket(client_fd);
}

static void* ipc_server_worker(void* arg) {
    (void)arg;
#ifdef _WIN32
    WSADATA wsa;
    WSAStartup(MAKEWORD(2, 2), &wsa);
#endif

    int server_fd = socket(AF_INET, SOCK_STREAM, 0);
    if (server_fd < 0) {
        perror("Failed to create IPC socket");
        return NULL;
    }

    int opt = 1;
    setsockopt(server_fd, SOL_SOCKET, SO_REUSEADDR, (const char*)&opt, sizeof(opt));

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = INADDR_ANY;
    addr.sin_port = htons(IPC_SERVER_PORT);

    if (bind(server_fd, (struct sockaddr*)&addr, sizeof(addr)) < 0) {
        perror("IPC socket bind failed");
        closesocket(server_fd);
        return NULL;
    }

    listen(server_fd, 5);
    printf("[IPC Server] Real-time CRTK socket listening on TCP port %d...\n", IPC_SERVER_PORT);

    g_ipc_running = true;

    while (g_ipc_running) {
        struct sockaddr_in client_addr;
        socklen_t client_len = sizeof(client_addr);
        int client_fd = accept(server_fd, (struct sockaddr*)&client_addr, &client_len);
        if (client_fd >= 0) {
            handle_client(client_fd);
        }
    }

    closesocket(server_fd);
#ifdef _WIN32
    WSACleanup();
#endif
    return NULL;
}

int start_ipc_server(void) {
    return pthread_create(&g_ipc_thread, NULL, ipc_server_worker, NULL);
}

void stop_ipc_server(void) {
    g_ipc_running = false;
}
