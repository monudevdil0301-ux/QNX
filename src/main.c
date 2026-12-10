/**
 * @file main.c
 * @brief Entry point for NeuroSurg-RT Surgical Robotics Safety & Control Research Platform.
 * Defaults to non-actuating research mode (CRTK DISABLED).
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <signal.h>
#include <pthread.h>
#include <unistd.h>
#include "common.h"
#include "ipc_server.h"
#include "safety_supervisor.h"

#ifdef _WIN32
#include <conio.h>
#endif

int start_resource_manager(void);
void stop_resource_manager(void);
void* rt_loop_thread(void* arg);
void* ai_sentinel_thread(void* arg);

extern system_telemetry_t g_telemetry;
extern safety_supervisor_t g_safety_supervisor;

volatile bool g_system_running = true;

static void handle_sigint(int sig) {
    (void)sig;
    g_system_running = false;
}

int main(int argc, char* argv[]) {
    (void)argc;
    (void)argv;

    signal(SIGINT, handle_sigint);
    signal(SIGTERM, handle_sigint);

    printf("====================================================================\n");
    printf("  NeuroSurg-RT : Surgical Robotics Safety & Control Research Engine \n");
    printf("  Default Mode : CRTK DISABLED (Non-Actuating Research Default)     \n");
    printf("  IPC Endpoint : 127.0.0.1:%d (Token-Authenticated)               \n", IPC_SERVER_PORT);
    printf("====================================================================\n\n");

    if (start_resource_manager() != 0) {
        fprintf(stderr, "Failed to start Resource Manager!\n");
        return 1;
    }

    if (start_ipc_server() != 0) {
        fprintf(stderr, "Failed to start IPC Server!\n");
        stop_resource_manager();
        return 1;
    }

    pthread_t rt_tid, ai_tid;
    if (pthread_create(&rt_tid, NULL, rt_loop_thread, NULL) != 0) {
        perror("Failed to create RT thread");
        stop_ipc_server();
        stop_resource_manager();
        return 1;
    }

    if (pthread_create(&ai_tid, NULL, ai_sentinel_thread, NULL) != 0) {
        perror("Failed to create AI thread");
        g_system_running = false;
        pthread_join(rt_tid, NULL);
        stop_ipc_server();
        stop_resource_manager();
        return 1;
    }

    while (g_system_running) {
#ifdef _WIN32
        if (_kbhit()) {
            char ch = _getch();
            if (ch == 'q' || ch == 'Q') {
                g_system_running = false;
                break;
            }
        }
#endif
        sleep(1);
    }

    printf("[NeuroSurg-RT] Graceful shutdown initiated...\n");
    g_system_running = false;
    pthread_join(rt_tid, NULL);
    pthread_join(ai_tid, NULL);
    stop_ipc_server();
    stop_resource_manager();
    printf("[NeuroSurg-RT] Shutdown complete.\n");
    return 0;
}
