/**
 * @file ipc_server.h
 * @brief Loopback-restricted, authenticated TCP IPC Server for NeuroSurg-RT (Port 9876).
 * Requires NEUROSURG_CONTROL_TOKEN (>= 16 chars) for privileged control.
 */

#ifndef NEUROSURG_IPC_SERVER_H
#define NEUROSURG_IPC_SERVER_H

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

#define IPC_SERVER_PORT   9876
#define IPC_MAX_MSG_LEN   512
#define IPC_MAX_CLIENTS   16
#define IPC_MIN_TOKEN_LEN 16

int start_ipc_server(void);
void stop_ipc_server(void);
void audit_log_event(const char *category, const char *actor, const char *detail);
size_t get_audit_log_json(char *out_buf, size_t out_len);

#endif /* NEUROSURG_IPC_SERVER_H */
