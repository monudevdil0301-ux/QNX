/**
 * @file ipc_server.h
 * @brief High-speed TCP/Socket Server for CRTK and ROS 2 client connections (Port 9876).
 */

#ifndef NEUROSURG_IPC_SERVER_H
#define NEUROSURG_IPC_SERVER_H

#include <stdbool.h>
#include <stdint.h>

#define IPC_SERVER_PORT 9876

int start_ipc_server(void);
void stop_ipc_server(void);

#endif /* NEUROSURG_IPC_SERVER_H */
