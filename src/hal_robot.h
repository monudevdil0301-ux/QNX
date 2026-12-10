/**
 * @file hal_robot.h
 * @brief Hardware Abstraction Layer (HAL) for Medical & Cobot Robotic Arms.
 * Supports dVRK PSM, Franka Emika FCI, KUKA LBR Med, Universal Robots RTDE, and EtherCAT.
 */

#ifndef NEUROSURG_HAL_ROBOT_H
#define NEUROSURG_HAL_ROBOT_H

#include <stdint.h>
#include <stdbool.h>
#include "common.h"

/* Supported Hardware Robotics Arms */
typedef enum {
    HW_TYPE_DVRK_PSM         = 0, /* da Vinci Research Kit (dVRK PSM 7-DOF Master/Slave Controller) */
    HW_TYPE_FRANKA_FCI       = 1, /* Franka Emika Research 3 / Panda (FCI 1 kHz UDP Datagram) */
    HW_TYPE_KUKA_LBR_MED     = 2, /* KUKA LBR Med 7 R800 (Fast Robot Interface - FRI 1 kHz) */
    HW_TYPE_UR3E_RTDE        = 3, /* Universal Robots UR3e / UR5e (RTDE 500 Hz TCP/IP) */
    HW_TYPE_ETHERCAT_CIA402  = 4  /* Generic EtherCAT Distributed Clock Ring (CiA 402 Servo Amplifiers) */
} hardware_type_t;

/* Real-Time Hardware Status & Diagnostics */
typedef struct {
    hardware_type_t hw_type;
    char            hw_name[64];
    char            interface_type[32];   /* e.g. "Ethernet FPGA / FireWire", "1 kHz UDP FCI", "EtherCAT DC" */
    char            ip_address[32];
    uint16_t        port;
    bool            is_connected;
    bool            is_hardware_active;
    double          round_trip_latency_us;/* Round-trip packet latency */
    float           bus_voltage_v;        /* e.g. 48.0 VDC */
    float           motor_temps_c[ROBOT_NUM_JOINTS]; /* Thermal monitoring per axis */
    uint32_t        packets_sent;
    uint32_t        packets_received;
    uint32_t        packets_dropped;
    uint64_t        bytes_transmitted;
    uint64_t        bytes_received;
    int             socket_fd;
} hardware_config_t;

/* HAL Interface Functions */
void hal_init(hardware_type_t default_type);
bool hal_switch_hardware(hardware_type_t new_type);
bool hal_set_endpoint(const char *ip, uint16_t port);
void hal_read_feedback(joint_state_t *feedback);
void hal_write_commands(const joint_state_t *commands);
const hardware_config_t* hal_get_config(void);

#endif /* NEUROSURG_HAL_ROBOT_H */
