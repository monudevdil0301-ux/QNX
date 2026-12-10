/**
 * @file cia402.h
 * @brief CiA 402 CANopen / EtherCAT Drive Profile State Machine.
 * Directly based on ros2_control / ethercat_driver_ros2 standards.
 */

#ifndef NEUROSURG_CIA402_H
#define NEUROSURG_CIA402_H

#include <stdint.h>
#include <stdbool.h>

/* CiA 402 Standard Drive States */
typedef enum {
    CIA402_STATE_NOT_READY_TO_SWITCH_ON = 0,
    CIA402_STATE_SWITCH_ON_DISABLED     = 1,
    CIA402_STATE_READY_TO_SWITCH_ON     = 2,
    CIA402_STATE_SWITCHED_ON            = 3,
    CIA402_STATE_OPERATION_ENABLED      = 4,
    CIA402_STATE_QUICK_STOP_ACTIVE      = 5,
    CIA402_STATE_FAULT_REACTION_ACTIVE  = 6,
    CIA402_STATE_FAULT                  = 7
} cia402_state_t;

/* CiA 402 Modes of Operation (0x6060) */
typedef enum {
    CIA402_MODE_NO_MODE                 = 0,
    CIA402_MODE_PROFILE_POSITION        = 1,
    CIA402_MODE_PROFILE_VELOCITY        = 3,
    CIA402_MODE_PROFILE_TORQUE          = 4,
    CIA402_MODE_HOMING                  = 6,
    CIA402_MODE_CYCLIC_SYNC_POSITION    = 8,   /* CSP - ros2_control standard */
    CIA402_MODE_CYCLIC_SYNC_VELOCITY    = 9,   /* CSV */
    CIA402_MODE_CYCLIC_SYNC_TORQUE      = 10   /* CST - Impedance control */
} cia402_mode_t;

/* CiA 402 Drive Instance */
typedef struct {
    uint16_t controlword; /* 0x6040 */
    uint16_t statusword;  /* 0x6041 */
    int8_t mode_of_operation; /* 0x6060 */
    cia402_state_t current_state;
    
    /* Target & Actual Process Data Objects (PDOs) */
    int32_t target_position_cnt;
    int32_t actual_position_cnt;
    int16_t target_torque_per_mille;
    int16_t actual_torque_per_mille;
} cia402_drive_t;

/* Core State Machine Functions */
void cia402_init_drive(cia402_drive_t *drive);
cia402_state_t cia402_get_state(uint16_t statusword);
uint16_t cia402_step_state_machine(cia402_drive_t *drive, bool request_enable, bool request_quick_stop, bool request_reset_fault);
void cia402_set_mode(cia402_drive_t *drive, cia402_mode_t mode);

#endif /* NEUROSURG_CIA402_H */
