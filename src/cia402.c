/**
 * @file cia402.c
 * @brief Implementation of CiA 402 drive state machine for EtherCAT & CANopen drives.
 */

#include <stdio.h>
#include <string.h>
#include "cia402.h"

/* Statusword Bitmasks */
#define SW_READY_TO_SWITCH_ON  0x0001
#define SW_SWITCHED_ON         0x0002
#define SW_OPERATION_ENABLED   0x0004
#define SW_FAULT               0x0008
#define SW_VOLTAGE_ENABLED     0x0010
#define SW_QUICK_STOP          0x0020
#define SW_SWITCH_ON_DISABLED  0x0040
#define SW_WARNING             0x0080

/* Controlword Commands */
#define CW_SHUTDOWN            0x0006
#define CW_SWITCH_ON           0x0007
#define CW_DISABLE_VOLTAGE     0x0000
#define CW_QUICK_STOP          0x0002
#define CW_ENABLE_OPERATION    0x000F
#define CW_FAULT_RESET         0x0080

void cia402_init_drive(cia402_drive_t *drive) {
    memset(drive, 0, sizeof(cia402_drive_t));
    drive->current_state = CIA402_STATE_SWITCH_ON_DISABLED;
    drive->statusword = SW_SWITCH_ON_DISABLED | SW_VOLTAGE_ENABLED | SW_QUICK_STOP;
    drive->mode_of_operation = CIA402_MODE_CYCLIC_SYNC_POSITION;
}

/**
 * Decode statusword into CiA 402 state enum
 */
cia402_state_t cia402_get_state(uint16_t sw) {
    if ((sw & 0x004F) == 0x0000) return CIA402_STATE_NOT_READY_TO_SWITCH_ON;
    if ((sw & 0x004F) == 0x0040) return CIA402_STATE_SWITCH_ON_DISABLED;
    if ((sw & 0x006F) == 0x0021) return CIA402_STATE_READY_TO_SWITCH_ON;
    if ((sw & 0x006F) == 0x0023) return CIA402_STATE_SWITCHED_ON;
    if ((sw & 0x006F) == 0x0027) return CIA402_STATE_OPERATION_ENABLED;
    if ((sw & 0x006F) == 0x0007) return CIA402_STATE_QUICK_STOP_ACTIVE;
    if ((sw & 0x004F) == 0x000F) return CIA402_STATE_FAULT_REACTION_ACTIVE;
    if ((sw & 0x004F) == 0x0008) return CIA402_STATE_FAULT;
    return CIA402_STATE_NOT_READY_TO_SWITCH_ON;
}

/**
 * Executes transitions in the CiA 402 Power State Machine
 */
uint16_t cia402_step_state_machine(cia402_drive_t *drive, bool request_enable, bool request_quick_stop, bool request_reset_fault) {
    cia402_state_t state = cia402_get_state(drive->statusword);
    drive->current_state = state;

    if (request_reset_fault && state == CIA402_STATE_FAULT) {
        drive->controlword = CW_FAULT_RESET;
        drive->statusword = SW_SWITCH_ON_DISABLED | SW_VOLTAGE_ENABLED | SW_QUICK_STOP;
        return drive->controlword;
    }

    if (request_quick_stop && state == CIA402_STATE_OPERATION_ENABLED) {
        drive->controlword = CW_QUICK_STOP;
        drive->statusword = SW_READY_TO_SWITCH_ON | SW_VOLTAGE_ENABLED;
        return drive->controlword;
    }

    if (request_enable) {
        switch (state) {
            case CIA402_STATE_SWITCH_ON_DISABLED:
                drive->controlword = CW_SHUTDOWN;
                drive->statusword = SW_READY_TO_SWITCH_ON | SW_VOLTAGE_ENABLED | SW_QUICK_STOP;
                break;
            case CIA402_STATE_READY_TO_SWITCH_ON:
                drive->controlword = CW_SWITCH_ON;
                drive->statusword = SW_READY_TO_SWITCH_ON | SW_SWITCHED_ON | SW_VOLTAGE_ENABLED | SW_QUICK_STOP;
                break;
            case CIA402_STATE_SWITCHED_ON:
                drive->controlword = CW_ENABLE_OPERATION;
                drive->statusword = SW_READY_TO_SWITCH_ON | SW_SWITCHED_ON | SW_OPERATION_ENABLED | SW_VOLTAGE_ENABLED | SW_QUICK_STOP;
                break;
            case CIA402_STATE_OPERATION_ENABLED:
                drive->controlword = CW_ENABLE_OPERATION;
                break;
            default:
                break;
        }
    } else {
        if (state == CIA402_STATE_OPERATION_ENABLED) {
            drive->controlword = CW_SHUTDOWN;
            drive->statusword = SW_READY_TO_SWITCH_ON | SW_VOLTAGE_ENABLED | SW_QUICK_STOP;
        }
    }

    drive->current_state = cia402_get_state(drive->statusword);
    return drive->controlword;
}

void cia402_set_mode(cia402_drive_t *drive, cia402_mode_t mode) {
    drive->mode_of_operation = (int8_t)mode;
}
