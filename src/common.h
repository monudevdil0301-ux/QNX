/**
 * @file common.h
 * @brief Common definitions, CRTK state machine, and lock-free state table for NeuroSurg-RT.
 * Incorporates design patterns from jhu-cisst (dVRK), uw-biorobotics (Raven-II), and ros2_control.
 */

#ifndef NEUROSURG_COMMON_H
#define NEUROSURG_COMMON_H

#include <stdint.h>
#include <stdbool.h>
#include <time.h>
#include <stdatomic.h>

#define RESMGR_DEVICE_NAME "/dev/safe_actuator"
#define ROBOT_NUM_JOINTS 7
#define STATE_TABLE_HISTORY_SIZE 64

#ifndef _PULSE_CODE_MINAVAIL
#define _PULSE_CODE_MINAVAIL 0
#endif

/* Pulse Codes for QNX IPC */
#define PULSE_CODE_TIMER_TICK     (_PULSE_CODE_MINAVAIL + 0)
#define PULSE_CODE_AI_BOUNDARY    (_PULSE_CODE_MINAVAIL + 1)
#define PULSE_CODE_AI_HEARTBEAT   (_PULSE_CODE_MINAVAIL + 2)
#define PULSE_CODE_CHAOS_EVENT    (_PULSE_CODE_MINAVAIL + 3)
#define PULSE_CODE_EMERGENCY_STOP (_PULSE_CODE_MINAVAIL + 4)

/* 
 * CRTK-Compliant Finite State Machine
 * Conforming to Collaborative Robotics Toolkit standards used in dVRK (sawIntuitiveResearchKit)
 */
typedef enum {
    CRTK_STATE_UNINITIALIZED = 0,
    CRTK_STATE_DISABLED      = 1,
    CRTK_STATE_HOMING        = 2,
    CRTK_STATE_ENABLED       = 3,
    CRTK_STATE_PAUSED        = 4,
    CRTK_STATE_FAULT         = 5
} crtk_state_t;

/* 7-DOF Joint Space Kinematics (dVRK PSM / Raven-II architecture) */
typedef struct {
    double q[ROBOT_NUM_JOINTS];       /* Joint positions (rad or m) */
    double qd[ROBOT_NUM_JOINTS];      /* Joint velocities (rad/s or m/s) */
    double tau[ROBOT_NUM_JOINTS];     /* Joint torques / efforts (N*m or N) */
} joint_state_t;

/* Cartesian End-Effector Pose (SE(3)) */
typedef struct {
    double x;           /* mm */
    double y;           /* mm */
    double z;           /* mm */
    double roll;        /* deg */
    double pitch;       /* deg */
    double yaw;         /* deg */
    double velocity;    /* mm/s */
    double force_mag;   /* N */
} cartesian_pose_t;

/* Real-Time Jitter Statistics */
typedef struct {
    uint64_t total_cycles;
    double current_interval_us;
    double min_interval_us;
    double max_interval_us;
    double avg_interval_us;
    double jitter_us;
    uint32_t missed_deadlines;
} jitter_stats_t;

/* 
 * Individual Time-Tic State Entry
 * Modeled after JHU cisst MultiTask (mtsStateTable)
 */
typedef struct {
    uint64_t tic_id;
    uint64_t timestamp_ns;
    crtk_state_t state;
    bool is_homed;
    bool is_busy;
    cartesian_pose_t cartesian;
    joint_state_t joints;
    double jitter_us;
} state_entry_t;

/* 
 * Lock-Free State Table (Circular Buffer)
 * Allows non-real-time threads (Resource Manager, Web Dashboard) to query historical
 * telemetry without taking mutexes or inducing priority inversion in the 1 kHz loop.
 */
typedef struct {
    state_entry_t entries[STATE_TABLE_HISTORY_SIZE];
    atomic_uint head_idx;
    uint32_t table_size;
} qnx_state_table_t;

/* Comprehensive System Telemetry Frame */
typedef struct {
    uint64_t timestamp_ns;
    crtk_state_t crtk_state;
    bool is_homed;
    bool is_busy;
    
    cartesian_pose_t cartesian;
    joint_state_t joints;
    jitter_stats_t jitter;
    
    /* AI & Subsystem Health */
    bool ai_vision_alive;
    uint32_t ai_heartbeat_counter;
    double obstacle_distance_mm;
    double safety_margin_mm;
    
    /* OS & Resource Partition Metrics */
    float cpu_load_rt_domain;
    float cpu_load_ai_domain;
    uint32_t active_processes;
    char last_event_msg[128];
} system_telemetry_t;

#endif /* NEUROSURG_COMMON_H */
