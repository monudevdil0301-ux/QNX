/**
 * @file common.h
 * @brief Common definitions, CRTK state machine, safety supervisor types, and lock-free state table.
 * Research & engineering validation platform (not certified for clinical use).
 */

#ifndef NEUROSURG_COMMON_H
#define NEUROSURG_COMMON_H

#include <stdint.h>
#include <stdbool.h>
#include <time.h>
#include <stdatomic.h>

#define RESMGR_DEVICE_NAME       "/dev/safe_actuator"
#define ROBOT_NUM_JOINTS         7
#define STATE_TABLE_HISTORY_SIZE 64
#define CMD_QUEUE_CAPACITY       32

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
 * Defaults to CRTK_STATE_DISABLED (non-actuating research mode).
 */
typedef enum {
    CRTK_STATE_UNINITIALIZED = 0,
    CRTK_STATE_DISABLED      = 1,
    CRTK_STATE_HOMING        = 2,
    CRTK_STATE_ENABLED       = 3,
    CRTK_STATE_PAUSED        = 4,
    CRTK_STATE_FAULT         = 5
} crtk_state_t;

/* 7-DOF Joint Space Kinematics */
typedef struct {
    double q[ROBOT_NUM_JOINTS];       /* Joint positions (rad or mm for J3) */
    double qd[ROBOT_NUM_JOINTS];      /* Joint velocities (rad/s or mm/s) */
    double tau[ROBOT_NUM_JOINTS];     /* Joint torques / efforts (N*m or N) */
} joint_state_t;

/* Cartesian End-Effector Pose */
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

/* Real-Time Timing & Execution Statistics */
typedef struct {
    uint64_t total_cycles;
    uint32_t target_freq_hz;
    double   expected_interval_us;
    double   current_interval_us;
    double   min_interval_us;
    double   max_interval_us;
    double   avg_interval_us;
    double   jitter_us;
    double   exec_time_us;
    double   max_exec_time_us;
    uint32_t missed_deadlines;
    char     timing_mode[48]; /* "QNX_SCHED_FIFO" or "WINDOWS_HOST_BEST_EFFORT" */
} jitter_stats_t;

/* Lock-Free State Table Entry */
typedef struct {
    uint64_t         tic_id;
    uint64_t         timestamp_ns;
    crtk_state_t     state;
    bool             is_homed;
    bool             is_busy;
    cartesian_pose_t cartesian;
    joint_state_t    joints;
    double           jitter_us;
    double           exec_time_us;
} state_entry_t;

/* Lock-Free State Table (Single-Producer Multiple-Consumer Circular Buffer) */
typedef struct {
    state_entry_t entries[STATE_TABLE_HISTORY_SIZE];
    atomic_uint   head_idx;
    uint32_t      table_size;
} qnx_state_table_t;

/* AI Perception Status (Decoupled from Deterministic Safety Supervisor) */
typedef struct {
    bool     worker_alive;
    int      worker_pid;
    uint64_t last_frame_ts_ns;
    uint32_t heartbeat_age_ms;
    uint32_t frames_processed;
    bool     object_detected;
    double   detected_x_mm;
    double   detected_y_mm;
    double   detected_z_mm;
    double   confidence;
    bool     restricted_zone_intrusion;
    double   obstacle_distance_mm;
    char     source_label[64]; /* e.g., "TEST_IMAGE_SYNTHETIC" or "UNAVAILABLE" */
    char     last_hazard_event[128];
} ai_perception_state_t;

/* Comprehensive System Telemetry Frame */
typedef struct {
    uint64_t              timestamp_ns;
    crtk_state_t          crtk_state;
    bool                  is_homed;
    bool                  is_busy;
    bool                  motion_authorized; /* Non-actuating research mode by default */

    cartesian_pose_t      cartesian;
    joint_state_t         joints;
    jitter_stats_t        jitter;
    ai_perception_state_t ai;

    double                safety_margin_mm;
    float                 cpu_load_rt_domain;
    float                 cpu_load_ai_domain;
    uint32_t              active_processes;
    uint32_t              recovery_count;
    char                  last_event_msg[160];
} system_telemetry_t;

/* Monotonic nanosecond clock helper */
uint64_t neurosurg_monotonic_ns(void);

#endif /* NEUROSURG_COMMON_H */
