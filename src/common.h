/**
 * @file common.h
 * @brief Common definitions, CRTK state machine, seqlock snapshots, and lock-free state table.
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

/* CRTK-Compliant Finite State Machine (Defaults to CRTK_STATE_DISABLED) */
typedef enum {
    CRTK_STATE_UNINITIALIZED = 0,
    CRTK_STATE_DISABLED      = 1,
    CRTK_STATE_HOMING        = 2,
    CRTK_STATE_ENABLED       = 3,
    CRTK_STATE_PAUSED        = 4,
    CRTK_STATE_FAULT         = 5
} crtk_state_t;

typedef struct {
    double q[ROBOT_NUM_JOINTS];
    double qd[ROBOT_NUM_JOINTS];
    double tau[ROBOT_NUM_JOINTS];
} joint_state_t;

typedef struct {
    double x, y, z;
    double roll, pitch, yaw;
    double velocity;
    double force_mag;
} cartesian_pose_t;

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
    char     timing_mode[48];
} jitter_stats_t;

typedef struct {
    atomic_uint      ctrl; /* Bit 31: SLOT_WRITING, Bits 0..30: active reader count (0 = FREE) */
    uint64_t         gen;  /* Publication generation for identity validation */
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

typedef struct {
    state_entry_t         entries[STATE_TABLE_HISTORY_SIZE];
    atomic_uint_least64_t head_ref; /* Packed (gen << 16) | head_idx */
    atomic_uint_least64_t next_gen;
    uint32_t              table_size;
} qnx_state_table_t;

typedef struct {
    bool     worker_alive;
    int      worker_pid;
    uint64_t last_frame_ts_ns;
    uint64_t last_valid_ts_ns;
    bool     perception_valid;
    char     status_kind[24];  /* "VALID", "MISSING", "CORRUPT", "STALE", "INIT" */
    uint32_t heartbeat_age_ms;
    uint32_t frames_processed;
    bool     object_detected;
    double   detected_x_mm;
    double   detected_y_mm;
    double   detected_z_mm;
    double   confidence;
    bool     confidence_is_heuristic;
    bool     restricted_zone_intrusion;
    double   obstacle_distance_mm;
    char     exit_reason[32];  /* "RUNNING", "NORMAL_EXIT", "CRASHED", "TERMINATED" */
    char     model_name[48];
    char     source_label[64];
    char     last_hazard_event[128];
} ai_perception_state_t;

/* Immutable-to-Reader Telemetry Snapshot (Published via C11 Seqlock) */
typedef struct {
    uint64_t              timestamp_ns;
    crtk_state_t          crtk_state;
    bool                  is_homed;
    bool                  is_busy;
    bool                  motion_authorized;

    /* Safety Supervisor Snapshot */
    int                   safety_state;
    bool                  fault_latched;
    bool                  fault_acknowledged;
    bool                  estop_engaged;
    bool                  estop_reset_confirmed;
    uint32_t              latched_fault_mask;
    char                  fault_reason[160];

    /* HAL Snapshot */
    int                   hw_type;
    char                  hw_name[64];
    char                  hw_iface[48];
    char                  hw_availability[24];
    bool                  hw_connected;
    bool                  hw_comm_healthy;
    double                hw_rtt_us;
    float                 hw_bus_voltage;
    uint32_t              hw_packets_sent;
    uint32_t              hw_packets_received;
    uint32_t              hw_comm_timeouts;
    uint32_t              hw_reconnects;
    double                hw_noise_std;
    float                 hw_temps[ROBOT_NUM_JOINTS];

    cartesian_pose_t      cartesian;
    joint_state_t         joints;
    jitter_stats_t        jitter;
    ai_perception_state_t ai;

    double                rcm_err_mm;
    double                safety_margin_mm;
    uint32_t              queue_pending;
    uint32_t              queue_dropped;
    float                 cpu_load_rt_domain;
    float                 cpu_load_ai_domain;
    bool                  stress_active;
    int                   stress_pid;
    uint32_t              recovery_count;
    char                  last_event_msg[160];
} system_telemetry_t;

/* C11 Seqlock Snapshot API */
void telemetry_snapshot_init(void);
void telemetry_snapshot_publish(const system_telemetry_t *src);
bool telemetry_snapshot_read(system_telemetry_t *dst);

void ai_mailbox_publish(const ai_perception_state_t *src);
bool ai_mailbox_read(ai_perception_state_t *dst);

uint64_t neurosurg_monotonic_ns(void);

#endif /* NEUROSURG_COMMON_H */
