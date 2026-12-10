/**
 * @file state_table.c
 * @brief C11-memory-model-safe lock-free multi-slot reader-refcount pools.
 * Eliminates concurrent non-atomic struct reads/writes (zero C11 data races / UB)
 * while preserving bounded, non-blocking execution in the RT control loop.
 */

#include <string.h>
#include "state_table.h"

void state_table_init(qnx_state_table_t *table) {
    memset(table, 0, sizeof(qnx_state_table_t));
    atomic_init(&table->head_idx, 0);
    for (int i = 0; i < STATE_TABLE_HISTORY_SIZE; i++) {
        atomic_init(&table->entries[i].readers, 0);
    }
    table->table_size = STATE_TABLE_HISTORY_SIZE;
}

void state_table_advance_entry(qnx_state_table_t *table, const state_entry_t *entry) {
    unsigned int head = atomic_load_explicit(&table->head_idx, memory_order_relaxed);
    unsigned int chosen = head;
    bool found = false;

    /* Scan bounded ring for next slot with zero active readers */
    for (unsigned int off = 1; off < STATE_TABLE_HISTORY_SIZE; off++) {
        unsigned int cand = (head + off) % STATE_TABLE_HISTORY_SIZE;
        if (atomic_load_explicit(&table->entries[cand].readers, memory_order_acquire) == 0) {
            chosen = cand;
            found = true;
            break;
        }
    }
    if (!found) {
        return; /* Bounded non-blocking drop if all 63 other slots are pinned */
    }

    state_entry_t *slot = &table->entries[chosen];
    slot->tic_id       = entry->tic_id;
    slot->timestamp_ns = entry->timestamp_ns;
    slot->state        = entry->state;
    slot->is_homed     = entry->is_homed;
    slot->is_busy      = entry->is_busy;
    slot->cartesian    = entry->cartesian;
    slot->joints       = entry->joints;
    slot->jitter_us    = entry->jitter_us;
    slot->exec_time_us = entry->exec_time_us;

    atomic_store_explicit(&table->head_idx, chosen, memory_order_release);
}

static bool read_slot_refcounted(qnx_state_table_t *table, unsigned int target_idx, state_entry_t *out_entry) {
    for (int attempt = 0; attempt < 16; attempt++) {
        state_entry_t *slot = &table->entries[target_idx];
        atomic_fetch_add_explicit(&slot->readers, 1, memory_order_acq_rel);

        /* Verify target_idx is still within valid unread window (not recycled) */
        unsigned int cur_head = atomic_load_explicit(&table->head_idx, memory_order_acquire);
        if (cur_head == target_idx ||
            ((cur_head + STATE_TABLE_HISTORY_SIZE - target_idx) % STATE_TABLE_HISTORY_SIZE) < (STATE_TABLE_HISTORY_SIZE - 4)) {
            out_entry->tic_id       = slot->tic_id;
            out_entry->timestamp_ns = slot->timestamp_ns;
            out_entry->state        = slot->state;
            out_entry->is_homed     = slot->is_homed;
            out_entry->is_busy      = slot->is_busy;
            out_entry->cartesian    = slot->cartesian;
            out_entry->joints       = slot->joints;
            out_entry->jitter_us    = slot->jitter_us;
            out_entry->exec_time_us = slot->exec_time_us;
            atomic_fetch_sub_explicit(&slot->readers, 1, memory_order_release);
            return true;
        }

        atomic_fetch_sub_explicit(&slot->readers, 1, memory_order_release);
        target_idx = cur_head;
    }
    return false;
}

bool state_table_get_latest(const qnx_state_table_t *table_const, state_entry_t *out_entry) {
    qnx_state_table_t *table = (qnx_state_table_t *)table_const;
    unsigned int head = atomic_load_explicit(&table->head_idx, memory_order_acquire);
    return read_slot_refcounted(table, head, out_entry);
}

bool state_table_get_history(const qnx_state_table_t *table_const, uint32_t tics_ago, state_entry_t *out_entry) {
    if (tics_ago >= STATE_TABLE_HISTORY_SIZE - 4) {
        return false;
    }
    qnx_state_table_t *table = (qnx_state_table_t *)table_const;
    unsigned int head = atomic_load_explicit(&table->head_idx, memory_order_acquire);
    unsigned int target_idx = (head + STATE_TABLE_HISTORY_SIZE - tics_ago) % STATE_TABLE_HISTORY_SIZE;
    return read_slot_refcounted(table, target_idx, out_entry);
}

/* =========================================================================
 * Global Telemetry Snapshot Pool (32 Slots > Max Concurrent Readers)
 * ========================================================================= */
#define SNAP_POOL_SIZE 32
static struct {
    atomic_uint        readers;
    system_telemetry_t data;
} g_snap_pool[SNAP_POOL_SIZE];
static atomic_uint g_snap_pub_idx = 0;

void telemetry_snapshot_init(void) {
    for (int i = 0; i < SNAP_POOL_SIZE; i++) {
        atomic_init(&g_snap_pool[i].readers, 0);
        memset(&g_snap_pool[i].data, 0, sizeof(system_telemetry_t));
    }
    atomic_init(&g_snap_pub_idx, 0);
}

void telemetry_snapshot_publish(const system_telemetry_t *src) {
    unsigned int pub = atomic_load_explicit(&g_snap_pub_idx, memory_order_relaxed);
    for (unsigned int off = 1; off < SNAP_POOL_SIZE; off++) {
        unsigned int cand = (pub + off) % SNAP_POOL_SIZE;
        if (atomic_load_explicit(&g_snap_pool[cand].readers, memory_order_acquire) == 0) {
            g_snap_pool[cand].data = *src;
            atomic_store_explicit(&g_snap_pub_idx, cand, memory_order_release);
            return;
        }
    }
}

bool telemetry_snapshot_read(system_telemetry_t *dst) {
    if (!dst) return false;
    for (int attempt = 0; attempt < 32; attempt++) {
        unsigned int idx = atomic_load_explicit(&g_snap_pub_idx, memory_order_acquire);
        atomic_fetch_add_explicit(&g_snap_pool[idx].readers, 1, memory_order_acq_rel);
        if (atomic_load_explicit(&g_snap_pub_idx, memory_order_acquire) == idx) {
            *dst = g_snap_pool[idx].data;
            atomic_fetch_sub_explicit(&g_snap_pool[idx].readers, 1, memory_order_release);
            return true;
        }
        atomic_fetch_sub_explicit(&g_snap_pool[idx].readers, 1, memory_order_release);
    }
    return false;
}

/* =========================================================================
 * AI Perception Mailbox Pool (8 Slots)
 * ========================================================================= */
#define AI_POOL_SIZE 8
static struct {
    atomic_uint           readers;
    ai_perception_state_t data;
} g_ai_pool[AI_POOL_SIZE];
static atomic_uint g_ai_pub_idx = 0;

void ai_mailbox_publish(const ai_perception_state_t *src) {
    unsigned int pub = atomic_load_explicit(&g_ai_pub_idx, memory_order_relaxed);
    for (unsigned int off = 1; off < AI_POOL_SIZE; off++) {
        unsigned int cand = (pub + off) % AI_POOL_SIZE;
        if (atomic_load_explicit(&g_ai_pool[cand].readers, memory_order_acquire) == 0) {
            g_ai_pool[cand].data = *src;
            atomic_store_explicit(&g_ai_pub_idx, cand, memory_order_release);
            return;
        }
    }
}

bool ai_mailbox_read(ai_perception_state_t *dst) {
    if (!dst) return false;
    for (int attempt = 0; attempt < 16; attempt++) {
        unsigned int idx = atomic_load_explicit(&g_ai_pub_idx, memory_order_acquire);
        atomic_fetch_add_explicit(&g_ai_pool[idx].readers, 1, memory_order_acq_rel);
        if (atomic_load_explicit(&g_ai_pub_idx, memory_order_acquire) == idx) {
            *dst = g_ai_pool[idx].data;
            atomic_fetch_sub_explicit(&g_ai_pool[idx].readers, 1, memory_order_release);
            return true;
        }
        atomic_fetch_sub_explicit(&g_ai_pool[idx].readers, 1, memory_order_release);
    }
    return false;
}
