/**
 * @file state_table.c
 * @brief C11 memory-model-safe lock-free state table & seqlock snapshot implementation.
 */

#include <string.h>
#include "state_table.h"

void state_table_init(qnx_state_table_t *table) {
    memset(table, 0, sizeof(qnx_state_table_t));
    atomic_init(&table->head_idx, 0);
    for (int i = 0; i < STATE_TABLE_HISTORY_SIZE; i++) {
        atomic_init(&table->entries[i].seq, 0);
    }
    table->table_size = STATE_TABLE_HISTORY_SIZE;
}

void state_table_advance_entry(qnx_state_table_t *table, const state_entry_t *entry) {
    unsigned int current_head = atomic_load_explicit(&table->head_idx, memory_order_relaxed);
    unsigned int next_head = (current_head + 1) % STATE_TABLE_HISTORY_SIZE;
    state_entry_t *slot = &table->entries[next_head];

    unsigned int s = atomic_load_explicit(&slot->seq, memory_order_relaxed);
    /* Mark odd: write in progress */
    atomic_store_explicit(&slot->seq, s + 1, memory_order_release);
    atomic_thread_fence(memory_order_release);

    slot->tic_id       = entry->tic_id;
    slot->timestamp_ns = entry->timestamp_ns;
    slot->state        = entry->state;
    slot->is_homed     = entry->is_homed;
    slot->is_busy      = entry->is_busy;
    slot->cartesian    = entry->cartesian;
    slot->joints       = entry->joints;
    slot->jitter_us    = entry->jitter_us;
    slot->exec_time_us = entry->exec_time_us;

    /* Mark even: write complete */
    atomic_store_explicit(&slot->seq, s + 2, memory_order_release);
    atomic_store_explicit(&table->head_idx, next_head, memory_order_release);
}

static bool read_slot_seqlock(const state_entry_t *slot, state_entry_t *out_entry) {
    for (int attempt = 0; attempt < 16; attempt++) {
        unsigned int s1 = atomic_load_explicit(&slot->seq, memory_order_acquire);
        if (s1 & 1u) continue; /* Writer active */

        out_entry->tic_id       = slot->tic_id;
        out_entry->timestamp_ns = slot->timestamp_ns;
        out_entry->state        = slot->state;
        out_entry->is_homed     = slot->is_homed;
        out_entry->is_busy      = slot->is_busy;
        out_entry->cartesian    = slot->cartesian;
        out_entry->joints       = slot->joints;
        out_entry->jitter_us    = slot->jitter_us;
        out_entry->exec_time_us = slot->exec_time_us;

        atomic_thread_fence(memory_order_acquire);
        unsigned int s2 = atomic_load_explicit(&slot->seq, memory_order_acquire);
        if (s1 == s2) return true;
    }
    return false;
}

bool state_table_get_latest(const qnx_state_table_t *table, state_entry_t *out_entry) {
    unsigned int head = atomic_load_explicit(&table->head_idx, memory_order_acquire);
    return read_slot_seqlock(&table->entries[head], out_entry);
}

bool state_table_get_history(const qnx_state_table_t *table, uint32_t tics_ago, state_entry_t *out_entry) {
    if (tics_ago >= STATE_TABLE_HISTORY_SIZE) {
        return false;
    }
    unsigned int head = atomic_load_explicit(&table->head_idx, memory_order_acquire);
    unsigned int target_idx = (head + STATE_TABLE_HISTORY_SIZE - tics_ago) % STATE_TABLE_HISTORY_SIZE;
    return read_slot_seqlock(&table->entries[target_idx], out_entry);
}

/* =========================================================================
 * Global Telemetry Seqlock Snapshot (Single Writer: RT Loop, Multiple Readers)
 * ========================================================================= */
static struct {
    atomic_uint        seq;
    system_telemetry_t data;
} g_snap = { .seq = 0 };

void telemetry_snapshot_init(void) {
    memset(&g_snap.data, 0, sizeof(g_snap.data));
    atomic_init(&g_snap.seq, 0);
}

void telemetry_snapshot_publish(const system_telemetry_t *src) {
    unsigned int s = atomic_load_explicit(&g_snap.seq, memory_order_relaxed);
    atomic_store_explicit(&g_snap.seq, s + 1, memory_order_release);
    atomic_thread_fence(memory_order_release);
    g_snap.data = *src;
    atomic_store_explicit(&g_snap.seq, s + 2, memory_order_release);
}

bool telemetry_snapshot_read(system_telemetry_t *dst) {
    if (!dst) return false;
    for (int attempt = 0; attempt < 32; attempt++) {
        unsigned int s1 = atomic_load_explicit(&g_snap.seq, memory_order_acquire);
        if (s1 & 1u) continue;
        *dst = g_snap.data;
        atomic_thread_fence(memory_order_acquire);
        unsigned int s2 = atomic_load_explicit(&g_snap.seq, memory_order_acquire);
        if (s1 == s2) return true;
    }
    return false;
}

/* =========================================================================
 * AI Perception Mailbox Seqlock (Single Writer: AI Thread, Reader: RT Loop)
 * ========================================================================= */
static struct {
    atomic_uint           seq;
    ai_perception_state_t data;
} g_ai_box = { .seq = 0 };

void ai_mailbox_publish(const ai_perception_state_t *src) {
    unsigned int s = atomic_load_explicit(&g_ai_box.seq, memory_order_relaxed);
    atomic_store_explicit(&g_ai_box.seq, s + 1, memory_order_release);
    atomic_thread_fence(memory_order_release);
    g_ai_box.data = *src;
    atomic_store_explicit(&g_ai_box.seq, s + 2, memory_order_release);
}

bool ai_mailbox_read(ai_perception_state_t *dst) {
    if (!dst) return false;
    for (int attempt = 0; attempt < 16; attempt++) {
        unsigned int s1 = atomic_load_explicit(&g_ai_box.seq, memory_order_acquire);
        if (s1 & 1u) continue;
        *dst = g_ai_box.data;
        atomic_thread_fence(memory_order_acquire);
        unsigned int s2 = atomic_load_explicit(&g_ai_box.seq, memory_order_acquire);
        if (s1 == s2) return true;
    }
    return false;
}
