/**
 * @file state_table.c
 * @brief C11-memory-model-safe Exclusive Slot Reservation Protocol.
 *
 * Each slot has an atomic `ctrl` word:
 *   - 0               : FREE
 *   - SLOT_WRITING    : Bit 31 set -> exclusive writer ownership
 *   - 1..0x7FFFFFFF   : READING (active reader count)
 *
 * Writers atomically transition FREE (0) -> SLOT_WRITING via CAS before writing
 * payload or generation, then release to FREE (0) before publishing (gen, idx).
 * Readers atomically increment ctrl only when SLOT_WRITING is clear, validate
 * publication identity (gen, idx), copy payload disjointly, and decrement ctrl.
 */

#include <string.h>
#include "state_table.h"

#define SLOT_WRITING_BIT 0x80000000u

static inline uint64_t pack_pub_ref(uint64_t gen, unsigned int idx) {
    return (gen << 16) | ((uint64_t)idx & 0xFFFFULL);
}

static inline unsigned int unpack_idx(uint64_t pub_ref) {
    return (unsigned int)(pub_ref & 0xFFFFULL);
}

static inline uint64_t unpack_gen(uint64_t pub_ref) {
    return pub_ref >> 16;
}

/* =========================================================================
 * 1. History State Table (64-Slot Ring, Single Writer, Multi Reader)
 *    Bounded non-blocking: returns false (drops update) if no FREE slot.
 * ========================================================================= */
void state_table_init(qnx_state_table_t *table) {
    memset(table, 0, sizeof(qnx_state_table_t));
    atomic_init(&table->head_ref, pack_pub_ref(0, 0));
    atomic_init(&table->next_gen, 1);
    for (int i = 0; i < STATE_TABLE_HISTORY_SIZE; i++) {
        atomic_init(&table->entries[i].ctrl, 0);
    }
    table->table_size = STATE_TABLE_HISTORY_SIZE;
}

bool state_table_advance_entry(qnx_state_table_t *table, const state_entry_t *entry) {
    uint64_t cur_ref = atomic_load_explicit(&table->head_ref, memory_order_relaxed);
    unsigned int head = unpack_idx(cur_ref);

    for (unsigned int off = 1; off < STATE_TABLE_HISTORY_SIZE; off++) {
        unsigned int cand = (head + off) % STATE_TABLE_HISTORY_SIZE;
        state_entry_t *slot = &table->entries[cand];
        uint32_t expected = 0; /* Must be FREE */
        if (atomic_compare_exchange_strong_explicit(
                &slot->ctrl, &expected, SLOT_WRITING_BIT,
                memory_order_acq_rel, memory_order_relaxed)) {
            uint64_t gen = atomic_fetch_add_explicit(&table->next_gen, 1, memory_order_relaxed);
            slot->gen          = gen;
            slot->tic_id       = entry->tic_id;
            slot->timestamp_ns = entry->timestamp_ns;
            slot->state        = entry->state;
            slot->is_homed     = entry->is_homed;
            slot->is_busy      = entry->is_busy;
            slot->cartesian    = entry->cartesian;
            slot->joints       = entry->joints;
            slot->jitter_us    = entry->jitter_us;
            slot->exec_time_us = entry->exec_time_us;

            atomic_store_explicit(&slot->ctrl, 0, memory_order_release);
            atomic_store_explicit(&table->head_ref, pack_pub_ref(gen, cand), memory_order_release);
            return true;
        }
    }
    return false; /* All other slots reserved; drop update without blocking RT path */
}

bool state_table_get_latest(const qnx_state_table_t *table_const, state_entry_t *out_entry) {
    qnx_state_table_t *table = (qnx_state_table_t *)table_const;
    if (!table || !out_entry) return false;

    for (int attempt = 0; attempt < 32; attempt++) {
        uint64_t pub = atomic_load_explicit(&table->head_ref, memory_order_acquire);
        unsigned int idx = unpack_idx(pub);
        uint64_t exp_gen = unpack_gen(pub);
        state_entry_t *slot = &table->entries[idx];

        uint32_t c = atomic_load_explicit(&slot->ctrl, memory_order_acquire);
        while (!(c & SLOT_WRITING_BIT)) {
            if (atomic_compare_exchange_weak_explicit(
                    &slot->ctrl, &c, c + 1,
                    memory_order_acq_rel, memory_order_acquire)) {
                if (slot->gen == exp_gen &&
                    atomic_load_explicit(&table->head_ref, memory_order_acquire) == pub) {
                    out_entry->tic_id       = slot->tic_id;
                    out_entry->timestamp_ns = slot->timestamp_ns;
                    out_entry->state        = slot->state;
                    out_entry->is_homed     = slot->is_homed;
                    out_entry->is_busy      = slot->is_busy;
                    out_entry->cartesian    = slot->cartesian;
                    out_entry->joints       = slot->joints;
                    out_entry->jitter_us    = slot->jitter_us;
                    out_entry->exec_time_us = slot->exec_time_us;
                    atomic_fetch_sub_explicit(&slot->ctrl, 1, memory_order_release);
                    return true;
                }
                atomic_fetch_sub_explicit(&slot->ctrl, 1, memory_order_release);
                break;
            }
        }
    }
    return false;
}

bool state_table_get_history(const qnx_state_table_t *table_const, uint32_t tics_ago, state_entry_t *out_entry) {
    if (tics_ago >= STATE_TABLE_HISTORY_SIZE) return false;
    if (tics_ago == 0) return state_table_get_latest(table_const, out_entry);

    qnx_state_table_t *table = (qnx_state_table_t *)table_const;
    if (!table || !out_entry) return false;

    for (int attempt = 0; attempt < 8; attempt++) {
        uint64_t pub = atomic_load_explicit(&table->head_ref, memory_order_acquire);
        uint64_t cur_gen = unpack_gen(pub);
        if (cur_gen <= tics_ago) {
            return false; /* Requested generation has not been published yet */
        }
        uint64_t expected_gen = cur_gen - tics_ago;
        unsigned int head = unpack_idx(pub);

        /* Search ring starting from nominal offset (handles writer skipping pinned slots) */
        for (unsigned int i = 0; i < STATE_TABLE_HISTORY_SIZE; i++) {
            unsigned int idx = (head + STATE_TABLE_HISTORY_SIZE - ((tics_ago + i) % STATE_TABLE_HISTORY_SIZE)) % STATE_TABLE_HISTORY_SIZE;
            state_entry_t *slot = &table->entries[idx];

            uint32_t c = atomic_load_explicit(&slot->ctrl, memory_order_acquire);
            while (!(c & SLOT_WRITING_BIT)) {
                if (atomic_compare_exchange_weak_explicit(
                        &slot->ctrl, &c, c + 1,
                        memory_order_acq_rel, memory_order_acquire)) {
                    if (slot->gen == expected_gen) {
                        out_entry->tic_id       = slot->tic_id;
                        out_entry->timestamp_ns = slot->timestamp_ns;
                        out_entry->state        = slot->state;
                        out_entry->is_homed     = slot->is_homed;
                        out_entry->is_busy      = slot->is_busy;
                        out_entry->cartesian    = slot->cartesian;
                        out_entry->joints       = slot->joints;
                        out_entry->jitter_us    = slot->jitter_us;
                        out_entry->exec_time_us = slot->exec_time_us;
                        /* Revalidate generation identity after copy before releasing */
                        bool ok = (slot->gen == expected_gen);
                        atomic_fetch_sub_explicit(&slot->ctrl, 1, memory_order_release);
                        if (ok) return true;
                        break;
                    }
                    atomic_fetch_sub_explicit(&slot->ctrl, 1, memory_order_release);
                    break;
                }
            }
        }
    }
    return false; /* Requested generation overwritten or unavailable */
}

/* =========================================================================
 * 2. Telemetry Snapshot Pool (32 Slots, Single RT Writer, Multi IPC/ResMgr Readers)
 *    Bounded non-blocking: drops update if all 31 other slots are reserved.
 * ========================================================================= */
#define SNAP_POOL_SIZE 32
static struct {
    atomic_uint        ctrl;
    uint64_t           gen;
    system_telemetry_t data;
} g_snap_pool[SNAP_POOL_SIZE];
static atomic_uint_least64_t g_snap_pub_ref = 0;
static atomic_uint_least64_t g_snap_next_gen = 1;

void telemetry_snapshot_init(void) {
    for (int i = 0; i < SNAP_POOL_SIZE; i++) {
        atomic_init(&g_snap_pool[i].ctrl, 0);
        g_snap_pool[i].gen = 0;
        memset(&g_snap_pool[i].data, 0, sizeof(system_telemetry_t));
    }
    atomic_init(&g_snap_pub_ref, pack_pub_ref(0, 0));
    atomic_init(&g_snap_next_gen, 1);
}

void telemetry_snapshot_publish(const system_telemetry_t *src) {
    uint64_t cur_ref = atomic_load_explicit(&g_snap_pub_ref, memory_order_relaxed);
    unsigned int pub = unpack_idx(cur_ref);

    for (unsigned int off = 1; off < SNAP_POOL_SIZE; off++) {
        unsigned int cand = (pub + off) % SNAP_POOL_SIZE;
        uint32_t expected = 0;
        if (atomic_compare_exchange_strong_explicit(
                &g_snap_pool[cand].ctrl, &expected, SLOT_WRITING_BIT,
                memory_order_acq_rel, memory_order_relaxed)) {
            uint64_t gen = atomic_fetch_add_explicit(&g_snap_next_gen, 1, memory_order_relaxed);
            g_snap_pool[cand].gen = gen;
            g_snap_pool[cand].data = *src;
            atomic_store_explicit(&g_snap_pool[cand].ctrl, 0, memory_order_release);
            atomic_store_explicit(&g_snap_pub_ref, pack_pub_ref(gen, cand), memory_order_release);
            return;
        }
    }
}

bool telemetry_snapshot_read(system_telemetry_t *dst) {
    if (!dst) return false;
    for (int attempt = 0; attempt < 32; attempt++) {
        uint64_t pub = atomic_load_explicit(&g_snap_pub_ref, memory_order_acquire);
        unsigned int idx = unpack_idx(pub);
        uint64_t exp_gen = unpack_gen(pub);

        uint32_t c = atomic_load_explicit(&g_snap_pool[idx].ctrl, memory_order_acquire);
        while (!(c & SLOT_WRITING_BIT)) {
            if (atomic_compare_exchange_weak_explicit(
                    &g_snap_pool[idx].ctrl, &c, c + 1,
                    memory_order_acq_rel, memory_order_acquire)) {
                if (g_snap_pool[idx].gen == exp_gen &&
                    atomic_load_explicit(&g_snap_pub_ref, memory_order_acquire) == pub) {
                    *dst = g_snap_pool[idx].data;
                    atomic_fetch_sub_explicit(&g_snap_pool[idx].ctrl, 1, memory_order_release);
                    return true;
                }
                atomic_fetch_sub_explicit(&g_snap_pool[idx].ctrl, 1, memory_order_release);
                break;
            }
        }
    }
    return false;
}

/* =========================================================================
 * 3. AI Perception Mailbox (8 Slots, Single AI Writer, Single RT Reader)
 * ========================================================================= */
#define AI_POOL_SIZE 8
static struct {
    atomic_uint           ctrl;
    uint64_t              gen;
    ai_perception_state_t data;
} g_ai_pool[AI_POOL_SIZE];
static atomic_uint_least64_t g_ai_pub_ref = 0;
static atomic_uint_least64_t g_ai_next_gen = 1;

void ai_mailbox_publish(const ai_perception_state_t *src) {
    uint64_t cur_ref = atomic_load_explicit(&g_ai_pub_ref, memory_order_relaxed);
    unsigned int pub = unpack_idx(cur_ref);

    for (unsigned int off = 1; off < AI_POOL_SIZE; off++) {
        unsigned int cand = (pub + off) % AI_POOL_SIZE;
        uint32_t expected = 0;
        if (atomic_compare_exchange_strong_explicit(
                &g_ai_pool[cand].ctrl, &expected, SLOT_WRITING_BIT,
                memory_order_acq_rel, memory_order_relaxed)) {
            uint64_t gen = atomic_fetch_add_explicit(&g_ai_next_gen, 1, memory_order_relaxed);
            g_ai_pool[cand].gen = gen;
            g_ai_pool[cand].data = *src;
            atomic_store_explicit(&g_ai_pool[cand].ctrl, 0, memory_order_release);
            atomic_store_explicit(&g_ai_pub_ref, pack_pub_ref(gen, cand), memory_order_release);
            return;
        }
    }
}

bool ai_mailbox_read(ai_perception_state_t *dst) {
    if (!dst) return false;
    for (int attempt = 0; attempt < 16; attempt++) {
        uint64_t pub = atomic_load_explicit(&g_ai_pub_ref, memory_order_acquire);
        unsigned int idx = unpack_idx(pub);
        uint64_t exp_gen = unpack_gen(pub);

        uint32_t c = atomic_load_explicit(&g_ai_pool[idx].ctrl, memory_order_acquire);
        while (!(c & SLOT_WRITING_BIT)) {
            if (atomic_compare_exchange_weak_explicit(
                    &g_ai_pool[idx].ctrl, &c, c + 1,
                    memory_order_acq_rel, memory_order_acquire)) {
                if (g_ai_pool[idx].gen == exp_gen &&
                    atomic_load_explicit(&g_ai_pub_ref, memory_order_acquire) == pub) {
                    *dst = g_ai_pool[idx].data;
                    atomic_fetch_sub_explicit(&g_ai_pool[idx].ctrl, 1, memory_order_release);
                    return true;
                }
                atomic_fetch_sub_explicit(&g_ai_pool[idx].ctrl, 1, memory_order_release);
                break;
            }
        }
    }
    return false;
}
