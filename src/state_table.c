/**
 * @file state_table.c
 * @brief Lock-free state table implementation.
 */

#include <string.h>
#include "state_table.h"

void state_table_init(qnx_state_table_t *table) {
    memset(table, 0, sizeof(qnx_state_table_t));
    atomic_init(&table->head_idx, 0);
    table->table_size = STATE_TABLE_HISTORY_SIZE;
}

void state_table_advance_entry(qnx_state_table_t *table, const state_entry_t *entry) {
    unsigned int current_head = atomic_load_explicit(&table->head_idx, memory_order_relaxed);
    unsigned int next_head = (current_head + 1) % STATE_TABLE_HISTORY_SIZE;

    /* Write entry to the slot before making it visible */
    table->entries[next_head] = *entry;

    /* Memory barrier ensures entry is completely written before head index is updated */
    atomic_store_explicit(&table->head_idx, next_head, memory_order_release);
}

bool state_table_get_latest(const qnx_state_table_t *table, state_entry_t *out_entry) {
    unsigned int head = atomic_load_explicit(&table->head_idx, memory_order_acquire);
    *out_entry = table->entries[head];
    return true;
}

bool state_table_get_history(const qnx_state_table_t *table, uint32_t tics_ago, state_entry_t *out_entry) {
    if (tics_ago >= STATE_TABLE_HISTORY_SIZE) {
        return false; /* Beyond buffer history depth */
    }

    unsigned int head = atomic_load_explicit(&table->head_idx, memory_order_acquire);
    unsigned int target_idx = (head + STATE_TABLE_HISTORY_SIZE - tics_ago) % STATE_TABLE_HISTORY_SIZE;
    *out_entry = table->entries[target_idx];
    return true;
}
