/**
 * @file state_table.h
 * @brief C11-memory-model-safe exclusive slot reservation for state_table,
 *        telemetry_snapshot, and ai_mailbox.
 *
 * Bounded non-blocking contract:
 * - Writers reserve a FREE slot atomically via CAS(0 -> SLOT_WRITING).
 * - If all non-published slots are currently reserved by readers/writers,
 *   publication drops that update rather than blocking the RT path.
 * - state_table_get_history() provides a linearizable point-in-time snapshot
 *   of generation (cur_gen - tics_ago), validated before and after copying,
 *   and returns false if unavailable or overwritten.
 */

#ifndef NEUROSURG_STATE_TABLE_H
#define NEUROSURG_STATE_TABLE_H

#include <stdint.h>
#include <stdbool.h>
#include <stdatomic.h>
#include "common.h"

void state_table_init(qnx_state_table_t *table);
bool state_table_advance_entry(qnx_state_table_t *table, const state_entry_t *entry);
bool state_table_get_latest(const qnx_state_table_t *table, state_entry_t *out_entry);
bool state_table_get_history(const qnx_state_table_t *table, uint32_t tics_ago, state_entry_t *out_entry);

#endif /* NEUROSURG_STATE_TABLE_H */
