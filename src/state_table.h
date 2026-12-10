/**
 * @file state_table.h
 * @brief Lock-free state table implementation based on JHU cisstMultiTask (mtsStateTable).
 */

#ifndef NEUROSURG_STATE_TABLE_H
#define NEUROSURG_STATE_TABLE_H

#include <stdint.h>
#include <stdbool.h>
#include <stdatomic.h>
#include "common.h"

void state_table_init(qnx_state_table_t *table);
void state_table_advance_entry(qnx_state_table_t *table, const state_entry_t *entry);
bool state_table_get_latest(const qnx_state_table_t *table, state_entry_t *out_entry);
bool state_table_get_history(const qnx_state_table_t *table, uint32_t tics_ago, state_entry_t *out_entry);

#endif /* NEUROSURG_STATE_TABLE_H */
