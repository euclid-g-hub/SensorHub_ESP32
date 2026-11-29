// SD card logger task. Owns the card; other tasks hand it records via a queue.
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "record.h"

// Starts the logger task. Also prints every record to the serial console,
// whether or not a card is present.
esp_err_t sdlog_start(void);

// Non-blocking. Returns false (and counts a drop) if the queue is full.
bool sdlog_submit(const record_t *r);

bool     sdlog_card_ok(void);
uint32_t sdlog_dropped(void);
