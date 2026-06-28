#ifndef CDC_LOGGER_H
#define CDC_LOGGER_H

#include "usbd_cdc_if.h"
#include "usbd_def.h"
#include <stdint.h>

#define CDC_QUEUE_SIZE  512

void cdcLoggerInit(void);
void cdcLoggerPush(const uint8_t *data, uint16_t len);
void cdcLoggerFlush(void);

#endif
