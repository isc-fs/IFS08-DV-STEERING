#ifndef CDC_LOGGER_H
#define CDC_LOGGER_H

#include "usbd_cdc_if.h"
#include "usbd_def.h"
#include <stdint.h>

#define CDC_QUEUE_SIZE  512

void CDC_Logger_Init(void);
void CDC_Logger_Push(const uint8_t *data, uint16_t len);
void CDC_Logger_Flush(void);

#endif