#include "cdc_print.h"
#include "usbd_cdc_if.h"
#include "main.h"

typedef struct {
    uint8_t  buf[CDC_QUEUE_SIZE];
    uint16_t head;
    uint16_t tail;
    uint8_t  full;
} CdcQueue;

static CdcQueue gQueue = {0};

void cdcLoggerInit(void)
{
    gQueue.head = 0;
    gQueue.tail = 0;
    gQueue.full = 0;
}

void cdcLoggerPush(const uint8_t *data, uint16_t len)
{
    for (uint16_t i = 0; i < len; i++) {
        if (gQueue.full) break;
        gQueue.buf[gQueue.head] = data[i];
        gQueue.head = (gQueue.head + 1) % CDC_QUEUE_SIZE;
        if (gQueue.head == gQueue.tail) gQueue.full = 1;
    }
}

void cdcLoggerFlush(void)
{
    extern USBD_HandleTypeDef hUsbDeviceHS;
    if (hUsbDeviceHS.dev_state != USBD_STATE_CONFIGURED) return;
    if (gQueue.head == gQueue.tail && !gQueue.full) return;
    uint16_t pending;
    if (gQueue.full) {
        pending = CDC_QUEUE_SIZE;
    } else if (gQueue.head > gQueue.tail) {
        pending = gQueue.head - gQueue.tail;
    } else {
        pending = CDC_QUEUE_SIZE - gQueue.tail + gQueue.head;
    }

    uint16_t chunk = (gQueue.tail + pending > CDC_QUEUE_SIZE)
                     ? CDC_QUEUE_SIZE - gQueue.tail
                     : pending;

    if (CDC_Transmit_HS(&gQueue.buf[gQueue.tail], chunk) == USBD_OK) {
        gQueue.tail = (gQueue.tail + chunk) % CDC_QUEUE_SIZE;
        gQueue.full = 0;
    }
}

int _write(int file, char *ptr, int len)
{
    extern USBD_HandleTypeDef hUsbDeviceHS;
    if (hUsbDeviceHS.dev_state != USBD_STATE_CONFIGURED) return len;

    cdcLoggerPush((uint8_t*)ptr, (uint16_t)len);
    return len;
}
