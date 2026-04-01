#include "cdc_print.h"
#include "usbd_cdc_if.h"
#include "main.h"

typedef struct {
    uint8_t  buf[CDC_QUEUE_SIZE];
    uint16_t head;
    uint16_t tail;
    uint8_t  full;
} CDC_Queue_t;

static CDC_Queue_t queue = {0};

void CDC_Logger_Init(void)
{
    queue.head = 0;
    queue.tail = 0;
    queue.full = 0;
}

void CDC_Logger_Push(const uint8_t *data, uint16_t len)
{
    for (uint16_t i = 0; i < len; i++) {
        if (queue.full) break;
        queue.buf[queue.head] = data[i];
        queue.head = (queue.head + 1) % CDC_QUEUE_SIZE;
        if (queue.head == queue.tail) queue.full = 1;
    }
}

void CDC_Logger_Flush(void)
{
    extern USBD_HandleTypeDef hUsbDeviceHS;
    if (hUsbDeviceHS.dev_state != USBD_STATE_CONFIGURED) return;
    if (queue.head == queue.tail && !queue.full) return;
    uint16_t pending;
    if (queue.full) {
        pending = CDC_QUEUE_SIZE;
    } else if (queue.head > queue.tail) {
        pending = queue.head - queue.tail;
    } else {
        pending = CDC_QUEUE_SIZE - queue.tail + queue.head;
    }

    uint16_t chunk = (queue.tail + pending > CDC_QUEUE_SIZE)
                     ? CDC_QUEUE_SIZE - queue.tail
                     : pending;

    if (CDC_Transmit_HS(&queue.buf[queue.tail], chunk) == USBD_OK) {
        queue.tail = (queue.tail + chunk) % CDC_QUEUE_SIZE;
        queue.full = 0;
    }
}

int _write(int file, char *ptr, int len)
{
    extern USBD_HandleTypeDef hUsbDeviceHS;
    if (hUsbDeviceHS.dev_state != USBD_STATE_CONFIGURED) return len;

    CDC_Logger_Push((uint8_t*)ptr, (uint16_t)len);
    return len;
}