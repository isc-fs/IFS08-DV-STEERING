#include "hal_fakes.h"
#include <string.h>

static uint32_t fake_tick = 0;
static uint32_t fake_tick_step = 0;   // auto-avance por llamada (para esperas activas)

#define GPIO_STATE_SLOTS 16
typedef struct {
    GPIO_TypeDef *port;
    uint16_t pin;
    GPIO_PinState state;
    int used;
} Fake_GpioSlot_t;

static Fake_GpioSlot_t gpio_state[GPIO_STATE_SLOTS];

Fake_CanTx_t fake_can_tx_last;
int fake_can_tx_count = 0;

void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state) {
    for (int i = 0; i < GPIO_STATE_SLOTS; i++) {
        if (gpio_state[i].used && gpio_state[i].port == port && gpio_state[i].pin == pin) {
            gpio_state[i].state = state;
            return;
        }
    }
    for (int i = 0; i < GPIO_STATE_SLOTS; i++) {
        if (!gpio_state[i].used) {
            gpio_state[i].used = 1;
            gpio_state[i].port = port;
            gpio_state[i].pin = pin;
            gpio_state[i].state = state;
            return;
        }
    }
}

GPIO_PinState Fake_GPIO_ReadLast(GPIO_TypeDef *port, uint16_t pin) {
    for (int i = 0; i < GPIO_STATE_SLOTS; i++) {
        if (gpio_state[i].used && gpio_state[i].port == port && gpio_state[i].pin == pin) {
            return gpio_state[i].state;
        }
    }
    return GPIO_PIN_RESET;
}

uint32_t HAL_GetTick(void) { uint32_t t = fake_tick; fake_tick += fake_tick_step; return t; }

void HAL_Delay(uint32_t ms) { fake_tick += ms; }

void Fake_HAL_SetTick(uint32_t ms) { fake_tick = ms; }
void Fake_HAL_AdvanceTick(uint32_t delta_ms) { fake_tick += delta_ms; }
void Fake_HAL_SetAutoAdvance(uint32_t delta) { fake_tick_step = delta; }

HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *hfdcan,
                                                 FDCAN_TxHeaderTypeDef *pTxHeader,
                                                 uint8_t *pTxData) {
    (void)hfdcan;
    fake_can_tx_last.identifier = pTxHeader->Identifier;
    fake_can_tx_last.data_length = pTxHeader->DataLength;
    memset(fake_can_tx_last.data, 0, sizeof(fake_can_tx_last.data));
    memcpy(fake_can_tx_last.data, pTxData, pTxHeader->DataLength);
    fake_can_tx_count++;
    return HAL_OK;
}

void HAL_TIM_PWM_Start(TIM_HandleTypeDef *htim, uint32_t channel) { (void)htim; (void)channel; }
void HAL_TIM_PWM_Stop(TIM_HandleTypeDef *htim, uint32_t channel) { (void)htim; (void)channel; }
void HAL_TIM_Base_Start_IT(TIM_HandleTypeDef *htim) { (void)htim; }
void HAL_TIM_Base_Stop_IT(TIM_HandleTypeDef *htim) { (void)htim; }

void Fake_HAL_Reset(void) {
    memset(gpio_state, 0, sizeof(gpio_state));
    fake_can_tx_count = 0;
    memset(&fake_can_tx_last, 0, sizeof(fake_can_tx_last));
    fake_tick = 0;
    fake_tick_step = 0;
}
