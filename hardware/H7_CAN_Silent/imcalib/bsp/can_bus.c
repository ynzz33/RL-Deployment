/* H7 support firmware for Jetson-only control. No CAN controller may run.
 * Original main snapshot: 99ca4bd; reference/can_bus.original.c is not built.
 * Keep power, USB, UART and the original task code; replace only CAN services.
 */
#include "can_bus.h"
#include <string.h>

volatile can_bus_diagnostics_t can_bus_diagnostics[CAN_BUS_NUM] __attribute__((aligned(32)));
static FDCAN_HandleTypeDef *const handles[CAN_BUS_NUM] = {&hfdcan1, &hfdcan2, &hfdcan3};

void Can_Bus_Reset_Hardware(void)
{
    const IRQn_Type irqs[] = {FDCAN1_IT0_IRQn, FDCAN1_IT1_IRQn,
        FDCAN2_IT0_IRQn, FDCAN2_IT1_IRQn, FDCAN3_IT0_IRQn, FDCAN3_IT1_IRQn};
    GPIO_InitTypeDef pins = {0};
    uint32_t i;
    for (i = 0u; i < sizeof(irqs) / sizeof(irqs[0]); ++i)
    {
        HAL_NVIC_DisableIRQ(irqs[i]);
        HAL_NVIC_ClearPendingIRQ(irqs[i]);
    }
    __HAL_RCC_FDCAN_CLK_ENABLE();
    __HAL_RCC_FDCAN_FORCE_RESET();
    __DSB();
    __HAL_RCC_FDCAN_RELEASE_RESET();
    __HAL_RCC_FDCAN_CLK_DISABLE();
    __DSB();

    /* High at each transceiver TXD is recessive; remove peripheral ownership.
     * The same function runs before CubeMX init and again at Can_Bus_Init.
     * MX_FDCANx_Init only configures stopped controllers; nothing starts them.
     */
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    pins.Mode = GPIO_MODE_INPUT;
    pins.Pull = GPIO_PULLUP;
    pins.Speed = GPIO_SPEED_FREQ_LOW;
    pins.Pin = GPIO_PIN_1 | GPIO_PIN_13;
    HAL_GPIO_Init(GPIOD, &pins);
    pins.Pin = GPIO_PIN_6;
    HAL_GPIO_Init(GPIOB, &pins);
}

void Can_Bus_Init(void)
{
    uint32_t i;
    Can_Bus_Reset_Hardware();
    for (i = 0u; i < CAN_BUS_NUM; ++i) handles[i]->State = HAL_FDCAN_STATE_RESET;
    Can_Bus_Diagnostics_Reset(0x53494c54u);
}

void Can_Bus_Diagnostics_Reset(uint32_t tag)
{
    uint32_t i;
    memset((void *)can_bus_diagnostics, 0, sizeof(can_bus_diagnostics));
    for (i = 0u; i < CAN_BUS_NUM; ++i) can_bus_diagnostics[i].tag = tag;
    SCB_CleanDCache_by_Addr((uint32_t *)(void *)can_bus_diagnostics, (int32_t)sizeof(can_bus_diagnostics));
}

FDCAN_HandleTypeDef *Can_Bus_Handle(uint8_t bus)
{
    return bus >= 1u && bus <= CAN_BUS_NUM ? handles[bus - 1u] : NULL;
}

bool Can_Bus_Register(FDCAN_HandleTypeDef *handle, uint32_t id, can_parse_fn_t fn, void *ctx)
{
    (void)handle; (void)id; (void)fn; (void)ctx;
    return false;
}

HAL_StatusTypeDef Can_Bus_Transmit(FDCAN_HandleTypeDef *handle, uint32_t id,
                                  const uint8_t *data, uint8_t length)
{
    (void)handle; (void)id; (void)data; (void)length;
    return HAL_ERROR;
}

can_bus_state_t Can_Bus_State(uint8_t bus)
{
    (void)bus;
    return CAN_BUS_STATE_DEAD;
}

bool Can_Bus_Online(bool expect_traffic)
{
    (void)expect_traffic;
    return false; /* No watchdog/recovery path can re-enable CAN. */
}
