/* LPUART1 BDMA固定帧发送，采样任务单一调用；忙时只计数并返回。 */
#include "Vofa_send.h"
#include "dma_cache.h"
#include <string.h>

vofa_tx_stats_t vofa_tx_stats;
static const uint8_t tail[4] = {0x00, 0x00, 0x80, 0x7F};
uint8_t Vofa_Send(const float *data, uint8_t n)
{
    static uint8_t buf[VOFA_MAX_CH * sizeof(float) + sizeof(tail)]
        __attribute__((section(".bdma_buffer"), aligned(DMA_CACHE_LINE_SIZE)));
    uint16_t data_len;
    if (n == 0u || n > VOFA_MAX_CH) { return 0u; }
    if (VOFA_UART->gState != HAL_UART_STATE_READY)
    {
        ++vofa_tx_stats.busy;
        return 0u;
    }
    data_len = (uint16_t)(n * sizeof(float));
    memcpy(buf, data, data_len);
    memcpy(buf + data_len, tail, sizeof(tail));
    Dma_Cache_Clean_Tx(buf, data_len + sizeof(tail));
    if (HAL_UART_Transmit_DMA(VOFA_UART, buf, (uint16_t)(data_len + sizeof(tail))) != HAL_OK)
    {
        ++vofa_tx_stats.errors;
        return 0u;
    }
    ++vofa_tx_stats.accepted;
    return 1u;
}
