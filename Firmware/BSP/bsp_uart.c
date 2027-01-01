#include "bsp_uart.h"

#include "main.h"
#include <string.h>
#if J1_BENCH_ENABLED || (defined(ROBOT_3DOF_BENCH_ENABLED) && ROBOT_3DOF_BENCH_ENABLED)
#include "bsp_uart_memory.h"
#endif

extern UART_HandleTypeDef huart1;

/* Default .bss is in normal SRAM (0x20000000), not CCM (0x10000000).
 * Verify placement in the Keil map if linker/scatter settings change. */
static void (*notify_task)(void);
static uint32_t lock_uart(void);
static void unlock_uart(uint32_t key);
void bsp_uart_set_notify(void (*notify)(void))
{uint32_t key=lock_uart();notify_task=notify;unlock_uart(key);}
static uint8_t rx_dma[BSP_UART_RX_DMA_CAPACITY];
static uint8_t tx_dma[BSP_UART_TX_CAPACITY];
static uint8_t rx_ring[BSP_UART_RX_RING_CAPACITY];
static volatile uint16_t ring_head;
static volatile uint16_t ring_tail;
static uint16_t dma_position;
static bool full_captured;
static volatile uint32_t rx_overflow_bytes;
static volatile uint32_t hal_error;
static volatile bool rx_active;
static volatile bool tx_busy;
static volatile bool fault;
static volatile bool aborting;
static volatile uint32_t rx_ambiguous_events;
/* Serialize task access against the three UART/DMA IRQs only. TIM6 remains
 * enabled. Bounded copies never wait for a peripheral or mask the control IRQ. */
static uint32_t lock_uart(void)
{
 uint32_t key=(NVIC_GetEnableIRQ(USART1_IRQn)?1U:0U)|
              (NVIC_GetEnableIRQ(DMA2_Stream2_IRQn)?2U:0U)|
              (NVIC_GetEnableIRQ(DMA2_Stream7_IRQn)?4U:0U);
 NVIC_DisableIRQ(USART1_IRQn);NVIC_DisableIRQ(DMA2_Stream2_IRQn);NVIC_DisableIRQ(DMA2_Stream7_IRQn);
 __DSB();__ISB();return key;
}
static void unlock_uart(uint32_t key)
{
 __DMB();if(key&1U)NVIC_EnableIRQ(USART1_IRQn);
 if(key&2U)NVIC_EnableIRQ(DMA2_Stream2_IRQn);if(key&4U)NVIC_EnableIRQ(DMA2_Stream7_IRQn);
}

static bool dma_sram_buffer(const void *buffer, uint32_t length)
{
#ifdef BSP_UART_HOST_TEST
    (void)buffer;(void)length;return true;
#elif J1_BENCH_ENABLED || (defined(ROBOT_3DOF_BENCH_ENABLED) && ROBOT_3DOF_BENCH_ENABLED)
    return bsp_uart_bench_dma_address((uintptr_t)buffer,length);
#else
    uintptr_t start = (uintptr_t)buffer;
    /* STM32F407 DMA2 sees SRAM1/2, not CCM at 0x10000000. */
    return start >= 0x20000000UL && start < 0x2001C000UL &&
           length <= 0x2001C000UL - start;
#endif
}

static void ring_push(uint8_t byte)
{
    uint16_t next = (uint16_t)((ring_head + 1U) % BSP_UART_RX_RING_CAPACITY);
    if (next == ring_tail) {
        ++rx_overflow_bytes; /* Drop newest; never overwrite unread bytes. */
        fault = true; /* Quarantine the stream until task abort/restart. */
        return;
    }
    rx_ring[ring_head] = byte;
    ring_head = next;
}

static void capture_rx(uint16_t size)
{
    uint16_t i;
    if (!rx_active || fault || size > BSP_UART_RX_DMA_CAPACITY)
        return;
    if (size == BSP_UART_RX_DMA_CAPACITY && full_captured)
        return; /* Same boundary reported by both TC and IDLE. */
    if (size < BSP_UART_RX_DMA_CAPACITY)
        full_captured = false;
    if (size < dma_position) {
        for (i = dma_position; i < BSP_UART_RX_DMA_CAPACITY; ++i)
            ring_push(rx_dma[i]);
        dma_position = 0U;
    }
    for (i = dma_position; i < size; ++i)
        ring_push(rx_dma[i]);
    dma_position = size == BSP_UART_RX_DMA_CAPACITY ? 0U : size;
    if (size == BSP_UART_RX_DMA_CAPACITY)
        full_captured = true;
}

bsp_status_t bsp_uart_start_rx(void)
{
    uint32_t key;
    HAL_StatusTypeDef result;
    if (huart1.Instance != USART1 || huart1.hdmarx == 0 || huart1.hdmatx == 0)
        return BSP_NOT_READY;
    if (huart1.hdmarx->Init.Mode != DMA_CIRCULAR ||
        huart1.hdmatx->Init.Mode != DMA_NORMAL)
        return BSP_NOT_READY;
    if (!dma_sram_buffer(rx_dma, sizeof rx_dma)) return BSP_NOT_READY;
    key=lock_uart();
    if (fault || aborting) {unlock_uart(key);return BSP_IO_ERROR;}
    if (rx_active) {unlock_uart(key);return BSP_BUSY;}
    ring_head = ring_tail = dma_position = 0U;
    full_captured = false;
    rx_active = true;
    result=HAL_UARTEx_ReceiveToIdle_DMA(&huart1, rx_dma, BSP_UART_RX_DMA_CAPACITY);
    if (result != HAL_OK) {
        rx_active = false;
        fault=true;unlock_uart(key);return result==HAL_BUSY?BSP_BUSY:BSP_IO_ERROR;
    }
    unlock_uart(key);
    return BSP_OK;
}

bsp_status_t bsp_uart_abort(void)
{
    uint32_t key;HAL_StatusTypeDef result;
    if (huart1.Instance != USART1) return BSP_NOT_READY;
    key=lock_uart();
    if(aborting){unlock_uart(key);return BSP_BUSY;}
    if(!rx_active&&!tx_busy&&!fault){unlock_uart(key);return BSP_OK;}
    aborting=true;rx_active=false;fault=true;
    /* HAL Abort_IT uses DMA Abort_IT, no polling HAL_DMA_Abort timeout loop.
     * TX storage is retained until HAL_UART_AbortCpltCallback. */
    result=HAL_UART_Abort_IT(&huart1);
    if(result!=HAL_OK){aborting=false;unlock_uart(key);return BSP_IO_ERROR;}
    result=aborting?HAL_BUSY:HAL_OK;unlock_uart(key);
    return result==HAL_OK?BSP_OK:BSP_BUSY;
}

bsp_status_t bsp_uart_read(uint8_t *dst, uint16_t capacity, uint16_t *read_count)
{
    uint16_t n = 0U;
    uint32_t key;
    if (dst == 0 || read_count == 0 || capacity == 0U)
        return BSP_INVALID_ARGUMENT;
    *read_count = 0U;
    key=lock_uart();
    if (fault) {unlock_uart(key);return BSP_IO_ERROR;}
    if (!rx_active) {unlock_uart(key);return BSP_NOT_READY;}
    while (n < capacity && ring_tail != ring_head) {
        dst[n++] = rx_ring[ring_tail];
        ring_tail = (uint16_t)((ring_tail + 1U) % BSP_UART_RX_RING_CAPACITY);
    }
    *read_count = n;
    unlock_uart(key);
    return BSP_OK;
}

bsp_status_t bsp_uart_write(const uint8_t *src, uint16_t length)
{
    uint32_t key;HAL_StatusTypeDef result;
    if (src == 0 || length == 0U || length > BSP_UART_TX_CAPACITY)
        return BSP_INVALID_ARGUMENT;
    if (huart1.Instance != USART1 || huart1.hdmatx == 0 ||
        huart1.hdmatx->Init.Mode != DMA_NORMAL)
        return BSP_NOT_READY;
    if (!dma_sram_buffer(tx_dma, sizeof tx_dma)) return BSP_NOT_READY;
    key=lock_uart();
    if (fault) {unlock_uart(key);return BSP_IO_ERROR;}
    if (tx_busy || aborting) {unlock_uart(key);return BSP_BUSY;}
    tx_busy = true;
    memcpy(tx_dma, src, length);
    result=HAL_UART_Transmit_DMA(&huart1, tx_dma, length);
    if (result != HAL_OK) {
        tx_busy = false;
        if(result!=HAL_BUSY)fault=true;
        unlock_uart(key);return result==HAL_BUSY?BSP_BUSY:BSP_IO_ERROR;
    }
    unlock_uart(key);
    return BSP_OK;
}

void bsp_uart_get_status(bsp_uart_status_t *status)
{
    uint32_t key;
    if (status == 0) return;
    key=lock_uart();
    status->rx_overflow_bytes = rx_overflow_bytes;
    status->hal_error = hal_error;
    status->rx_active = rx_active;
    status->tx_busy = tx_busy;
    status->fault = fault;
    status->aborting=aborting;
    status->rx_ambiguous_events=rx_ambiguous_events;
    unlock_uart(key);
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size)
{
    if (huart == &huart1) {
        /* IDLE can run before a pending HT/TC callback with an older Size.
         * Sample the live DMA cursor instead of replaying stale event offsets. */
        uint32_t remaining=__HAL_DMA_GET_COUNTER(huart1.hdmarx);
        (void)size;
        if(remaining<=BSP_UART_RX_DMA_CAPACITY)
            capture_rx(remaining==BSP_UART_RX_DMA_CAPACITY?BSP_UART_RX_DMA_CAPACITY:
                       (uint16_t)(BSP_UART_RX_DMA_CAPACITY-remaining));
        else {fault=true;rx_ambiguous_events++;}
        if(notify_task)notify_task();
    }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart1) {tx_busy = false;if(notify_task)notify_task();}
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart1) {
        hal_error = HAL_UART_GetError(huart);
        fault = true;
        rx_active = false;
        /* An RX error does not release an independently active TX DMA buffer. */
        if(notify_task)notify_task();
    }
}

void HAL_UART_AbortCpltCallback(UART_HandleTypeDef *huart)
{
 if(huart!=&huart1)return;
 rx_active=tx_busy=fault=aborting=false;hal_error=0;
 ring_head=ring_tail=dma_position=0;full_captured=false;
 if(notify_task)notify_task();
}
void bsp_uart_rx_dma_irq_check(void)
{
 if(!rx_active||fault)return;
 if(__HAL_DMA_GET_FLAG(huart1.hdmarx,__HAL_DMA_GET_HT_FLAG_INDEX(huart1.hdmarx)) &&
    __HAL_DMA_GET_FLAG(huart1.hdmarx,__HAL_DMA_GET_TC_FLAG_INDEX(huart1.hdmarx))) {
  /* More than one service boundary pending: cannot prove no DMA overwrite. */
  fault=true;rx_ambiguous_events++;rx_overflow_bytes+=BSP_UART_RX_DMA_CAPACITY;
  if(notify_task)notify_task();
 }
}
