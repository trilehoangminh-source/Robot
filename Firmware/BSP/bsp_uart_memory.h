#ifndef BSP_UART_MEMORY_H
#define BSP_UART_MEMORY_H
#include <stdbool.h>
#include <stdint.h>
/* F407 SRAM1 112 KiB + SRAM2 16 KiB. Neither CCM nor peripheral/Flash
 * addresses are DMA buffers. Subtraction avoids address+length overflow.
 * Bench-only until an explicitly authorized production change. */
static inline bool bsp_uart_bench_dma_address(uintptr_t start,uint32_t length)
{
 return length>0U && start>=0x20000000UL && start<0x20020000UL &&
        length<=0x20020000UL-start;
}
#endif
