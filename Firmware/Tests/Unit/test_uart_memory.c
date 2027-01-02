#include "bsp_uart_memory.h"
#include <assert.h>
#include <stdio.h>
int main(void)
{
 assert(bsp_uart_bench_dma_address(0x20000000U,256));
 assert(bsp_uart_bench_dma_address(0x2001bfffU,1));
 assert(bsp_uart_bench_dma_address(0x2001c000U,256));
 assert(bsp_uart_bench_dma_address(0x2001c480U,256)); /* failing J1B11 placement */
 assert(bsp_uart_bench_dma_address(0x2001ffffU,1));
 assert(!bsp_uart_bench_dma_address(0x2001ffffU,2));
 assert(!bsp_uart_bench_dma_address(0x20020000U,1));
 assert(!bsp_uart_bench_dma_address(0x10000000U,256));
 assert(!bsp_uart_bench_dma_address(0x08000000U,256));
 assert(!bsp_uart_bench_dma_address(0x40000000U,256));
 assert(!bsp_uart_bench_dma_address(UINTPTR_MAX-1U,256));
 assert(!bsp_uart_bench_dma_address(0x20000000U,UINT32_MAX));
 assert(!bsp_uart_bench_dma_address(0x20000000U,0));
 puts("UART bench DMA address: PASS (SRAM1/2, actual J1B11 address, CCM/Flash/peripheral/end/overflow rejection)");return 0;
}
