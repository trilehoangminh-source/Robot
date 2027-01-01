#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "main.h"
#include "bsp_uart.h"
static DMA_HandleTypeDef rx={{DMA_CIRCULAR}},tx={{DMA_NORMAL}};
UART_HandleTypeDef huart1={USART1,&rx,&tx};
uint32_t test_uart_irq_mask=7,test_uart_priority=6,test_ipsr,test_dma_remaining=256,test_dma_flags;
static uint8_t *receive_buffer,*transmit_buffer;static unsigned notifications;
static bool delayed_abort;static int tx_result=HAL_OK,rx_result=HAL_OK;
int HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *h,uint8_t *p,uint16_t n)
{(void)h;assert(n==256);receive_buffer=p;test_dma_remaining=256;return rx_result;}
int HAL_UART_Transmit_DMA(UART_HandleTypeDef *h,uint8_t *p,uint16_t n)
{(void)h;(void)n;transmit_buffer=p;return tx_result;}
int HAL_UART_Abort_IT(UART_HandleTypeDef *h)
{if(!delayed_abort)HAL_UART_AbortCpltCallback(h);return HAL_OK;}
uint32_t HAL_UART_GetError(UART_HandleTypeDef *h){(void)h;return 8;}
static void notify(void){notifications++;}
static void event(uint16_t actual,uint16_t stale)
{test_dma_remaining=actual==256?256U:256U-actual;HAL_UARTEx_RxEventCallback(&huart1,stale);}
int main(void)
{
 uint8_t out[512],data[20];uint16_t n;unsigned i;bsp_uart_status_t s;
 bsp_uart_set_notify(notify);assert(bsp_uart_start_rx()==BSP_OK);
 for(i=0;i<256;i++)receive_buffer[i]=(uint8_t)i;
 event(128,128);event(256,256);event(256,256);
 assert(bsp_uart_read(out,512,&n)==BSP_OK&&n==256);
 for(i=0;i<n;i++)assert(out[i]==(uint8_t)i);
 event(20,20);event(20,128); /* Late HT after newer IDLE must not duplicate. */
 assert(bsp_uart_read(out,512,&n)==BSP_OK&&n==20);
 event(128,128);event(256,256);event(128,128);event(256,256);event(128,128);
 bsp_uart_get_status(&s);assert(s.rx_overflow_bytes>0&&s.fault);
 assert(bsp_uart_read(out,512,&n)==BSP_IO_ERROR&&n==0);
 assert(bsp_uart_abort()==BSP_OK&&bsp_uart_start_rx()==BSP_OK);
 memset(data,42,sizeof data);assert(bsp_uart_write(data,sizeof data)==BSP_OK);
 memset(data,17,sizeof data);assert(bsp_uart_write(data,sizeof data)==BSP_BUSY);
 for(i=0;i<sizeof data;i++)assert(transmit_buffer[i]==42);
 HAL_UART_ErrorCallback(&huart1);bsp_uart_get_status(&s);
 assert(s.fault&&s.hal_error==8&&s.tx_busy); /* RX error retains live TX. */
 delayed_abort=true;assert(bsp_uart_abort()==BSP_BUSY);
 assert(bsp_uart_write(data,sizeof data)!=BSP_OK);
 for(i=0;i<sizeof data;i++)assert(transmit_buffer[i]==42);
 assert(bsp_uart_abort()==BSP_BUSY);HAL_UART_AbortCpltCallback(&huart1);
 assert(bsp_uart_abort()==BSP_OK&&bsp_uart_start_rx()==BSP_OK);
 tx_result=HAL_BUSY;assert(bsp_uart_write(data,sizeof data)==BSP_BUSY);
 tx_result=HAL_OK;assert(bsp_uart_write(data,sizeof data)==BSP_OK);
 HAL_UART_TxCpltCallback(&huart1);bsp_uart_get_status(&s);assert(!s.tx_busy);
 test_dma_flags=3;bsp_uart_rx_dma_irq_check();bsp_uart_get_status(&s);
 assert(s.fault&&s.rx_ambiguous_events==1);test_dma_flags=0;
 delayed_abort=false;assert(bsp_uart_abort()==BSP_OK);
 rx_result=HAL_ERROR;assert(bsp_uart_start_rx()==BSP_IO_ERROR);
 assert(bsp_uart_abort()==BSP_OK);rx_result=HAL_OK;assert(bsp_uart_start_rx()==BSP_OK);
 assert(test_uart_irq_mask==7&&notifications>0);
 puts("BSP UART DMA: PASS (HT/TC/IDLE cursor, wrap, quarantine, ambiguous flags, TX ownership, async abort, HAL BUSY/errors)");
 return 0;
}
