#ifndef UART_TEST_MAIN_H
#define UART_TEST_MAIN_H
#include <stdint.h>
#define USART1 ((void *)1)
#define DMA_CIRCULAR 1U
#define DMA_NORMAL 0U
#define HAL_OK 0
#define HAL_ERROR 1
#define HAL_BUSY 2
typedef int HAL_StatusTypeDef;
#define USART1_IRQn 0
#define DMA2_Stream2_IRQn 1
#define DMA2_Stream7_IRQn 2
extern uint32_t test_uart_irq_mask,test_uart_priority,test_ipsr;
static inline uint32_t NVIC_GetEnableIRQ(int irq){return (test_uart_irq_mask>>(unsigned)irq)&1U;}
static inline void NVIC_DisableIRQ(int irq){test_uart_irq_mask&=~(1U<<(unsigned)irq);}
static inline void NVIC_EnableIRQ(int irq){test_uart_irq_mask|=1U<<(unsigned)irq;}
static inline uint32_t NVIC_GetPriority(int irq){(void)irq;return test_uart_priority;}
static inline uint32_t __get_IPSR(void){return test_ipsr;}
static inline void __DMB(void){}
static inline void __DSB(void){}
static inline void __ISB(void){}
extern uint32_t test_dma_remaining,test_dma_flags;
#define __HAL_DMA_GET_COUNTER(h) ((void)(h),test_dma_remaining)
#define __HAL_DMA_GET_HT_FLAG_INDEX(h) ((void)(h),1U)
#define __HAL_DMA_GET_TC_FLAG_INDEX(h) ((void)(h),2U)
#define __HAL_DMA_GET_FLAG(h,f) ((void)(h),test_dma_flags&(f))
typedef struct {struct {unsigned Mode;} Init;} DMA_HandleTypeDef;
typedef struct {void *Instance;DMA_HandleTypeDef *hdmarx,*hdmatx;} UART_HandleTypeDef;
int HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *,uint8_t *,uint16_t);
int HAL_UART_Transmit_DMA(UART_HandleTypeDef *,uint8_t *,uint16_t);
int HAL_UART_Abort_IT(UART_HandleTypeDef *);
void HAL_UART_AbortCpltCallback(UART_HandleTypeDef *);
uint32_t HAL_UART_GetError(UART_HandleTypeDef *);
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *,uint16_t);
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *);
void HAL_UART_ErrorCallback(UART_HandleTypeDef *);
#endif
