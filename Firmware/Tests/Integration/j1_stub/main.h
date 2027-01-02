#ifndef J1_TEST_MAIN_H
#define J1_TEST_MAIN_H
#include <stdint.h>
#include <stddef.h>
#define GPIOB 1U
#define GPIO_PIN_7 128U
#define GPIO_PIN_SET 1U
unsigned HAL_GPIO_ReadPin(unsigned port,unsigned pin);
#define TIM6_DAC_IRQn 54
typedef struct {uint32_t DEMCR;} test_debug_t;
typedef struct {uint32_t CTRL,CYCCNT;} test_dwt_t;
extern test_debug_t test_debug;
extern test_dwt_t test_dwt;
#define CoreDebug (&test_debug)
#define DWT (&test_dwt)
#define CoreDebug_DEMCR_TRCENA_Msk 1U
#define DWT_CTRL_CYCCNTENA_Msk 1U
#define SystemCoreClock 168000000U
static inline uint32_t NVIC_GetPriority(int irq){(void)irq;return 5U;}
#endif
