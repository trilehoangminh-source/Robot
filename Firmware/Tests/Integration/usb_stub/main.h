#ifndef USB_TEST_MAIN_H
#define USB_TEST_MAIN_H
#include <stdint.h>
#include <stddef.h>
#define OTG_FS_IRQn 67
#define UNUSED(x) (void)(x)
typedef struct {uint32_t maxpacket;} test_endpoint_t;
typedef struct {test_endpoint_t IN_ep[16];} PCD_HandleTypeDef;
extern uint32_t test_irq_enabled,test_ipsr,test_irq_priority;
static inline uint32_t NVIC_GetEnableIRQ(int irq){(void)irq;return test_irq_enabled;}
static inline void NVIC_DisableIRQ(int irq){(void)irq;test_irq_enabled=0;}
static inline void NVIC_EnableIRQ(int irq){(void)irq;test_irq_enabled=1;}
static inline uint32_t NVIC_GetPriority(int irq){(void)irq;return test_irq_priority;}
static inline uint32_t __get_IPSR(void){return test_ipsr;}
static inline void __DMB(void){}
static inline void __DSB(void){}
static inline void __ISB(void){}
#endif
