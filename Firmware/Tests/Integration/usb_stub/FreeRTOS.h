#ifndef USB_TEST_RTOS_H
#define USB_TEST_RTOS_H
#include <stdint.h>
typedef int BaseType_t;
typedef void *TaskHandle_t;
#define pdFALSE 0
#define pdTRUE 1
#define taskSCHEDULER_RUNNING 2
#define configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY 5U
#define pdMS_TO_TICKS(n) (n)
#define portYIELD_FROM_ISR(n) ((void)(n))
#endif
