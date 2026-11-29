#include "FreeRTOS.h"
int xTaskGetSchedulerState(void);
TaskHandle_t xTaskGetCurrentTaskHandle(void);
void vTaskNotifyGiveFromISR(TaskHandle_t task,BaseType_t *wake);
BaseType_t xTaskNotifyGive(TaskHandle_t task);
void vTaskSuspend(TaskHandle_t task);
uint32_t ulTaskNotifyTake(BaseType_t clear,uint32_t ticks);
