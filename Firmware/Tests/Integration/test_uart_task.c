#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "main.h"
#include "FreeRTOS.h"
#include "communication_task.h"
static DMA_HandleTypeDef rx={{DMA_CIRCULAR}},tx={{DMA_NORMAL}};
UART_HandleTypeDef huart1={USART1,&rx,&tx};
uint32_t test_uart_irq_mask=7,test_uart_priority=6,test_ipsr,test_dma_remaining=256,test_dma_flags;
static uint32_t now;static unsigned cursor,scheduler=2,isr_notifications,task_notifications;
static uint8_t *rx_buffer,*tx_buffer;static uint16_t tx_length;
static bool delayed_abort;static communication_task_t comm;
int xTaskGetSchedulerState(void){return (int)scheduler;}
TaskHandle_t xTaskGetCurrentTaskHandle(void){return &comm;}
void vTaskNotifyGiveFromISR(TaskHandle_t task,BaseType_t *wake)
{assert(task&&test_ipsr);isr_notifications++;*wake=pdFALSE;}
BaseType_t xTaskNotifyGive(TaskHandle_t task)
{assert(task&&!test_ipsr);task_notifications++;return pdTRUE;}
void vTaskSuspend(TaskHandle_t task){(void)task;assert(!"unexpected suspend");}
uint32_t ulTaskNotifyTake(BaseType_t clear,uint32_t ticks){(void)clear;(void)ticks;return 1;}
uint32_t bsp_timebase_now_ms(void){return now;}
int HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *h,uint8_t *p,uint16_t n)
{(void)h;assert(n==256);rx_buffer=p;cursor=0;test_dma_remaining=256;return HAL_OK;}
int HAL_UART_Transmit_DMA(UART_HandleTypeDef *h,uint8_t *p,uint16_t n)
{(void)h;tx_buffer=p;tx_length=n;return HAL_OK;}
int HAL_UART_Abort_IT(UART_HandleTypeDef *h)
{if(!delayed_abort)HAL_UART_AbortCpltCallback(h);return HAL_OK;}
uint32_t HAL_UART_GetError(UART_HandleTypeDef *h){(void)h;return 8;}
static void step(uint32_t stamp){now=stamp;communication_uart_step(&comm);}
static size_t wire(uint8_t id,uint8_t seq,uint8_t *out)
{frame_t f={0};size_t n;f.id=id;f.seq=seq;assert(frame_encode(&f,out,136,&n)==FRAME_OK);return n;}
static void packet(const uint8_t *p,size_t n)
{
 size_t i;test_ipsr=1;
 for(i=0;i<n;i++){
  rx_buffer[cursor++]=p[i];if(cursor==256)cursor=0;
  test_dma_remaining=256U-cursor;
  if(cursor==128||cursor==0)HAL_UARTEx_RxEventCallback(&huart1,(uint16_t)(cursor?128:256));
 }
 HAL_UARTEx_RxEventCallback(&huart1,(uint16_t)(cursor?cursor:256));test_ipsr=0;
}
static void complete(void){test_ipsr=1;HAL_UART_TxCpltCallback(&huart1);test_ipsr=0;}
static frame_t output(void)
{frame_t f={0};assert(frame_decode(tx_buffer,tx_length,&f)==FRAME_OK);return f;}
int main(void)
{
 uint8_t bytes[600],saved[136];size_t n,m;frame_t f;command_t c;uint32_t stamp;unsigned i,before;
 shared_data_initialize();assert(bsp_uart_start_rx()==BSP_OK);
 n=wire(COMM_CMD_PING,10,bytes);packet(bytes,n);assert(!isr_notifications&&!task_notifications);
 test_uart_priority=4;assert(!communication_uart_initialize(&comm));test_uart_priority=6;
 assert(communication_uart_initialize(&comm));step(0);step(1);
 f=output();assert(f.id==COMM_MSG_PONG&&f.seq==10);complete();step(2);
 n=wire(COMM_CMD_GET_INFO,11,bytes);packet(bytes,3);step(3);packet(bytes+3,n-3);step(4);step(5);
 f=output();assert(f.id==COMM_MSG_ROBOT_INFO&&f.seq==11);complete();step(6);
 n=wire(COMM_CMD_HEARTBEAT,99,bytes);m=wire(COMM_CMD_PING,12,bytes+n);packet(bytes,n+m);step(7);step(8);
 assert(shared_heartbeat_take(&stamp)&&stamp==7);f=output();assert(f.id==COMM_MSG_PONG&&f.seq==12);
 memcpy(saved,tx_buffer,tx_length);delayed_abort=true;step(108);step(109);
 assert(comm.diagnostics.tx_timeouts==1&&comm.inflight&&shared_stop_take());
 assert(!memcmp(saved,tx_buffer,tx_length));
 before=task_notifications;HAL_UART_AbortCpltCallback(&huart1);assert(task_notifications>before);
 step(110);step(111);f=output();assert(f.id==COMM_MSG_PONG&&f.seq==12);complete();step(112);
 delayed_abort=false;
 n=wire(COMM_CMD_GET_INFO,13,bytes);packet(bytes,n);step(113);step(114);
 test_ipsr=1;HAL_UART_ErrorCallback(&huart1);test_ipsr=0;step(115);
 assert(shared_stop_take()&&comm.valid&&comm.request.seq==13);
 step(116);f=output();assert(f.id==COMM_MSG_ROBOT_INFO&&f.seq==13);complete();step(117);
 packet(bytes,n);step(118);step(119);assert(comm.diagnostics.duplicates==1);complete();step(120);
 n=wire(COMM_CMD_PING,14,bytes);bytes[n-1]^=1;packet(bytes,n);step(121);
 assert(comm.parser.crc_errors==1);bytes[n-1]^=1;packet(bytes,3);step(122);step(222);
 assert(comm.parser.timeouts==1);
 {shared_snapshot_t ready={0};shared_snapshot_publish(&ready);}
 n=wire(COMM_CMD_HOME,14,bytes);packet(bytes,n);step(223);assert(comm.pending&&shared_command_pop(&c));
 memset(bytes,0xAA,sizeof bytes);packet(bytes,sizeof bytes);step(224);
 assert(!comm.pending&&shared_stop_take()&&comm.diagnostics.rx_overflows==1);
 if(comm.inflight){complete();step(225);}
 c.id=COMM_CMD_HOME;for(i=0;i<SHARED_COMMAND_CAPACITY;i++)assert(shared_command_push(&c));
 n=wire(COMM_CMD_HEARTBEAT,70,bytes);m=wire(COMM_CMD_STOP,15,bytes+n);packet(bytes,n+m);step(226);
 assert(shared_heartbeat_take(&stamp)&&stamp==226);
 assert(shared_stop_command_take(&c)&&c.id==COMM_CMD_STOP&&!shared_command_pop(&c));
 scheduler=0;before=task_notifications;HAL_UART_TxCpltCallback(&huart1);assert(task_notifications==before);scheduler=2;
 assert(isr_notifications>0&&test_uart_irq_mask==7);
 puts("UART communication runtime: PASS (startup race, split/coalesced frames, async abort/retry, CRC, timeout, overflow, STOP, heartbeat, task/ISR notify)");
 return 0;
}
