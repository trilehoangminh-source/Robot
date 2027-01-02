/* Real CDC class + generated interface are compiled. Only hardware/RTOS are mocked. */
#include <assert.h>
#include <stdbool.h>
#include <string.h>
#include "usb_mock.h"
#include "usbd_ctlreq.h"
#include "usbd_ioreq.h"
#include "bsp_timebase.h"
USBD_HandleTypeDef hUsbDeviceFS;
static USBD_CDC_HandleTypeDef class_storage;
static PCD_HandleTypeDef pcd;
uint32_t test_irq_enabled=1,test_ipsr,test_irq_priority=6,test_now;
unsigned test_isr_notifications,test_task_notifications,test_prepares,test_zlps;
bool test_prepare_fail;
USBD_StatusTypeDef test_transmit_result=USBD_OK;
int test_scheduler;
static uint32_t received;
void *test_usb_malloc(uint32_t size){assert(size<=sizeof class_storage);return &class_storage;}
void test_usb_free(void *p){assert(p==&class_storage);}
USBD_StatusTypeDef USBD_LL_OpenEP(USBD_HandleTypeDef *d,uint8_t ep,uint8_t type,uint16_t size)
{(void)d;(void)type;pcd.IN_ep[ep&15U].maxpacket=size;return USBD_OK;}
USBD_StatusTypeDef USBD_LL_CloseEP(USBD_HandleTypeDef *d,uint8_t ep){(void)d;(void)ep;return USBD_OK;}
USBD_StatusTypeDef USBD_LL_PrepareReceive(USBD_HandleTypeDef *d,uint8_t ep,uint8_t *p,uint32_t size)
{(void)d;(void)ep;(void)p;assert(size==64);test_prepares++;return test_prepare_fail?USBD_FAIL:USBD_OK;}
USBD_StatusTypeDef USBD_LL_Transmit(USBD_HandleTypeDef *d,uint8_t ep,uint8_t *p,uint32_t size)
{(void)d;(void)ep;(void)p;if(size==0)test_zlps++;return test_transmit_result;}
uint32_t USBD_LL_GetRxDataSize(USBD_HandleTypeDef *d,uint8_t ep){(void)d;(void)ep;return received;}
USBD_StatusTypeDef USBD_CtlSendData(USBD_HandleTypeDef *d,uint8_t *p,uint32_t size)
{(void)d;(void)p;(void)size;return USBD_OK;}
USBD_StatusTypeDef USBD_CtlPrepareRx(USBD_HandleTypeDef *d,uint8_t *p,uint32_t size)
{(void)d;(void)p;(void)size;return USBD_OK;}
void USBD_CtlError(USBD_HandleTypeDef *d,USBD_SetupReqTypedef *r){(void)d;(void)r;assert(false);}
void *USBD_GetEpDesc(uint8_t *p,uint8_t ep){static USBD_EpDescTypeDef desc;(void)p;(void)ep;return &desc;}
void test_usb_configure(void)
{
 memset(&hUsbDeviceFS,0,sizeof hUsbDeviceFS);memset(&class_storage,0,sizeof class_storage);
 hUsbDeviceFS.dev_speed=USBD_SPEED_FULL;hUsbDeviceFS.pData=&pcd;
 assert(USBD_CDC_RegisterInterface(&hUsbDeviceFS,&USBD_Interface_fops_FS)==USBD_OK);
 assert(USBD_CDC.Init(&hUsbDeviceFS,0)==USBD_OK);
 hUsbDeviceFS.dev_state=USBD_STATE_CONFIGURED;
}
void MX_USB_DEVICE_Init(void){test_usb_configure();}
void test_usb_dtr(bool open)
{
 USBD_SetupReqTypedef req={0};req.bmRequest=0x21;req.bRequest=CDC_SET_CONTROL_LINE_STATE;req.wValue=open?1:0;
 assert(USBD_CDC.Setup(&hUsbDeviceFS,&req)==USBD_OK);
}
void test_usb_receive(const uint8_t *p,uint16_t length)
{
 USBD_CDC_HandleTypeDef *c=hUsbDeviceFS.pClassData;assert(c&&length<=64);
 memcpy(c->RxBuffer,p,length);received=length;
 assert(USBD_CDC.DataOut(&hUsbDeviceFS,CDC_OUT_EP&15U)==USBD_OK);
 /* Prove caller must copy before rearm/next transfer reuses the buffer. */
 memset(c->RxBuffer,0xEE,length);
}
void test_usb_complete(void){assert(USBD_CDC.DataIn(&hUsbDeviceFS,CDC_IN_EP&15U)==USBD_OK);}
const uint8_t *test_usb_tx_buffer(void){return class_storage.TxBuffer;}
void test_usb_deinit(void)
{
 assert(USBD_CDC.DeInit(&hUsbDeviceFS,0)==USBD_OK);
 hUsbDeviceFS.dev_state=USBD_STATE_DEFAULT;
}
int xTaskGetSchedulerState(void){return test_scheduler;}
TaskHandle_t xTaskGetCurrentTaskHandle(void){test_scheduler=taskSCHEDULER_RUNNING;return (void *)&test_scheduler;}
void vTaskNotifyGiveFromISR(TaskHandle_t t,BaseType_t *wake)
{assert(t&&test_ipsr&&test_scheduler==taskSCHEDULER_RUNNING);test_isr_notifications++;*wake=pdTRUE;}
BaseType_t xTaskNotifyGive(TaskHandle_t t)
{assert(t&&!test_ipsr&&test_scheduler==taskSCHEDULER_RUNNING);test_task_notifications++;return pdTRUE;}
void vTaskSuspend(TaskHandle_t t){(void)t;assert(false);}
uint32_t ulTaskNotifyTake(BaseType_t clear,uint32_t ticks){(void)clear;(void)ticks;assert(false);return 0;}
uint32_t bsp_timebase_now_ms(void){return test_now;}
