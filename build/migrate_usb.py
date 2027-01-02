from pathlib import Path
import re,json
def edit(name, f):
 p=Path(name); old=p.read_text(encoding='utf-8-sig'); new=f(old)
 if old!=new:p.write_text(new,encoding='utf-8',newline='\n')
edit('Firmware/Config/hardware_config.h',lambda s: re.sub(r'^(#define[^\n]+?)\s+#([^\n]+)$',r'\1 /* \2 */',s,flags=re.M).replace(s[s.index('#define HW_UART_INSTANCE'):s.index('#define HW_FREERTOS_HEAP_BYTES')],'''#define HW_USB_CLOCK_HZ 48000000U
#define HW_USB_DM_PORT 'A'
#define HW_USB_DM_PIN 11U
#define HW_USB_DP_PORT 'A'
#define HW_USB_DP_PIN 12U
#define HW_USB_VBUS_SENSING_ENABLED 0U
''').replace('#define HW_UART_IRQ_PRIORITY 6U\n#define HW_UART_DMA_IRQ_PRIORITY 6U','#define HW_USB_IRQ_PRIORITY 6U'))
edit('Firmware/Config/communication_config.h',lambda s:s.replace('#define COMM_UART_BAUD 115200U','/* CDC line coding only; USB FS bus runs at 12 Mbps. */\n#define COMM_USB_LINE_CODING_BAUD 115200U').replace('/* Design timing from context; not measured under target load. */','/* Preserve baseline timing; USB CDC timing still needs hardware validation. */'))
edit('Firmware/Tasks/communication_task.h',lambda s:s.replace('bsp_uart.h','bsp_usb_cdc.h').replace('BSP DMA storage; abort must synchronously\n * stop DMA before returning OK. No heap and no UART waits in Control Task.','BSP static storage; abort returns BUSY while\n * USB owns TX storage. No heap or USB waits in Control Task.').replace('uart_errors','transport_errors').replace('bool uart_error','bool transport_error').replace('active_valid;','active_valid,tx_timed_out;').replace('void communication_task_run', '''#if !defined(TASKS_HOST_TEST) || defined(TASKS_USB_RUNTIME_TEST)
bool communication_usb_initialize(communication_task_t *task);
void communication_usb_step(communication_task_t *task);
#endif
void communication_task_run'''))
def task(s):
 s=s.replace('uart_errors','transport_errors')
 s=s.replace('if(t->inflight){if(busy){if((uint32_t)(now-t->tx_started)>=COMM_ACK_TIMEOUT_MS){t->diagnostics.tx_timeouts++;', 'if(t->inflight){if(busy){if((uint32_t)(now-t->tx_started)>=COMM_ACK_TIMEOUT_MS){if(!t->tx_timed_out){t->diagnostics.tx_timeouts++;t->tx_timed_out=true;shared_stop_request();}')
 s=s.replace('t->inflight=true;t->tx_started=now','t->inflight=true;t->tx_timed_out=false;t->tx_started=now')
 s=s[:s.index('#ifndef TASKS_HOST_TEST')]+'''#if !defined(TASKS_HOST_TEST) || defined(TASKS_USB_RUNTIME_TEST)
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "bsp_timebase.h"
#include "usb_device.h"
static TaskHandle_t comm_handle;
static uint32_t last_overflow;
static void usb_notify(void)
{
 BaseType_t wake=pdFALSE;
 /* Init/reset/deinit can also arrive from task context or before scheduler. */
 if(!comm_handle||xTaskGetSchedulerState()!=taskSCHEDULER_RUNNING)return;
 if(__get_IPSR()!=0U){vTaskNotifyGiveFromISR(comm_handle,&wake);portYIELD_FROM_ISR(wake);}
 else (void)xTaskNotifyGive(comm_handle);
}
bool communication_usb_initialize(communication_task_t *state)
{
 const communication_io_t io={bsp_usb_cdc_write,bsp_usb_cdc_abort,bsp_usb_cdc_start_rx};
 if(NVIC_GetPriority(OTG_FS_IRQn)<configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY)return false;
 if(!communication_initialize(state,&io))return false;
 comm_handle=xTaskGetCurrentTaskHandle();last_overflow=0;
 bsp_usb_cdc_set_notify(usb_notify);
 return true;
}
void communication_usb_step(communication_task_t *state)
{
 uint8_t chunk[64];bsp_usb_cdc_status_t status;unsigned budget=COMM_RX_BUDGET;uint16_t n;
 bsp_usb_cdc_get_status(&status);
 if(!status.rx_active&&!status.fault)(void)bsp_usb_cdc_start_rx();
 communication_poll(state,bsp_timebase_now_ms(),status.tx_busy,status.fault,status.rx_overflow_bytes!=last_overflow);
 last_overflow=status.rx_overflow_bytes;
 while(budget){if(bsp_usb_cdc_read(chunk,sizeof chunk,&n)!=BSP_OK||!n)break;
  (void)communication_feed(state,chunk,n,bsp_timebase_now_ms());budget-=n;}
}
void communication_task_run(void *argument)
{
 static communication_task_t state;(void)argument;
 /* USB init moved out of Control Task. Attach notification before enumeration. */
 bsp_usb_cdc_initialize();
 /* IRQ priority is configured inside MX_USB_DEVICE_Init; check after init too. */
 comm_handle=NULL;
 MX_USB_DEVICE_Init();
 if(!communication_usb_initialize(&state)){vTaskSuspend(NULL);return;}
 for(;;){communication_usb_step(&state);(void)ulTaskNotifyTake(pdTRUE,pdMS_TO_TICKS(1));}
}
#endif
'''
 return s
edit('Firmware/Tasks/communication_task.c',task)
edit('Firmware/Core/Src/main.c',lambda s:s.replace('  /* init code for USB_DEVICE */\n  MX_USB_DEVICE_Init();\n',''))
def cdc(s):
 s=s.replace('/* USER CODE BEGIN INCLUDE */','/* USER CODE BEGIN INCLUDE */\n#include "bsp_usb_cdc.h"\n#include <string.h>')
 s=s.replace('/* USER CODE BEGIN PRIVATE_VARIABLES */','/* USER CODE BEGIN PRIVATE_VARIABLES */\nstatic uint8_t line_coding[7]={0x00,0xC2,0x01,0x00,0x00,0x00,0x08};')
 s=s.replace('  return (USBD_OK);\n  /* USER CODE END 3 */','  bsp_usb_cdc_on_configure();\n  return (USBD_OK);\n  /* USER CODE END 3 */')
 s=s.replace('/* USER CODE BEGIN 4 */','/* USER CODE BEGIN 4 */\n  bsp_usb_cdc_on_deinit();')
 s=s.replace('case CDC_SET_LINE_CODING:\n','case CDC_SET_LINE_CODING:\n      if(length!=sizeof line_coding)return USBD_FAIL;\n      memcpy(line_coding,pbuf,sizeof line_coding);\n')
 s=s.replace('case CDC_GET_LINE_CODING:\n','case CDC_GET_LINE_CODING:\n      if(length!=sizeof line_coding)return USBD_FAIL;\n      memcpy(pbuf,line_coding,sizeof line_coding);\n')
 s=s.replace('case CDC_SET_CONTROL_LINE_STATE:\n','case CDC_SET_CONTROL_LINE_STATE:\n      /* This middleware passes the SETUP request for zero-length controls. */\n      bsp_usb_cdc_on_control_line(((USBD_SetupReqTypedef *)pbuf)->wValue);\n')
 s=s.replace('  USBD_CDC_SetRxBuffer(&hUsbDeviceFS, &Buf[0]);\n  USBD_CDC_ReceivePacket(&hUsbDeviceFS);','  bsp_usb_cdc_on_receive(Buf,*Len);\n  if(USBD_CDC_SetRxBuffer(&hUsbDeviceFS,Buf)!=USBD_OK ||\n     USBD_CDC_ReceivePacket(&hUsbDeviceFS)!=USBD_OK){\n    bsp_usb_cdc_on_rx_error();\n    return USBD_FAIL;\n  }')
 s=s.replace('  if (hcdc->TxState != 0){','  if(hUsbDeviceFS.dev_state!=USBD_STATE_CONFIGURED || hcdc==NULL)return USBD_FAIL;\n  if (hcdc->TxState != 0){')
 s=s.replace('  UNUSED(Buf);\n  UNUSED(Len);','  bsp_usb_cdc_on_transmit_complete(Buf);\n  UNUSED(Len);')
 return s
edit('Firmware/USB_DEVICE/App/usbd_cdc_if.c',cdc)
def conf(s):
 s=s.replace('/* USER CODE BEGIN Includes */','/* USER CODE BEGIN Includes */\n#include "bsp_usb_cdc.h"')
 s=s.replace('/* USER CODE BEGIN 2 */','/* USER CODE BEGIN 2 */\n  bsp_usb_cdc_on_suspend();')
 s=s.replace('/* USER CODE BEGIN 3 */','/* USER CODE BEGIN 3 */\n  bsp_usb_cdc_on_resume();')
 return s
edit('Firmware/USB_DEVICE/Target/usbd_conf.c',conf)
edit('Firmware/MDK-ARM/Firmware.uvprojx',lambda s:s.replace('bsp_uart.c','bsp_usb_cdc.c'))
def vscode(s):
 d=json.loads(s);c=d['configurations'][0]
 for p in ['USB_DEVICE/App','USB_DEVICE/Target','Middlewares/ST/STM32_USB_Device_Library/Core/Inc','Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc']:
  c['includePath'].append('${workspaceFolder}/Firmware/'+p);c['browse']['path'].append('${workspaceFolder}/Firmware/'+p+'/*')
 return json.dumps(d,indent=4)+'\n'
edit('.vscode/c_cpp_properties.json',vscode)
edit('.vscode/tasks.json',lambda s:s.replace("'-b'","'-r'").replace('-Wait -PassThru','-WindowStyle Hidden -Wait -PassThru'))
for p in ['Firmware/Tests/Unit/test_communication_task.c','Firmware/Tests/Integration/test_task_pipeline.c']:
 edit(p,lambda s:s.replace('uart_errors','transport_errors').replace('UART traffic','USB traffic'))
