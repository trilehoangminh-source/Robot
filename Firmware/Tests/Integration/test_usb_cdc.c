#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "bsp_usb_cdc.h"
#include "usb_mock.h"
static unsigned notifications;
static void notify(void){notifications++;}
int main(void)
{
 uint8_t packet[64],out[64],data[136];uint16_t n;unsigned i,j;bsp_usb_cdc_status_t s;
 bsp_usb_cdc_initialize();assert(bsp_usb_cdc_write(data,8)==BSP_NOT_READY);
 assert(CDC_Transmit_FS(data,8)==USBD_FAIL); /* Null class must not dereference. */
 bsp_usb_cdc_set_notify(notify);test_usb_configure();
 assert(bsp_usb_cdc_start_rx()==BSP_NOT_READY);test_usb_dtr(true);
 bsp_usb_cdc_get_status(&s);assert(s.state==BSP_USB_READY&&s.port_open&&s.configured);
 for(i=0;i<64;i++)packet[i]=(uint8_t)i;
 for(j=0;j<20;j++){
  test_usb_receive(packet,64);assert(bsp_usb_cdc_read(out,64,&n)==BSP_OK&&n==64);
  assert(memcmp(packet,out,n)==0); /* wrap + copy-before-rearm */
 }
 for(i=0;i<8;i++)test_usb_receive(packet,64);
 bsp_usb_cdc_get_status(&s);assert(s.rx_overflow_bytes==64&&s.fault);
 assert(bsp_usb_cdc_read(out,64,&n)==BSP_IO_ERROR&&n==0);
 assert(bsp_usb_cdc_abort()==BSP_OK);assert(bsp_usb_cdc_read(out,64,&n)==BSP_OK&&n==0);
 test_usb_receive(packet,8);assert(bsp_usb_cdc_read(out,64,&n)==BSP_OK&&n==8);
 for(j=0;j<3;j++){
  uint16_t size=j==0?63:(j==1?64:128);unsigned z=test_zlps;
  memset(data,42,sizeof data);assert(bsp_usb_cdc_write(data,size)==BSP_OK);
  memset(data,17,sizeof data);assert(bsp_usb_cdc_write(data,size)==BSP_BUSY);
  assert(bsp_usb_cdc_abort()==BSP_BUSY);
  for(i=0;i<size;i++)assert(test_usb_tx_buffer()[i]==42);
  test_usb_complete();bsp_usb_cdc_get_status(&s);
  if(size%64==0){assert(s.tx_busy&&test_zlps==z+1);test_usb_complete();}
  bsp_usb_cdc_get_status(&s);assert(!s.tx_busy);
 }
 /* Unexpected middleware BUSY must never overwrite referenced storage. */
 ((USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData)->TxState=1;
 assert(bsp_usb_cdc_write(data,8)==BSP_BUSY);assert(test_usb_tx_buffer()[0]==42);
 ((USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData)->TxState=0;
 test_transmit_result=USBD_BUSY;assert(bsp_usb_cdc_write(data,8)==BSP_BUSY);
 bsp_usb_cdc_get_status(&s);assert(!s.tx_busy&&!s.fault);
 test_transmit_result=USBD_FAIL;assert(bsp_usb_cdc_write(data,8)==BSP_IO_ERROR);
 bsp_usb_cdc_get_status(&s);assert(s.tx_errors==1&&!s.tx_busy&&s.fault);
 test_transmit_result=USBD_OK;assert(bsp_usb_cdc_abort()==BSP_OK);
 assert(bsp_usb_cdc_write(data,8)==BSP_OK);bsp_usb_cdc_on_suspend();
 bsp_usb_cdc_get_status(&s);assert(s.suspended&&s.tx_busy&&s.fault);
 assert(bsp_usb_cdc_abort()==BSP_BUSY);bsp_usb_cdc_on_resume();test_usb_complete();
 assert(bsp_usb_cdc_abort()==BSP_OK);test_usb_dtr(false);
 assert(bsp_usb_cdc_write(data,8)==BSP_NOT_READY);assert(bsp_usb_cdc_abort()==BSP_OK);
 test_usb_dtr(true);assert(bsp_usb_cdc_write(data,8)==BSP_OK);
 test_usb_deinit();bsp_usb_cdc_get_status(&s);assert(!s.tx_busy&&!s.configured&&s.fault);
 assert(bsp_usb_cdc_abort()==BSP_OK);test_usb_configure();test_usb_dtr(true);
 test_prepare_fail=true;test_usb_receive(packet,8);bsp_usb_cdc_get_status(&s);
 assert(s.rx_errors==1&&!s.rx_active&&s.fault);test_prepare_fail=false;
 assert(bsp_usb_cdc_abort()==BSP_OK&&bsp_usb_cdc_start_rx()==BSP_OK);
 bsp_usb_cdc_on_receive(packet,65);bsp_usb_cdc_get_status(&s);assert(s.rx_errors==2&&s.fault);
 assert(test_prepares>20&&notifications>20&&test_irq_enabled);
 puts("BSP USB CDC: PASS (real CDC class, ring, ZLP, TX ownership, lifecycle, rearm)");return 0;
}
