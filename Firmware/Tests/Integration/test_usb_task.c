#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "communication_task.h"
#include "usb_mock.h"
static communication_task_t comm;
static void step(uint32_t now){test_now=now;communication_usb_step(&comm);}
static size_t wire(uint8_t id,uint8_t seq,uint8_t *out)
{frame_t f={0};size_t n;f.id=id;f.seq=seq;assert(frame_encode(&f,out,136,&n)==FRAME_OK);return n;}
static void packet(const uint8_t *p,size_t n){assert(n<=64);test_ipsr=1;test_usb_receive(p,(uint16_t)n);test_ipsr=0;}
static void complete(void){test_ipsr=1;test_usb_complete();test_ipsr=0;}
static frame_t tx(void)
{frame_t f={0};USBD_CDC_HandleTypeDef *c=hUsbDeviceFS.pClassData;assert(c&&frame_decode(c->TxBuffer,c->TxLength,&f)==FRAME_OK);return f;}
int main(void)
{
 uint8_t bytes[272],saved[136];size_t n,m;frame_t f;command_t c;uint32_t stamp;unsigned before;
 shared_data_initialize();bsp_usb_cdc_initialize();
 /* Real generated callbacks before any task handle or running scheduler. */
 test_usb_configure();test_usb_dtr(true);n=wire(COMM_CMD_PING,10,bytes);packet(bytes,n);
 assert(test_isr_notifications==0&&test_task_notifications==0);
 test_irq_priority=4;assert(!communication_usb_initialize(&comm));test_irq_priority=6;
 assert(communication_usb_initialize(&comm));step(0);assert(comm.hn==1);step(1);
 before=test_task_notifications;test_scheduler=0;bsp_usb_cdc_on_resume();
 assert(test_task_notifications==before);test_scheduler=taskSCHEDULER_RUNNING;
 f=tx();assert(f.id==COMM_MSG_PONG&&f.seq==10);memcpy(saved,test_usb_tx_buffer(),8);
 n=wire(COMM_CMD_GET_INFO,11,bytes);packet(bytes,3);step(2);packet(bytes+3,n-3);step(3);
 assert(comm.inflight&&!memcmp(saved,test_usb_tx_buffer(),8));complete();step(4);
 f=tx();assert(f.id==COMM_MSG_ROBOT_INFO&&f.seq==11);complete();step(5);
 /* Two complete protocol frames in one USB OUT packet. */
 n=wire(COMM_CMD_HEARTBEAT,99,bytes);m=wire(COMM_CMD_PING,12,bytes+n);packet(bytes,n+m);step(6);
 assert(shared_heartbeat_take(&stamp)&&stamp==6);step(7);f=tx();assert(f.id==COMM_MSG_PONG&&f.seq==12);
 /* TX timeout does not lie about cancellation or reuse the referenced buffer. */
 memcpy(saved,test_usb_tx_buffer(),8);step(107);step(108);
 assert(comm.diagnostics.tx_timeouts==1&&comm.inflight&&shared_stop_take());
 assert(!memcmp(saved,test_usb_tx_buffer(),8));complete();step(109);
 /* Reset while TX busy; sequence cache survives, retry returns cached response. */
 n=wire(COMM_CMD_GET_INFO,13,bytes);packet(bytes,n);step(110);step(111);assert(comm.inflight);
 test_ipsr=1;test_usb_deinit();test_ipsr=0;step(112);assert(shared_stop_take()&&comm.valid&&comm.request.seq==13);
 assert(comm.diagnostics.tx_not_ready>0);
 test_usb_configure();test_usb_dtr(true);step(113);f=tx();assert(f.id==COMM_MSG_ROBOT_INFO&&f.seq==13);
 complete();step(114);packet(bytes,n);step(115);step(116);
 assert(comm.diagnostics.duplicates==1);f=tx();assert(f.id==COMM_MSG_ROBOT_INFO&&f.seq==13);
 complete();step(117);
 /* CRC failure and parser timeout through actual CDC -> ring -> task. */
 n=wire(COMM_CMD_PING,14,bytes);bytes[n-1]^=1;packet(bytes,n);step(118);
 assert(comm.parser.crc_errors==1&&comm.request.seq==13);bytes[n-1]^=1;
 packet(bytes,3);step(119);step(219);assert(comm.parser.timeouts==1);
 /* Transport overflow cancels pending command through the existing STOP path. */
 {shared_snapshot_t ready={0};shared_snapshot_publish(&ready);}
 n=wire(COMM_CMD_HOME,14,bytes);packet(bytes,n);step(220);assert(comm.pending&&shared_command_pop(&c));
 memset(bytes,0xAA,64);for(before=0;before<8;before++)packet(bytes,64);
 step(221);assert(!comm.pending&&shared_stop_take()&&comm.diagnostics.rx_overflows==1);
 if(comm.inflight){complete();step(222);}
 /* STOP/heartbeat keep their priority with normal command queue full. */
 c.id=COMM_CMD_HOME;for(before=0;before<SHARED_COMMAND_CAPACITY;before++)assert(shared_command_push(&c));
 n=wire(COMM_CMD_HEARTBEAT,70,bytes);m=wire(COMM_CMD_STOP,15,bytes+n);packet(bytes,n+m);step(223);
 assert(shared_heartbeat_take(&stamp)&&stamp==223);
 assert(shared_stop_command_take(&c)&&c.id==COMM_CMD_STOP&&c.seq==15&&!shared_command_pop(&c));
 /* DTR close in task context uses normal notification, not FromISR. */
 before=test_task_notifications;test_usb_dtr(false);assert(test_task_notifications>before);
 assert(test_isr_notifications>0&&test_irq_enabled);
 puts("USB communication runtime: PASS (startup, split/coalesced frames, watchdog, reset/retry, STOP, notifications)");
 return 0;
}
