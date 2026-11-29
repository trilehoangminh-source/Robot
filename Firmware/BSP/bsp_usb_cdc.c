#include "bsp_usb_cdc.h"
#include "main.h"
#include "usbd_cdc_if.h"
#include <string.h>
extern USBD_HandleTypeDef hUsbDeviceFS;
static bsp_usb_cdc_status_t state;
static void (*notify_task)(void);
static uint16_t head, tail;
static bool rx_poisoned;
static uint8_t rx_ring[BSP_USB_CDC_RX_RING_CAPACITY];
/* USB FIFO writes round up to words; full static storage covers the padding. */
static uint32_t tx_words[BSP_USB_CDC_TX_CAPACITY / 4U];
/* Mask only USB IRQ, preserving TIM6/Control preemption. All shared state is
 * protected with barriers; volatile is not the synchronization mechanism.
 * Single task consumer/writer, USB callbacks sole producer. */
static uint32_t lock_usb(void)
{
    uint32_t enabled = NVIC_GetEnableIRQ(OTG_FS_IRQn);
    NVIC_DisableIRQ(OTG_FS_IRQn); __DSB(); __ISB();
    return enabled;
}
static void unlock_usb(uint32_t enabled)
{
    __DMB(); if (enabled) NVIC_EnableIRQ(OTG_FS_IRQn);
}
static void notify(void) { if (notify_task) notify_task(); }
static bool ready(void)
{
    return state.configured && !state.suspended && state.port_open &&
           hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED && hUsbDeviceFS.pClassData != NULL;
}
void bsp_usb_cdc_initialize(void)
{
    uint32_t key=lock_usb();
    memset(&state,0,sizeof state); head=tail=0; rx_poisoned=false; notify_task=NULL;
    unlock_usb(key);
}
void bsp_usb_cdc_set_notify(void (*callback)(void))
{
    uint32_t key=lock_usb(); notify_task=callback; unlock_usb(key);
}
void bsp_usb_cdc_on_configure(void)
{
    uint32_t key=lock_usb();
    state.configured=true; state.suspended=false; state.port_open=false;
    state.rx_active=true; state.tx_busy=false; head=tail=0;
    state.configurations++; unlock_usb(key); notify();
}
void bsp_usb_cdc_on_deinit(void)
{
    uint32_t key=lock_usb();
    /* CDC DeInit calls this AFTER closing endpoints, including during reset. */
    state.configured=false; state.port_open=false; state.suspended=false;
    state.rx_active=false; state.tx_busy=false; state.fault=true;
    head=tail=0; state.deinitializations++; state.link_events++;
    unlock_usb(key); notify();
}
void bsp_usb_cdc_on_suspend(void)
{
    uint32_t key=lock_usb();
    state.suspended=true; state.suspends++; state.link_events++; state.fault=true;
    /* Suspend is NOT completion: the stack can still reference tx_words. */
    head=tail=0; unlock_usb(key); notify();
}
void bsp_usb_cdc_on_resume(void)
{
    uint32_t key=lock_usb(); state.suspended=false; state.resumes++;
    unlock_usb(key); notify();
}
void bsp_usb_cdc_on_control_line(uint16_t value)
{
    uint32_t key=lock_usb(); bool open=(value&1U)!=0U;
    if(state.port_open&&!open) {
        state.port_closes++; state.link_events++; state.fault=true; head=tail=0;
    }
    state.port_open=open; unlock_usb(key); notify();
}
void bsp_usb_cdc_on_receive(const uint8_t *src,uint32_t length)
{
    uint32_t key=lock_usb(); uint32_t i;
    if(!src||length>BSP_USB_CDC_PACKET_SIZE) {
        state.rx_errors++; state.fault=true; rx_poisoned=true;
    } else if(state.configured&&!state.suspended&&state.port_open) {
        uint16_t free_bytes=(uint16_t)((tail+BSP_USB_CDC_RX_RING_CAPACITY-head-1U)%BSP_USB_CDC_RX_RING_CAPACITY);
        /* Drop the whole packet on overflow; quarantine until task flushes the
         * damaged stream. Never join a surviving prefix to post-loss bytes. */
        if(rx_poisoned||length>free_bytes) {
            state.rx_overflow_bytes+=length; rx_poisoned=true; state.fault=true;
        } else for(i=0;i<length;i++) {
            rx_ring[head]=src[i]; head=(uint16_t)((head+1U)%BSP_USB_CDC_RX_RING_CAPACITY);
        }
    }
    unlock_usb(key); notify();
}
void bsp_usb_cdc_on_rx_error(void)
{
    uint32_t key=lock_usb(); state.rx_errors++; state.rx_active=false; state.fault=true;
    unlock_usb(key); notify();
}
void bsp_usb_cdc_on_transmit_complete(const uint8_t *buffer)
{
    uint32_t key=lock_usb();
    if(state.tx_busy&&buffer==(const uint8_t *)tx_words) {
        state.tx_busy=false; state.tx_completed++;
    }
    unlock_usb(key); notify();
}
bsp_status_t bsp_usb_cdc_start_rx(void)
{
    uint32_t key=lock_usb(); bsp_status_t result=BSP_OK;
    if(!ready()) result=BSP_NOT_READY;
    else if(!state.rx_active) {
        if(bsp_usb_cdc_rearm()!=USBD_OK) {
            state.rx_errors++; state.fault=true; result=BSP_IO_ERROR;
        } else state.rx_active=true;
    }
    unlock_usb(key); return result;
}
uint8_t bsp_usb_cdc_rearm(void)
{
    USBD_CDC_HandleTypeDef *cdc=(USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
    if(!cdc||!cdc->RxBuffer)return (uint8_t)USBD_FAIL;
    return (uint8_t)USBD_LL_PrepareReceive(&hUsbDeviceFS,CDC_OUT_EP,cdc->RxBuffer,CDC_DATA_FS_OUT_PACKET_SIZE);
}
bsp_status_t bsp_usb_cdc_abort(void)
{
    uint32_t key=lock_usb();
    if(state.tx_busy) { unlock_usb(key); return BSP_BUSY; }
    head=tail=0; rx_poisoned=false; state.fault=false;
    unlock_usb(key); return BSP_OK;
}
bsp_status_t bsp_usb_cdc_read(uint8_t *dst,uint16_t capacity,uint16_t *count)
{
    uint32_t key; uint16_t n=0;
    if(!dst||!count||!capacity) return BSP_INVALID_ARGUMENT;
    *count=0;
    /* At most one endpoint packet per critical section. */
    if(capacity>BSP_USB_CDC_PACKET_SIZE) capacity=BSP_USB_CDC_PACKET_SIZE;
    key=lock_usb();
    if(state.fault) { unlock_usb(key); return BSP_IO_ERROR; }
    while(n<capacity&&tail!=head) {
        dst[n++]=rx_ring[tail]; tail=(uint16_t)((tail+1U)%BSP_USB_CDC_RX_RING_CAPACITY);
    }
    *count=n; unlock_usb(key); return BSP_OK;
}
bsp_status_t bsp_usb_cdc_write(const uint8_t *src,uint16_t length)
{
    uint32_t key; uint8_t result;
    if(!src||!length||length>BSP_USB_CDC_TX_CAPACITY) return BSP_INVALID_ARGUMENT;
    key=lock_usb();
    if(state.tx_busy) { unlock_usb(key); return BSP_BUSY; }
    if(!ready()) { unlock_usb(key); return BSP_NOT_READY; }
    if(state.fault) { unlock_usb(key); return BSP_IO_ERROR; }
    /* Check middleware ownership BEFORE copying, even for an unexpected BUSY. */
    if(((USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData)->TxState) {
        unlock_usb(key); return BSP_BUSY;
    }
    memcpy(tx_words,src,length); state.tx_busy=true;
    result=CDC_Transmit_FS((uint8_t *)tx_words,length);
    if(result!=USBD_OK) {
        state.tx_busy=false;
        if(result!=USBD_BUSY) { state.tx_errors++; state.fault=true; }
    }
    unlock_usb(key);
    return result==USBD_OK?BSP_OK:(result==USBD_BUSY?BSP_BUSY:BSP_IO_ERROR);
}
void bsp_usb_cdc_get_status(bsp_usb_cdc_status_t *status)
{
    uint32_t key;
    if(!status) return;
    key=lock_usb(); *status=state;
    status->state=state.fault?BSP_USB_ERROR:(!ready()?BSP_USB_OFFLINE:(state.tx_busy?BSP_USB_BUSY:BSP_USB_READY));
    unlock_usb(key);
}
