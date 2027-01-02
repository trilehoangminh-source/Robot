#ifndef BSP_USB_CDC_H
#define BSP_USB_CDC_H
#include <stdbool.h>
#include <stdint.h>
#include "bsp_status.h"
#define BSP_USB_CDC_RX_RING_CAPACITY 512U
#define BSP_USB_CDC_TX_CAPACITY 256U
#define BSP_USB_CDC_PACKET_SIZE 64U
typedef enum { BSP_USB_OFFLINE, BSP_USB_READY, BSP_USB_BUSY, BSP_USB_ERROR } bsp_usb_state_t;
typedef struct {
    uint32_t rx_overflow_bytes, rx_errors, tx_errors, link_events;
    uint32_t configurations, deinitializations, suspends, resumes, port_closes, tx_completed;
    bool configured, suspended, port_open, rx_active, tx_busy, fault;
    bsp_usb_state_t state;
} bsp_usb_cdc_status_t;
/* Initialize once BEFORE MX_USB_DEVICE_Init; never resets the protocol cache. */
void bsp_usb_cdc_initialize(void);
/* Callback may run in IRQ or task context; notification adapter must check both. */
void bsp_usb_cdc_set_notify(void (*notify)(void));
bsp_status_t bsp_usb_cdc_start_rx(void);
/* Non-blocking: returns BUSY until the stack releases TX. Does not pretend to
 * cancel a live USB transfer. Flushes RX/fault only after TX is quiescent. */
bsp_status_t bsp_usb_cdc_abort(void);
bsp_status_t bsp_usb_cdc_read(uint8_t *dst, uint16_t capacity, uint16_t *count);
/* Comm Task is sole writer; internal static copy survives through final ZLP. */
bsp_status_t bsp_usb_cdc_write(const uint8_t *src, uint16_t length);
void bsp_usb_cdc_get_status(bsp_usb_cdc_status_t *status);
/* USB glue only: no parser, protocol, manager or RTOS calls here. */
void bsp_usb_cdc_on_configure(void);
void bsp_usb_cdc_on_deinit(void);
void bsp_usb_cdc_on_suspend(void);
void bsp_usb_cdc_on_resume(void);
void bsp_usb_cdc_on_control_line(uint16_t value);
void bsp_usb_cdc_on_receive(const uint8_t *src, uint32_t length);
void bsp_usb_cdc_on_rx_error(void);
/* Equivalent to USBD_CDC_ReceivePacket for this fixed FS/non-composite class,
 * but propagates LL errors (the vendor convenience API discards them). */
uint8_t bsp_usb_cdc_rearm(void);
void bsp_usb_cdc_on_transmit_complete(const uint8_t *buffer);
#endif
