#ifndef USB_MOCK_H
#define USB_MOCK_H
#include <stdbool.h>
#include "usbd_cdc_if.h"
#include "task.h"
extern USBD_HandleTypeDef hUsbDeviceFS;
extern uint32_t test_now;
extern unsigned test_isr_notifications,test_task_notifications,test_prepares,test_zlps;
extern bool test_prepare_fail;
extern USBD_StatusTypeDef test_transmit_result;
extern int test_scheduler;
void test_usb_configure(void);
void test_usb_dtr(bool open);
void test_usb_receive(const uint8_t *p,uint16_t length);
void test_usb_complete(void);
void test_usb_deinit(void);
const uint8_t *test_usb_tx_buffer(void);
#endif
