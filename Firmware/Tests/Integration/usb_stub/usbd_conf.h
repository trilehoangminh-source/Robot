#ifndef USB_TEST_CONF_H
#define USB_TEST_CONF_H
#include "main.h"
#include <string.h>
#define __PACKED
#define __IO volatile
#define __STATIC_INLINE static inline
#define __packed
#define __ALIGN_BEGIN
#define __ALIGN_END
#define USBD_MAX_NUM_INTERFACES 1U
#define USBD_MAX_NUM_CONFIGURATION 1U
#define USBD_MAX_STR_DESC_SIZ 512U
#define USBD_LPM_ENABLED 0U
#define USBD_SELF_POWERED 1U
#define USBD_DEBUG_LEVEL 0U
#define USBD_memset memset
#define USBD_memcpy memcpy
#define USBD_malloc test_usb_malloc
#define USBD_free test_usb_free
void *test_usb_malloc(uint32_t size);
void test_usb_free(void *p);
#endif
