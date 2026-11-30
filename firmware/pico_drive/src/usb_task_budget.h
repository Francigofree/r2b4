/* Forced include ONLY for pinned TinyUSB device/usbd.c. Keep its maintained
 * event handlers unchanged; stop queue consumption after an explicit budget.
 * The original inline function must be defined before the name substitution.
 * No stdio/background task or second-core TinyUSB caller exists in this image. */
#include "osal/osal.h"
extern unsigned r2_usb_event_budget;
static inline bool r2_usb_queue_receive(osal_queue_t queue, void *data, uint32_t timeout) {
    if (!r2_usb_event_budget) return false;
    --r2_usb_event_budget;
    return osal_queue_receive(queue,data,timeout);
}
#define osal_queue_receive r2_usb_queue_receive
