/*
 * This file is based on a file originally part of the
 * MicroPython project, http://micropython.org/
 *
 * The MIT License (MIT)
 *
 * Copyright (c) 2020 Raspberry Pi (Trading) Ltd.
 * Copyright (c) 2019 Damien P. George
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
 * THE SOFTWARE.
 */

/* Adapted SDK CDC descriptors: one binary interface; no stdio/reset interface.
 * SDK commit 079c6f39023649b154152db30f1d781e884879bc. */
#include "pico/unique_id.h"
#include "tusb.h"

static const tusb_desc_device_t device={
    .bLength=sizeof(tusb_desc_device_t), .bDescriptorType=TUSB_DESC_DEVICE,
    .bcdUSB=0x0200, .bDeviceClass=TUSB_CLASS_MISC,
    .bDeviceSubClass=MISC_SUBCLASS_COMMON, .bDeviceProtocol=MISC_PROTOCOL_IAD,
    .bMaxPacketSize0=64, .idVendor=0x2e8a, .idProduct=0x0009,
    .bcdDevice=0x0100, .iManufacturer=1, .iProduct=2, .iSerialNumber=3,
    .bNumConfigurations=1
};
static const uint8_t configuration[]={
    TUD_CONFIG_DESCRIPTOR(1,2,0,TUD_CONFIG_DESC_LEN+TUD_CDC_DESC_LEN,0,250),
    TUD_CDC_DESCRIPTOR(0,0,0x81,8,0x02,0x82,64)
};
const uint8_t *tud_descriptor_device_cb(void) { return (const uint8_t *)&device; }
const uint8_t *tud_descriptor_configuration_cb(uint8_t index) {
    (void)index; return configuration;
}
const uint16_t *tud_descriptor_string_cb(uint8_t index, uint16_t langid) {
    (void)langid;
    static uint16_t descriptor[32];
    static char serial[PICO_UNIQUE_BOARD_ID_SIZE_BYTES*2+1];
    const char *text;
    if (!serial[0]) pico_get_unique_board_id_string(serial,sizeof(serial));
    if (index==0) { descriptor[0]=0x0304; descriptor[1]=0x0409; return descriptor; }
    switch (index) {
        case 1: text="Raspberry Pi"; break;
        case 2:
#ifdef R2B4_MOTOR_OUTPUT
            text="R2B4 Pico Drive";
#else
            text="R2B4 Pico Probe";
#endif
            break;
        case 3: text=serial; break;
        default: return NULL;
    }
    uint16_t length=0;
    while (length<31 && text[length]) { descriptor[length+1]=(uint8_t)text[length]; ++length; }
    descriptor[0]=(uint16_t)(0x0300u|((length+1u)*2u));
    return descriptor;
}
