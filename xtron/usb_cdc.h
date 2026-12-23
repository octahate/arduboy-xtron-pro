#pragma once

#include "CodalUSB.h"
#include <stdint.h>
#include <string.h>

/* ============================================================================
 * Minimal USB CDC-ACM (Virtual Serial Port) Interface for CodalUSB
 * Enumerates natively on macOS (/dev/cu.usbmodem*), Linux, and Windows with
 * zero drivers. Uses a 4 KB RX ring buffer fed from OTG_FS_IRQHandler.
 * ============================================================================ */

static const uint8_t cdc_ctrl_supp_desc[] = {
    /* Header Functional Descriptor */
    5, 0x24, 0x00, 0x10, 0x01,
    /* Call Management Functional Descriptor */
    5, 0x24, 0x01, 0x00, 0x01,
    /* ACM Functional Descriptor (bmCapabilities = 0x00: no line-coding OUT stage required) */
    4, 0x24, 0x02, 0x00,
    /* Union Functional Descriptor (Control=0, Data=1) */
    5, 0x24, 0x06, 0x00, 0x01,
};

static const InterfaceInfo cdc_ctrl_iface_info = {
    cdc_ctrl_supp_desc,
    sizeof(cdc_ctrl_supp_desc),
    1, /* allocate 1 endpoint (EP1 IN interrupt) */
    {
        1,    /* numEndpoints */
        0x02, /* bInterfaceClass: CDC */
        0x02, /* bInterfaceSubClass: ACM */
        0x01, /* bInterfaceProtocol: AT commands */
        0,
        0,
    },
    { USB_EP_TYPE_INTERRUPT, 16 },
    { 0, 0 },
};

static const InterfaceInfo cdc_data_iface_info = {
    NULL,
    0,
    1, /* allocate 1 bidirectional endpoint number (EP2 IN + EP2 OUT) */
    {
        2,    /* numEndpoints */
        0x0A, /* bInterfaceClass: CDC-Data */
        0x00,
        0x00,
        0,
        0,
    },
    { USB_EP_TYPE_BULK, 0 },
    { USB_EP_TYPE_BULK, 0 },
};

class UsbCdcControl : public CodalUSBInterface {
    uint8_t line_coding[7];
public:
    UsbCdcControl() {
        /* Default 115200 8N1 */
        line_coding[0] = 0x00; line_coding[1] = 0xC2; line_coding[2] = 0x01; line_coding[3] = 0x00;
        line_coding[4] = 0; line_coding[5] = 0; line_coding[6] = 8;
    }

    virtual const InterfaceInfo *getInterfaceInfo() {
        return &cdc_ctrl_iface_info;
    }

    virtual int classRequest(UsbEndpointIn &ctrl, USBSetup &setup) {
        if (setup.bRequest == 0x20) { /* SET_LINE_CODING (7 bytes OUT) */
            if (CodalUSB::usbInstance && CodalUSB::usbInstance->ctrlOut) {
                CodalUSB::usbInstance->ctrlOut->startRead();
            }
            ctrl.wLength = 0;
            return ctrl.write(NULL, 0);
        } else if (setup.bRequest == 0x21) { /* GET_LINE_CODING */
            return ctrl.write(line_coding, sizeof(line_coding));
        } else if (setup.bRequest == 0x22) { /* SET_CONTROL_LINE_STATE */
            ctrl.wLength = 0;
            return ctrl.write(NULL, 0);
        }
        return DEVICE_NOT_SUPPORTED;
    }
};

class UsbCdcData : public CodalUSBInterface {
    static const uint32_t RX_MASK = 4095u;
    volatile uint8_t  rx_buf[4096];
    volatile uint32_t rx_head;
    volatile uint32_t rx_tail;

public:
    volatile uint32_t rx_total;
    UsbCdcData() : rx_head(0), rx_tail(0), rx_total(0) {}

    virtual const InterfaceInfo *getInterfaceInfo() {
        return &cdc_data_iface_info;
    }

    virtual int endpointRequest() {
        if (!out) return DEVICE_OK;
        uint8_t pkt[USB_MAX_PKT_SIZE];
        int len = out->read(pkt, sizeof(pkt));
        if (len > 0) rx_total += (uint32_t)len;
        for (int i = 0; i < len; i++) {
            uint32_t next = (rx_head + 1u) & RX_MASK;
            if (next != rx_tail) {
                rx_buf[rx_head] = pkt[i];
                rx_head = next;
            }
        }
        return DEVICE_OK;
    }

    uint32_t available() const {
        return (rx_head - rx_tail) & RX_MASK;
    }

    int read_byte() {
        if (rx_head == rx_tail) return -1;
        uint8_t b = rx_buf[rx_tail];
        rx_tail = (rx_tail + 1u) & RX_MASK;
        return (int)b;
    }

    void write_bytes(const void *data, int len) {
        if (in && len > 0) {
            in->write(data, len);
        }
    }
};

static const DeviceDescriptor cdc_device_desc = {
    0x12, 0x01, 0x0200,
    0x02, 0x00, 0x00, /* CDC device class */
    0x40,
    0x0483, 0x5740,   /* Standard STM32 Virtual COM Port VID/PID */
    0x0200,
    0x01, 0x02, 0x03,
    0x01
};

static const char *cdc_strings[] = {
    "Arduboy Xtron",
    "Arduboy FX Uploader",
    "ABFX0001",
};
