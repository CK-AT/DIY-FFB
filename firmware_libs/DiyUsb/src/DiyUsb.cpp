#include "DiyUsb.h"

#if !defined(CONFIG_IDF_TARGET_ESP32S3)
    #error "DiyUsb targets the ESP32-S3 native USB (TinyUSB)"
#endif
#if ARDUINO_USB_MODE
    #error "DiyUsb needs ARDUINO_USB_MODE=0 (TinyUSB device stack)"
#endif
#if ARDUINO_USB_CDC_ON_BOOT
    #error "DiyUsb needs ARDUINO_USB_CDC_ON_BOOT=0 (see DiyUsb.h)"
#endif

#include <USB.h>
// usb_persist_restart() / RESTART_BOOTLOADER; not pulled in by USBCDC.h.
#include "esp32-hal-tinyusb.h"
#include "esp_mac.h"

#ifndef TUSB_DESC_STRING
    #define TUSB_DESC_STRING 0x03
#endif

// NOTE: keep tud_descriptor_string_cb in THIS file. It overrides a weak symbol
// in the core; a strong definition in a library archive member is only linked
// if something else pulls that member in -- here, the application's calls to
// cdc()/begin_cdc()/start(). In a file of its own it would be silently dropped
// and the joystick would be named "TinyUSB HID" again.

// Replaces the core's weak tud_descriptor_string_cb (esp32-hal-tinyusb.c).
//
// This is a composite device (bDeviceClass 0xEF + IAD), so Windows creates a
// child devnode per function and names each one from its INTERFACE string, not
// from iProduct -- the joystick would enumerate as "TinyUSB HID".
//
// The core's string table is static, so a single entry cannot be patched -- the
// whole callback has to be supplied. Indices 0..3 are the device-level strings
// the HAL always allocates first; everything from 4 up is an interface or
// configuration string (e.g. 4 = HID, 5 = CDC, 6 = configuration). They all
// return the product name on purpose: it stays correct if the interface order
// ever shifts, and it gives the CDC port a real name in Device Manager too.
//
// Index 3 reproduces the HAL's serial byte-for-byte -- lowercase hex of the eFuse
// MAC. Windows keys the device instance on it, so any difference would look like
// new hardware and lose the user's per-device settings.
extern "C" uint16_t const *tud_descriptor_string_cb(uint8_t index, uint16_t langid) {
    (void)langid;
    static uint16_t desc[127];
    static char serial[13];
    const char *str;

    if (index == 0) {
        desc[0] = (TUSB_DESC_STRING << 8) | 4;
        desc[1] = 0x0409;  // English (United States)
        return desc;
    }

    switch (index) {
        case 1:
            str = USB.manufacturerName();
            break;
        case 2:
            str = USB.productName();
            break;
        case 3:
            if (serial[0] == '\0') {
                static const char hex[] = "0123456789abcdef";
                uint8_t mac[6] = {};
                esp_efuse_mac_get_default(mac);
                char *out = serial;
                for (uint8_t i = 0; i < sizeof(mac); i++) {
                    *out++ = hex[mac[i] >> 4];
                    *out++ = hex[mac[i] & 0x0f];
                }
                *out = '\0';
            }
            str = serial;
            break;
        default:
            // Interface + configuration strings: this is the whole point.
            str = USB.productName();
            break;
    }

    if (str == nullptr || *str == '\0') return nullptr;

    uint8_t chr_count = strlen(str);
    if (chr_count > 126) chr_count = 126;
    for (uint8_t i = 0; i < chr_count; i++) {
        desc[1 + i] = (uint16_t)str[i];
    }
    desc[0] = (TUSB_DESC_STRING << 8) | (2 * chr_count + 2);
    return desc;
}

namespace DiyUsb {

// Re-implements ONLY the useful half of USBCDC's built-in reboot behaviour.
//
// The core gates two separate triggers behind the same reboot_enable flag:
//   1. _onLineState() watches a DTR/RTS sequence
//        (!dtr,rts) -> (dtr,rts) -> (dtr,!rts) -> (!dtr,!rts)
//      and drops into the bootloader at the end of it. An ordinary host opening
//      and closing the port can walk exactly that sequence, so starting or
//      stopping SimHub -- or any connect/disconnect on the VCP -- sent the board
//      into boot mode. Unusable.
//   2. _onLineCoding() reboots on a line-coding change to 1200 baud. That is the
//      esptool / "1200bps touch" convention and the only way into download mode
//      once the app owns the USB PHY (USB-Serial-JTAG is not enumerated then).
//
// enableReboot(false) disables both, so trigger 2 is reinstated here: with the
// flag off the core still posts LINE_CODING_EVENT for a 1200 baud open, and we
// act on it ourselves.
static void on_cdc_line_coding(void *, esp_event_base_t, int32_t, void *event_data) {
    auto *data = static_cast<arduino_usb_cdc_event_data_t *>(event_data);
    if (data != nullptr && data->line_coding.bit_rate == 1200) {
        usb_persist_restart(RESTART_BOOTLOADER);
    }
}

// Our only CDC function, so CDC instance 0. TinyUSB's tud_cdc_n_* functions take
// this CDC instance index (the same index USBCDC stores in `itf`), not the USB
// interface number.
static constexpr uint8_t kCdcInstance = 0;

USBCDC &cdc() {
    static USBCDC instance(kCdcInstance);
    return instance;
}

// DTR only, straight from TinyUSB (cdc_device.h, via esp32-hal-tinyusb.h ->
// tusb.h): the same test USBCDC::write() uses. See DiyUsb.h for why the core's
// operator bool (DTR && RTS) must not be used with our plugin.
bool host_connected() {
    return tud_cdc_n_connected(kCdcInstance);
}

void begin_cdc(size_t rx_buffer_size, uint32_t read_timeout_ms) {
    USBCDC &port = cdc();
    // With a host connected but not draining, USBCDC::write busy-spins up to
    // tx_timeout_ms (250 ms default). An unopened port is already safe: write()
    // bails on !tud_cdc_n_connected, which tracks the host's DTR line.
    port.setTxTimeoutMs(0);
    if (rx_buffer_size > 0) port.setRxBufferSize(rx_buffer_size);
    port.setTimeout(read_timeout_ms);
    // Order matters: disable the built-in triggers, then register our own 1200
    // baud handler, before begin() brings the interface up.
    port.enableReboot(false);
    port.onEvent(ARDUINO_USB_CDC_LINE_CODING_EVENT, on_cdc_line_coding);
    port.begin();
}

bool start(uint16_t vid, uint16_t pid, const char *product, const char *manufacturer) {
    bool ok = USB.VID(vid);
    ok = USB.PID(pid) && ok;
    ok = USB.productName(product) && ok;
    ok = USB.manufacturerName(manufacturer) && ok;
    return USB.begin() && ok;
}

void restart_to_bootloader() {
    usb_persist_restart(RESTART_BOOTLOADER);
}

}  // namespace DiyUsb
