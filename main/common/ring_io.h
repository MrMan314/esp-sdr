/* Nonblocking transport access while capture masks interrupts. UART receive
 * must read hardware directly because its normal ISR cannot fill the driver
 * queue during a ring run. Ordinary commands retain the shared lease parser. */
#include "burst_serial.h"
#include "driver/uart.h"
#include "hal/uart_ll.h"
#include "soc/uart_struct.h"
#include "soc/soc_caps.h"
#if SOC_USB_SERIAL_JTAG_SUPPORTED
#include "hal/usb_serial_jtag_ll.h"
#endif
#if CONFIG_ESP_SDR_LINK_ENABLED
#define RING_UART(port) ((port) == BURST_SERIAL_LINK ? &UART1 : &UART0)
#else
#define RING_UART(port) (&UART0)
#endif
static bool ring_input_available(void) {
    if (BURST_SERIAL_IS_UART(burst_serial_port())) return uart_ll_get_rxfifo_len(RING_UART(burst_serial_port())) > 0;
#if SOC_USB_SERIAL_JTAG_SUPPORTED
    return usb_serial_jtag_ll_rxfifo_data_available();
#else
    return false;
#endif
}
static int ring_read_byte(uint8_t *b) {
    if (BURST_SERIAL_IS_UART(burst_serial_port())) {
        if (!uart_ll_get_rxfifo_len(RING_UART(burst_serial_port()))) return 0;
        uart_ll_read_rxfifo(RING_UART(burst_serial_port()), b, 1);
        return 1;
    }
#if SOC_USB_SERIAL_JTAG_SUPPORTED
    return usb_serial_jtag_ll_read_rxfifo(b, 1);
#else
    return 0;
#endif
}
static int ring_write(const uint8_t *p, unsigned n) {
    if (BURST_SERIAL_IS_UART(burst_serial_port()))
        return uart_tx_chars(BURST_SERIAL_UART_NUM(burst_serial_port()), (const char *)p, n);
#if SOC_USB_SERIAL_JTAG_SUPPORTED
    if (!usb_serial_jtag_ll_txfifo_writable()) return 0;
#if CONFIG_IDF_TARGET_ESP32S3
    /* The ring is the only USB writer and flushes every packet, so a writable
     * FIFO is empty and holds the caller's <= 64 bytes. Skip the generic
     * per-byte FIFO status read (from inlanger/esp-sdr). */
    for (unsigned i = 0; i < n; i++) USB_SERIAL_JTAG.ep1.rdwr_byte = p[i];
    int written = (int)n;
#else
    int written = usb_serial_jtag_ll_write_txfifo(p, n);
#endif
    usb_serial_jtag_ll_txfifo_flush();
    return written;
#else
    return 0;
#endif
}
