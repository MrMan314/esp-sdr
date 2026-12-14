/* ESP32-S3 parallel sample bus transmitter (LCD_CAM i80 + GDMA, polled).
 * Nothing here uses interrupts: ring capture runs with them masked. */
#include "pbus.h"

#include <inttypes.h>
#include <stdio.h>
#include <string.h>
#include "burst_serial.h"
#include "driver/gpio.h"
#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_private/esp_clk_tree_common.h"
#include "esp_private/gdma.h"
#include "esp_private/gpio.h"
#include "esp_private/periph_ctrl.h"
#include "esp_rom_crc.h"
#include "esp_rom_gpio.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "hal/dma_types.h"
#include "hal/gdma_ll.h"
#include "hal/gpio_hal.h"
#include "hal/lcd_ll.h"
#include "soc/gpio_sig_map.h"
#include "soc/lcd_cam_struct.h"
#include "soc/soc.h"

#define SOURCE_HZ 160000000u
#define NODE_MAX  4092u
#define NODES     13u /* two buffers of PBUS_MAX_BYTES in total, and the padding */
_Static_assert(PBUS_MAX_BYTES <= NODE_MAX * (NODES - 3u) && !(PBUS_MAX_BYTES & 1u), "transfer limit");

static const uint8_t data_pins[16] = PBUS_DATA_PINS;
static dma_descriptor_t *nodes;
static gdma_channel_handle_t channel;
static gdma_dev_t *dma;
static int dma_channel;
static unsigned clock_hz, drive_cap;
static bool ready, enabled, active;

static void pins_release(void) {
    for (unsigned i = 0; i < 17; i++) {
        unsigned pin = i < 16 ? data_pins[i] : PBUS_CLK_PIN;
        gpio_set_direction(pin, GPIO_MODE_DISABLE);
        gpio_set_pull_mode(pin, GPIO_FLOATING);
    }
    enabled = false;
}

/* Bring LCD_CAM from reset to an idle i80 transmitter at 160 MHz / (n * m).
 * Always from a module reset: changing the pixel clock prescaler of a
 * running LCD_CAM does not take effect reliably (it can stay at /64). */
static void configure(bool pll240, unsigned n, unsigned m) {
    lcd_cam_dev_t *lcd = &LCD_CAM;
    PERIPH_RCC_ACQUIRE_ATOMIC(PERIPH_LCD_CAM_MODULE, ref_count) {
        (void)ref_count;
        lcd_ll_reset_register(0);
    }
    PERIPH_RCC_RELEASE_ATOMIC(PERIPH_LCD_CAM_MODULE, ref_count) {
        (void)ref_count;
    }
    lcd_ll_enable_clock(lcd, true);
    PERIPH_RCC_ATOMIC() {
        lcd_ll_select_clk_src(lcd, pll240 ? LCD_CLK_SRC_PLL240M : LCD_CLK_SRC_PLL160M);
        lcd_ll_set_group_clock_coeff(lcd, n, 0, 0);
    }
    lcd_ll_set_pixel_clock_prescale(lcd, m);
    lcd_ll_reset(lcd);
    lcd_ll_fifo_reset(lcd);
    PERIPH_RCC_ATOMIC() {
        lcd_ll_enable_interrupt(lcd, UINT32_MAX, false);
    }
    lcd_ll_clear_interrupt_status(lcd, UINT32_MAX);
    lcd_ll_enable_rgb_mode(lcd, false);
    lcd_ll_enable_color_convert(lcd, false);
    lcd_ll_set_dma_read_stride(lcd, 16);
    lcd_ll_enable_swizzle(lcd, false);
    lcd_ll_reverse_dma_data_bit_order(lcd, false);
    lcd_ll_swap_dma_data_byte_order(lcd, false);
    /* The data phase lasts as long as GDMA has data. */
    lcd_ll_enable_output_always_on(lcd, true);
    /* Data phase only (no command or dummy cycles), with one setup and one
     * hold cycle around it as in the ESP-IDF i80 driver. */
    lcd_ll_set_phase_cycles(lcd, 0, 0, 1);
    lcd_ll_set_blank_cycles(lcd, 1, 1);
    /* Low when idle and during the first half of each word, so the rising
     * edge sits in the middle of the data-valid window. */
    lcd_ll_set_clock_idle_level(lcd, false);
    lcd_ll_set_pixel_clock_edge(lcd, false);
}

bool pbus_init(void) {
    if (ready) return true;
    pins_release();
    nodes = heap_caps_aligned_alloc(4, NODES * sizeof(*nodes), MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    if (!nodes) return false;
    PERIPH_RCC_ACQUIRE_ATOMIC(PERIPH_LCD_CAM_MODULE, ref_count) {
        if (ref_count == 0) {
            lcd_ll_enable_bus_clock(0, true);
            lcd_ll_reset_register(0);
        }
    }
    if (esp_clk_tree_enable_src((soc_module_clk_t)LCD_CLK_SRC_PLL160M, true) != ESP_OK ||
        esp_clk_tree_enable_src((soc_module_clk_t)LCD_CLK_SRC_PLL240M, true) != ESP_OK)
        return false;
    gdma_channel_alloc_config_t alloc = {0};
    if (gdma_new_ahb_channel(&alloc, &channel, NULL) != ESP_OK) return false;
    gdma_connect(channel, GDMA_MAKE_TRIGGER(GDMA_TRIG_PERIPH_LCD, 0));
    gdma_strategy_config_t strategy = {.auto_update_desc = true, .owner_check = true};
    gdma_apply_strategy(channel, &strategy);
    gdma_transfer_config_t transfer = {.max_data_burst_size = 32};
    if (gdma_config_transfer(channel, &transfer) != ESP_OK) return false;
    int group = 0;
    if (gdma_get_group_channel_id(channel, &group, &dma_channel) != ESP_OK) return false;
    dma = GDMA_LL_GET_HW(group);

    ready = true;
    return pbus_set_clock(PBUS_CLOCK_DEFAULT, 0) != 0;
}

unsigned pbus_set_clock(unsigned hz, unsigned drive) {
    if (!ready || hz < PBUS_CLOCK_MIN || hz > PBUS_CLOCK_MAX || drive > 19) return 0;
    /* pclk = source / (n * m): source 160 or 240 MHz, n = 2..256 (integer
     * only: a fractional divider jitters), m = 2..64. Take the fastest clock
     * not above hz. Above 4 MHz only even m: an odd prescaler gives a 1:2
     * duty cycle, which the receiver cannot sample at these rates. */
    unsigned best_n = 0, best_m = 0, best = 0;
    bool best_240 = false;
    for (unsigned source = 0; source < 2; source++) {
        const unsigned source_hz = source ? 240000000u : SOURCE_HZ;
        for (unsigned m = 2; m <= 64; m++) {
            /* hz + 1: the rates this function reports are rounded down, and
             * asking for one of them must give it again. */
            unsigned n = (unsigned)(((uint64_t)source_hz + ((uint64_t)hz + 1u) * m - 1u) / (((uint64_t)hz + 1u) * m));
            if (n < 2) n = 2;
            if (n > 256) continue;
            unsigned f = source_hz / (n * m);
            if (f > 4000000u && (m & 1u)) continue;
            if (f > best) {
                best = f;
                best_n = n;
                best_m = m;
                best_240 = source != 0;
            }
        }
    }
    if (!best) return 0;
    /* The pads float (the receiver pulls them low) while the module resets. */
    const bool was_enabled = enabled;
    pins_release();
    configure(best_240, best_n, best_m);
    active = false;
    clock_hz = best;
    drive_cap = drive;
    if (was_enabled) pbus_enable(true);
    return best;
}

unsigned pbus_clock(void) {
    return clock_hz;
}
unsigned pbus_drive(void) {
    return drive_cap;
}

void pbus_enable(bool on) {
    if (!ready) return;
    if (!on) {
        pins_release();
        return;
    }
    for (unsigned i = 0; i < 17; i++) {
        unsigned pin = i < 16 ? data_pins[i] : PBUS_CLK_PIN;
        gpio_set_pull_mode(pin, GPIO_FLOATING);
        /* drive 0..3: all pins; 4..19: data = drive & 3, clock = drive / 4 - 1 */
        gpio_set_drive_capability(pin, (gpio_drive_cap_t)(drive_cap < 4u ? drive_cap : i < 16 ? (drive_cap & 3u) : drive_cap / 4u - 1u));
        gpio_func_sel(pin, PIN_FUNC_GPIO);
        esp_rom_gpio_connect_out_signal(pin, i < 16 ? LCD_DATA_OUT0_IDX + i : LCD_PCLK_IDX, false, false);
    }
    enabled = true;
}

void pbus_static(uint32_t levels) {
    if (!ready) return;
    for (unsigned i = 0; i < 17; i++) {
        unsigned pin = i < 16 ? data_pins[i] : PBUS_CLK_PIN;
        gpio_set_pull_mode(pin, GPIO_FLOATING);
        gpio_set_drive_capability(pin, (gpio_drive_cap_t)(drive_cap & 3u));
        gpio_set_level(pin, (levels >> i) & 1u);
        gpio_func_sel(pin, PIN_FUNC_GPIO);
        esp_rom_gpio_connect_out_signal(pin, SIG_GPIO_OUT_IDX, false, false);
    }
    enabled = false;
}

IRAM_ATTR bool pbus_idle(void) {
    if (!active) return true;
    /* Polled, so the interrupt stays disabled and only the raw flag is set
     * (lcd_ll_get_interrupt_status() reads the masked register). */
    if (!(LCD_CAM.lc_dma_int_raw.val & LCD_LL_EVENT_TRANS_DONE)) return false;
    active = false;
    return true;
}

/* One transfer over up to two buffers (the two halves of a queue wrap).
 *
 * LCD_CAM does not start or end a transfer cleanly: it clocks an all-zero
 * word in its setup and hold cycles, and depending on the clock dividers
 * (and on which dividers were in use before) it drops the first word GDMA
 * delivers, or more without the setup and hold cycles. A command phase or
 * an explicit cycle count only move the problem. So every transfer carries
 * expendable zero words around the data, and because the receiver accepts
 * zero words only between frames, a transfer must begin and end on a frame
 * boundary: never split a frame across two calls. */
#define PAD_HEAD 16u /* bytes; measured loss is at most two words */
#define PAD_TAIL 8u
static uint8_t pad_zero[PAD_HEAD] __attribute__((aligned(4))); /* in RAM: GDMA cannot read flash */

static inline unsigned IRAM_ATTR node_fill(unsigned n, const uint8_t *p, unsigned bytes) {
    nodes[n].buffer = (void *)p;
    nodes[n].next = &nodes[n + 1];
    nodes[n].dw0.size = bytes;
    nodes[n].dw0.length = bytes;
    nodes[n].dw0.err_eof = 0;
    nodes[n].dw0.suc_eof = 0;
    nodes[n].dw0.owner = 1;
    return n + 1;
}

IRAM_ATTR void pbus_start2(const void *data, unsigned bytes, const void *more, unsigned more_bytes) {
    unsigned n = node_fill(0, pad_zero, PAD_HEAD);
    for (unsigned part = 0; part < 2; part++) {
        const uint8_t *p = part ? more : data;
        unsigned left = part ? more_bytes : bytes;
        while (left) {
            unsigned take = left > NODE_MAX ? NODE_MAX : left;
            left -= take;
            n = node_fill(n, p, take);
            p += take;
        }
    }
    n = node_fill(n, pad_zero, PAD_TAIL);
    nodes[n - 1].next = NULL;
    nodes[n - 1].dw0.suc_eof = 1;
    lcd_cam_dev_t *lcd = &LCD_CAM;
    lcd_ll_clear_interrupt_status(lcd, LCD_LL_EVENT_TRANS_DONE);
    lcd_ll_reset(lcd);
    lcd_ll_fifo_reset(lcd);
    gdma_ll_tx_reset_channel(dma, dma_channel);
    gdma_ll_tx_set_desc_addr(dma, dma_channel, (uint32_t)nodes);
    gdma_ll_tx_start(dma, dma_channel);
    /* The LCD starts clocking as soon as it is started; give GDMA time to
     * fill the asynchronous FIFO first (as the ESP-IDF i80 driver does). */
    esp_rom_delay_us(4);
    lcd_ll_start(lcd);
    active = true;
}

IRAM_ATTR void pbus_start(const void *data, unsigned bytes) {
    pbus_start2(data, bytes, NULL, 0);
}

static void reply(const char *s) {
    (void)burst_serial_send(s, strlen(s));
}

/* Test frames use the IQS1 layout (docs/iq-stream.md) with flag bit 7 set, so
 * the receiver's ordinary frame check (magic, length, CRC32, sequence) counts
 * every corrupted or lost word. Payload patterns stress the wiring:
 * 0 pseudo-random, 1 all lines toggling together, 2 walking one,
 * 3 neighbours in antiphase (0x5555/0xaaaa). */
typedef struct __attribute__((packed)) {
    uint32_t magic, frame;
    uint64_t sample_index;
    uint16_t samples;
    uint8_t bits, flags;
    uint16_t dec;
    uint8_t gain, shift;
} test_header_t;
#define TEST_PAYLOAD 1024u

/* Clock out `words` zero words and wait for them. The receiver ignores them
 * between frames; they flush its DMA ring after a run, and before one they
 * absorb the clock edges it needs to leave reset when it has just booted. */
bool pbus_flush(unsigned words) {
    static uint16_t zeros[128] __attribute__((aligned(4)));
    while (words) {
        unsigned n = words > 128 ? 128 : words;
        words -= n;
        pbus_start(zeros, 2 * n);
        int64_t deadline = esp_timer_get_time() + 2000000;
        while (!pbus_idle())
            if (esp_timer_get_time() > deadline) {
                active = false;
                return false;
            }
    }
    return true;
}

#define TEST_FRAME (sizeof(test_header_t) + TEST_PAYLOAD + 4)
/* burst: frames per transfer, as a busy stream sends them. */
static void test_run(unsigned frames, unsigned pattern, unsigned run, unsigned burst) {
    uint8_t *const block = heap_caps_aligned_alloc(4, burst * TEST_FRAME, MALLOC_CAP_DMA);
    uint8_t *buffer = block;
    if (!buffer) {
        reply("ERR memory\n");
        return;
    }
    pbus_enable(true);
    uint32_t lfsr = 0x1234abcdu;
    uint64_t index = 0;
    bool timeout = !pbus_flush(64);
    int64_t start = esp_timer_get_time();
    for (unsigned f = 0; f < frames && !timeout; f++) {
        test_header_t h = {.magic = 0x31535149u,
                           .frame = f,
                           .sample_index = index,
                           .samples = TEST_PAYLOAD / 2,
                           .bits = 8,
                           .flags = (uint8_t)(0x80u | (run << 2)),
                           .dec = (uint16_t)pattern};
        memcpy(buffer, &h, sizeof(h));
        uint16_t *w = (uint16_t *)(buffer + sizeof(h));
        for (unsigned i = 0; i < TEST_PAYLOAD / 2; i++) {
            if (pattern == 1)
                w[i] = i & 1u ? 0xffffu : 0;
            else if (pattern == 2)
                w[i] = (uint16_t)(1u << ((i + f) & 15u));
            else if (pattern == 20)
                w[i] = (uint16_t)(f * (TEST_PAYLOAD / 2) + i); /* every word says where it belongs */
            else if (pattern >= 4)
                w[i] = (i & 1u) ? (uint16_t)((1u << (pattern - 3)) - 1u) : 0; /* 1..16 lines switch together */
            else if (pattern == 3)
                w[i] = i & 1u ? 0xaaaau : 0x5555u;
            else {
                lfsr ^= lfsr << 13;
                lfsr ^= lfsr >> 17;
                lfsr ^= lfsr << 5;
                w[i] = (uint16_t)lfsr;
            }
        }
        uint32_t crc = esp_rom_crc32_le(0, buffer, sizeof(h) + TEST_PAYLOAD);
        memcpy(buffer + sizeof(h) + TEST_PAYLOAD, &crc, 4);
        index += TEST_PAYLOAD / 2;
        buffer += TEST_FRAME;
        if (buffer != block + burst * TEST_FRAME && f + 1u != frames) continue;
        /* Two buffers per transfer, as a queue wrap produces. */
        const unsigned total = (unsigned)(buffer - block), cut = 4u * (f % 250u);
        buffer = block;
        pbus_start2(block, cut, block + cut, total - cut);
        int64_t deadline = esp_timer_get_time() + 2000000;
        while (!pbus_idle()) {
            if (esp_timer_get_time() > deadline) {
                timeout = true;
                break;
            }
        }
        if ((f & 63u) == 63u) vTaskDelay(1);
    }
    int64_t elapsed = esp_timer_get_time() - start;
    /* Zero words push the last frames through the receiver's DMA ring,
     * which only reports complete 4 KiB nodes. */
    if (!timeout) timeout = !pbus_flush(4096);
    free(block);
    if (timeout) {
        active = false;
        char d[160];
        snprintf(d, sizeof(d), "ERR pbus_timeout clock=%08" PRIx32 " user=%08" PRIx32 " misc=%08" PRIx32
                 " int=%08" PRIx32 " dma_int=%08" PRIx32 " link=%08" PRIx32 "\n",
                 LCD_CAM.lcd_clock.val, LCD_CAM.lcd_user.val, LCD_CAM.lcd_misc.val, LCD_CAM.lc_dma_int_raw.val,
                 gdma_ll_tx_get_interrupt_status(dma, dma_channel, true), dma->channel[dma_channel].out.link.val);
        reply(d);
        return;
    }
    char h[80];
    snprintf(h, sizeof(h), "OK PTEST %u %u %u %" PRId64 "\n", frames, pattern, clock_hz, elapsed);
    reply(h);
}

bool pbus_command(const char *line) {
    unsigned a, b, c, d, n;
    char extra;
    char h[64];
    if (strncmp(line, "PBUS", 4) && strncmp(line, "PSET", 4) && strncmp(line, "PTEST", 5)) return false;
    if (!ready) {
        reply("ERR pbus\n");
        return true;
    }
    if (!strcmp(line, "PBUS?")) {
        snprintf(h, sizeof(h), "PBUS %u %u %u\n", clock_hz, drive_cap, (unsigned)enabled);
        reply(h);
    } else if ((n = sscanf(line, "PBUS %u %u %c", &a, &b, &extra)) == 1 || n == 2) {
        unsigned set = pbus_set_clock(a, n == 2 ? b : drive_cap);
        if (!set) {
            reply("ERR args\n");
            return true;
        }
        snprintf(h, sizeof(h), "OK PBUS %u %u\n", set, drive_cap);
        reply(h);
    } else if (!strcmp(line, "PSET Z")) {
        pbus_enable(false);
        reply("OK\n");
    } else if (sscanf(line, "PSET %x %c", &a, &extra) == 1 && a < (1u << 17)) {
        pbus_static(a);
        reply("OK\n");
    } else if ((n = sscanf(line, "PTEST %u %u %u %u %c", &a, &b, &c, &d, &extra)) >= 1 && n <= 4 && a &&
               a <= 1000000u && (n < 2 || b <= 20) && (n < 3 || c <= 31) && (n < 4 || (d >= 1 && d <= 15))) {
        test_run(a, n >= 2 ? b : 0, n >= 3 ? c : 0, n >= 4 ? d : 1);
    } else
        reply("ERR args\n");
    return true;
}
