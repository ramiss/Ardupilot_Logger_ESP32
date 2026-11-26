// ArduPilot MAVLink DataFlash logger for ESP32-C6.
//
// Tasks:
//   fc_link  (prio 12) UART1 -> MAVLink parser -> LogReceiver: ACK/NACK,
//                      START/STOP, HEARTBEAT; pushes records into g_ring.
//                      Never touches the SD card.
//   sd_write (prio  6) drains g_ring into NNNNNNNN.BIN / NNNNNNNN.tlog,
//                      fsync every 2 s, remounts after errors.
//   led      (prio  2) status LED patterns.
//   loop()   (prio  1) status line on USB serial, optional WiFi/web page.
#include <Arduino.h>
#include <FS.h>
#include <SD.h>
#include <SPI.h>
#include <driver/uart.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/message_buffer.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <atomic>

#include "app.h"
#include "board_config.h"
#include "settings.h"
#include "lc_config.h"
#include "lc_mavlink.h"
#include "log_receiver.h"
#include "log_writer.h"
#include "spsc_ring.h"

#if FC_UART_NUM >= SOC_UART_HP_NUM
#error "FC_UART_NUM must be an HP UART that exists on this chip (ESP32-C6: 0 or 1)"
#endif

WriterStatus g_writer_status;
ReceiverStatus g_rx_status;

static uint32_t s_ring_mem[LC_RING_BYTES / 4];   // 4-byte aligned
static SpscRing s_ring;
static LogReceiver s_receiver;
static LogWriter s_writer;
static SPIClass s_spi(FSPI);
static SemaphoreHandle_t s_console_mutex;
static QueueHandle_t s_uart_events;

static constexpr uart_port_t kFcUart = (uart_port_t)FC_UART_NUM;
static constexpr mavlink_channel_t kChan = MAVLINK_COMM_0;

// ----------------------------------------------------------------------------
// Console
// ----------------------------------------------------------------------------

// Never blocks the caller: lines go into a message buffer and loop() prints
// them. (USB-Serial-JTAG writes can wait up to the TX timeout when no host is
// attached, i.e. in flight; the fc_link task must never do that.)
static MessageBufferHandle_t s_console_buf;
static std::atomic<uint32_t> s_console_dropped{0};

void console_line(const char* line) {
    char out[560];
    const int n = snprintf(out, sizeof(out), "[%9.3f] %s\n", millis() / 1000.0, line);
    if (n <= 0 || !s_console_buf || !s_console_mutex) return;
    const size_t len = (size_t)n < sizeof(out) ? (size_t)n : sizeof(out) - 1;
    // Several tasks write; the mutex is only ever held for a memcpy.
    if (xSemaphoreTake(s_console_mutex, pdMS_TO_TICKS(2)) != pdTRUE) {
        s_console_dropped.fetch_add(1);
        return;
    }
    if (xMessageBufferSend(s_console_buf, out, len, 0) != len) s_console_dropped.fetch_add(1);
    xSemaphoreGive(s_console_mutex);
}

static void console_drain() {
    char line[560];
    size_t n;
    while ((n = xMessageBufferReceive(s_console_buf, line, sizeof(line), 0)) > 0) {
        Serial.write((const uint8_t*)line, n);
    }
}

// ----------------------------------------------------------------------------
// FC link task
// ----------------------------------------------------------------------------

static void fc_send(void*, const uint8_t* buf, uint16_t len) {
    // Copies into the driver's TX ring buffer; only blocks if 4 KB of output
    // is already queued, which the ACK rate (~1 KB/s) never reaches.
    uart_write_bytes(kFcUart, (const char*)buf, len);
}

static void core_text(void*, const char* line) { console_line(line); }

static void fc_link_task(void*) {
    uart_config_t cfg = {};
    cfg.baud_rate = FC_UART_BAUD;
    cfg.data_bits = UART_DATA_8_BITS;
    cfg.parity = UART_PARITY_DISABLE;
    cfg.stop_bits = UART_STOP_BITS_1;
    cfg.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    cfg.source_clk = UART_SCLK_DEFAULT;
    ESP_ERROR_CHECK(uart_driver_install(kFcUart, FC_UART_RX_BUF, FC_UART_TX_BUF, 16, &s_uart_events, 0));
    ESP_ERROR_CHECK(uart_param_config(kFcUart, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(kFcUart, FC_UART_TX_PIN, FC_UART_RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    gpio_pullup_en((gpio_num_t)FC_UART_RX_PIN);   // idle-high if the FC is unplugged

    s_receiver.init(&s_ring, &g_writer_status, &g_rx_status, &g_cfg, fc_send, core_text, nullptr, kChan, millis());

    static uint8_t buf[256];
    mavlink_message_t msg;
    mavlink_status_t st;
    for (;;) {
        uart_event_t ev;
        while (xQueueReceive(s_uart_events, &ev, 0) == pdTRUE) {
            if (ev.type == UART_FIFO_OVF || ev.type == UART_BUFFER_FULL) {
                g_rx_status.uart_overflows.fetch_add(1, std::memory_order_relaxed);
                uart_flush_input(kFcUart);
                xQueueReset(s_uart_events);
                break;
            }
        }
        const int n = uart_read_bytes(kFcUart, buf, sizeof(buf), pdMS_TO_TICKS(5));
        if (n > 0) g_rx_status.bytes_rx.fetch_add((uint32_t)n, std::memory_order_relaxed);
        for (int i = 0; i < n; i++) {
            if (mavlink_parse_char(kChan, buf[i], &msg, &st)) {
                s_receiver.on_message(msg, millis(), (uint64_t)esp_timer_get_time());
            }
        }
        g_rx_status.parse_errors.store(mavlink_get_channel_status(kChan)->packet_rx_drop_count,
                                       std::memory_order_relaxed);
        s_receiver.tick(millis());
    }
}

// ----------------------------------------------------------------------------
// SD writer task
// ----------------------------------------------------------------------------

static bool sd_mount(void*) {
    SD.end();
    s_spi.end();
    s_spi.begin(SD_SCK_PIN, SD_MISO_PIN, SD_MOSI_PIN, SD_CS_PIN);
    if (!SD.begin(SD_CS_PIN, s_spi, SD_SPI_HZ, SD_MOUNT_POINT, 4, false)) return false;
    if (SD.cardType() == CARD_NONE) {
        SD.end();
        return false;
    }
    char line[96];
    snprintf(line, sizeof(line), "SD: card type %d, %llu MB", (int)SD.cardType(),
             (unsigned long long)(SD.cardSize() / (1024ULL * 1024ULL)));
    console_line(line);
    return true;
}

static void sd_unmount(void*) { SD.end(); }
static uint32_t sd_millis(void*) { return millis(); }

static void sd_write_task(void*) {
    LogWriter::Platform p{};
    p.mount = sd_mount;
    p.unmount = sd_unmount;
    p.text = core_text;
    p.millis = sd_millis;
    p.ctx = nullptr;
    p.root = SD_MOUNT_POINT;
    s_writer.init(&s_ring, &g_writer_status, p, &g_cfg, &g_rx_status);
    for (;;) {
        // Busy or not, always block for at least a tick so lower-priority
        // tasks (and the idle task the watchdog watches) get CPU time.
        vTaskDelay(s_writer.service() ? 1 : pdMS_TO_TICKS(5));
    }
}

// ----------------------------------------------------------------------------
// Status LED
// ----------------------------------------------------------------------------
//   SD error           fast strobe 10 Hz          (RGB: red)
//   no FC heartbeat    one short blip every 2 s   (RGB: blue)
//   FC heartbeat seen  slow blink 1 Hz            (RGB: yellow)
//   logging            on, short off-blink 1 Hz   (RGB: green)

enum LedMode { LED_NO_FC, LED_FC_OK, LED_LOGGING, LED_SD_ERROR };

static LedMode led_mode(uint32_t now) {
    if (g_writer_status.sd_state.load() == SD_ERROR) return LED_SD_ERROR;
    if (g_rx_status.session_active.load()) return LED_LOGGING;
    const uint32_t hb = g_rx_status.last_fc_heartbeat_ms.load();
    if (g_rx_status.fc_seen.load() && now - hb < 3000) return LED_FC_OK;
    return LED_NO_FC;
}

static void led_set(bool on, LedMode m) {
#if LED_IS_RGB
    uint8_t r = 0, g = 0, b = 0;
    if (on) {
        const uint8_t v = LED_RGB_BRIGHTNESS;
        switch (m) {
        case LED_SD_ERROR: r = v; break;
        case LED_NO_FC:    b = v; break;
        case LED_FC_OK:    r = v; g = v / 2; break;
        case LED_LOGGING:  g = v; break;
        }
    }
    rgbLedWrite(LED_PIN, r, g, b);
#else
    (void)m;
    digitalWrite(LED_PIN, (on ^ (LED_ACTIVE_LOW != 0)) ? HIGH : LOW);
#endif
}

static void led_task(void*) {
#if !LED_IS_RGB
    pinMode(LED_PIN, OUTPUT);
#endif
    int last_state = -1;
    for (;;) {
        const uint32_t now = millis();
        const LedMode m = led_mode(now);
        bool on = false;
        switch (m) {
        case LED_SD_ERROR: on = (now % 100) < 50; break;
        case LED_NO_FC:    on = (now % 2000) < 100; break;
        case LED_FC_OK:    on = (now % 1000) < 500; break;
        case LED_LOGGING:  on = (now % 1000) >= 100; break;
        }
        const int state = (int)m * 2 + (on ? 1 : 0);
        if (state != last_state) {   // only touch the LED on changes (RGB writes use RMT)
            led_set(on, m);
            last_state = state;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

// ----------------------------------------------------------------------------
// Status line
// ----------------------------------------------------------------------------

static void print_status() {
    const ReceiverStatus& r = g_rx_status;
    const WriterStatus& w = g_writer_status;
    const uint32_t now = millis();
    const char* sd = w.sd_state == SD_READY ? "ok" : (w.sd_state == SD_ERROR ? "ERROR" : "-");
    char line[520];
    snprintf(line, sizeof(line),
             "fc:%s%s log:%s file:%08lu seq:%lu bin:%luB tlog:%luB | rx bytes:%lu pkts:%lu blk:%lu ack:%lu "
             "nack:%lu rec:%lu aband:%lu dup:%lu miss:%lu | hold:%lu drop bin:%luB tlog:%luB "
             "orphan:%lu | sd:%s err:%lu remount:%lu late:%lu sync_max:%lums queue:%lu/%lu | "
             "uart_ovf:%lu crc_err:%lu gps_time:%s",
             (r.fc_seen && now - r.last_fc_heartbeat_ms < 3000) ? "ok" : "none",
             r.fc_armed ? "(armed)" : "",
             r.session_active ? "ON" : "off", (unsigned long)w.file_number.load(),
             (unsigned long)r.session_highest_seq.load(), (unsigned long)w.bin_bytes.load(),
             (unsigned long)w.tlog_bytes.load(), (unsigned long)r.bytes_rx.load(), (unsigned long)r.packets_rx.load(),
             (unsigned long)r.blocks_rx.load(), (unsigned long)r.acks_sent.load(),
             (unsigned long)r.nacks_sent.load(), (unsigned long)r.recovered.load(),
             (unsigned long)r.abandoned.load(), (unsigned long)r.duplicates.load(),
             (unsigned long)r.session_missing.load(), (unsigned long)r.acks_deferred.load(),
             (unsigned long)(r.dropped_bin_bytes.load() + w.discarded_bin_bytes.load()),
             (unsigned long)(r.dropped_tlog_bytes.load() + w.discarded_tlog_bytes.load()),
             (unsigned long)r.orphan_blocks.load(), sd, (unsigned long)w.io_errors.load(),
             (unsigned long)w.remounts.load(), (unsigned long)w.late_blocks.load(),
             (unsigned long)w.max_sync_ms.load(), (unsigned long)s_ring.used(),
             (unsigned long)s_ring.capacity(), (unsigned long)r.uart_overflows.load(),
             (unsigned long)r.parse_errors.load(), r.time_valid ? "yes" : "no");
    console_line(line);
}

// ----------------------------------------------------------------------------

void setup() {
    Serial.begin(115200);
    Serial.setTxTimeoutMs(0);   // never wait for a USB host that is not there
    s_console_mutex = xSemaphoreCreateMutex();
    s_console_buf = xMessageBufferCreate(4096);
    delay(300);   // let the USB CDC console attach

    char line[200];
    snprintf(line, sizeof(line),
             "ArduPilot MAVLink logger: UART%d rx=%d tx=%d @%d | SD sck=%d miso=%d mosi=%d cs=%d @%d Hz | "
             "sysid %d compid %d -> FC %d/%d",
             FC_UART_NUM, FC_UART_RX_PIN, FC_UART_TX_PIN, FC_UART_BAUD, SD_SCK_PIN, SD_MISO_PIN,
             SD_MOSI_PIN, SD_CS_PIN, SD_SPI_HZ, LC_OUR_SYSID, LC_OUR_COMPID, LC_FC_SYSID, LC_FC_COMPID);
    console_line(line);

    settings_load();
    snprintf(line, sizeof(line),
             "settings: sync %lu ms armed / %lu ms disarmed, idle close %lu s, close after disarm %s, "
             "tlog blocks %s",
             (unsigned long)g_cfg.sync_armed_ms.load(), (unsigned long)g_cfg.sync_disarmed_ms.load(),
             (unsigned long)(g_cfg.idle_close_ms.load() / 1000),
             g_cfg.close_after_disarm_ms.load() ? String(g_cfg.close_after_disarm_ms.load() / 1000).c_str() : "off",
             g_cfg.tlog_include_blocks.load() ? "yes" : "no");
    console_line(line);

    s_ring.init((uint8_t*)s_ring_mem, sizeof(s_ring_mem));

    xTaskCreate(led_task, "led", 3072, nullptr, 2, nullptr);
    xTaskCreate(sd_write_task, "sd_write", 8192, nullptr, 6, nullptr);
    xTaskCreate(fc_link_task, "fc_link", 8192, nullptr, 12, nullptr);

#if ENABLE_WIFI_AP
    web_setup();
#endif
}

void loop() {
    static uint32_t next_status = 0;
    const uint32_t now = millis();
    if ((int32_t)(now - next_status) >= 0) {
        next_status = now + STATUS_PRINT_MS;
        print_status();
    }
    console_drain();
#if ENABLE_WIFI_AP
    web_loop();
    delay(2);
#else
    delay(20);
#endif
}
