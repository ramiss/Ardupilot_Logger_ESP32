// Pin and hardware configuration. Every value can be overridden from
// platformio.ini build_flags, e.g.  -D FC_UART_RX_PIN=5
#pragma once
#include <Arduino.h>

// ---------------------------------------------------------------------------
// Flight controller link (FlyingRC F4Wing Mini UART4 = SERIAL3)
//   FC TX  ->  FC_UART_RX_PIN      FC RX  <-  FC_UART_TX_PIN      GND <-> GND
// The ESP32-C6 has two HP UARTs (UART0, UART1) and no UART2; the console is
// the USB-Serial-JTAG port, so UART1 is free for the FC.
// ---------------------------------------------------------------------------
#ifndef FC_UART_NUM
#define FC_UART_NUM 1
#endif
#ifndef FC_UART_BAUD
#define FC_UART_BAUD 115200
#endif
#ifndef FC_UART_RX_BUF
#define FC_UART_RX_BUF 8192          // driver ring buffer (~0.7 s at 115200)
#endif
#ifndef FC_UART_TX_BUF
#define FC_UART_TX_BUF 4096
#endif

#if defined(BOARD_XIAO_ESP32C6)
// Seeed XIAO ESP32C6: use the pins silk-screened TX/RX (D6/D7) and the SPI header.
#ifndef FC_UART_RX_PIN
#define FC_UART_RX_PIN 17            // D7 / RX
#endif
#ifndef FC_UART_TX_PIN
#define FC_UART_TX_PIN 16            // D6 / TX
#endif
#ifndef SD_SCK_PIN
#define SD_SCK_PIN 19                // D8
#endif
#ifndef SD_MISO_PIN
#define SD_MISO_PIN 20               // D9
#endif
#ifndef SD_MOSI_PIN
#define SD_MOSI_PIN 18               // D10
#endif
#ifndef SD_CS_PIN
#define SD_CS_PIN 21                 // D3
#endif
#ifndef LED_PIN
#define LED_PIN 15                   // yellow user LED
#endif
#ifndef LED_IS_RGB
#define LED_IS_RGB 0
#endif
#ifndef LED_ACTIVE_LOW
#define LED_ACTIVE_LOW 1
#endif

#else
// Espressif ESP32-C6-DevKitC-1 (default). GPIO16/17 are wired to the on-board
// USB-UART bridge, so the FC link uses GPIO4/5 instead.
#ifndef FC_UART_RX_PIN
#define FC_UART_RX_PIN 4
#endif
#ifndef FC_UART_TX_PIN
#define FC_UART_TX_PIN 5
#endif
#ifndef SD_SCK_PIN
#define SD_SCK_PIN 21
#endif
#ifndef SD_MISO_PIN
#define SD_MISO_PIN 20
#endif
#ifndef SD_MOSI_PIN
#define SD_MOSI_PIN 19
#endif
#ifndef SD_CS_PIN
#define SD_CS_PIN 18
#endif
#ifndef LED_PIN
#define LED_PIN 8                    // on-board WS2812 RGB LED
#endif
#ifndef LED_IS_RGB
#define LED_IS_RGB 1
#endif
#ifndef LED_ACTIVE_LOW
#define LED_ACTIVE_LOW 0
#endif
#endif

// ---------------------------------------------------------------------------
// microSD (Adafruit 4682 breakout, SPI mode - the C6 has no SDMMC host)
// ---------------------------------------------------------------------------
#ifndef SD_SPI_HZ
#define SD_SPI_HZ 20000000           // drop to 10 MHz for long jumper wires
#endif
#ifndef SD_MOUNT_POINT
#define SD_MOUNT_POINT "/sd"
#endif

// ---------------------------------------------------------------------------
// Status LED brightness (RGB only)
// ---------------------------------------------------------------------------
#ifndef LED_RGB_BRIGHTNESS
#define LED_RGB_BRIGHTNESS 40
#endif

// ---------------------------------------------------------------------------
// WiFi access point + web page (logs, settings). SSID/password defaults;
// the settings page can change them.
// ---------------------------------------------------------------------------
#ifndef ENABLE_WIFI_AP
#define ENABLE_WIFI_AP 1               // build with -D ENABLE_WIFI_AP=0 for no radio at all
#endif
#ifndef WIFI_AP_SSID
#define WIFI_AP_SSID "ArduLogger"
#endif
#ifndef WIFI_AP_PASSWORD
#define WIFI_AP_PASSWORD "ardulogger"  // >= 8 characters, or "" for an open AP
#endif
#ifndef WIFI_AP_ONLY_DISARMED
#define WIFI_AP_ONLY_DISARMED 1        // radio off whenever the FC reports armed
#endif
#ifndef WIFI_EXT_ANTENNA
#define WIFI_EXT_ANTENNA 0             // XIAO only: default antenna (settings page can change it)
#endif
#ifndef WIFI_AP_ON_DELAY_S
#define WIFI_AP_ON_DELAY_S 5           // default; adjustable on the settings page
#endif

// Periodic status line on the USB serial console.
#ifndef STATUS_PRINT_MS
#define STATUS_PRINT_MS 5000
#endif
