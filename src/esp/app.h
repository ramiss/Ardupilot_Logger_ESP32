// Globals shared by the ESP32 application modules.
#pragma once
#include "board_config.h"
#include "lc_shared.h"

extern WriterStatus g_writer_status;
extern ReceiverStatus g_rx_status;

// Thread-safe line output to the USB serial console.
void console_line(const char* line);

#if ENABLE_WIFI_AP
void web_setup();
void web_loop();   // call from loop(); handles AP on/off and HTTP clients
#endif
