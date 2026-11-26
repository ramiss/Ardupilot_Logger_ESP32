// User settings, edited on the web page and kept in flash (NVS) across reboots.
#pragma once
#include <Arduino.h>
#include "lc_shared.h"

struct WifiSettings {
    char ssid[33];
    char password[65];      // "" = open network, otherwise 8..63 characters
    uint32_t on_delay_s;    // turn the AP on this long after disarm
    bool ext_antenna;       // XIAO ESP32C6: use the U.FL connector instead of the on-board antenna
};

extern RuntimeConfig g_cfg;     // read live by the logger tasks
extern WifiSettings g_wifi;

struct SettingLimits {
    static constexpr uint32_t sync_min_ms = 200, sync_max_ms = 10000;
    static constexpr uint32_t idle_min_s = 3, idle_max_s = 120;
    static constexpr uint32_t close_max_s = 120;
    static constexpr uint32_t wifi_delay_max_s = 120;
};

void settings_load();               // call once in setup(), before the tasks start
bool settings_save(String* error);  // validates g_cfg / g_wifi, writes flash
void settings_reset();              // back to compile-time defaults (and saved)
