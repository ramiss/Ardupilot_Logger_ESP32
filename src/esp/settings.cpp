#include "settings.h"
#include <Preferences.h>
#include "board_config.h"

RuntimeConfig g_cfg;
WifiSettings g_wifi;

static const char* kNs = "logger";

static void wifi_defaults() {
    strlcpy(g_wifi.ssid, WIFI_AP_SSID, sizeof(g_wifi.ssid));
    strlcpy(g_wifi.password, WIFI_AP_PASSWORD, sizeof(g_wifi.password));
    g_wifi.on_delay_s = WIFI_AP_ON_DELAY_S;
    g_wifi.ext_antenna = WIFI_EXT_ANTENNA != 0;
}

static uint32_t clampu(uint32_t v, uint32_t lo, uint32_t hi) { return v < lo ? lo : (v > hi ? hi : v); }

void settings_load() {
    wifi_defaults();
    Preferences p;
    if (!p.begin(kNs, true)) return;   // nothing saved yet: keep defaults
    using L = SettingLimits;
    g_cfg.sync_armed_ms = clampu(p.getUInt("sync_arm", LC_SYNC_INTERVAL_MS), L::sync_min_ms, L::sync_max_ms);
    g_cfg.sync_disarmed_ms = clampu(p.getUInt("sync_dis", LC_SYNC_DISARMED_MS), L::sync_min_ms, L::sync_max_ms);
    g_cfg.idle_close_ms = clampu(p.getUInt("idle_ms", LC_SESSION_IDLE_MS), L::idle_min_s * 1000, L::idle_max_s * 1000);
    g_cfg.close_after_disarm_ms = clampu(p.getUInt("close_dis", LC_CLOSE_AFTER_DISARM_MS), 0, L::close_max_s * 1000);
    g_cfg.tlog_include_blocks = p.getUInt("tlog_blk", LC_TLOG_INCLUDE_LOG_BLOCKS) ? 1 : 0;
    if (p.isKey("ssid")) p.getString("ssid", g_wifi.ssid, sizeof(g_wifi.ssid));
    if (p.isKey("pass")) p.getString("pass", g_wifi.password, sizeof(g_wifi.password));
    g_wifi.on_delay_s = clampu(p.getUInt("wifi_dly", WIFI_AP_ON_DELAY_S), 0, L::wifi_delay_max_s);
    g_wifi.ext_antenna = p.getBool("ext_ant", WIFI_EXT_ANTENNA != 0);
    if (g_wifi.ssid[0] == 0) wifi_defaults();
    p.end();
}

bool settings_save(String* error) {
    const size_t pl = strlen(g_wifi.password);
    if (strlen(g_wifi.ssid) == 0) { *error = "WiFi name cannot be empty."; return false; }
    if (pl != 0 && (pl < 8 || pl > 63)) { *error = "WiFi password must be empty (open network) or 8 to 63 characters."; return false; }
    Preferences p;
    if (!p.begin(kNs, false)) { *error = "Could not open the settings store in flash."; return false; }
    p.putUInt("sync_arm", g_cfg.sync_armed_ms);
    p.putUInt("sync_dis", g_cfg.sync_disarmed_ms);
    p.putUInt("idle_ms", g_cfg.idle_close_ms);
    p.putUInt("close_dis", g_cfg.close_after_disarm_ms);
    p.putUInt("tlog_blk", g_cfg.tlog_include_blocks);
    p.putString("ssid", g_wifi.ssid);
    p.putString("pass", g_wifi.password);
    p.putUInt("wifi_dly", g_wifi.on_delay_s);
    p.putBool("ext_ant", g_wifi.ext_antenna);
    p.end();
    return true;
}

void settings_reset() {
    Preferences p;
    if (p.begin(kNs, false)) { p.clear(); p.end(); }
    g_cfg.sync_armed_ms = LC_SYNC_INTERVAL_MS;
    g_cfg.sync_disarmed_ms = LC_SYNC_DISARMED_MS;
    g_cfg.idle_close_ms = LC_SESSION_IDLE_MS;
    g_cfg.close_after_disarm_ms = LC_CLOSE_AFTER_DISARM_MS;
    g_cfg.tlog_include_blocks = LC_TLOG_INCLUDE_LOG_BLOCKS;
    wifi_defaults();
}
