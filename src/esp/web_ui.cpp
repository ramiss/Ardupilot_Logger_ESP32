// WiFi access point + web page: list / download / delete logs, change settings.
//
// The AP is up only while the FC is disarmed (WIFI_AP_ONLY_DISARMED, default):
// it comes up g_wifi.on_delay_s after disarm (or at boot with no FC) and is
// switched off the moment the FC reports armed, so the radio never runs in flight.
#include "app.h"

#if ENABLE_WIFI_AP
#include <Arduino.h>
#include <SD.h>
#include <WebServer.h>
#include <WiFi.h>
#include <dirent.h>
#include <sys/stat.h>
#include <algorithm>
#include <map>
#include "lc_config.h"
#include "settings.h"

static WebServer s_server(80);
static bool s_ap_up = false;
static bool s_server_started = false;
static uint32_t s_ap_restart_at = 0;   // apply new SSID/password shortly after saving

static const String kDir = String(SD_MOUNT_POINT "/") + LC_LOG_DIR;

// ---------------------------------------------------------------------------
// helpers
// ---------------------------------------------------------------------------

static bool valid_log_name(const String& n) {
    if (n.length() < 12 || n.length() > 13) return false;
    for (int i = 0; i < 8; i++) if (!isDigit(n[i])) return false;
    const String ext = n.substring(8);
    return ext == ".BIN" || ext == ".tlog";
}

static bool valid_log_number(const String& s) {
    if (s.length() != 8) return false;
    for (int i = 0; i < 8; i++) if (!isDigit(s[i])) return false;
    return true;
}

static bool is_active_number(uint32_t n) {
    const uint32_t open_num = g_writer_status.file_number.load();
    return open_num != 0 && n == open_num;
}

static String html_escape(const char* s) {
    String o;
    for (; *s; s++) {
        switch (*s) {
        case '&': o += "&amp;"; break;
        case '<': o += "&lt;"; break;
        case '>': o += "&gt;"; break;
        case '"': o += "&quot;"; break;
        case '\'': o += "&#39;"; break;
        default: o += *s;
        }
    }
    return o;
}

static String fmt_size(long long b) {
    if (b < 0) return "–";
    if (b < 1024) return String((long)b) + " B";
    if (b < 1024LL * 1024) return String(b / 1024.0, 1) + " KB";
    if (b < 1024LL * 1024 * 1024) return String(b / (1024.0 * 1024.0), 1) + " MB";
    return String(b / (1024.0 * 1024.0 * 1024.0), 2) + " GB";
}

static const char kStyle[] PROGMEM =
    "<meta charset=utf-8><meta name=viewport content='width=device-width,initial-scale=1'>"
    "<style>"
    ":root{--bg:#f4f6f5;--panel:#fff;--fg:#1a211e;--mut:#5d6a64;--line:#d3dbd7;--acc:#0d7a5f;--bad:#b3261e;--warnbg:#fff1e8}"
    "@media(prefers-color-scheme:dark){:root{--bg:#121715;--panel:#1a211e;--fg:#e2eae6;--mut:#99a7a0;--line:#34403a;"
    "--acc:#3fd0a5;--bad:#ff8a80;--warnbg:#2d1d14;color-scheme:dark}}"
    "body{font:15px/1.5 system-ui,-apple-system,'Segoe UI',sans-serif;background:var(--bg);color:var(--fg);"
    "margin:0;padding:16px}main{max-width:760px;margin:0 auto;display:flex;flex-direction:column;gap:16px}"
    "h1{font-size:1.35rem;margin:0}h2{font-size:1rem;margin:0 0 8px}"
    "nav{display:flex;gap:14px}a{color:var(--acc)}"
    ".card{background:var(--panel);border:1px solid var(--line);border-radius:8px;padding:14px}"
    ".mut{color:var(--mut)}.bad{color:var(--bad);font-weight:600}.ok{color:var(--acc);font-weight:600}"
    "table{border-collapse:collapse;width:100%}td,th{padding:7px 8px 7px 0;border-bottom:1px solid var(--line);"
    "text-align:left;font-variant-numeric:tabular-nums;vertical-align:middle}th{font-size:.78rem;color:var(--mut);"
    "text-transform:uppercase;letter-spacing:.05em}.wrap{overflow-x:auto}"
    "button{font:inherit;border-radius:6px;border:1px solid var(--line);background:var(--panel);color:var(--fg);"
    "padding:5px 12px;cursor:pointer}button.del{color:var(--bad)}button.pri{background:var(--acc);color:var(--bg);"
    "border-color:var(--acc)}form.inl{display:inline;margin:0}"
    ".grid{display:grid;grid-template-columns:minmax(0,1fr) 150px;gap:10px 14px;align-items:center}"
    ".grid label{display:block}.grid small{display:block;color:var(--mut)}input{font:inherit;padding:5px 8px;"
    "border:1px solid var(--line);border-radius:6px;background:var(--bg);color:var(--fg);width:100%;box-sizing:border-box}"
    "input[type=checkbox]{width:auto}.msg{padding:9px 12px;border-radius:6px;background:var(--warnbg)}"
    "@media(max-width:520px){.grid{grid-template-columns:minmax(0,1fr)}}"
    "</style>";

static void page_start(String& h, const char* title) {
    h.reserve(6000);
    h += "<!doctype html><html><head><title>";
    h += title;
    h += "</title>";
    h += FPSTR(kStyle);
    h += "</head><body><main><header><h1>ArduPilot logger</h1>"
         "<nav><a href='/'>Logs</a><a href='/settings'>Settings</a></nav></header>";
}

static void page_end(String& h) { h += "</main></body></html>"; }

static void status_card(String& h) {
    const ReceiverStatus& r = g_rx_status;
    const WriterStatus& w = g_writer_status;
    const bool fc = r.fc_seen && millis() - r.last_fc_heartbeat_ms < 3000;
    h += "<section class=card><h2>Status</h2><div>FC: ";
    h += fc ? "<span class=ok>connected</span>" : "<span class=mut>no heartbeat</span>";
    h += " &middot; Logging: ";
    h += r.session_active ? "<span class=ok>recording</span>" : "idle";
    h += " &middot; SD card: ";
    h += w.sd_state == SD_READY ? "<span class=ok>ok</span>"
                                : (w.sd_state == SD_ERROR ? "<span class=bad>error</span>" : "–");
    if (w.sd_state == SD_READY) {
        const uint64_t total = SD.totalBytes(), used = SD.usedBytes();
        h += ", " + fmt_size((long long)(total - used)) + " free of " + fmt_size((long long)total);
    }
    h += "</div><div class=mut>Since boot: from FC " + String(r.bytes_rx.load()) + " bytes, " +
         String(r.packets_rx.load()) + " MAVLink packets, " + String(r.parse_errors.load()) + " bad packets; ";
    h += String(r.blocks_rx.load()) + " blocks, " + String(r.nacks_sent.load()) + " NACKs, " +
         String(r.abandoned.load()) + " abandoned, lost " +
         fmt_size(r.dropped_bin_bytes.load() + w.discarded_bin_bytes.load()) + " BIN / " +
         fmt_size(r.dropped_tlog_bytes.load() + w.discarded_tlog_bytes.load()) + " tlog, " +
         String(w.io_errors.load()) + " SD errors";
    h += "</div></section>";
}

// ---------------------------------------------------------------------------
// pages
// ---------------------------------------------------------------------------

struct LogPair { long long bin = -1, tlog = -1; };

static void handle_root() {
    String h;
    page_start(h, "Logs");
    if (s_server.hasArg("msg")) h += "<div class=msg>" + html_escape(s_server.arg("msg").c_str()) + "</div>";
    status_card(h);

    std::map<String, LogPair, std::greater<String>> logs;   // newest first
    DIR* d = opendir(kDir.c_str());
    if (d) {
        struct dirent* e;
        while ((e = readdir(d)) != nullptr) {
            const String n(e->d_name);
            if (!valid_log_name(n)) continue;
            struct stat st;
            const long long size = stat((kDir + "/" + n).c_str(), &st) == 0 ? (long long)st.st_size : -1;
            LogPair& p = logs[n.substring(0, 8)];
            if (n.endsWith(".BIN")) p.bin = size; else p.tlog = size;
        }
        closedir(d);
    }

    h += "<section class=card><h2>Logs</h2><div class=wrap><table><tr><th>Log</th><th>DataFlash</th>"
         "<th>Telemetry</th><th></th></tr>";
    for (const auto& kv : logs) {
        const String& num = kv.first;
        const bool active = is_active_number((uint32_t)num.toInt());
        h += "<tr><td>" + num + "</td><td>";
        if (kv.second.bin >= 0) {
            h += active ? String(".BIN ") : "<a href='/dl?f=" + num + ".BIN'>.BIN</a> ";
            h += "<span class=mut>" + fmt_size(kv.second.bin) + "</span>";
        }
        h += "</td><td>";
        if (kv.second.tlog >= 0) {
            h += active ? String(".tlog ") : "<a href='/dl?f=" + num + ".tlog'>.tlog</a> ";
            h += "<span class=mut>" + fmt_size(kv.second.tlog) + "</span>";
        }
        h += "</td><td>";
        if (active) {
            h += "<span class=ok>recording</span>";
        } else {
            h += "<form class=inl method=post action='/delete' onsubmit=\"return confirm('Delete log " + num +
                 " (.BIN and .tlog)? This cannot be undone.')\"><input type=hidden name=n value='" + num +
                 "'><button class=del>Delete</button></form>";
        }
        h += "</td></tr>";
    }
    if (logs.empty()) h += "<tr><td colspan=4 class=mut>No logs on the card yet.</td></tr>";
    h += "</table></div></section>";
    page_end(h);
    s_server.send(200, "text/html", h);
}

static void handle_download() {
    const String n = s_server.arg("f");
    if (!valid_log_name(n)) { s_server.send(400, "text/plain", "Bad file name."); return; }
    if (is_active_number((uint32_t)n.substring(0, 8).toInt())) {
        s_server.send(409, "text/plain", "This log is still being recorded.");
        return;
    }
    File f = SD.open(String("/") + LC_LOG_DIR + "/" + n, FILE_READ);
    if (!f) { s_server.send(404, "text/plain", "File not found."); return; }
    s_server.sendHeader("Content-Disposition", "attachment; filename=" + n);
    s_server.streamFile(f, "application/octet-stream");
    f.close();
}

static void redirect(const String& to) {
    s_server.sendHeader("Location", to);
    s_server.send(303, "text/plain", "");
}

static String url_encode(const String& v) {
    static const char* hex = "0123456789ABCDEF";
    String o;
    for (unsigned i = 0; i < v.length(); i++) {
        const uint8_t c = (uint8_t)v[i];
        if (isAlphaNumeric(c) || c == '-' || c == '_' || c == '.') {
            o += (char)c;
        } else {
            o += '%';
            o += hex[c >> 4];
            o += hex[c & 15];
        }
    }
    return o;
}

// Redirect to 'path' with a message shown at the top of that page.
static void redirect_msg(const char* path, const char* key, const String& text) {
    redirect(String(path) + "?" + key + "=" + url_encode(text));
}

static void handle_delete() {
    const String num = s_server.arg("n");
    if (!valid_log_number(num)) { redirect_msg("/", "msg", "Bad log number."); return; }
    if (is_active_number((uint32_t)num.toInt())) { redirect_msg("/", "msg", "Log " + num + " is being recorded."); return; }
    int removed = 0;
    for (const char* ext : {".BIN", ".tlog"}) {
        const String path = String("/") + LC_LOG_DIR + "/" + num + ext;
        if (SD.exists(path) && SD.remove(path)) removed++;
    }
    redirect_msg("/", "msg", removed ? "Deleted log " + num + "." : "Nothing to delete for log " + num + ".");
}

static void num_row(String& h, const char* id, const char* label, const char* help, uint32_t value,
                    uint32_t lo, uint32_t hi, const char* unit) {
    h += "<label for=";
    h += id;
    h += ">";
    h += label;
    h += "<small>";
    h += help;
    h += "</small></label><span><input type=number id=";
    h += id;
    h += " name=";
    h += id;
    h += " min=" + String(lo) + " max=" + String(hi) + " value=" + String(value) + "> <small>" + unit + "</small></span>";
}

static void handle_settings_get() {
    using L = SettingLimits;
    String h;
    page_start(h, "Settings");
    if (s_server.hasArg("saved")) h += "<div class=msg>Settings saved. They apply immediately and survive reboots.</div>";
    if (s_server.hasArg("err")) h += "<div class=msg>" + html_escape(s_server.arg("err").c_str()) + "</div>";

    h += "<form method=post action='/settings'><section class=card><h2>Recording</h2><div class=grid>";
    num_row(h, "sync_arm", "Save to card while armed", "How often buffered data is flushed to the card in flight.",
            g_cfg.sync_armed_ms, L::sync_min_ms, L::sync_max_ms, "ms");
    num_row(h, "sync_dis", "Save to card while disarmed",
            "Shorter means less is lost if the battery is unplugged right after landing.",
            g_cfg.sync_disarmed_ms, L::sync_min_ms, L::sync_max_ms, "ms");
    num_row(h, "idle", "Close the file after no data for",
            "ArduPilot keeps logging 15 s after disarm, so a file normally closes about 25 s after landing.",
            g_cfg.idle_close_ms / 1000, L::idle_min_s, L::idle_max_s, "s");
    num_row(h, "close_dis", "Close the file after disarm",
            "0 = off. Otherwise the file is closed this long after disarm, dropping the rest of ArduPilot's "
            "post-disarm logging.",
            g_cfg.close_after_disarm_ms / 1000, 0, L::close_max_s, "s");
    h += "<label for=tlog_blk>Put DataFlash blocks in the tlog<small>Off makes the tlog about half the size; "
         "the .BIN is unaffected.</small></label><span><input type=checkbox id=tlog_blk name=tlog_blk value=1";
    if (g_cfg.tlog_include_blocks) h += " checked";
    h += "></span></div></section>";

    h += "<section class=card><h2>WiFi</h2><div class=grid>";
    h += "<label for=ssid>Network name</label><span><input id=ssid name=ssid maxlength=32 required value=\"" +
         html_escape(g_wifi.ssid) + "\"></span>";
    h += "<label for=pass>Password<small>8–63 characters, or empty for an open network.</small></label>"
         "<span><input id=pass name=pass maxlength=63 value=\"" + html_escape(g_wifi.password) + "\"></span>";
    num_row(h, "wifi_dly", "Turn WiFi on after disarm", "WiFi is always off while the FC is armed.",
            g_wifi.on_delay_s, 0, L::wifi_delay_max_s, "s");
#if defined(BOARD_XIAO_ESP32C6)
    h += "<label for=ext_ant>Use external antenna<small>Only with an antenna plugged into the XIAO's U.FL "
         "connector; otherwise the on-board antenna is used.</small></label><span><input type=checkbox "
         "id=ext_ant name=ext_ant value=1";
    if (g_wifi.ext_antenna) h += " checked";
    h += "></span>";
#endif
    h += "</div><p class=mut>Changing the network name or password restarts WiFi; reconnect with the new details.</p>"
         "</section><div><button class=pri>Save settings</button></div></form>";

    h += "<form method=post action='/settings/reset' onsubmit=\"return confirm('Restore all settings to the "
         "firmware defaults?')\"><button>Restore defaults</button></form>";
    page_end(h);
    s_server.send(200, "text/html", h);
}

static bool arg_u32(const char* name, uint32_t lo, uint32_t hi, uint32_t* out, String* err, const char* label) {
    const String v = s_server.arg(name);
    if (v.length() == 0 || v.length() > 9) { *err = String(label) + ": enter a number."; return false; }
    for (unsigned i = 0; i < v.length(); i++) {
        if (!isDigit(v[i])) { *err = String(label) + ": enter a whole number."; return false; }
    }
    const uint32_t x = (uint32_t)v.toInt();
    if (x < lo || x > hi) {
        *err = String(label) + " must be between " + lo + " and " + hi + ".";
        return false;
    }
    *out = x;
    return true;
}

static void handle_settings_post() {
    using L = SettingLimits;
    String err;
    uint32_t sync_arm, sync_dis, idle_s, close_s, wifi_dly;
    if (!arg_u32("sync_arm", L::sync_min_ms, L::sync_max_ms, &sync_arm, &err, "Save to card while armed") ||
        !arg_u32("sync_dis", L::sync_min_ms, L::sync_max_ms, &sync_dis, &err, "Save to card while disarmed") ||
        !arg_u32("idle", L::idle_min_s, L::idle_max_s, &idle_s, &err, "Close the file after no data for") ||
        !arg_u32("close_dis", 0, L::close_max_s, &close_s, &err, "Close the file after disarm") ||
        !arg_u32("wifi_dly", 0, L::wifi_delay_max_s, &wifi_dly, &err, "Turn WiFi on after disarm")) {
        redirect_msg("/settings", "err", err);
        return;
    }
    const String ssid = s_server.arg("ssid"), pass = s_server.arg("pass");
    if (ssid.length() == 0 || ssid.length() > 32) { redirect_msg("/settings", "err", "Network name must be 1 to 32 characters."); return; }
    if (pass.length() != 0 && (pass.length() < 8 || pass.length() > 63)) {
        redirect_msg("/settings", "err", "Password must be empty or 8 to 63 characters.");
        return;
    }
#if defined(BOARD_XIAO_ESP32C6)
    const bool ext_ant = s_server.hasArg("ext_ant");
#else
    const bool ext_ant = false;
#endif
    const bool wifi_changed = ssid != g_wifi.ssid || pass != g_wifi.password || ext_ant != g_wifi.ext_antenna;

    // Keep a copy so a failed save can be rolled back.
    const WifiSettings old_wifi = g_wifi;
    const uint32_t old[5] = {g_cfg.sync_armed_ms, g_cfg.sync_disarmed_ms, g_cfg.idle_close_ms,
                             g_cfg.close_after_disarm_ms, g_cfg.tlog_include_blocks};
    g_cfg.sync_armed_ms = sync_arm;
    g_cfg.sync_disarmed_ms = sync_dis;
    g_cfg.idle_close_ms = idle_s * 1000;
    g_cfg.close_after_disarm_ms = close_s * 1000;
    g_cfg.tlog_include_blocks = s_server.hasArg("tlog_blk") ? 1 : 0;
    strlcpy(g_wifi.ssid, ssid.c_str(), sizeof(g_wifi.ssid));
    strlcpy(g_wifi.password, pass.c_str(), sizeof(g_wifi.password));
    g_wifi.on_delay_s = wifi_dly;
    g_wifi.ext_antenna = ext_ant;
    if (!settings_save(&err)) {
        g_wifi = old_wifi;
        g_cfg.sync_armed_ms = old[0];
        g_cfg.sync_disarmed_ms = old[1];
        g_cfg.idle_close_ms = old[2];
        g_cfg.close_after_disarm_ms = old[3];
        g_cfg.tlog_include_blocks = old[4];
        redirect_msg("/settings", "err", err);
        return;
    }
    console_line("settings saved from the web page");
    if (wifi_changed) s_ap_restart_at = millis() + 1500;   // let this response reach the browser first
    redirect("/settings?saved=1");
}

static void handle_settings_reset() {
    const String old_ssid = g_wifi.ssid, old_pass = g_wifi.password;
    const bool old_ant = g_wifi.ext_antenna;
    settings_reset();
    console_line("settings restored to defaults from the web page");
    if (old_ssid != g_wifi.ssid || old_pass != g_wifi.password || old_ant != g_wifi.ext_antenna)
        s_ap_restart_at = millis() + 1500;
    redirect("/settings?saved=1");
}

static void handle_status() {
    const ReceiverStatus& r = g_rx_status;
    const WriterStatus& w = g_writer_status;
    char b[900];
    snprintf(b, sizeof(b),
             "{\"fc_heartbeat_age_ms\":%lu,\"fc_armed\":%lu,\"session_active\":%lu,\"file_number\":%lu,"
             "\"bin_bytes\":%lu,\"tlog_bytes\":%lu,\"blocks_rx\":%lu,\"acks\":%lu,\"nacks\":%lu,"
             "\"recovered\":%lu,\"abandoned\":%lu,\"duplicates\":%lu,\"acks_deferred\":%lu,"
             "\"dropped_bin_bytes\":%lu,\"dropped_tlog_bytes\":%lu,\"orphan_blocks\":%lu,"
             "\"sd_state\":%lu,\"sd_io_errors\":%lu,\"remounts\":%lu,\"late_blocks\":%lu,"
             "\"max_sync_ms\":%lu,\"uart_overflows\":%lu,\"crc_errors\":%lu,\"gps_time\":%lu,"
             "\"settings\":{\"sync_armed_ms\":%lu,\"sync_disarmed_ms\":%lu,\"idle_close_ms\":%lu,"
             "\"close_after_disarm_ms\":%lu,\"tlog_include_blocks\":%lu,\"wifi_on_delay_s\":%lu}}",
             (unsigned long)(millis() - r.last_fc_heartbeat_ms.load()), (unsigned long)r.fc_armed.load(),
             (unsigned long)r.session_active.load(), (unsigned long)w.file_number.load(),
             (unsigned long)w.bin_bytes.load(), (unsigned long)w.tlog_bytes.load(),
             (unsigned long)r.blocks_rx.load(), (unsigned long)r.acks_sent.load(),
             (unsigned long)r.nacks_sent.load(), (unsigned long)r.recovered.load(),
             (unsigned long)r.abandoned.load(), (unsigned long)r.duplicates.load(),
             (unsigned long)r.acks_deferred.load(),
             (unsigned long)(r.dropped_bin_bytes.load() + w.discarded_bin_bytes.load()),
             (unsigned long)(r.dropped_tlog_bytes.load() + w.discarded_tlog_bytes.load()),
             (unsigned long)r.orphan_blocks.load(), (unsigned long)w.sd_state.load(),
             (unsigned long)w.io_errors.load(), (unsigned long)w.remounts.load(),
             (unsigned long)w.late_blocks.load(), (unsigned long)w.max_sync_ms.load(),
             (unsigned long)r.uart_overflows.load(), (unsigned long)r.parse_errors.load(),
             (unsigned long)r.time_valid.load(), (unsigned long)g_cfg.sync_armed_ms.load(),
             (unsigned long)g_cfg.sync_disarmed_ms.load(), (unsigned long)g_cfg.idle_close_ms.load(),
             (unsigned long)g_cfg.close_after_disarm_ms.load(), (unsigned long)g_cfg.tlog_include_blocks.load(),
             (unsigned long)g_wifi.on_delay_s);
    s_server.send(200, "application/json", b);
}

// ---------------------------------------------------------------------------
// AP control
// ---------------------------------------------------------------------------

static void select_antenna() {
#if defined(BOARD_XIAO_ESP32C6)
    // The XIAO's RF switch: WIFI_ENABLE (GPIO3) low enables it, WIFI_ANT_CONFIG
    // (GPIO14) picks the antenna. The Arduino variant sets the on-board one at boot.
    pinMode(WIFI_ENABLE, OUTPUT);
    digitalWrite(WIFI_ENABLE, LOW);
    pinMode(WIFI_ANT_CONFIG, OUTPUT);
    digitalWrite(WIFI_ANT_CONFIG, g_wifi.ext_antenna ? HIGH : LOW);
#endif
}

static void ap_up() {
    select_antenna();
    WiFi.mode(WIFI_AP);
    WiFi.softAP(g_wifi.ssid, g_wifi.password[0] ? g_wifi.password : nullptr);
    if (!s_server_started) {
        s_server.on("/", HTTP_GET, handle_root);
        s_server.on("/dl", HTTP_GET, handle_download);
        s_server.on("/delete", HTTP_POST, handle_delete);
        s_server.on("/settings", HTTP_GET, handle_settings_get);
        s_server.on("/settings", HTTP_POST, handle_settings_post);
        s_server.on("/settings/reset", HTTP_POST, handle_settings_reset);
        s_server.on("/status.json", HTTP_GET, handle_status);
        s_server.begin();
        s_server_started = true;
    }
    s_ap_up = true;
    char line[120];
    snprintf(line, sizeof(line), "WiFi on: network \"%s\", http://%s/%s", g_wifi.ssid,
             WiFi.softAPIP().toString().c_str(), g_wifi.ext_antenna ? " (external antenna)" : "");
    console_line(line);
}

static void ap_down(const char* why) {
    WiFi.softAPdisconnect(true);
    WiFi.mode(WIFI_OFF);
    s_ap_up = false;
    char line[64];
    snprintf(line, sizeof(line), "WiFi off (%s)", why);
    console_line(line);
}

void web_setup() {}   // the AP is brought up from web_loop() once it is safe

void web_loop() {
    static uint32_t disarmed_since = 0;
    const uint32_t now = millis();
#if WIFI_AP_ONLY_DISARMED
    const bool armed = g_rx_status.fc_armed.load() && now - g_rx_status.last_fc_heartbeat_ms.load() < 5000;
#else
    const bool armed = false;
#endif
    if (armed) {
        disarmed_since = 0;
        s_ap_restart_at = 0;
        if (s_ap_up) ap_down("FC armed");
    } else {
        if (disarmed_since == 0) disarmed_since = now | 1;
        if (!s_ap_up && now - disarmed_since >= g_wifi.on_delay_s * 1000UL) ap_up();
        if (s_ap_up && s_ap_restart_at && (int32_t)(now - s_ap_restart_at) >= 0) {
            s_ap_restart_at = 0;
            ap_down("applying new WiFi settings");
            ap_up();
        }
    }
    if (s_ap_up) s_server.handleClient();
}
#endif  // ENABLE_WIFI_AP
