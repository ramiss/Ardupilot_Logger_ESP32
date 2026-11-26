// MAVLink remote-logging client (the "logger" end of AP_Logger_MAVLink).
//
// Runs entirely in the UART task: it is fed every parsed MAVLink message,
// sends START/STOP/ACK/NACK/HEARTBEAT itself, and hands data to the SD writer
// through a non-blocking SpscRing. Nothing here ever waits on storage.
#pragma once
#include <stdint.h>
#include "lc_config.h"
#include "lc_mavlink.h"
#include "lc_shared.h"
#include "gap_tracker.h"
#include "spsc_ring.h"

#ifndef LC_SEND_STATUSTEXT
#define LC_SEND_STATUSTEXT 1   // short STATUSTEXT to the FC/GCS on session open/close and SD errors
#endif

class LogReceiver {
public:
    typedef void (*SendFn)(void* ctx, const uint8_t* buf, uint16_t len);
    typedef void (*TextFn)(void* ctx, const char* line);

    void init(SpscRing* ring, WriterStatus* ws, ReceiverStatus* rs, const RuntimeConfig* cfg,
              SendFn send, TextFn text, void* ctx, uint8_t mav_chan, uint32_t now_ms);

    // A complete, CRC-checked message from the FC link. now_us is the local
    // monotonic clock (microseconds since boot) at the moment it was parsed.
    void on_message(const mavlink_message_t& msg, uint32_t now_ms, uint64_t now_us);

    // Call often (every few ms, and after each batch of received bytes).
    void tick(uint32_t now_ms);

    void note_parse_error() { rs_->parse_errors.fetch_add(1, std::memory_order_relaxed); }

    bool session_active() const { return active_; }

private:
    // --- outgoing ---
    void send_msg(const mavlink_message_t& m);
    void send_block_status(uint32_t seq, uint8_t status);
    void send_heartbeat();
    void send_start(uint32_t now_ms);
    void send_stop(uint32_t now_ms);
    void statustext(uint8_t severity, const char* fmt, ...);
    void diag(const char* fmt, ...);
    static void nack_cb(void* self, uint32_t seq);

    // --- incoming ---
    void handle_block(const mavlink_message_t& msg, uint32_t now_ms);
    void handle_system_time(const mavlink_message_t& msg, uint32_t now_ms, uint64_t now_us);
    void log_tlog(const mavlink_message_t& msg, uint64_t now_us);

    // --- sessions ---
    void open_session(uint32_t now_ms, const char* why);
    void close_session(uint32_t now_ms, const char* why, bool stop_fc);

    // --- writer queue ---
    bool queue_ctrl(uint8_t type, int64_t arg = 0);
    bool flush_ctrl();

    SpscRing* ring_ = nullptr;
    WriterStatus* ws_ = nullptr;
    ReceiverStatus* rs_ = nullptr;
    const RuntimeConfig* cfg_ = nullptr;
    SendFn send_ = nullptr;
    TextFn text_ = nullptr;
    void* ctx_ = nullptr;
    uint8_t chan_ = 0;

    GapTracker gap_;
    GapTracker::Counters gap_prev_;   // counters already folded into rs_ totals

    bool active_ = false;
    bool block0_seen_ = false;
    uint32_t block0_ms_ = 0;
    uint32_t last_block_ms_ = 0;
    uint32_t session_blocks_ = 0;
    uint32_t hold_since_ms_ = 0;      // 0 = queue not currently refusing blocks
    bool hold_active_ = false;

    uint32_t next_hb_ms_ = 0;
    uint32_t next_start_ms_ = 0;
    uint32_t last_stop_ms_ = 0;
    uint32_t ignore_blocks_until_ms_ = 0;
    bool stop_sent_once_ = false;
    uint32_t restart_seen_ = 0;
    uint32_t last_sd_state_ = SD_NOT_MOUNTED;

    bool fc_armed_ = false;           // from the FC heartbeat
    bool session_armed_seen_ = false; // FC was armed at some point during this session
    uint32_t disarm_ms_ = 0;          // when the FC disarmed during this session (0 = not)
    uint32_t last_hb_ms_ = 0;
    uint32_t last_any_block_ms_ = 0;  // any block for us, even one whose ACK was withheld
    bool rescue_start_ = false;       // START sent mid-session because the FC went silent while armed

    uint32_t fc_boot_ms_ = 0;         // last SYSTEM_TIME.time_boot_ms (reboot detection)
    bool fc_boot_ms_valid_ = false;

    // Time base for tlog timestamps.
    bool time_valid_ = false;
    int64_t unix_offset_us_ = 0;      // unix_us = local_us + offset
    bool session_boot_relative_ = false;

    struct Ctrl { uint8_t type; int64_t arg; };
    Ctrl ctrl_[8];
    uint8_t ctrl_n_ = 0;
};
