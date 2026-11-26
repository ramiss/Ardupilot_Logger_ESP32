#include "log_receiver.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

static inline void put_be64(uint8_t* p, uint64_t v) {
    for (int i = 7; i >= 0; i--) { p[i] = (uint8_t)(v & 0xFF); v >>= 8; }
}

void LogReceiver::init(SpscRing* ring, WriterStatus* ws, ReceiverStatus* rs, const RuntimeConfig* cfg,
                       SendFn send, TextFn text, void* ctx, uint8_t mav_chan, uint32_t now_ms) {
    ring_ = ring;
    ws_ = ws;
    rs_ = rs;
    cfg_ = cfg;
    send_ = send;
    text_ = text;
    ctx_ = ctx;
    chan_ = mav_chan;
    gap_.reset(now_ms);
    gap_prev_ = GapTracker::Counters();
    next_hb_ms_ = now_ms;
    next_start_ms_ = now_ms + 500;   // give the FC link a moment after boot
    restart_seen_ = ws_->restart_request.load(std::memory_order_relaxed);
}

// ----------------------------------------------------------------------------
// Outgoing
// ----------------------------------------------------------------------------

void LogReceiver::send_msg(const mavlink_message_t& m) {
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    const uint16_t n = mavlink_msg_to_send_buffer(buf, &m);
    send_(ctx_, buf, n);
}

void LogReceiver::send_block_status(uint32_t seq, uint8_t status) {
    mavlink_message_t m;
    mavlink_msg_remote_log_block_status_pack_chan(LC_OUR_SYSID, LC_OUR_COMPID, chan_, &m,
                                                  LC_FC_SYSID, LC_FC_COMPID, seq, status);
    send_msg(m);
}

void LogReceiver::send_heartbeat() {
    const uint32_t sd = ws_->sd_state.load(std::memory_order_relaxed);
    mavlink_message_t m;
    mavlink_msg_heartbeat_pack_chan(LC_OUR_SYSID, LC_OUR_COMPID, chan_, &m,
                                    MAV_TYPE_ONBOARD_CONTROLLER, MAV_AUTOPILOT_INVALID,
                                    0, 0,
                                    sd == SD_ERROR ? MAV_STATE_CRITICAL : MAV_STATE_ACTIVE);
    send_msg(m);
}

void LogReceiver::send_start(uint32_t now_ms) {
    send_block_status(MAV_REMOTE_LOG_DATA_BLOCK_START, MAV_REMOTE_LOG_DATA_BLOCK_ACK);
    rs_->starts_sent.fetch_add(1, std::memory_order_relaxed);
    next_start_ms_ = now_ms + LC_START_INTERVAL_MS;
}

void LogReceiver::send_stop(uint32_t now_ms) {
    // Sent twice back-to-back: it is tiny and a lost STOP costs a whole log.
    send_block_status(MAV_REMOTE_LOG_DATA_BLOCK_STOP, MAV_REMOTE_LOG_DATA_BLOCK_ACK);
    send_block_status(MAV_REMOTE_LOG_DATA_BLOCK_STOP, MAV_REMOTE_LOG_DATA_BLOCK_ACK);
    rs_->stops_sent.fetch_add(1, std::memory_order_relaxed);
    last_stop_ms_ = now_ms;
    stop_sent_once_ = true;
    // START follows shortly; the FC handles them in order (STOP drops the
    // client, START registers a new one and restarts at seqno 0).
    next_start_ms_ = now_ms + 200;
    // Blocks of the old log may still be in flight (FC UART buffer). Ignore
    // everything until a little after the START, so a stale low seqno cannot
    // open a session. A genuine new-log block is simply resent 100 ms later.
    ignore_blocks_until_ms_ = now_ms + 200 + 300;
}

void LogReceiver::statustext(uint8_t severity, const char* fmt, ...) {
    char text[MAVLINK_MSG_STATUSTEXT_FIELD_TEXT_LEN + 1];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(text, sizeof(text), fmt, ap);
    va_end(ap);
    diag("%s", text);
#if LC_SEND_STATUSTEXT
    mavlink_message_t m;
    char field[MAVLINK_MSG_STATUSTEXT_FIELD_TEXT_LEN];
    memset(field, 0, sizeof(field));
    const size_t tl = strlen(text);
    memcpy(field, text, tl < sizeof(field) ? tl : sizeof(field));   // NUL not required when full
    mavlink_msg_statustext_pack_chan(LC_OUR_SYSID, LC_OUR_COMPID, chan_, &m, severity, field, 0, 0);
    send_msg(m);
#else
    (void)severity;
#endif
}

void LogReceiver::diag(const char* fmt, ...) {
    if (!text_) return;
    char line[160];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(line, sizeof(line), fmt, ap);
    va_end(ap);
    text_(ctx_, line);
}

void LogReceiver::nack_cb(void* self, uint32_t seq) {
    static_cast<LogReceiver*>(self)->send_block_status(seq, MAV_REMOTE_LOG_DATA_BLOCK_NACK);
}

// ----------------------------------------------------------------------------
// Writer queue
// ----------------------------------------------------------------------------

bool LogReceiver::queue_ctrl(uint8_t type, int64_t arg) {
    if (ctrl_n_ >= sizeof(ctrl_) / sizeof(ctrl_[0])) {
        diag("ctrl queue overflow (type %u)", type);   // cannot happen in practice
        return false;
    }
    ctrl_[ctrl_n_++] = Ctrl{type, arg};
    flush_ctrl();
    return true;
}

// Control records must reach the writer in order and before any later data,
// so data pushes are refused while any control record is still pending.
bool LogReceiver::flush_ctrl() {
    uint8_t done = 0;
    while (done < ctrl_n_) {
        const Ctrl& c = ctrl_[done];
        bool ok;
        if (c.type == REC_TIME_FIXUP) {
            uint8_t p[8];
            uint64_t v = (uint64_t)c.arg;
            for (int i = 0; i < 8; i++) { p[i] = (uint8_t)(v & 0xFF); v >>= 8; }
            ok = ring_->push(c.type, p, 8);
        } else {
            ok = ring_->push(c.type, nullptr, 0);
        }
        if (!ok) break;
        done++;
    }
    if (done) {
        memmove(ctrl_, ctrl_ + done, (ctrl_n_ - done) * sizeof(Ctrl));
        ctrl_n_ -= done;
    }
    return ctrl_n_ == 0;
}

// ----------------------------------------------------------------------------
// Sessions
// ----------------------------------------------------------------------------

void LogReceiver::open_session(uint32_t now_ms, const char* why) {
    queue_ctrl(REC_SESSION_OPEN);
    active_ = true;
    block0_seen_ = false;
    session_blocks_ = 0;
    last_block_ms_ = now_ms;
    hold_since_ms_ = 0;
    hold_active_ = false;
    gap_.reset(now_ms);
    gap_prev_ = GapTracker::Counters();
    session_boot_relative_ = !time_valid_;
    session_armed_seen_ = fc_armed_;
    disarm_ms_ = 0;
    rescue_start_ = false;
    rs_->session_active.store(1, std::memory_order_relaxed);
    rs_->sessions.fetch_add(1, std::memory_order_relaxed);
    rs_->session_highest_seq.store(0, std::memory_order_relaxed);
    rs_->session_missing.store(0, std::memory_order_relaxed);
    diag("session open (%s)%s", why, time_valid_ ? "" : ", tlog time boot-relative until GPS time");
}

void LogReceiver::close_session(uint32_t now_ms, const char* why, bool stop_fc) {
    if (!active_) return;
    queue_ctrl(REC_SESSION_CLOSE);
    active_ = false;
    rs_->session_active.store(0, std::memory_order_relaxed);
    const GapTracker::Counters& c = gap_.counters();
    statustext(MAV_SEVERITY_INFO, "Logger: log closed (%s) %lu blk, %lu NACK, %lu lost",
               why, (unsigned long)session_blocks_, (unsigned long)c.nacks_sent,
               (unsigned long)(c.abandoned + gap_.missing_count()));
    if (stop_fc) {
        send_stop(now_ms);
    } else {
        next_start_ms_ = now_ms + 200;
    }
}

// ----------------------------------------------------------------------------
// Incoming
// ----------------------------------------------------------------------------

void LogReceiver::on_message(const mavlink_message_t& msg, uint32_t now_ms, uint64_t now_us) {
    rs_->packets_rx.fetch_add(1, std::memory_order_relaxed);

    switch (msg.msgid) {
    case MAVLINK_MSG_ID_REMOTE_LOG_DATA_BLOCK:
        handle_block(msg, now_ms);
        break;
    case MAVLINK_MSG_ID_HEARTBEAT:
        if (msg.sysid == LC_FC_SYSID && msg.compid == LC_FC_COMPID) {
            rs_->last_fc_heartbeat_ms.store(now_ms, std::memory_order_relaxed);
            rs_->fc_seen.store(1, std::memory_order_relaxed);
            const uint8_t base_mode = mavlink_msg_heartbeat_get_base_mode(&msg);
            const bool armed = (base_mode & MAV_MODE_FLAG_SAFETY_ARMED) != 0;
            rs_->fc_armed.store(armed ? 1 : 0, std::memory_order_relaxed);
            last_hb_ms_ = now_ms;
            if (armed) {
                // Arming restarts the idle timer: a log held open while disarmed
                // has (rightly) seen no data for a while and must not idle-close
                // before the flight's first block arrives.
                if (!fc_armed_ && active_) last_block_ms_ = now_ms;
                session_armed_seen_ = true;
                disarm_ms_ = 0;
            } else if (fc_armed_ && active_) {
                disarm_ms_ = now_ms | 1;   // never 0
            }
            fc_armed_ = armed;
        }
        break;
    case MAVLINK_MSG_ID_SYSTEM_TIME:
        if (msg.sysid == LC_FC_SYSID && msg.compid == LC_FC_COMPID) {
            handle_system_time(msg, now_ms, now_us);
        }
        break;
    default:
        break;
    }

    // Every received packet goes to the tlog while a session is open (after the
    // block handling above, so the block that opens a session is in it too).
    if (active_ && (cfg_->tlog_include_blocks.load(std::memory_order_relaxed) ||
                    msg.msgid != MAVLINK_MSG_ID_REMOTE_LOG_DATA_BLOCK)) {
        log_tlog(msg, now_us);
    }
}

void LogReceiver::log_tlog(const mavlink_message_t& msg, uint64_t now_us) {
    uint8_t ts[8];
    const uint64_t t = time_valid_ ? (uint64_t)((int64_t)now_us + unix_offset_us_) : now_us;
    put_be64(ts, t);
    uint8_t pkt[MAVLINK_MAX_PACKET_LEN];
    const uint16_t n = mavlink_msg_to_send_buffer(pkt, &msg);
    if (!flush_ctrl() || !ring_->push(REC_TLOG, ts, 8, pkt, n, LC_TLOG_RESERVE_BYTES)) {
        rs_->dropped_tlog_bytes.fetch_add(8u + n, std::memory_order_relaxed);
    }
}

void LogReceiver::handle_system_time(const mavlink_message_t& msg, uint32_t now_ms, uint64_t now_us) {
    // FC reboot detection: its boot clock went backwards. The rebooted FC has
    // no logging client, so waiting for the 10 s idle timeout would lose 10 s
    // of flight; START it again right away instead.
    const uint32_t boot_ms = mavlink_msg_system_time_get_time_boot_ms(&msg);
    if (fc_boot_ms_valid_ && boot_ms + 2000 < fc_boot_ms_) {
        rs_->fc_reboots.fetch_add(1, std::memory_order_relaxed);
        diag("FC rebooted (boot time %lu -> %lu ms)", (unsigned long)fc_boot_ms_, (unsigned long)boot_ms);
        close_session(now_ms, "FC rebooted", false);
        next_start_ms_ = now_ms;   // START on the next tick
    }
    fc_boot_ms_ = boot_ms;
    fc_boot_ms_valid_ = true;

    const uint64_t unix_us = mavlink_msg_system_time_get_time_unix_usec(&msg);
    if (unix_us < LC_MIN_VALID_UNIX_US) return;   // FC has no GPS time yet
    const int64_t off = (int64_t)unix_us - (int64_t)now_us;
    if (!time_valid_) {
        time_valid_ = true;
        unix_offset_us_ = off;
        rs_->time_valid.store(1, std::memory_order_relaxed);
        diag("GPS time valid (unix %llu us)", (unsigned long long)unix_us);
        if (active_ && session_boot_relative_) {
            // Every tlog record queued so far in this session has a boot-relative
            // stamp; the writer rewrites them in place by adding 'off'.
            queue_ctrl(REC_TIME_FIXUP, off);
            session_boot_relative_ = false;
        }
        return;
    }
    // Follow the FC clock only if it steps by more than a second; otherwise keep
    // the local monotonic clock, which is smoother than the MAVLink arrival time.
    const int64_t d = off - unix_offset_us_;
    if (d > 1000000 || d < -1000000) {
        diag("GPS time stepped by %lld ms", (long long)(d / 1000));
        unix_offset_us_ = off;
    }
}

void LogReceiver::handle_block(const mavlink_message_t& msg, uint32_t now_ms) {
    if (msg.sysid != LC_FC_SYSID ||
        mavlink_msg_remote_log_data_block_get_target_system(&msg) != LC_OUR_SYSID ||
        mavlink_msg_remote_log_data_block_get_target_component(&msg) != LC_OUR_COMPID) {
        rs_->wrong_target.fetch_add(1, std::memory_order_relaxed);
        return;
    }
    const uint32_t seq = mavlink_msg_remote_log_data_block_get_seqno(&msg);
    if (seq >= MAV_REMOTE_LOG_DATA_BLOCK_STOP) return;   // never valid for data
    last_any_block_ms_ = now_ms;

    if (!active_) {
        if ((int32_t)(now_ms - ignore_blocks_until_ms_) < 0) {
            rs_->stale_blocks.fetch_add(1, std::memory_order_relaxed);
            return;
        }
        if (seq < LC_EARLY_SEQ_MAX) {
            open_session(now_ms, seq == 0 ? "seqno 0" : "early seqno, block 0 pending");
        } else {
            // A log we did not see start (we rebooted mid-log, or the FC kept
            // us as its client after we closed). Without its first blocks
            // (FMT headers) it cannot be parsed, so ask the FC for a fresh log.
            rs_->orphan_blocks.fetch_add(1, std::memory_order_relaxed);
            if (!stop_sent_once_ || now_ms - last_stop_ms_ > LC_ORPHAN_GRACE_MS) {
                diag("orphan block %lu: sending STOP+START for a fresh log", (unsigned long)seq);
                send_stop(now_ms);
            }
            return;
        }
    } else if (seq == 0 && (rescue_start_ || (block0_seen_ && now_ms - block0_ms_ > LC_BLOCK0_RESTART_MS))) {
        // The FC started a new log at seqno 0. A resend of the session's own
        // block 0 cannot arrive this late: the FC resends every 100 ms and we
        // ACK every copy. (Only block 0 is used: an *old* block with a small
        // seqno can legitimately arrive hundreds of blocks late, because the
        // FC keeps resending one unacked block while newer ones stream past.)
        close_session(now_ms, "seqno restart", false);
        open_session(now_ms, "seqno restart");
    }

    // Hand the block to the SD writer. If the queue is full, withhold the ACK:
    // the FC keeps the block and resends it 100 ms later, so nothing is lost.
    uint8_t seqle[4] = {(uint8_t)seq, (uint8_t)(seq >> 8), (uint8_t)(seq >> 16), (uint8_t)(seq >> 24)};
    // The parser zero-extends MAVLink 2 trimmed payloads, so this is always
    // the full 200 bytes (trailing zero bytes of the block included).
    uint8_t block[LC_BLOCK_SIZE];
    mavlink_msg_remote_log_data_block_get_data(&msg, block);

    if (!flush_ctrl() || !ring_->push(REC_BIN_BLOCK, seqle, 4, block, LC_BLOCK_SIZE, LC_BIN_RESERVE_BYTES)) {
        if (!hold_active_) { hold_active_ = true; hold_since_ms_ = now_ms; }
        if (now_ms - hold_since_ms_ < LC_ACK_HOLD_MAX_MS) {
            rs_->acks_deferred.fetch_add(1, std::memory_order_relaxed);
            return;    // no ACK, not marked received: the FC will resend
        }
        // Queue stuck for too long: keep the FC link alive and count the loss.
        rs_->dropped_bin_bytes.fetch_add(LC_BLOCK_SIZE, std::memory_order_relaxed);
    } else {
        hold_active_ = false;
    }

    if (rescue_start_ && seq >= LC_EARLY_SEQ_MAX) rescue_start_ = false;   // the FC had kept us after all

    send_block_status(seq, MAV_REMOTE_LOG_DATA_BLOCK_ACK);
    rs_->acks_sent.fetch_add(1, std::memory_order_relaxed);
    rs_->blocks_rx.fetch_add(1, std::memory_order_relaxed);

    gap_.on_block(seq, now_ms);
    if (seq == 0 && !block0_seen_) { block0_seen_ = true; block0_ms_ = now_ms; }
    session_blocks_++;
    last_block_ms_ = now_ms;
    rs_->last_block_ms.store(now_ms, std::memory_order_relaxed);
    rs_->session_highest_seq.store(gap_.next_expected() - 1, std::memory_order_relaxed);
}

// ----------------------------------------------------------------------------
// Periodic
// ----------------------------------------------------------------------------

void LogReceiver::tick(uint32_t now_ms) {
    if ((int32_t)(now_ms - next_hb_ms_) >= 0) {
        send_heartbeat();
        next_hb_ms_ = now_ms + 1000;
    }

    flush_ctrl();

    // SD state changes -> tell the pilot.
    const uint32_t sd = ws_->sd_state.load(std::memory_order_relaxed);
    if (sd != last_sd_state_) {
        if (sd == SD_ERROR) statustext(MAV_SEVERITY_ERROR, "Logger: SD card error");
        else if (sd == SD_READY && last_sd_state_ == SD_ERROR) statustext(MAV_SEVERITY_NOTICE, "Logger: SD card OK");
        last_sd_state_ = sd;
    }

    // The writer recovered from an SD error: the files of the current session
    // are gone, so restart the FC's log from seqno 0 into a new file pair.
    const uint32_t rr = ws_->restart_request.load(std::memory_order_relaxed);
    if (rr != restart_seen_) {
        restart_seen_ = rr;
        if (active_) close_session(now_ms, "SD recovered", true);
    }

    if (active_) {
        gap_.tick(now_ms, &LogReceiver::nack_cb, this);

        // Fold gap counters into the global totals.
        const GapTracker::Counters& c = gap_.counters();
        rs_->nacks_sent.fetch_add(c.nacks_sent - gap_prev_.nacks_sent, std::memory_order_relaxed);
        rs_->recovered.fetch_add(c.recovered - gap_prev_.recovered, std::memory_order_relaxed);
        rs_->abandoned.fetch_add(c.abandoned - gap_prev_.abandoned, std::memory_order_relaxed);
        rs_->duplicates.fetch_add(c.duplicates - gap_prev_.duplicates, std::memory_order_relaxed);
        gap_prev_ = c;
        rs_->session_missing.store(gap_.missing_count(), std::memory_order_relaxed);

        const uint32_t close_after = cfg_->close_after_disarm_ms.load(std::memory_order_relaxed);
        const bool fc_alive = now_ms - last_hb_ms_ < 3000;
        if (fc_armed_ && fc_alive && now_ms - last_any_block_ms_ > LC_ARMED_SILENCE_MS &&
            now_ms - last_block_ms_ > LC_ARMED_SILENCE_MS &&
            (int32_t)(now_ms - next_start_ms_) >= 0) {
            // Armed but silent: the FC dropped us. START again (it ignores this
            // if it still has us); its new log at seqno 0 goes to a new file.
            if (!rescue_start_) diag("FC armed but no log data for %u ms: sending START", LC_ARMED_SILENCE_MS);
            send_start(now_ms);
            rescue_start_ = true;
            rs_->rescue_starts.fetch_add(1, std::memory_order_relaxed);
        }
        if (close_after && disarm_ms_ && now_ms - disarm_ms_ >= close_after) {
            // Optional early close: the pilot may unplug the battery soon after
            // landing. Costs the rest of ArduPilot's 15 s post-disarm logging.
            close_session(now_ms, "disarmed", true);
        } else if (now_ms - last_block_ms_ > cfg_->idle_close_ms.load(std::memory_order_relaxed) &&
                   !(close_after && !session_armed_seen_ && fc_alive)) {
            // Blocks stopped (disarmed with LOG_FILE_DSRMROT=1, FC rebooted, or
            // the link died). STOP+START so the next log starts at seqno 0.
            // With close-after-disarm on, the log the FC starts right after that
            // STOP (it is still in its post-disarm logging window) is kept open
            // until the FC arms, so it becomes the next flight's file instead of
            // a stub of a few seconds.
            close_session(now_ms, "idle", true);
        }
    } else if ((int32_t)(now_ms - next_start_ms_) >= 0) {
        send_start(now_ms);
    }
}
