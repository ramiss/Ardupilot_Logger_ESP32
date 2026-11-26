// Types shared between the UART/protocol task and the SD writer task.
#pragma once
#include <atomic>
#include <stdint.h>
#include "lc_config.h"

// Record types carried by SpscRing from LogReceiver to LogWriter.
enum RecType : uint8_t {
    REC_SESSION_OPEN  = 1,  // payload: none
    REC_SESSION_CLOSE = 2,  // payload: none
    REC_BIN_BLOCK     = 3,  // payload: uint32 seqno (LE) + 200 data bytes
    REC_TLOG          = 4,  // payload: 8-byte BE timestamp + raw MAVLink packet
    REC_TIME_FIXUP    = 5,  // payload: int64 offset_us (LE) to add to every tlog
                            //          timestamp written so far in this session
};

enum SdState : uint32_t {
    SD_NOT_MOUNTED = 0,
    SD_READY       = 1,
    SD_ERROR       = 2,
};

// Written by the SD writer task, read by everyone else. All relaxed atomics:
// these are counters and flags for status/LED, not synchronisation.
struct WriterStatus {
    std::atomic<uint32_t> sd_state{SD_NOT_MOUNTED};
    std::atomic<uint32_t> file_number{0};        // number of the open file pair, 0 = none
    std::atomic<uint32_t> files_open{0};
    std::atomic<uint32_t> restart_request{0};    // bumped after an SD recovery
    std::atomic<uint32_t> io_errors{0};
    std::atomic<uint32_t> remounts{0};
    std::atomic<uint32_t> bin_bytes{0};          // current session
    std::atomic<uint32_t> tlog_bytes{0};         // current session
    std::atomic<uint32_t> late_blocks{0};        // blocks written behind the window
    std::atomic<uint32_t> discarded_bin_bytes{0};  // received but not written (SD error)
    std::atomic<uint32_t> discarded_tlog_bytes{0};
    std::atomic<uint32_t> rejected_jumps{0};     // absurd forward seqno jumps ignored
    std::atomic<uint32_t> fixups_done{0};
    std::atomic<uint32_t> max_sync_ms{0};
};

// Settings that can change at run time (web settings page). Defaults come from
// lc_config.h; the ESP32 app loads saved values from flash before the tasks start.
struct RuntimeConfig {
    std::atomic<uint32_t> sync_armed_ms{LC_SYNC_INTERVAL_MS};       // fsync interval while armed
    std::atomic<uint32_t> sync_disarmed_ms{LC_SYNC_DISARMED_MS};    // ... while disarmed (battery may be pulled)
    std::atomic<uint32_t> idle_close_ms{LC_SESSION_IDLE_MS};        // no blocks this long -> close
    std::atomic<uint32_t> close_after_disarm_ms{LC_CLOSE_AFTER_DISARM_MS};  // 0 = off
    std::atomic<uint32_t> tlog_include_blocks{LC_TLOG_INCLUDE_LOG_BLOCKS};
};

// Written by the protocol task, read by the LED / status / web code.
struct ReceiverStatus {
    std::atomic<uint32_t> last_fc_heartbeat_ms{0};
    std::atomic<uint32_t> fc_seen{0};
    std::atomic<uint32_t> fc_armed{0};
    std::atomic<uint32_t> session_active{0};
    std::atomic<uint32_t> last_block_ms{0};
    std::atomic<uint32_t> sessions{0};
    std::atomic<uint32_t> time_valid{0};

    // Totals since boot.
    std::atomic<uint32_t> bytes_rx{0};           // raw bytes from the FC UART (filled by platform)
    std::atomic<uint32_t> packets_rx{0};
    std::atomic<uint32_t> blocks_rx{0};
    std::atomic<uint32_t> acks_sent{0};
    std::atomic<uint32_t> nacks_sent{0};
    std::atomic<uint32_t> recovered{0};
    std::atomic<uint32_t> abandoned{0};
    std::atomic<uint32_t> duplicates{0};
    std::atomic<uint32_t> acks_deferred{0};      // ACK withheld because the SD queue was full
    std::atomic<uint32_t> dropped_bin_bytes{0};  // queue full too long: ACKed but lost
    std::atomic<uint32_t> dropped_tlog_bytes{0}; // queue full: tlog packet lost
    std::atomic<uint32_t> orphan_blocks{0};      // blocks from a log we did not see start
    std::atomic<uint32_t> stale_blocks{0};       // old-log blocks ignored right after a STOP
    std::atomic<uint32_t> wrong_target{0};
    std::atomic<uint32_t> fc_reboots{0};
    std::atomic<uint32_t> rescue_starts{0};      // START re-sent because the FC went silent while armed
    std::atomic<uint32_t> stops_sent{0};
    std::atomic<uint32_t> starts_sent{0};
    std::atomic<uint32_t> parse_errors{0};       // MAVLink CRC/framing errors
    std::atomic<uint32_t> uart_overflows{0};     // UART driver lost bytes (filled by platform)
    std::atomic<uint32_t> session_highest_seq{0};
    std::atomic<uint32_t> session_missing{0};
};
