// Compile-time tunables for the portable logger core.
//
// Every value can be overridden with -D in platformio.ini (or on the host
// compiler command line). The defaults follow ArduPilot's AP_Logger_MAVLink
// (Plane-4.7.2) and MAVProxy's mavproxy_dataflash_logger.py.
#pragma once

// ---- MAVLink identities ------------------------------------------------------
#ifndef LC_OUR_SYSID
#define LC_OUR_SYSID 1          // same system as the FC (accepted as "own component")
#endif
#ifndef LC_OUR_COMPID
#define LC_OUR_COMPID 191       // MAV_COMP_ID_ONBOARD_COMPUTER
#endif
#ifndef LC_FC_SYSID
#define LC_FC_SYSID 1
#endif
#ifndef LC_FC_COMPID
// START/STOP/ACK/NACK are addressed to (FC_SYSID, FC_COMPID). With an exact
// match ArduPilot's MAVLink_routing::forward() processes the message locally
// and never forwards it to other links (the telemetry radio).
#define LC_FC_COMPID 1
#endif

// ---- Session control ---------------------------------------------------------
#ifndef LC_START_INTERVAL_MS
#define LC_START_INTERVAL_MS 1000   // repeat START while no session is active
#endif
#ifndef LC_SESSION_IDLE_MS
#define LC_SESSION_IDLE_MS 10000    // no blocks for this long -> close session
#endif
#ifndef LC_BLOCK0_RESTART_MS
// A seqno 0 arriving this long after the session's first block 0 is a new
// log (FC reboot / log restart), not a resend. The FC resends an unacked block
// every 100 ms, so a genuine resend of block 0 arrives well inside this.
#define LC_BLOCK0_RESTART_MS 3000
#endif
#ifndef LC_EARLY_SEQ_MAX
// With no session open, a block with seqno below this opens a session anyway
// (block 0 was lost or reordered; it gets NACKed). Anything higher is an
// orphan from a log we did not see start, and we force STOP+START instead.
#define LC_EARLY_SEQ_MAX 64
#endif
#ifndef LC_ARMED_SILENCE_MS
// FC armed (heartbeat) but no blocks for this long: an armed FC produces a
// block every ~0.2 s, so it has dropped us as its client (its 10 s ACK timeout
// can fire on the first block after a long quiet spell). Send START to recover.
#define LC_ARMED_SILENCE_MS 2000
#endif
#ifndef LC_ORPHAN_GRACE_MS
#define LC_ORPHAN_GRACE_MS 3000     // after a STOP, ignore stragglers for this long
#endif

// ---- Gap tracking / NACK (mirrors MAVProxy dataflash_logger) -----------------
#ifndef LC_MAX_MISSING
#define LC_MAX_MISSING 256
#endif
#ifndef LC_NACK_INTERVAL_MS
#define LC_NACK_INTERVAL_MS 100     // per missing seqno
#endif
#ifndef LC_NACK_RATE_PER_S
#define LC_NACK_RATE_PER_S 100      // global token bucket (~1.9 KB/s worst case)
#endif
#ifndef LC_NACK_BURST
#define LC_NACK_BURST 20
#endif
#ifndef LC_ABANDON_DISTANCE
#define LC_ABANDON_DISTANCE 200     // give up once newest seqno is this far ahead
#endif
#ifndef LC_ABANDON_MS
#define LC_ABANDON_MS 60000         // ... or after this long
#endif

// ---- Back-pressure -----------------------------------------------------------
#ifndef LC_RING_BYTES
#define LC_RING_BYTES 40960         // UART task -> SD task queue (~3.5 s at full link rate)
#endif
#ifndef LC_ACK_HOLD_MAX_MS
// If the SD queue is full we withhold the ACK so the FC keeps the block and
// resends it (nothing is lost). If the queue stays full this long the SD is
// treated as stalled: blocks are ACKed and dropped (counted) so the FC does
// not hit its 10 s client timeout.
#define LC_ACK_HOLD_MAX_MS 3000
#endif
#ifndef LC_TLOG_RESERVE_BYTES
#define LC_TLOG_RESERVE_BYTES 4096  // tlog records never use the last N bytes of the queue
#endif
#ifndef LC_BIN_RESERVE_BYTES
#define LC_BIN_RESERVE_BYTES 256    // keeps room for session control records
#endif

// ---- tlog --------------------------------------------------------------------
#ifndef LC_TLOG_INCLUDE_LOG_BLOCKS
#define LC_TLOG_INCLUDE_LOG_BLOCKS 1  // 1 = tlog holds every received packet, incl. msg 184
#endif
#ifndef LC_MIN_VALID_UNIX_US
#define LC_MIN_VALID_UNIX_US 1600000000000000ULL  // 2020-09-13; below = GPS time not valid
#endif

// ---- SD writer ---------------------------------------------------------------
#ifndef LC_BIN_WINDOW_BLOCKS
#define LC_BIN_WINDOW_BLOCKS 64     // 64 * 200 B = 12800 B = 25 sectors, sector aligned
#endif
#ifndef LC_TLOG_BUF_BYTES
#define LC_TLOG_BUF_BYTES 8192
#endif
#ifndef LC_SYNC_INTERVAL_MS
#define LC_SYNC_INTERVAL_MS 2000      // fsync while armed
#endif
#ifndef LC_SYNC_DISARMED_MS
#define LC_SYNC_DISARMED_MS 500       // fsync while disarmed: the battery may be pulled any moment
#endif
#ifndef LC_CLOSE_AFTER_DISARM_MS
#define LC_CLOSE_AFTER_DISARM_MS 0    // close the file this long after disarm (0 = only on idle)
#endif
#ifndef LC_MAX_ZERO_FILL_BLOCKS
#define LC_MAX_ZERO_FILL_BLOCKS 2048  // refuse forward jumps bigger than 400 KB
#endif
#ifndef LC_REMOUNT_INTERVAL_MS
#define LC_REMOUNT_INTERVAL_MS 3000
#endif
#ifndef LC_LOG_DIR
#define LC_LOG_DIR "LOGS"           // relative to the mount point
#endif

#define LC_BLOCK_SIZE 200           // MAVLINK_MSG_REMOTE_LOG_DATA_BLOCK_FIELD_DATA_LEN
