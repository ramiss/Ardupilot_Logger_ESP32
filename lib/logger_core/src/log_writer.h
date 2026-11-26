// SD writer: consumes records from the SpscRing and maintains one
// NNNNNNNN.BIN / NNNNNNNN.tlog pair per session.
//
// BIN: block seqno N lives at file offset N*200. Blocks are assembled in a
// sector-aligned RAM window of LC_BIN_WINDOW_BLOCKS blocks; blocks that arrive
// after their window was written (late resends) are written in place.
// Gaps that are never filled are zeros.
//
// tlog: [8-byte big-endian unix-us timestamp][raw MAVLink packet] repeated,
// buffered in RAM. If GPS time arrives mid-session, the boot-relative stamps
// already on the card are rewritten in place, one 4 KB chunk per service()
// call so the writer keeps draining the queue meanwhile.
//
// Any I/O error closes everything, unmounts, and retries the mount every
// LC_REMOUNT_INTERVAL_MS; incoming data is discarded (and counted) meanwhile.
#pragma once
#include <stdint.h>
#include "lc_config.h"
#include "lc_shared.h"
#include "spsc_ring.h"

class LogWriter {
public:
    struct Platform {
        bool (*mount)(void* ctx);          // make 'root' usable; false = no card / failed
        void (*unmount)(void* ctx);
        void (*text)(void* ctx, const char* line);
        uint32_t (*millis)(void* ctx);
        void* ctx;
        const char* root;                  // e.g. "/sd" on the ESP32
    };

    // cfg/rs supply the run-time sync intervals and the FC armed state.
    void init(SpscRing* ring, WriterStatus* ws, const Platform& p,
              const RuntimeConfig* cfg, const ReceiverStatus* rs);

    // Drain queued records and do periodic work. Returns true if any record
    // was processed (callers can sleep a little when it returns false).
    bool service();

private:
    void handle(const SpscRing::Record& r);
    void try_mount();
    void io_error(const char* what);
    void scan_next_number();
    bool open_files();
    void close_files();

    void bin_put(uint32_t seq, const uint8_t* data);
    bool bin_write_window(uint32_t nblocks);
    bool bin_zero_fill(uint32_t first_block, uint32_t nblocks);
    bool write_at(int fd, uint32_t off, const void* p, uint32_t n);

    void tlog_put(const uint8_t* p, uint32_t n);
    bool tlog_flush();
    void fixup_start(int64_t off_us);
    void fixup_step();

    void sync();
    void text(const char* fmt, ...);

    SpscRing* ring_ = nullptr;
    WriterStatus* ws_ = nullptr;
    const RuntimeConfig* cfg_ = nullptr;
    const ReceiverStatus* rs_ = nullptr;
    Platform p_{};

    bool mounted_ = false;
    bool was_error_ = false;
    uint32_t next_mount_ms_ = 0;
    uint32_t next_num_ = 1;

    bool session_ = false;    // between OPEN and CLOSE records
    bool open_ = false;       // files are open (false while discarding)
    int fd_bin_ = -1;
    int fd_tlog_ = -1;
    uint32_t last_sync_ms_ = 0;
    uint32_t last_probe_ms_ = 0;

    // BIN window
    uint8_t win_[LC_BIN_WINDOW_BLOCKS * LC_BLOCK_SIZE];
    uint64_t present_ = 0;
    uint32_t base_ = 0;       // first block index in the window
    uint32_t hi_ = 0;         // window blocks [0, hi_) contain data or zero holes
    bool dirty_ = false;
    uint32_t bin_size_ = 0;

    // tlog
    uint8_t tbuf_[LC_TLOG_BUF_BYTES];
    uint32_t tlen_ = 0;
    uint32_t tpos_ = 0;       // bytes already in the file

    // tlog time fix-up
    bool fix_active_ = false;
    int64_t fix_off_ = 0;
    uint32_t fix_pos_ = 0;
    uint32_t fix_end_ = 0;
    uint8_t fixbuf_[4096];

    char path_bin_[96];
    char path_tlog_[96];
};
