#include "log_writer.h"
#include <dirent.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "lc_posix.h"

static_assert(LC_BIN_WINDOW_BLOCKS <= 64, "present_ is a 64-bit mask");
static_assert((LC_BIN_WINDOW_BLOCKS * LC_BLOCK_SIZE) % 512 == 0, "window should be sector aligned");

void LogWriter::init(SpscRing* ring, WriterStatus* ws, const Platform& p,
                     const RuntimeConfig* cfg, const ReceiverStatus* rs) {
    ring_ = ring;
    ws_ = ws;
    cfg_ = cfg;
    rs_ = rs;
    p_ = p;
    next_mount_ms_ = p_.millis(p_.ctx);
}

void LogWriter::text(const char* fmt, ...) {
    if (!p_.text) return;
    char line[160];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(line, sizeof(line), fmt, ap);
    va_end(ap);
    p_.text(p_.ctx, line);
}

// ----------------------------------------------------------------------------
// Mount / error handling
// ----------------------------------------------------------------------------

void LogWriter::try_mount() {
    next_mount_ms_ = p_.millis(p_.ctx) + LC_REMOUNT_INTERVAL_MS;
    if (!p_.mount(p_.ctx)) {
        if (ws_->sd_state.load() != SD_ERROR) text("SD: mount failed (no card?)");
        ws_->sd_state.store(SD_ERROR);
        was_error_ = true;
        return;
    }
    char dir[80];
    snprintf(dir, sizeof(dir), "%s/%s", p_.root, LC_LOG_DIR);
    struct stat st;
    if (stat(dir, &st) != 0 && lc_mkdir(dir) != 0) {
        text("SD: cannot create %s (errno %d)", dir, errno);
        p_.unmount(p_.ctx);
        ws_->sd_state.store(SD_ERROR);
        was_error_ = true;
        return;
    }
    mounted_ = true;
    scan_next_number();
    ws_->sd_state.store(SD_READY);
    text("SD: mounted, next log %08lu", (unsigned long)next_num_);
    if (was_error_) {
        was_error_ = false;
        ws_->remounts.fetch_add(1);
        ws_->restart_request.fetch_add(1);   // receiver restarts any running session
    }
}

void LogWriter::io_error(const char* what) {
    text("SD: I/O error during %s (errno %d) - closing files, will remount", what, errno);
    ws_->io_errors.fetch_add(1);
    if (fd_bin_ >= 0) close(fd_bin_);
    if (fd_tlog_ >= 0) close(fd_tlog_);
    fd_bin_ = fd_tlog_ = -1;
    open_ = false;
    fix_active_ = false;
    tlen_ = 0;
    ws_->files_open.store(0);
    ws_->file_number.store(0);
    if (mounted_) p_.unmount(p_.ctx);
    mounted_ = false;
    was_error_ = true;
    ws_->sd_state.store(SD_ERROR);
    next_mount_ms_ = p_.millis(p_.ctx) + LC_REMOUNT_INTERVAL_MS;
}

// ----------------------------------------------------------------------------
// File naming: 8-digit sequential numbers, never overwrite
// ----------------------------------------------------------------------------

static bool parse_log_name(const char* name, uint32_t* num) {
    // "NNNNNNNN.BIN" or "NNNNNNNN.tlog" (any case)
    for (int i = 0; i < 8; i++) {
        if (name[i] < '0' || name[i] > '9') return false;
    }
    if (name[8] != '.') return false;
    const char* ext = name + 9;
    char e[6] = {0};
    for (int i = 0; i < 5 && ext[i]; i++) e[i] = (char)((ext[i] >= 'a' && ext[i] <= 'z') ? ext[i] - 32 : ext[i]);
    if (strcmp(e, "BIN") != 0 && strcmp(e, "TLOG") != 0) return false;
    *num = (uint32_t)strtoul(name, nullptr, 10);
    return true;
}

void LogWriter::scan_next_number() {
    char dir[80];
    snprintf(dir, sizeof(dir), "%s/%s", p_.root, LC_LOG_DIR);
    uint32_t maxn = 0;
    DIR* d = opendir(dir);
    if (d) {
        struct dirent* e;
        while ((e = readdir(d)) != nullptr) {
            uint32_t n;
            if (parse_log_name(e->d_name, &n) && n > maxn) maxn = n;
        }
        closedir(d);
    }
    if (maxn + 1 > next_num_) next_num_ = maxn + 1;
}

bool LogWriter::open_files() {
    for (int attempt = 0; attempt < 1000; attempt++) {
        const uint32_t n = next_num_;
        snprintf(path_bin_, sizeof(path_bin_), "%s/%s/%08lu.BIN", p_.root, LC_LOG_DIR, (unsigned long)n);
        snprintf(path_tlog_, sizeof(path_tlog_), "%s/%s/%08lu.tlog", p_.root, LC_LOG_DIR, (unsigned long)n);
        // O_EXCL: an existing file is never truncated or overwritten.
        fd_bin_ = open(path_bin_, O_WRONLY | O_CREAT | O_EXCL | O_BINARY, 0666);
        if (fd_bin_ < 0) {
            if (errno == EEXIST) { next_num_++; continue; }
            return false;
        }
        fd_tlog_ = open(path_tlog_, O_RDWR | O_CREAT | O_EXCL | O_BINARY, 0666);   // RDWR: time fix-up reads back
        if (fd_tlog_ < 0) {
            const int err = errno;
            close(fd_bin_);
            fd_bin_ = -1;
            unlink(path_bin_);   // the empty file we just created
            if (err == EEXIST) { next_num_++; continue; }
            errno = err;
            return false;
        }
        next_num_ = n + 1;
        memset(win_, 0, sizeof(win_));
        present_ = 0;
        base_ = 0;
        hi_ = 0;
        dirty_ = false;
        bin_size_ = 0;
        tlen_ = 0;
        tpos_ = 0;
        fix_active_ = false;
        open_ = true;
        last_sync_ms_ = p_.millis(p_.ctx);
        ws_->file_number.store(n);
        ws_->files_open.store(1);
        ws_->bin_bytes.store(0);
        ws_->tlog_bytes.store(0);
        text("SD: opened %08lu.BIN / %08lu.tlog", (unsigned long)n, (unsigned long)n);
        return true;
    }
    errno = EEXIST;
    return false;
}

void LogWriter::close_files() {
    if (!open_) return;
    while (fix_active_ && open_) fixup_step();   // finish any pending time fix-up
    if (!open_) return;                          // fix-up hit an I/O error
    sync();
    if (!open_) return;
    const bool ok = (close(fd_bin_) == 0) & (close(fd_tlog_) == 0);
    fd_bin_ = fd_tlog_ = -1;
    open_ = false;
    ws_->files_open.store(0);
    text("SD: closed %08lu: BIN %lu bytes, tlog %lu bytes%s",
         (unsigned long)ws_->file_number.load(), (unsigned long)bin_size_, (unsigned long)tpos_,
         ok ? "" : " (close reported an error)");
    ws_->file_number.store(0);
}

// ----------------------------------------------------------------------------
// Low-level write
// ----------------------------------------------------------------------------

bool LogWriter::write_at(int fd, uint32_t off, const void* p, uint32_t n) {
    if (lseek(fd, (off_t)off, SEEK_SET) != (off_t)off) return false;
    const uint8_t* b = (const uint8_t*)p;
    while (n) {
        const int w = (int)write(fd, b, n);
        if (w <= 0) return false;
        b += w;
        n -= (uint32_t)w;
    }
    return true;
}

// ----------------------------------------------------------------------------
// BIN
// ----------------------------------------------------------------------------

bool LogWriter::bin_write_window(uint32_t nblocks) {
    if (nblocks == 0) return true;
    if (!write_at(fd_bin_, base_ * LC_BLOCK_SIZE, win_, nblocks * LC_BLOCK_SIZE)) {
        io_error("BIN write");
        return false;
    }
    const uint32_t end = (base_ + nblocks) * LC_BLOCK_SIZE;
    if (end > bin_size_) bin_size_ = end;
    ws_->bin_bytes.store(bin_size_);
    return true;
}

bool LogWriter::bin_zero_fill(uint32_t first_block, uint32_t nblocks) {
    // win_ is all zeros when this is called.
    while (nblocks) {
        const uint32_t n = nblocks < LC_BIN_WINDOW_BLOCKS ? nblocks : LC_BIN_WINDOW_BLOCKS;
        if (!write_at(fd_bin_, first_block * LC_BLOCK_SIZE, win_, n * LC_BLOCK_SIZE)) {
            io_error("BIN zero fill");
            return false;
        }
        first_block += n;
        nblocks -= n;
    }
    const uint32_t end = first_block * LC_BLOCK_SIZE;
    if (end > bin_size_) bin_size_ = end;
    return true;
}

void LogWriter::bin_put(uint32_t seq, const uint8_t* data) {
    const uint32_t W = LC_BIN_WINDOW_BLOCKS;
    if (seq >= base_ + W) {
        const uint32_t new_base = seq - (seq % W);
        const uint32_t skipped = new_base - (base_ + W);
        if (skipped > LC_MAX_ZERO_FILL_BLOCKS) {
            ws_->rejected_jumps.fetch_add(1);   // corrupt seqno; refuse a huge hole
            return;
        }
        // Write the whole window (absent blocks as zeros; if they turn up
        // later they are written in place by the late path below).
        if (!bin_write_window(W)) return;
        memset(win_, 0, sizeof(win_));
        if (skipped && !bin_zero_fill(base_ + W, skipped)) return;
        base_ = new_base;
        present_ = 0;
        hi_ = 0;
        dirty_ = false;
    }
    if (seq >= base_) {
        const uint32_t idx = seq - base_;
        memcpy(win_ + idx * LC_BLOCK_SIZE, data, LC_BLOCK_SIZE);
        present_ |= (1ull << idx);
        if (idx + 1 > hi_) hi_ = idx + 1;
        dirty_ = true;
    } else {
        // Late block (a resend after its window was flushed): write in place.
        if (!write_at(fd_bin_, seq * LC_BLOCK_SIZE, data, LC_BLOCK_SIZE)) {
            io_error("BIN late write");
            return;
        }
        ws_->late_blocks.fetch_add(1);
    }
}

// ----------------------------------------------------------------------------
// tlog
// ----------------------------------------------------------------------------

bool LogWriter::tlog_flush() {
    if (tlen_ == 0) return true;
    if (!write_at(fd_tlog_, tpos_, tbuf_, tlen_)) {
        io_error("tlog write");
        return false;
    }
    tpos_ += tlen_;
    tlen_ = 0;
    ws_->tlog_bytes.store(tpos_);
    return true;
}

void LogWriter::tlog_put(const uint8_t* p, uint32_t n) {
    if (n > sizeof(tbuf_)) return;
    if (tlen_ + n > sizeof(tbuf_) && !tlog_flush()) return;
    memcpy(tbuf_ + tlen_, p, n);
    tlen_ += n;
}

void LogWriter::fixup_start(int64_t off_us) {
    while (fix_active_ && open_) fixup_step();   // (only one fix-up per session in practice)
    if (!open_ || !tlog_flush()) return;
    fix_off_ = off_us;
    fix_pos_ = 0;
    fix_end_ = tpos_;
    fix_active_ = fix_end_ > 0;
    if (fix_active_) text("tlog: rewriting %lu bytes of boot-relative timestamps", (unsigned long)fix_end_);
}

// One chunk of the in-place timestamp rewrite. Records are exactly what we
// wrote: 8-byte stamp, then a MAVLink 1 (0xFE) or 2 (0xFD) packet.
void LogWriter::fixup_step() {
    if (!fix_active_) return;
    uint32_t n = fix_end_ - fix_pos_;
    if (n > sizeof(fixbuf_)) n = sizeof(fixbuf_);
    if (lseek(fd_tlog_, (off_t)fix_pos_, SEEK_SET) != (off_t)fix_pos_ ||
        read(fd_tlog_, fixbuf_, n) != (int)n) {
        io_error("tlog fix-up read");
        return;
    }
    uint32_t p = 0;
    bool bad = false;
    while (p + 11 <= n) {
        const uint8_t magic = fixbuf_[p + 8];
        uint32_t plen;
        if (magic == 0xFD) {
            plen = 10u + fixbuf_[p + 9] + 2u + ((fixbuf_[p + 10] & 0x01) ? 13u : 0u);
        } else if (magic == 0xFE) {
            plen = 6u + fixbuf_[p + 9] + 2u;
        } else {
            bad = true;
            break;
        }
        uint64_t ts = 0;
        for (int i = 0; i < 8; i++) ts = (ts << 8) | fixbuf_[p + i];
        ts = (uint64_t)((int64_t)ts + fix_off_);
        for (int i = 7; i >= 0; i--) { fixbuf_[p + i] = (uint8_t)(ts & 0xFF); ts >>= 8; }
        p += 8 + plen;   // may run past the chunk; the next chunk starts there
    }
    if (!write_at(fd_tlog_, fix_pos_, fixbuf_, n)) {
        io_error("tlog fix-up write");
        return;
    }
    if (bad || p == 0) {
        text("tlog: fix-up stopped at byte %lu (unexpected data)", (unsigned long)(fix_pos_ + p));
        fix_active_ = false;
        return;
    }
    fix_pos_ += p;
    if (fix_pos_ >= fix_end_) {
        fix_active_ = false;
        ws_->fixups_done.fetch_add(1);
        text("tlog: timestamps converted to GPS time");
    }
}

// ----------------------------------------------------------------------------
// Sync / service
// ----------------------------------------------------------------------------

void LogWriter::sync() {
    if (!open_) return;
    const uint32_t t0 = p_.millis(p_.ctx);
    if (dirty_) {
        if (!bin_write_window(hi_)) return;
        dirty_ = false;
    }
    if (!tlog_flush()) return;
    if (lc_fsync(fd_bin_) != 0) { io_error("BIN fsync"); return; }
    if (lc_fsync(fd_tlog_) != 0) { io_error("tlog fsync"); return; }
    const uint32_t t1 = p_.millis(p_.ctx);
    last_sync_ms_ = t1;
    if (t1 - t0 > ws_->max_sync_ms.load()) ws_->max_sync_ms.store(t1 - t0);
}

void LogWriter::handle(const SpscRing::Record& r) {
    switch (r.type) {
    case REC_SESSION_OPEN:
        if (open_) close_files();
        session_ = true;
        if (!mounted_) try_mount();
        if (mounted_ && !open_files()) io_error("file create");
        break;
    case REC_SESSION_CLOSE:
        close_files();
        session_ = false;
        break;
    case REC_BIN_BLOCK:
        if (r.len != 4 + LC_BLOCK_SIZE) break;
        if (!open_) { ws_->discarded_bin_bytes.fetch_add(LC_BLOCK_SIZE); break; }
        bin_put((uint32_t)r.data[0] | ((uint32_t)r.data[1] << 8) | ((uint32_t)r.data[2] << 16) |
                    ((uint32_t)r.data[3] << 24),
                r.data + 4);
        break;
    case REC_TLOG:
        if (!open_) { ws_->discarded_tlog_bytes.fetch_add(r.len); break; }
        tlog_put(r.data, r.len);
        break;
    case REC_TIME_FIXUP:
        if (open_ && r.len == 8) {
            uint64_t v = 0;
            for (int i = 7; i >= 0; i--) v = (v << 8) | r.data[i];
            fixup_start((int64_t)v);
        }
        break;
    default:
        break;
    }
}

bool LogWriter::service() {
    const uint32_t now = p_.millis(p_.ctx);
    if (!mounted_ && (int32_t)(now - next_mount_ms_) >= 0) try_mount();

    bool did = false;
    SpscRing::Record r;
    // Bounded so a fix-up chunk and the periodic sync still get their turn.
    for (int i = 0; i < 256 && ring_->peek(r); i++) {
        handle(r);
        ring_->pop(r);
        did = true;
    }
    if (fix_active_) fixup_step();
    // Sync more often while disarmed: that is when the battery gets pulled.
    const uint32_t sync_ms = rs_->fc_armed.load(std::memory_order_relaxed)
                                 ? cfg_->sync_armed_ms.load(std::memory_order_relaxed)
                                 : cfg_->sync_disarmed_ms.load(std::memory_order_relaxed);
    if (open_ && p_.millis(p_.ctx) - last_sync_ms_ >= sync_ms) sync();

    // While idle, probe the card now and then so a removed/dead card shows up
    // on the LED before the next flight rather than at the next session open.
    if (mounted_ && !open_ && now - last_probe_ms_ >= 5000) {
        last_probe_ms_ = now;
        char dir[80];
        snprintf(dir, sizeof(dir), "%s/%s", p_.root, LC_LOG_DIR);
        DIR* d = opendir(dir);
        if (!d) io_error("card probe");
        else closedir(d);
    }
    return did;
}
