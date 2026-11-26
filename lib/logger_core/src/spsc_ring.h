// Lock-free single-producer / single-consumer ring of variable-length records.
//
// Producer: the UART task (never blocks: push() fails instead).
// Consumer: the SD writer task (peek() / pop(), processes records in place).
//
// Each record is a 4-byte header {uint16 len, uint8 type, uint8 0} followed by
// the payload, padded to 4 bytes. A record never wraps; if it does not fit at
// the end of the buffer a WRAP marker is written and it goes to offset 0.
#pragma once
#include <atomic>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

class SpscRing {
public:
    static constexpr uint8_t kWrap = 0xFF;

    struct Record {
        uint8_t type;
        uint16_t len;
        const uint8_t* data;
    };

    // buf must be 4-byte aligned; cap must be a multiple of 4.
    void init(uint8_t* buf, uint32_t cap) {
        buf_ = buf;
        cap_ = cap & ~3u;
        head_.store(0, std::memory_order_relaxed);
        tail_.store(0, std::memory_order_relaxed);
    }

    // Bytes currently queued (approximate from the consumer side).
    uint32_t used() const {
        uint32_t h = head_.load(std::memory_order_acquire);
        uint32_t t = tail_.load(std::memory_order_acquire);
        return (h >= t) ? (h - t) : (cap_ - t + h);
    }
    uint32_t capacity() const { return cap_; }

    // Two-part payload (a then b) so callers can prepend a header without a copy.
    // 'reserve' bytes must remain free afterwards (keeps headroom for more
    // important records).
    bool push(uint8_t type, const void* a, uint32_t alen,
              const void* b = nullptr, uint32_t blen = 0, uint32_t reserve = 0) {
        const uint32_t len = alen + blen;
        if (len > 0xFFFF) return false;
        const uint32_t rec = 4 + ((len + 3) & ~3u);
        const uint32_t h = head_.load(std::memory_order_relaxed);
        const uint32_t t = tail_.load(std::memory_order_acquire);
        const uint32_t used_now = (h >= t) ? (h - t) : (cap_ - t + h);
        // +8: worst-case wrap marker + the one-slot gap that tells full from empty.
        if (used_now + rec + reserve + 8 > cap_) return false;

        uint32_t at;
        if (h >= t) {
            if (cap_ - h >= rec + (t == 0 ? 4u : 0u)) {
                at = h;
            } else if (t > rec) {          // wrap to the start
                write_hdr(h, kWrap, 0);
                at = 0;
            } else {
                return false;
            }
        } else {
            if (t - h > rec) at = h; else return false;
        }
        write_hdr(at, type, (uint16_t)len);
        if (alen) memcpy(buf_ + at + 4, a, alen);
        if (blen) memcpy(buf_ + at + 4 + alen, b, blen);
        uint32_t nh = at + rec;
        if (nh == cap_) nh = 0;
        head_.store(nh, std::memory_order_release);
        return true;
    }

    // Consumer: look at the oldest record without removing it.
    bool peek(Record& r) {
        for (;;) {
            uint32_t t = tail_.load(std::memory_order_relaxed);
            const uint32_t h = head_.load(std::memory_order_acquire);
            if (t == h) return false;
            const uint8_t* p = buf_ + t;
            const uint8_t type = p[2];
            if (type == kWrap) {
                tail_.store(0, std::memory_order_release);
                continue;
            }
            r.type = type;
            r.len = (uint16_t)(p[0] | (p[1] << 8));
            r.data = p + 4;
            return true;
        }
    }

    // Consumer: drop the record returned by the last peek().
    void pop(const Record& r) {
        const uint32_t t = tail_.load(std::memory_order_relaxed);
        uint32_t nt = t + 4 + ((r.len + 3u) & ~3u);
        if (nt == cap_) nt = 0;
        tail_.store(nt, std::memory_order_release);
    }

private:
    void write_hdr(uint32_t at, uint8_t type, uint16_t len) {
        buf_[at + 0] = (uint8_t)(len & 0xFF);
        buf_[at + 1] = (uint8_t)(len >> 8);
        buf_[at + 2] = type;
        buf_[at + 3] = 0;
    }

    uint8_t* buf_ = nullptr;
    uint32_t cap_ = 0;
    std::atomic<uint32_t> head_{0};
    std::atomic<uint32_t> tail_{0};
};
