// Tracks missing DataFlash block seqnos within a session and decides when to
// NACK them. Same policy as MAVProxy's mavproxy_dataflash_logger.py:
//   - any seqno skipped over by a newer block is "missing" and NACKed
//   - each missing seqno is re-NACKed at most every LC_NACK_INTERVAL_MS
//   - give up when the newest seqno is LC_ABANDON_DISTANCE ahead, or after
//     LC_ABANDON_MS
// plus a global token bucket so a burst of loss can never flood the link.
#pragma once
#include <stdint.h>
#include "lc_config.h"

class GapTracker {
public:
    enum Result : uint8_t { BLOCK_NEW, BLOCK_RECOVERED, BLOCK_DUPLICATE };

    struct Counters {
        uint32_t nacks_sent = 0;
        uint32_t recovered = 0;    // missing blocks that later arrived
        uint32_t abandoned = 0;    // missing blocks we gave up on
        uint32_t duplicates = 0;   // blocks received more than once
    };

    void reset(uint32_t now_ms);

    // Record arrival of 'seq'.
    Result on_block(uint32_t seq, uint32_t now_ms);

    // Calls send_nack(ctx, seq) for each NACK due now. Also abandons stale entries.
    void tick(uint32_t now_ms, void (*send_nack)(void* ctx, uint32_t seq), void* ctx);

    uint32_t next_expected() const { return next_expected_; }
    uint32_t missing_count() const { return n_; }
    bool is_missing(uint32_t seq) const { return find(seq) >= 0; }
    const Counters& counters() const { return c_; }

private:
    struct Entry {
        uint32_t seq;
        uint32_t first_ms;
        uint32_t last_nack_ms;
        bool nacked;
    };
    int find(uint32_t seq) const;    // binary search; entries are sorted by seq
    void remove_at(uint32_t i);

    Entry e_[LC_MAX_MISSING];
    uint32_t n_ = 0;
    uint32_t next_expected_ = 0;     // highest seqno seen + 1
    uint32_t tokens_milli_ = 0;      // token bucket, in 1/1000 tokens
    uint32_t last_refill_ms_ = 0;
    Counters c_;
};
