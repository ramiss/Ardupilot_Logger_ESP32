#include "gap_tracker.h"
#include <string.h>

void GapTracker::reset(uint32_t now_ms) {
    n_ = 0;
    next_expected_ = 0;
    tokens_milli_ = LC_NACK_BURST * 1000u;
    last_refill_ms_ = now_ms;
    c_ = Counters();
}

int GapTracker::find(uint32_t seq) const {
    int lo = 0, hi = (int)n_ - 1;
    while (lo <= hi) {
        const int mid = (lo + hi) / 2;
        if (e_[mid].seq == seq) return mid;
        if (e_[mid].seq < seq) lo = mid + 1; else hi = mid - 1;
    }
    return -1;
}

void GapTracker::remove_at(uint32_t i) {
    memmove(&e_[i], &e_[i + 1], (n_ - i - 1) * sizeof(Entry));
    n_--;
}

GapTracker::Result GapTracker::on_block(uint32_t seq, uint32_t now_ms) {
    if (seq >= next_expected_) {
        // Everything between the previous newest block and this one is missing.
        // New entries are always larger than existing ones, so the array stays sorted.
        for (uint32_t s = next_expected_; s < seq; s++) {
            if (n_ >= LC_MAX_MISSING) {
                c_.abandoned += seq - s;   // no room to track them: cannot NACK them
                break;
            }
            e_[n_++] = Entry{s, now_ms, 0, false};
        }
        next_expected_ = seq + 1;
        return BLOCK_NEW;
    }
    const int i = find(seq);
    if (i >= 0) {
        remove_at((uint32_t)i);
        c_.recovered++;
        return BLOCK_RECOVERED;
    }
    c_.duplicates++;
    return BLOCK_DUPLICATE;
}

void GapTracker::tick(uint32_t now_ms, void (*send_nack)(void*, uint32_t), void* ctx) {
    // Refill the token bucket.
    const uint32_t dt = now_ms - last_refill_ms_;
    last_refill_ms_ = now_ms;
    uint32_t t = tokens_milli_ + dt * LC_NACK_RATE_PER_S;  // dt[ms] * rate[1/s] = milli-tokens
    if (t > LC_NACK_BURST * 1000u) t = LC_NACK_BURST * 1000u;
    tokens_milli_ = t;

    const uint32_t newest = next_expected_ ? next_expected_ - 1 : 0;
    uint32_t i = 0;
    while (i < n_) {
        Entry& e = e_[i];
        if (newest - e.seq > LC_ABANDON_DISTANCE || now_ms - e.first_ms > LC_ABANDON_MS) {
            remove_at(i);
            c_.abandoned++;
            continue;
        }
        if ((!e.nacked || now_ms - e.last_nack_ms >= LC_NACK_INTERVAL_MS) &&
            tokens_milli_ >= 1000) {
            tokens_milli_ -= 1000;
            e.nacked = true;
            e.last_nack_ms = now_ms;
            c_.nacks_sent++;
            send_nack(ctx, e.seq);
        }
        i++;
    }
}
