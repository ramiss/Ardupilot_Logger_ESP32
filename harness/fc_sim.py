#!/usr/bin/env python3
"""
Impersonate an ArduPilot flight controller's MAVLink logging backend
(AP_Logger_MAVLink, Plane-4.7.2) to test the ESP32 logger.

Connect a USB-serial adapter to the ESP32's FC UART (adapter TX -> ESP32 RX,
adapter RX <- ESP32 TX, GND) and run, e.g.:

    python harness/fc_sim.py --port COM7 --bin source.BIN --scenario lossy

or against the host build of the same firmware core:

    .pio/build/native/program --listen 5770 --sd sim_sd
    python harness/fc_sim.py --port tcp:127.0.0.1:5770 --bin source.BIN \
        --scenario lossy --recorded-dir sim_sd/LOGS

What the FC side does here (mirrors AP_Logger_MAVLink.cpp):
  * waits for REMOTE_LOG_BLOCK_STATUS seqno=START, records the sender as client
  * streams the .BIN as 200-byte REMOTE_LOG_DATA_BLOCKs (sysid 1, compid 110)
    from seqno 0, at most --fc-buffer blocks unacknowledged
  * resends any block not ACKed within 100 ms; NACK moves a block to the retry queue
  * drops the client after 10 s without ACKs; STOP drops it immediately
  * sends HEARTBEAT / SYSTEM_TIME / ATTITUDE telemetry like a real FC

Fault injection (per transmission): --drop, --corrupt, --reorder, --dup,
and --ack-loss (ignore received ACKs). Scenarios bundle these and add
FC reboot / log restart / orphan-stream events.

Checks (exit status 1 if any fails):
  * logger HEARTBEAT: sysid 1 compid 191, MAV_TYPE_ONBOARD_CONTROLLER, MAV_AUTOPILOT_INVALID, ~1 Hz
  * START/STOP/ACK/NACK all addressed to the FC (1/1)
  * every block that reached the logger intact is ACKed; ACK latency reported
  * no NACK for a block the logger had already ACKed (spurious NACK)
  * blocks lost on the wire get NACKed
  * after the stream ends the logger closes the session after ~10 s idle and
    sends STOP then START again
  * with --recorded-dir: the new .BIN file(s) match the source byte for byte
"""
import argparse
import glob
import os
import random
import statistics
import sys
import time

os.environ.setdefault("MAVLINK20", "1")
from pymavlink import mavutil  # noqa: E402

START = 2147483646
STOP = 2147483645
BLOCK = 200
LOGGER_SYSID, LOGGER_COMPID = 1, 191
FC_SYSID, FC_COMPID = 1, 1
MAV_COMP_ID_LOG = 110

SCENARIOS = {
    #            drop  corrupt reorder dup  ack_loss
    "clean":    (0.00, 0.00, 0.00, 0.00, 0.00),
    "lossy":    (0.05, 0.02, 0.05, 0.03, 0.03),
    "brutal":   (0.20, 0.05, 0.10, 0.10, 0.10),
    # event scenarios (light loss on top)
    "reboot":   (0.02, 0.00, 0.02, 0.00, 0.00),   # FC reboots half way
    "restart0": (0.02, 0.00, 0.02, 0.00, 0.00),   # FC restarts its log at seqno 0 half way
    "orphan":   (0.00, 0.00, 0.00, 0.00, 0.00),   # FC already streaming to us at seqno 5000
    "gpsdelay": (0.02, 0.00, 0.00, 0.00, 0.00),   # no GPS time for the first 15 s of the log
    # scenarios whose fault is on the logger side (run the host sim with
    # --stall-every/--stall-ms or --sd-fail-at/--sd-fail-for, see run_sim_tests.py)
    "stall":    (0.02, 0.00, 0.02, 0.00, 0.00),   # slow SD: logger withholds ACKs, must lose nothing
    "sdfail":   (0.00, 0.00, 0.00, 0.00, 0.00),   # SD fails mid-log: logger restarts the log afterwards
    # close-after-disarm setting (run the sim with --close-after-disarm 3)
    "disarmclose": (0.02, 0.00, 0.02, 0.00, 0.00),
    # FC (armed) silently drops the logger as client half way (its ACK timeout race)
    "silentdrop": (0.02, 0.00, 0.02, 0.00, 0.00),
}


def now():
    return time.monotonic()


class Fc:
    def __init__(self, args, source):
        self.a = args
        self.src = source
        self.nblocks = (len(source) + BLOCK - 1) // BLOCK
        self.rng = random.Random(args.seed)
        self.conn = mavutil.mavlink_connection(
            args.port, baud=args.baud, source_system=FC_SYSID, source_component=FC_COMPID,
            dialect="ardupilotmega", autoreconnect=False, robust_parsing=True)
        self.mav = self.conn.mav
        self.t0 = now()
        self.boot_t0 = now()          # FC "boot" time (reset on simulated reboot)
        self.tokens = 1000.0
        self.last_refill = now()
        self.armed = False

        # FC logging state
        self.client = None
        self.next_seq = 0
        self.seq_base = 0             # seqno offset (orphan scenario)
        self.pending = []             # seqnos produced, never sent
        self.sent = {}                # seq -> last_sent time (awaiting ACK)
        self.retry = []
        self.last_response = 0.0
        self.last_send = 0.0
        self.held = None              # (seq, bytes, time) held back for reordering
        self.produce_limit = None     # stop producing at this many blocks (event scenarios)
        self.log_generation = 0

        # observations
        self.events = []
        self.hb_times = []
        self.hb_bad = 0
        self.start_times = []
        self.stop_times = []
        self.bad_target = 0
        self.first_ack = {}           # (gen, seq) -> time
        self.last_tx_ok = {}          # (gen, seq) -> time of last intact delivery
        self.wire_lost_first = set()  # (gen, seq) whose first transmission was lost
        self.nacked = {}              # (gen, seq) -> count
        self.spurious_nacks = []
        self.ack_lat = []
        self.tx_count = 0
        self.tx_lost = 0
        self.resends = 0
        self.client_timeouts = 0
        self.gen_blocks = {}          # gen -> number of blocks produced
        self.next_hb = self.next_systime = self.next_att = now()

    # ------------------------------------------------------------------ util
    def log(self, msg):
        line = "[%7.2f] %s" % (now() - self.t0, msg)
        self.events.append(line)
        print(line, flush=True)

    def refill(self):
        t = now()
        self.tokens = min(self.a.link_bps * 0.1 + 600, self.tokens + (t - self.last_refill) * self.a.link_bps)
        self.last_refill = t

    def pack(self, msg, compid=FC_COMPID):
        self.mav.srcComponent = compid
        buf = msg.pack(self.mav)
        self.mav.seq = (self.mav.seq + 1) % 256
        self.mav.srcComponent = FC_COMPID
        return bytes(buf)

    def write(self, buf):
        self.tokens -= len(buf)
        self.conn.write(buf)

    def boot_ms(self):
        return int((now() - self.boot_t0) * 1000)

    # ------------------------------------------------------------ telemetry
    def telemetry(self):
        t = now()
        if t >= self.next_hb:
            self.next_hb = t + 1.0
            base_mode = mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
            if self.armed:
                base_mode |= mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
            self.write(self.pack(self.mav.heartbeat_encode(
                mavutil.mavlink.MAV_TYPE_FIXED_WING, mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
                base_mode, 0, mavutil.mavlink.MAV_STATE_ACTIVE)))
        if t >= self.next_systime:
            self.next_systime = t + 1.0
            unix_us = int(time.time() * 1e6)
            if self.a.scenario == "gpsdelay" and t - self.t0 < self.a.gps_delay:
                unix_us = 0
            self.write(self.pack(self.mav.system_time_encode(unix_us, self.boot_ms())))
        if t >= self.next_att and self.a.telemetry:
            self.next_att = t + 0.1
            ph = t - self.t0
            self.write(self.pack(self.mav.attitude_encode(
                self.boot_ms(), 0.1 * (ph % 3), -0.05, ph % 6.28, 0.01, 0.02, 0.03)))

    # --------------------------------------------------------------- blocks
    def block_bytes(self, seq):
        idx = seq - self.seq_base
        data = self.src[idx * BLOCK:(idx + 1) * BLOCK]
        data = data + bytes(BLOCK - len(data))
        return self.pack(self.mav.remote_log_data_block_encode(
            self.client[0], self.client[1], seq, data), MAV_COMP_ID_LOG)

    def transmit(self, seq, first):
        """Send one block with fault injection."""
        a = self.a
        key = (self.log_generation, seq)
        buf = self.block_bytes(seq)
        self.tx_count += 1
        r = self.rng.random()
        if r < a.drop:
            self.tokens -= len(buf)       # bytes "sent" but lost on the wire
            self.tx_lost += 1
            if first:
                self.wire_lost_first.add(key)
            return
        if r < a.drop + a.corrupt:
            b = bytearray(buf)
            b[self.rng.randrange(10, len(b))] ^= 0x5A
            self.write(bytes(b))
            self.tx_lost += 1
            if first:
                self.wire_lost_first.add(key)
            return
        if self.held is not None and self.held[0] == seq:
            self.held = None               # being resent anyway
        elif self.held is None and self.rng.random() < a.reorder:
            self.held = (seq, buf, now())  # goes out after the next block
            return
        self.write(buf)
        self.last_tx_ok[key] = now()
        if self.held is not None:
            self.flush_held()
        if self.rng.random() < a.dup:
            self.write(buf)

    def produce(self):
        """Move source data into the FC's send queue (bounded like LOG_MAV_BUFSIZE)."""
        if self.client is None:
            return
        limit = self.a.max_blocks or self.nblocks
        if self.produce_limit is not None:
            limit = min(limit, self.produce_limit)
        while (len(self.pending) + len(self.sent) + len(self.retry) < self.a.fc_buffer and
               self.next_seq - self.seq_base < limit):
            self.pending.append(self.next_seq)
            self.next_seq += 1
            self.gen_blocks[self.log_generation] = self.next_seq - self.seq_base

    def push_blocks(self):
        if self.client is None:
            return
        sent_now = 0
        for queue in (self.retry, self.pending):
            while queue and sent_now < 9:
                self.refill()
                if self.tokens < 260:
                    return
                seq = queue.pop(0)
                self.transmit(seq, first=(queue is self.pending))
                self.sent[seq] = now()
                self.last_send = now()
                sent_now += 1

    def do_resends(self):
        if self.client is None:
            return
        t = now()
        for seq, last in sorted(self.sent.items()):
            if last < t - 0.1:
                self.refill()
                if self.tokens < 260:
                    return
                self.transmit(seq, first=False)
                self.sent[seq] = t
                self.last_send = t
                self.resends += 1

    def flush_held(self):
        if self.held is not None:
            hseq, hbuf, _ = self.held
            self.held = None
            self.write(hbuf)
            self.last_tx_ok[(self.log_generation, hseq)] = now()

    def check_timeout(self):
        # AP_Logger_MAVLink::periodic_1Hz: checked once a second, like the FC.
        t = now()
        if t < getattr(self, "next_timeout_check", 0):
            return
        self.next_timeout_check = t + 1.0
        if self.client and self.last_response + 10.0 < self.last_send:
            self.log("FC: client timed out (no ACKs for 10 s) - dropping it")
            self.client = None
            self.client_timeouts += 1

    def new_log(self, client, seq_base=0):
        self.client = client
        self.log_generation += 1
        self.seq_base = seq_base
        self.next_seq = seq_base
        self.pending, self.sent, self.retry = [], {}, []
        self.held = None
        self.last_response = now()
        self.gen_blocks[self.log_generation] = 0

    # -------------------------------------------------------------- receive
    def receive(self):
        while True:
            m = self.conn.recv_msg()
            if m is None:
                return
            t = now()
            typ = m.get_type()
            src = (m.get_srcSystem(), m.get_srcComponent())
            if typ == "HEARTBEAT" and src == (LOGGER_SYSID, LOGGER_COMPID):
                self.hb_times.append(t)
                if (m.type != mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER or
                        m.autopilot != mavutil.mavlink.MAV_AUTOPILOT_INVALID):
                    self.hb_bad += 1
            elif typ == "REMOTE_LOG_BLOCK_STATUS":
                if (m.target_system, m.target_component) != (FC_SYSID, FC_COMPID):
                    self.bad_target += 1
                self.on_status(m, src, t)
            elif typ == "STATUSTEXT" and src == (LOGGER_SYSID, LOGGER_COMPID):
                self.log("logger says: %s" % m.text)

    def on_status(self, m, src, t):
        seq = m.seqno
        if seq == START:
            self.start_times.append(t)
            if self.client is None and not self.paused:
                self.log("FC: START from %d/%d -> new log (generation %d)" % (src[0], src[1], self.log_generation + 1))
                self.new_log(src)
            return
        if seq == STOP:
            self.stop_times.append(t)
            if self.client is not None:
                self.log("FC: STOP from %d/%d" % src)
                self.client = None
            return
        key = (self.log_generation, seq)
        if m.status == 1:   # ACK
            if key not in self.first_ack:
                self.first_ack[key] = t
                if key in self.last_tx_ok:
                    self.ack_lat.append(t - self.last_tx_ok[key])
            if self.client is None or self.rng.random() < self.a.ack_loss:
                return
            if seq in self.sent:
                del self.sent[seq]
                self.last_response = t
            elif seq in self.retry:
                self.retry.remove(seq)
                self.last_response = t
        else:               # NACK
            self.nacked[key] = self.nacked.get(key, 0) + 1
            if key in self.first_ack and self.first_ack[key] < t:
                self.spurious_nacks.append(seq)
            if self.client is not None and seq in self.sent:
                del self.sent[seq]
                self.retry.append(seq)
                self.last_response = t

    # ----------------------------------------------------------------- run
    paused = False

    def spin(self, seconds, produce=True):
        end = now() + seconds
        next_resend = now()
        while now() < end:
            self.receive()
            self.telemetry()
            if produce:
                self.produce()
            self.push_blocks()
            if now() >= next_resend:
                next_resend = now() + 0.1
                self.do_resends()
                if self.held is not None and now() - self.held[2] > 0.03:
                    self.flush_held()          # nothing followed it: send it now
            self.check_timeout()
            time.sleep(0.002)

    def all_done(self, gen):
        limit = self.a.max_blocks or self.nblocks
        return (self.log_generation == gen and self.client is not None and
                self.next_seq - self.seq_base >= limit and
                not self.pending and not self.sent and not self.retry and self.held is None)

    def stream_until(self, cond, timeout):
        end = now() + timeout
        while now() < end and not cond():
            self.spin(0.05)
        return cond()


def run(args):
    with open(args.bin, "rb") as f:
        source = f.read()
    if args.max_blocks:
        source = source[:args.max_blocks * BLOCK]
    fc = Fc(args, source)
    lim = fc.nblocks
    failures = []
    before = set(glob.glob(os.path.join(args.recorded_dir, "*.BIN"))) if args.recorded_dir else set()

    fc.log("source %s: %d bytes = %d blocks; scenario %s; link %d B/s" %
           (args.bin, len(source), lim, args.scenario, args.link_bps))
    expected = []   # list of (min_blocks, kind): kind = "complete" | "prefix" | "any"

    if args.scenario == "orphan":
        # The FC thinks the logger is its client and is mid-log at seqno 5000.
        fc.new_log((LOGGER_SYSID, LOGGER_COMPID), seq_base=5000)
        fc.paused = True
        fc.log("FC: pretending to be mid-log at seqno 5000 for client 1/191")
        fc.spin(4.0)
        if not fc.stop_times:
            failures.append("orphan: logger did not send STOP for an orphan stream")
        fc.paused = False
        fc.client = None   # (STOP handled in on_status already)
        if not fc.stream_until(lambda: fc.client is not None and fc.seq_base == 0, 5):
            failures.append("orphan: no START after STOP")

    if args.scenario in ("disarmclose", "silentdrop"):
        fc.armed = True

    # Wait for the logger's START.
    if fc.client is None:
        fc.log("waiting for START from the logger...")
        if not fc.stream_until(lambda: fc.client is not None, args.start_timeout):
            failures.append("no START received within %d s" % args.start_timeout)
            return report(fc, failures, [], args, before)
    gen1 = fc.log_generation

    if args.scenario in ("reboot", "restart0", "silentdrop"):
        half = lim // 2
        fc.produce_limit = half
        fc.stream_until(lambda: fc.next_seq - fc.seq_base >= half and not fc.sent and not fc.retry and not fc.pending, 600)
        acked_first = fc.next_seq - fc.seq_base
        expected.append((acked_first, "prefix"))
        if args.scenario == "reboot":
            fc.log("FC: *** reboot *** (client lost, boot clock reset)")
            fc.client = None
            fc.paused = True
            fc.spin(1.5, produce=False)     # rebooting: silent-ish
            fc.boot_t0 = now()
            fc.paused = False
            t_reboot = now()
            if not fc.stream_until(lambda: fc.client is not None, 15):
                failures.append("reboot: logger did not send START after FC reboot")
            else:
                dt = fc.start_times[-1] - t_reboot
                fc.log("logger re-STARTed %.2f s after the FC came back" % dt)
                if dt > 3.0:
                    failures.append("reboot: START took %.1f s (expected < 3 s)" % dt)
        elif args.scenario == "silentdrop":
            fc.log("FC: *** drops the logger as client without telling it (still armed) ***")
            fc.client = None
            t_drop = now()
            if not fc.stream_until(lambda: fc.client is not None, 8):
                failures.append("silentdrop: logger never re-sent START")
            else:
                dt = fc.start_times[-1] - t_drop
                fc.log("logger re-STARTed %.2f s after the FC went silent" % dt)
                if dt > 4.0:
                    failures.append("silentdrop: START took %.1f s (expected ~2-3 s)" % dt)
        else:
            fc.spin(4.0)   # > LC_BLOCK0_RESTART_MS since the first block 0
            fc.log("FC: *** log restart at seqno 0 (same client) ***")
            fc.new_log(fc.client)
        fc.produce_limit = None
    if args.scenario == "sdfail":
        expected.append((0, "any"))   # the log that was interrupted by the SD failure

    # Stream until the *current* log completes (the logger may STOP/START a
    # new one part way, e.g. after an SD failure).
    ok = fc.stream_until(lambda: fc.all_done(fc.log_generation), args.timeout)
    if not ok:
        failures.append("stream did not complete within %d s (pending %d, unacked %d, retry %d)" %
                        (args.timeout, len(fc.pending), len(fc.sent), len(fc.retry)))
    gen_last = fc.log_generation
    expected.append((lim, "complete"))
    if args.scenario == "sdfail" and gen_last < 2:
        failures.append("sdfail: the logger never restarted the log after the SD failure")
    if args.scenario == "disarmclose":
        return disarm_close_flow(fc, args, lim, failures, expected, before)
    t_last = now()
    fc.log("all %d blocks of generation %d ACKed; idling to let the logger close the session" % (lim, gen_last))

    # Idle: logger should close after ~10 s, then STOP + START.
    n_stop = len(fc.stop_times)
    fc.spin(args.idle_wait, produce=False)
    stops = [t for t in fc.stop_times[n_stop:]]
    if not stops:
        failures.append("logger did not send STOP after the stream went idle")
    else:
        dt = stops[0] - t_last
        fc.log("logger sent STOP %.2f s after the last block" % dt)
        if not 9.5 <= dt <= 12.0:
            failures.append("idle STOP after %.1f s (expected ~10 s)" % dt)
        starts_after = [t for t in fc.start_times if t > stops[0]]
        if not starts_after:
            failures.append("no START after the idle STOP")
        elif len(starts_after) >= 3:
            gaps = [b - a for a, b in zip(starts_after, starts_after[1:])]
            fc.log("START repeat interval %.2f s" % statistics.mean(gaps))
    return report(fc, failures, expected, args, before)


def disarm_close_flow(fc, args, lim, failures, expected, before):
    """Logger runs with close-after-disarm = args.close_after s."""
    def disarm_and_expect_stop(label):
        n = len(fc.stop_times)
        fc.armed = False
        fc.next_hb = now()               # heartbeat with the new state right away
        t_dis = now()
        fc.log("FC: disarmed (%s)" % label)
        fc.spin(args.close_after + 3.0, produce=False)
        stops = fc.stop_times[n:]
        if not stops:
            failures.append("%s: no STOP within %.0f s of disarm" % (label, args.close_after + 3))
            return
        dt = stops[0] - t_dis
        fc.log("logger sent STOP %.2f s after disarm" % dt)
        if not args.close_after - 0.2 <= dt <= args.close_after + 1.5:
            failures.append("%s: STOP %.1f s after disarm (expected ~%.0f s)" % (label, dt, args.close_after))

    disarm_and_expect_stop("flight 1")
    # The FC is still inside its 15 s post-disarm logging window: it accepts the
    # logger's START and starts a new log (startup messages) right away.
    if not fc.stream_until(lambda: fc.client is not None, 5):
        failures.append("no START after the disarm STOP")
        return report(fc, failures, expected, args, before)
    fc.produce_limit = 50
    fc.log("FC: post-disarm logging into a new log (50 blocks), then quiet while disarmed")
    n = len(fc.stop_times)
    fc.spin(16.0)                        # longer than the 10 s idle timeout
    if fc.stop_times[n:]:
        failures.append("logger closed the not-yet-armed log while the FC was disarmed (would leave a stub file)")
    fc.log("FC: armed again (flight 2)")
    fc.armed = True
    fc.next_hb = now()
    fc.produce_limit = None
    if not fc.stream_until(lambda: fc.all_done(fc.log_generation), args.timeout):
        failures.append("flight 2 log did not complete")
    expected.append((lim, "complete"))
    disarm_and_expect_stop("flight 2")
    return report(fc, failures, expected, args, before)


def report(fc, failures, expected, args, before):
    # Heartbeat
    hb = fc.hb_times
    if len(hb) < 3:
        failures.append("logger HEARTBEAT missing (%d seen)" % len(hb))
    else:
        rate = (len(hb) - 1) / (hb[-1] - hb[0])
        if not 0.8 <= rate <= 1.25:
            failures.append("HEARTBEAT rate %.2f Hz" % rate)
    if fc.hb_bad:
        failures.append("%d HEARTBEATs with wrong type/autopilot" % fc.hb_bad)
    if fc.bad_target:
        failures.append("%d REMOTE_LOG_BLOCK_STATUS not addressed to %d/%d" % (fc.bad_target, FC_SYSID, FC_COMPID))
    if fc.spurious_nacks:
        failures.append("%d spurious NACKs (block already ACKed): %s" % (len(fc.spurious_nacks), fc.spurious_nacks[:10]))

    lost = fc.wire_lost_first
    nacked_lost = sum(1 for k in lost if k in fc.nacked)
    lat = sorted(fc.ack_lat)
    print()
    print("=== summary ===")
    print("transmissions %d, lost on wire %d, FC resends %d, client timeouts %d" %
          (fc.tx_count, fc.tx_lost, fc.resends, fc.client_timeouts))
    print("ACKs (unique) %d, NACKed seqnos %d (total NACKs %d), first-tx losses NACKed %d/%d" %
          (len(fc.first_ack), len(fc.nacked), sum(fc.nacked.values()), nacked_lost, len(lost)))
    if lat:
        p = lambda q: lat[min(len(lat) - 1, int(q * len(lat)))] * 1000  # noqa: E731
        print("ACK latency ms: p50 %.1f  p99 %.1f  max %.1f" % (p(0.5), p(0.99), lat[-1] * 1000))
        if lat[-1] > args.max_ack_latency:
            failures.append("max ACK latency %.0f ms > %.0f ms" % (lat[-1] * 1000, args.max_ack_latency * 1000))
    if lost and nacked_lost < 0.9 * len(lost):
        failures.append("only %d/%d wire-lost blocks were NACKed" % (nacked_lost, len(lost)))
    if fc.client_timeouts:
        failures.append("FC dropped the logger as client %d time(s)" % fc.client_timeouts)

    # Recorded files
    if args.recorded_dir and expected:
        time.sleep(0.5)
        after = sorted(set(glob.glob(os.path.join(args.recorded_dir, "*.BIN"))) - before)
        print("new BIN files: %s" % [os.path.basename(x) for x in after])
        if len(after) != len(expected):
            failures.append("expected %d new .BIN file(s), found %d" % (len(expected), len(after)))
        padded = fc.src + bytes((-len(fc.src)) % BLOCK)
        for path, (min_blocks, kind) in zip(after, expected):
            with open(path, "rb") as f:
                rec = f.read()
            tlog = path[:-4] + ".tlog"
            if not os.path.exists(tlog):
                failures.append("%s has no matching .tlog" % os.path.basename(path))
            if kind == "any":
                print("%s: interrupted log, %d bytes (not compared)" % (os.path.basename(path), len(rec)))
            elif kind == "complete":
                if rec == padded:
                    print("%s: identical to source (%d bytes)" % (os.path.basename(path), len(rec)))
                else:
                    n = min(len(rec), len(padded))
                    first = next((i for i in range(n) if rec[i] != padded[i]), n)
                    failures.append("%s differs from source: %d vs %d bytes, first difference at offset %d (block %d)" %
                                    (os.path.basename(path), len(rec), len(padded), first, first // BLOCK))
            else:
                if len(rec) >= min_blocks * BLOCK and rec == padded[:len(rec)]:
                    print("%s: partial log, %d blocks, matches source prefix" % (os.path.basename(path), len(rec) // BLOCK))
                else:
                    failures.append("%s: partial log does not match source prefix (%d bytes, expected >= %d)" %
                                    (os.path.basename(path), len(rec), min_blocks * BLOCK))
    print()
    if failures:
        print("FAIL")
        for f in failures:
            print("  - " + f)
        return 1
    print("PASS")
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True, help="serial port (COM7, /dev/ttyUSB0) or tcp:HOST:PORT")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--bin", required=True, help="source DataFlash .BIN to stream")
    ap.add_argument("--scenario", choices=sorted(SCENARIOS), default="lossy")
    ap.add_argument("--drop", type=float, help="override: probability a transmission is lost")
    ap.add_argument("--corrupt", type=float, help="override: probability a transmission is corrupted")
    ap.add_argument("--reorder", type=float, help="override: probability a block is sent after the next one")
    ap.add_argument("--dup", type=float, help="override: probability a block is sent twice")
    ap.add_argument("--ack-loss", type=float, help="override: probability an ACK is ignored")
    ap.add_argument("--link-bps", type=float, default=11000, help="FC->logger byte rate (115200 baud ~ 11000)")
    ap.add_argument("--fc-buffer", type=int, default=40, help="max blocks queued+unacked (LOG_MAV_BUFSIZE 8 KB = 40)")
    ap.add_argument("--max-blocks", type=int, default=0, help="only stream the first N blocks")
    ap.add_argument("--no-telemetry", dest="telemetry", action="store_false", help="no ATTITUDE stream")
    ap.add_argument("--gps-delay", type=float, default=15.0, help="gpsdelay scenario: seconds without GPS time")
    ap.add_argument("--recorded-dir", help="directory where the logger's .BIN/.tlog files appear (sim, or mounted SD)")
    ap.add_argument("--start-timeout", type=float, default=15)
    ap.add_argument("--timeout", type=float, default=900, help="max seconds to stream the log")
    ap.add_argument("--idle-wait", type=float, default=14, help="seconds to idle after the stream (>10)")
    ap.add_argument("--max-ack-latency", type=float, default=0.25, help="seconds")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--close-after", type=float, default=3.0,
                    help="disarmclose scenario: the logger's close-after-disarm setting, seconds")
    args = ap.parse_args()
    d = SCENARIOS[args.scenario]
    for name, val in zip(("drop", "corrupt", "reorder", "dup", "ack_loss"), d):
        if getattr(args, name) is None:
            setattr(args, name, val)
    sys.exit(run(args))


if __name__ == "__main__":
    main()
