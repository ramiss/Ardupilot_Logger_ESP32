#!/usr/bin/env python3
"""
Check that logger output files parse cleanly with pymavlink.

    python harness/verify_logs.py LOGDIR_OR_FILES... [--compare-dir SITL_LOGS]

For every NNNNNNNN.BIN:
  * DataFlash parse with pymavlink DFReader: FMT present, no "Skipped bad bytes"
    (a zero-filled hole from an abandoned block would show up here)
  * pymavlink's mavlogdump.py runs over it without error
  * message counts per type
For every NNNNNNNN.tlog:
  * every record parses (no BAD_DATA), timestamps never go backwards,
    and are real GPS (unix) time if --expect-gps-time
  * mavlogdump.py runs over it without error
With --compare-dir: each logger .BIN is paired (in order) with the flight
controller's own file-backend logs (SITL, LOG_BACKEND_TYPE=3) and the counts
of the message types the logger must not lose are compared.

Exit status 1 if anything fails.
"""
import argparse
import collections
import contextlib
import glob
import io
import os
import subprocess
import sys
import time

os.environ.setdefault("MAVLINK20", "1")
from pymavlink import DFReader, mavutil  # noqa: E402

# Message types written once per event / at startup: the MAVLink log must
# contain exactly the same number as the FC's own log for the same flight.
EXACT_TYPES = ["FMT", "PARM", "MODE", "EV", "ARM", "CMD"]
UNIX_2020 = 1577836800.0


def mavlogdump_ok(path):
    """Run pymavlink's mavlogdump.py; return (ok, number of output lines)."""
    script = os.path.join(os.path.dirname(mavutil.__file__), "tools", "mavlogdump.py")
    p = subprocess.run([sys.executable, script, path], capture_output=True, text=True, errors="replace")
    return p.returncode == 0, p.stdout.count("\n"), p.stderr.strip()[-300:]


def check_bin(path):
    problems = []
    err = io.StringIO()
    counts = collections.Counter()
    with contextlib.redirect_stderr(err):
        log = DFReader.DFReader_binary(path, zero_time_base=False)
        first_t = last_t = None
        while True:
            m = log.recv_msg()
            if m is None:
                break
            t = m.get_type()
            counts[t] += 1
            ts = getattr(m, "TimeUS", None)
            if ts is not None:
                first_t = ts if first_t is None else first_t
                last_t = ts
    stderr = err.getvalue()
    skipped = stderr.count("Skipped")
    if skipped:
        problems.append("%d 'Skipped bad bytes' events: %s" % (skipped, stderr.strip().splitlines()[0]))
    if "Failed to parse" in stderr:
        problems.append("DFReader parse failures")
    if counts["FMT"] == 0:
        problems.append("no FMT messages (log does not start at block 0?)")
    size = os.path.getsize(path)
    if size % 200:
        problems.append("size %d is not a multiple of 200 bytes" % size)
    ok, lines, tail = mavlogdump_ok(path)
    if not ok:
        problems.append("mavlogdump.py failed: %s" % tail)
    dur = (last_t - first_t) / 1e6 if first_t is not None and last_t is not None else 0
    return problems, counts, dur, lines


def check_tlog(path, expect_gps):
    problems = []
    m = mavutil.mavlink_connection(path, dialect="ardupilotmega", robust_parsing=True)
    counts = collections.Counter()
    last_ts = None
    backsteps = 0
    first_ts = None
    non_unix = 0
    while True:
        msg = m.recv_match()
        if msg is None:
            break
        typ = msg.get_type()
        counts[typ] += 1
        if typ == "BAD_DATA":
            continue
        ts = msg._timestamp
        first_ts = ts if first_ts is None else first_ts
        if last_ts is not None and ts < last_ts - 1e-6:
            backsteps += 1
        last_ts = ts
        if ts < UNIX_2020:
            non_unix += 1
    if counts["BAD_DATA"]:
        problems.append("%d BAD_DATA records" % counts["BAD_DATA"])
    if backsteps:
        problems.append("timestamps go backwards %d times" % backsteps)
    if expect_gps and non_unix:
        problems.append("%d records still have boot-relative (non-GPS) timestamps" % non_unix)
    if sum(counts.values()) == 0:
        problems.append("empty tlog")
    ok, lines, tail = mavlogdump_ok(path)
    if not ok:
        problems.append("mavlogdump.py failed: %s" % tail)
    span = ""
    if first_ts is not None:
        if first_ts > UNIX_2020:
            span = "%s .. %s UTC" % (time.strftime("%Y-%m-%d %H:%M:%S", time.gmtime(first_ts)),
                                     time.strftime("%H:%M:%S", time.gmtime(last_ts)))
        else:
            span = "boot-relative %.1f .. %.1f s" % (first_ts, last_ts)
    return problems, counts, span


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("paths", nargs="+", help="logger output directories or files")
    ap.add_argument("--compare-dir", help="FC's own logs for the same flights (SITL logs/ dir)")
    ap.add_argument("--expect-gps-time", action="store_true", help="every tlog record must have unix time")
    a = ap.parse_args()

    bins, tlogs = [], []
    for p in a.paths:
        if os.path.isdir(p):
            bins += sorted(glob.glob(os.path.join(p, "*.BIN")))
            tlogs += sorted(glob.glob(os.path.join(p, "*.tlog")))
        elif p.lower().endswith(".bin"):
            bins.append(p)
        elif p.lower().endswith(".tlog"):
            tlogs.append(p)
    fail = False
    if not bins and not tlogs:
        print("no .BIN or .tlog files found")
        return 1

    bin_counts = []
    for b in bins:
        problems, counts, dur, lines = check_bin(b)
        bin_counts.append((b, counts))
        top = ", ".join("%s:%d" % kv for kv in counts.most_common(12))
        print("%s: %d bytes, %d msgs, %.1f s of log, mavlogdump %d lines" %
              (os.path.basename(b), os.path.getsize(b), sum(counts.values()), dur, lines))
        print("    %s" % top)
        for pr in problems:
            print("    FAIL: " + pr)
        fail |= bool(problems)

    for t in tlogs:
        problems, counts, span = check_tlog(t, a.expect_gps_time)
        top = ", ".join("%s:%d" % kv for kv in counts.most_common(8))
        print("%s: %d bytes, %d packets, %s" % (os.path.basename(t), os.path.getsize(t), sum(counts.values()), span))
        print("    %s" % top)
        for pr in problems:
            print("    FAIL: " + pr)
        fail |= bool(problems)

    if a.compare_dir:
        refs = sorted(glob.glob(os.path.join(a.compare_dir, "0*.BIN")))
        # Skip FC logs too short to be a flight (e.g. a boot log with no arming).
        refs = [r for r in refs if os.path.getsize(r) > 50000]
        print("\ncomparison with the FC's own logs (%d logger / %d FC):" % (len(bin_counts), len(refs)))
        if len(refs) != len(bin_counts):
            print("    FAIL: different number of flight logs")
            fail = True
        for (b, counts), r in zip(bin_counts, refs):
            _, rc, _, _ = check_bin(r)
            print("  %s <-> FC %s" % (os.path.basename(b), os.path.basename(r)))
            for typ in EXACT_TYPES + ["MSG", "ATT", "CTUN", "NTUN", "TECS", "GPS", "BAT", "RCIN", "RCOU", "IMU"]:
                if counts[typ] or rc[typ]:
                    flag = ""
                    if typ in EXACT_TYPES and counts[typ] != rc[typ]:
                        flag = "  <-- MISMATCH"
                        fail = True
                    print("    %-5s logger %6d   FC %6d%s" % (typ, counts[typ], rc[typ], flag))

    print("\nFAIL" if fail else "\nPASS")
    return 1 if fail else 0


if __name__ == "__main__":
    sys.exit(main())
