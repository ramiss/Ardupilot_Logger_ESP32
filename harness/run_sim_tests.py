#!/usr/bin/env python3
"""
Run every fc_sim.py scenario against the host build of the logger
(`pio run -e native`), each with a fresh simulator and SD directory, then
check the produced files with verify_logs.py.

    python harness/run_sim_tests.py --bin source.BIN [--sim PATH] [--only lossy,brutal]
"""
import argparse
import os
import shutil
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
DEFAULT_SIM = os.path.join(REPO, ".pio", "build", "native", "program.exe" if os.name == "nt" else "program")

# scenario -> (extra fc_sim args, extra simulator args, verify_logs args)
TESTS = {
    "clean":    ([], [], []),
    "lossy":    ([], [], []),
    "brutal":   ([], [], []),
    "reboot":   ([], [], []),
    "restart0": ([], [], []),
    "orphan":   ([], [], []),
    "gpsdelay": ([], [], ["--expect-gps-time"]),
    "stall":    (["--max-ack-latency", "3.5"], ["--stall-every", "3", "--stall-ms", "2500"], []),
    "sdfail":   (["--link-bps", "11000"], ["--sd-fail-at", "5", "--sd-fail-for", "4"], []),
    "realrate": (["--scenario", "lossy", "--link-bps", "11000"], [], []),
    "disarmclose": (["--close-after", "3"], ["--close-after-disarm", "3"], []),
    "silentdrop": ([], [], []),
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bin", required=True)
    ap.add_argument("--sim", default=DEFAULT_SIM)
    ap.add_argument("--only", help="comma separated scenario names")
    ap.add_argument("--link-bps", default="40000", help="FC->logger rate for the fast tests")
    ap.add_argument("--port", type=int, default=5770)
    ap.add_argument("--keep", action="store_true", help="keep the per-test SD directories")
    a = ap.parse_args()

    names = a.only.split(",") if a.only else list(TESTS)
    results = []
    root = tempfile.mkdtemp(prefix="logger_tests_")
    for i, name in enumerate(names):
        fc_args, sim_args, verify_args = TESTS[name]
        sd = os.path.join(root, name)
        os.makedirs(sd)
        port = a.port + i   # fresh port per test (no TIME_WAIT clashes)
        sim_log = open(os.path.join(root, name + "_sim.log"), "w")
        sim = subprocess.Popen([a.sim, "--listen", str(port), "--sd", sd, "--status-every", "5"] + sim_args,
                               stdout=sim_log, stderr=subprocess.STDOUT)
        time.sleep(0.5)
        scen = [] if "--scenario" in fc_args else ["--scenario", name]
        rate = [] if "--link-bps" in fc_args else ["--link-bps", a.link_bps]
        cmd = [sys.executable, os.path.join(HERE, "fc_sim.py"), "--port", "tcp:127.0.0.1:%d" % port,
               "--bin", a.bin, "--recorded-dir", os.path.join(sd, "LOGS")] + scen + rate + fc_args
        print("=" * 78)
        print("### %s" % name, flush=True)
        r = subprocess.run(cmd)
        sim.terminate()
        sim.wait()
        sim_log.close()
        v = subprocess.run([sys.executable, os.path.join(HERE, "verify_logs.py"), os.path.join(sd, "LOGS")] + verify_args)
        with open(os.path.join(root, name + "_sim.log")) as f:
            status = [l for l in f if "STATUS" in l]
        if status:
            print("logger final " + status[-1].split("] ", 1)[1].strip())
        results.append((name, r.returncode == 0, v.returncode == 0))

    print("=" * 78)
    for name, ok_h, ok_v in results:
        print("%-10s harness %-4s  verify %s" % (name, "PASS" if ok_h else "FAIL", "PASS" if ok_v else "FAIL"))
    if a.keep:
        print("outputs kept in %s" % root)
    else:
        shutil.rmtree(root, ignore_errors=True)
    return 0 if all(h and v for _, h, v in results) else 1


if __name__ == "__main__":
    sys.exit(main())
