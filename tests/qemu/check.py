#!/usr/bin/env python3
"""End to end test of the RTEMS IOC started by boot.sh (simulated boards), over
Channel Access:  check.py <directory of boot.sh> sim|missing|readonly
Needs caget/caput."""
import datetime
import math
import os
import subprocess
import sys
import time

calib = os.path.join(sys.argv[1], "export", "calib")
P = "TEST:"
NAMES = "TE001 TP001 TT002 TL001 TR001 TT001 TB002 TE002 TM001".split()
env = dict(os.environ, EPICS_CA_NAME_SERVERS="127.0.0.1:" + os.environ.get("CA_PORT", "15064"),
           EPICS_CA_AUTO_ADDR_LIST="NO", EPICS_CA_ADDR_LIST="")
failures = 0


def run(*args, ok=True):
    r = subprocess.run(args, env=env, capture_output=True, text=True)
    if ok and r.returncode:
        raise SystemExit(f"{' '.join(args)}: {r.stderr}")
    return r


def get(*names):
    out = [l.split() for l in run("caget", "-w5", "-t", "-n", "-g15", *[P + n for n in names]).stdout.splitlines()]
    vals = [[float(x) for x in (v[1:] if len(v) > 1 else v)] for v in out]
    return vals if len(names) > 1 else vals[0]


def text(name="BCM:Message"):
    return run("caget", "-w5", "-t", "-S", P + name).stdout.strip()


def put(name, value, ok=True):
    return run("caput", "-w5", "-t", P + name, str(value), ok=ok)


def check(what, ok, detail=""):
    global failures
    failures += not ok
    print("ok  " if ok else "FAIL", what, "" if ok else detail, flush=True)


def wait(what, condition, timeout=20):
    end = time.time() + timeout
    while time.time() < end:
        if condition():
            return check(what, True)
        time.sleep(0.2)
    check(what, False, text())


def done():
    print("FAILED" if failures else "passed", failures)
    sys.exit(1 if failures else 0)


mode = sys.argv[2]
wait("calibration files read from NFS", lambda: get("BCM:CalLoaded")[0] == 1)

if mode == "missing":
    check("off line boards reported", get("BCM:AdcOnline", "BCM:LinesOnline", "BCM:Connected", "BCM:Error") == [[0], [0], [0], [1]], text())
    check("timing word still read", get("BCM:TswOnline")[0] == 1)
    check("gain not known", get("BCMTE001:GainRB")[0] == -1)
    time.sleep(6)
    check("no events, IOC alive after a retry", get("BCM:Updates")[0] == 0 and "no answer" in text(), text())
    done()

wait("all boards on line", lambda: get("BCM:Connected")[0] == 1)
console = os.path.join(sys.argv[1], "console.log")
wait("BcmTrace: strobes and changes of the word", lambda: (lambda t: "# end" in t and t.count("STROBE STROBE") >= 4
     and "BUS ERROR" not in t.split("readings in")[-1])(open(console, errors="replace").read()))
boot = open(console, errors="replace").read().split("iocRun")[0]
check("no errors at start-up", "ERROR" not in boot and "rror:" not in boot, [l for l in boot.splitlines() if "ERROR" in l or "rror:" in l])
check("marked as simulated", get("BCM:Simulated")[0] == 1)

if mode == "readonly":
    # the simulated board starts with all lines at 0: not a legal gain
    check("lines not driven", get("BCMTE001:GainRB")[0] == -1)
    put("BCMTE001:Gain", "6 dB", ok=False)
    time.sleep(1.5)
    check("write refused", get("BCMTE001:GainRB")[0] == -1)
    wait("events counted", lambda: get("BCM:Updates")[0] > 3)
    check("no charge without a known gain", math.isnan(get("BCMTM001:Charge")[0]))
    done()

check("20 dB, INV and CAL off at start",
      all(v == [20] for v in get(*[f"BCM{n}:GainRB" for n in NAMES]))
      and all(v == [0] for v in get(*[f"BCM{n}:{l}RB" for n in NAMES for l in ("Invert", "CalLine")])))
factors = [v[0] for v in get(*[f"BCM{n}:Factor" for n in NAMES])]
check("factors of the 20 dB row", factors == [.549, .55, .5, .424, .417, .405, .5, .55, .428], factors)

# the time of the test server is 2.7% slow: the IOC has to follow it
off = os.path.join(sys.argv[1], "..", "ntp.off")
start, mono = map(float, open(os.path.join(sys.argv[1], "..", "ntpd.log")).readline().split())


def clock_error():
    """time stamp of a new event - time of the server [s]"""
    p = subprocess.Popen(["camonitor", "-t", "s", P + "BCM:Updates"], env=env, stdout=subprocess.PIPE, text=True)
    for _ in range(4):
        line = p.stdout.readline().split()
    now = start + (time.monotonic() - mono) / 1.027
    p.kill()
    return datetime.datetime.strptime(" ".join(line[1:3])[:26], "%Y-%m-%d %H:%M:%S.%f").timestamp() - now


wait("NTP: second server used, rate measured", lambda: get("BCM:ClockSync")[0] == 1
     and abs(get("BCM:ClockFast")[0] - 2.7) < 0.3, 40)
time.sleep(6)
e = [clock_error() for _ in range(5)]
check("NTP: time stamps right", max(map(abs, e)) < 0.06, e)
open(off, "w").close()
off_since = time.time()

u0, t0 = get("BCM:Updates")[0], time.time()
time.sleep(5)
rate = (get("BCM:Updates")[0] - u0) / (time.time() - t0)
check("every event of the simulation (10 Hz)", 8.5 < rate < 11, f"{rate:.1f} Hz")
late = get("BCM:LatePolls")[0]
time.sleep(3)
late = get("BCM:LatePolls")[0] - late
# of 300 polls 20-40 are late because QEMU gives the ticks unevenly (no tick is missed);
# with epicsThreadSleep(0.01), which lasts two ticks, 130 of 150
check("polled at every tick", late < 75, late)
print(f"     {late:.0f} late polls in 3 s")
check("no overruns, timeouts or events without state",
      get("BCM:OverrunsE", "BCM:OverrunsP", "BCM:Timeouts", "BCM:NoBeam") == [[0]] * 4)

put("BCM:Enable", 0)
time.sleep(1.5)
u, ee, ep = get("BCM:Updates", "BCM:EventsE", "BCM:EventsP")
check("states and modes counted", min(ee + ep) > 0 and sum(ee + ep) == u[0], (u, ee, ep))
raw, charges = get("BCM:RawSignals", "BCM:Charges")
check("charge = |counts| x 10 V / 2048 / factor",
      all(abs(abs(r) * 10 / 2048 / f - q) < 1e-9 for r, f, q in zip(raw, factors, charges)), (raw, charges))
by_e = dict(zip(NAMES, get(*[f"BCM{n}:ChargeE" for n in NAMES])))
sum_e = dict(zip(NAMES, get(*[f"BCM{n}:SumE" for n in NAMES])))
check("beam where the machine state sends it (LAC electrons)",
      {n for n in NAMES if by_e[n][2] > 0.5} == {"TM001", "TT001", "TL001"}, by_e)
check("only these are summed", {n for n in NAMES if sum_e[n][2] > 0} == {"TM001", "TT001", "TL001"}, sum_e)
hist = get("BCMTM001:HistoryE")
check("history: one value per electron event", len(hist) == sum(ee) or (len(hist) == 1000 and hist[int(sum(ee))] == 0),
      (len(hist), sum(ee)))
hist = get("BCMTP001:HistoryE")
check("a monitor out of all the electron paths: history, no sum", sum(hist) > 0 and sum(sum_e["TP001"]) == 0, sum_e["TP001"])
time.sleep(1)
check("Enable stops the acquisition", get("BCM:Updates")[0] == u[0])
put("BCM:Enable", 1)
wait("and restarts it", lambda: get("BCM:Updates")[0] > u[0], 5)

table = [[float(x) for x in l.split()] for f in ("WCMCalBergoz", "WCMCalToroids")
         for l in open(os.path.join(calib, f)) if l.strip() and l[0] != "#" and float(l.split()[0]) == 6]
factor6 = float(f"{table[0][9] * table[1][9]:.15g}")
put("BCMTM001:Gain", "6 dB")
wait("gain set and read back", lambda: get("BCMTM001:GainRB")[0] == 6 and get("BCMTM001:Factor")[0] == factor6, 5)
check("others unchanged", get("BCMTE002:GainRB")[0] == 20)
put("BCMTM001:Gain", "14 dB", ok=False)
time.sleep(0.5)
check("illegal gain refused", get("BCMTM001:GainRB")[0] == 6)
put("BCMTM001:CalLine", 1)
wait("CAL line pauses the sums", lambda: get("BCM:SumsPaused", "BCMTM001:CalLineRB") == [[1], [1]], 5)
put("BCM:SumReset", 1)
time.sleep(2.5)
check("sums cleared and paused", sum(get("BCMTM001:SumE")) == 0 and sum(get("BCM:EventsE")) > 0)
put("BCMTM001:Invert", 1)
wait("inversion line", lambda: get("BCMTM001:InvertRB")[0] == 1, 5)
put("BCM:Init", 1)
wait("Init: INV and CAL off, gain kept", lambda: get("BCMTM001:InvertRB", "BCMTM001:CalLineRB", "BCMTM001:CalLine", "BCMTM001:GainRB") == [[0], [0], [0], [6]], 5)
wait("sums again", lambda: sum(get("BCMTM001:SumE")) > 0, 5)
put("BCMTM001:Gain", "20 dB")

put("BCM:ForceState", 3)
put("BCM:ForceMode", 2)
time.sleep(0.5)
n = get("BCM:EventsP")[2]
wait("forced to LAC positrons", lambda: get("BCM:State", "BCM:Mode") == [[3], [1]] and get("BCM:EventsP")[2] > n + 10, 5)
put("BCM:ForceState", 0)
put("BCM:ForceMode", 0)

put("BCM:TestPattern", 1)
time.sleep(0.5)
check("test pattern", get("BCMTE001:Volts", "BCMTM001:CalVolts") == [[5], [1312 * 10 / 2048]])
put("BCM:Calibrate", 1)
wait("calibration factors measured", lambda: "calibration factors" in text() and get("BCM:CalBusy")[0] == 0, 3)
got = [v[0] for v in get(*[f"BCM{n}:CalFactor" for n in NAMES])]
trim = [v[0] for v in get(*[f"BCM{n}:Trim" for n in NAMES])]
want = [(512 + 100 * i) * 10 / 2048 / (t * f) for i, (t, f) in enumerate(zip(trim, factors))]
check("CalFactor = V / (trim x factor)", max(abs(a - b) for a, b in zip(got, want)) < 1e-9, (got, want))
put("BCM:CalApply", 1)
time.sleep(0.5)
check("CalApply multiplies the charge", abs(get("BCMTE001:Charge")[0] - 5 * got[0] / factors[0]) < 1e-9)
put("BCM:CalApply", 0)
put("BCM:TestPattern", 0)

name = os.path.join(calib, "WCMCalBergoz")
good = open(name).read()
open(name, "w").write("6 1 2\n")
put("BCM:CalLoad", 1)
wait("bad calibration file reported", lambda: get("BCM:Error")[0] == 1 and "WCMCalBergoz" in text(), 5)
check("the old one stays in use", get("BCMTE001:Factor")[0] == factors[0])
open(name, "w").write(good)
put("BCM:CalLoad", 1)
wait("loaded again", lambda: "calibration loaded" in text(), 8)

wait("NTP: servers lost reported", lambda: get("BCM:ClockSync")[0] == 0, 50)
e = clock_error()
print(f"     {e * 1e3:.0f} ms after {time.time() - off_since:.0f} s without servers")
check("NTP: time still right without servers", abs(e) < 0.2, e)
os.remove(off)
wait("NTP: found again", lambda: get("BCM:ClockSync")[0] == 1, 20)
time.sleep(5)
check("NTP: and right", abs(clock_error()) < 0.1)
done()
