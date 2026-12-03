#!/usr/bin/env python3
"""Drive one timing-probe rig run over SWD and save its per-spark rows as CSV.

Usage: rig_run.py MODE RATE START END OUT.csv [GAP_SCALE]
  MODE: up | down; RATE rpm/s; GAP_SCALE: 8 ':'-separated factors (uneven pulses)

The RAM addresses are read from the rig's ELF on every run, so a rebuild of the
rig firmware cannot leave this script writing to stale addresses (the ELF must
be the one flashed).

Never touch SWD during a run: each probe-rs CLI call halts the chip while it
attaches, which stalls the pulse emitter (seen: a 0.8 s dropout per poll).
"""
import re
import struct
import subprocess
import sys
import time

ELF = "/home/subaru/projects/4dn-firing-timing-probe/build-pico/src/prober.elf"
CHIP = ["--chip", "RP2040"]
ROW_WORDS = 5  # core::RampRow: rpm_cmd u32, cyl u8 (+3), rev_period_us u32, btdc f32, dwell f32
MAX_ROWS = 4096

SYMBOLS = {
    "RUN_MODE": "&app::g_ic.config.run_mode",
    "SWEEP_START": "&app::g_ic.config.sweep_start_rpm",
    "RATE_UP": "&app::g_ic.config.ramp_up_rpm_per_s",
    "GAP_SCALE": "&app::g_ic.config.gap_scale",
    "RUN_ACTIVE": "&app::g_ic.run_active",
    "CAPTURE_IDLE": "&app::g_ic.capture_idle",
    "LOST_SYNC": "&app::g_ic.lost_sync",
    "TRUNCATED": "&app::g_ic.ramp_truncated",
    "DEBUG_START": "&app::g_ic.debug_start",
    "ROW_SIZE": "sizeof(core::RampRow)",
    "SWEEP_GAP": "(char*)&app::g_ic.config.sweep_end_rpm - (char*)&app::g_ic.config.sweep_start_rpm",
    "RATE_GAP": "(char*)&app::g_ic.config.ramp_down_rpm_per_s - (char*)&app::g_ic.config.ramp_up_rpm_per_s",
}


def addresses():
    args = ["gdb", "--batch", "-q", ELF]
    for expr in SYMBOLS.values():
        args += ["-ex", f"print/x {expr}"]
    args += ["-ex", "info address main::ramp_rows"]
    out = subprocess.run(args, capture_output=True, text=True, check=True).stdout
    vals = re.findall(r"^\$\d+ = (?:\([^)]*\) )?(0x[0-9a-f]+)", out, re.M)
    if len(vals) != len(SYMBOLS):
        sys.exit(f"could not read addresses from the ELF:\n{out}")
    a = {k: int(v, 16) for k, v in zip(SYMBOLS, vals)}
    m = re.search(r"static storage at address (0x[0-9a-f]+)", out)
    if not m:
        sys.exit(f"main::ramp_rows not found in the ELF:\n{out}")
    a["RAMP_ROWS"] = int(m.group(1), 16)
    # The writes below rely on this layout; stop if the firmware changed it.
    if a["ROW_SIZE"] != 4 * ROW_WORDS or a["SWEEP_GAP"] != 4 or a["RATE_GAP"] != 4:
        sys.exit(f"rig firmware layout changed: {a}")
    return a


def pr(*args):
    r = subprocess.run(["probe-rs", *args], capture_output=True, text=True)
    if r.returncode != 0:
        sys.exit(f"probe-rs {' '.join(args)} failed:\n{r.stdout}{r.stderr}")
    return r.stdout


def read_words(addr, n):
    out = pr("read", *CHIP, "b32", hex(addr), str(n))
    words = []
    for line in out.splitlines():
        if ":" in line:
            words += [int(w, 16) for w in line.split(":", 1)[1].split()]
    if len(words) != n:
        sys.exit(f"read {n} words at {addr:#x}, got {len(words)}")
    return words


def read_u8(addr):
    out = pr("read", *CHIP, "b8", hex(addr), "1")
    return int(out.split(":", 1)[1].split()[0], 16)


def f32_bits(x):
    return struct.unpack("<I", struct.pack("<f", x))[0]


def main():
    mode, rate, start, end, out_path = sys.argv[1:6]
    gap = [float(x) for x in sys.argv[6].split(":")] if len(sys.argv) > 6 else [1.0] * 8
    if len(gap) != 8 or min(gap) <= 0:
        sys.exit("GAP_SCALE: 8 factors > 0")
    rate, start, end = float(rate), int(start), int(end)
    a = addresses()
    pr("reset", *CHIP)
    time.sleep(3.0)  # boot: mount, load CONFIG.INI, USB, then Ready
    if read_u8(a["RUN_ACTIVE"]) != 0 or read_u8(a["CAPTURE_IDLE"]) != 1:
        sys.exit("rig not idle after reset")
    pr("write", *CHIP, "b8", hex(a["RUN_MODE"]), "1" if mode == "up" else "2")
    pr("write", *CHIP, "b32", hex(a["SWEEP_START"]), hex(start), hex(end))
    pr("write", *CHIP, "b32", hex(a["RATE_UP"]), hex(f32_bits(rate)), hex(f32_bits(rate)))
    # Written straight to RAM: the loader's GAP_SCALE check does not run here, so
    # only tables that load from CONFIG.INI too should be used (see the rig's
    # test_gap_scale.cpp; the tooth gaps may stretch about +-25 %).
    pr("write", *CHIP, "b32", hex(a["GAP_SCALE"]), *[hex(f32_bits(g)) for g in gap])
    pr("write", *CHIP, "b8", hex(a["DEBUG_START"]), "1")
    t0 = time.time()
    span_s = (end - start) / rate
    time.sleep(span_s + 3.0)
    # Finished: the start request consumed, no run active, capture idle. (run_done
    # is cleared when core0 returns to Ready after the flush, so it is no signal.)
    while not (read_u8(a["DEBUG_START"]) == 0 and read_u8(a["RUN_ACTIVE"]) == 0
               and read_u8(a["CAPTURE_IDLE"]) == 1):
        if time.time() - t0 > span_s + 60:
            sys.exit("run did not finish (hang?)")
        time.sleep(5.0)
    lost = read_u8(a["LOST_SYNC"])
    time.sleep(2.0)  # core0 drains the last rows into ramp_rows, then flushes
    words = read_words(a["RAMP_ROWS"], MAX_ROWS * ROW_WORDS)
    rows = []
    for i in range(MAX_ROWS):
        w = words[i * ROW_WORDS:(i + 1) * ROW_WORDS]
        if w[0] == 0:
            break
        btdc = struct.unpack("<f", struct.pack("<I", w[3]))[0]
        dwell = struct.unpack("<f", struct.pack("<I", w[4]))[0]
        rows.append((w[0], w[1] & 0xFF, w[2], btdc, dwell))
    with open(out_path, "w") as f:
        f.write(f"# rig over SWD: {mode} {rate:g} rpm/s {start}->{end} rpm; "
                f"GAP_SCALE={':'.join(f'{g:g}' for g in gap)}; "
                f"lost_sync={lost} truncated={read_u8(a['TRUNCATED'])}\n")
        f.write("rpm_cmd,cyl,rev_period_us,btdc_deg,dwell_us\n")
        for r in rows:
            f.write(f"{r[0]},{r[1]},{r[2]},{r[3]:.2f},{r[4]:.2f}\n")
    print(f"{out_path}: {len(rows)} rows in {time.time() - t0:.1f} s, lost_sync={lost}")


if __name__ == "__main__":
    main()
