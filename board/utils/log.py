#!/usr/bin/env python3
# Usage: python3 utils/log.py [port] [-d] [--reset] [image@seconds ...]
#   e.g. python3 utils/log.py build/mpc_A.bin@3 build/mpc_B.bin@6
#   -d: degrade first (the PI runs while each image loads), --reset: reset the board via st-flash
from pathlib import Path

import csv
import struct
import subprocess
import sys
import time
import zlib

import serial
import matplotlib
matplotlib.use("Agg")                  # draw to a file, no window needed
import matplotlib.pyplot as plt

port, uploads, command, reset = "/dev/ttyACM0", [], b"U", False
for arg in sys.argv[1:]:
    if arg == "-d":
        command = b"D"
    elif arg == "--reset":
        reset = True
    elif "@" in arg:
        path, at = arg.split("@")
        uploads.append((float(at), path))
    else:
        port = arg
uploads.sort()


def packet(path):
    img = bytearray(open(path, "rb").read())
    slot = b"A" if struct.unpack_from("<I", img, 12)[0] < 0x20014000 else b"B"
    img[8:12] = bytes(4)
    img[8:12] = struct.pack("<I", zlib.crc32(img))
    return command + slot + struct.pack("<I", len(img)) + img


build = Path(__file__).resolve().parent.parent / "build"
build.mkdir(exist_ok=True)

csv_file = build / "log.csv"
png_file = build / "log.png"
compare_file = build / "compare.png"

events = []                            # (version, start_ms, switch_ms) for each update
with serial.Serial(port, 115200, timeout=0.05) as s:
    if reset:
        subprocess.run(["st-flash", "reset"], capture_output=True)
    else:
        print("Press RESET on the board. Recording takes 10 s, then the board sends it.")
    lines, receiving, buf, t0 = [], False, b"", None
    deadline = time.monotonic() + 120
    period_ms = 10
    while time.monotonic() < deadline:
        if t0 is not None and uploads and time.monotonic() - t0 >= uploads[0][0]:
            s.write(packet(uploads.pop(0)[1]))
        buf += s.readline()
        if not buf.endswith(b"\n"):
            continue                   # no complete line yet
        line, buf = buf.decode(errors="replace").strip(), b""
        if "base running" in line:
            t0 = time.monotonic()      # the board just reset: upload times count from here
        elif "# load" in line:
            print(line)
            w = line[line.index("# load"):].split()
            if w[2] == "ok":
                events.append((int(w[4][1:]), int(w[6]), int(w[8])))
        elif line == "# log start":
            receiving = True
            print("receiving...")
        elif line == "# log end":
            break
        elif line.startswith("# period_ms"):
            period_ms = int(line.split()[-1])
        elif receiving and line:
            lines.append(line)
    else:
        sys.exit("error: no complete log within 2 minutes")

with open(csv_file, "w") as f:
    f.write("\n".join(lines) + "\n")
print(f"wrote {csv_file} ({len(lines) - 1} rows)")

rows = list(csv.DictReader(open(csv_file)))
col = lambda name, scale=1.0: [float(r[name]) * scale for r in rows]
t = col("t_ms", 0.001)                                    # seconds

fig, (top, mid, bottom, cpu) = plt.subplots(4, 1, sharex=True, figsize=(10, 9),
                                            gridspec_kw={"height_ratios": [3, 2, 2, 1]})
top.plot(t, col("y_mv", 0.001), label="y (node 2)")
top.plot(t, col("x1_mv", 0.001), alpha=0.5, label="x1 (node 1)")
top.plot(t, col("target_mv", 0.001), "--", color="black", label="target")
top.set_ylabel("volts"); top.legend(loc="upper left"); top.grid()

mid.plot(t, col("u_permille", 0.001), color="tab:green", label="u (duty cycle)")
mid.legend(loc="upper left"); mid.grid()

bottom.plot(t, col("d_mv", 0.001), ":", color="tab:red", label="real disturbance (V)")
bottom.legend(loc="upper left"); bottom.grid()

cpu.plot(t, [v / (period_ms * 10) for v in col("mpc_us")], color="tab:gray", label="controller CPU use (%)")
cpu.set_ylim(0, 100); cpu.set_xlabel("time (s)"); cpu.legend(loc="upper left"); cpu.grid()

mode = col("mode")                                         # 0 = PI, otherwise the module version
start = None
for i in range(len(t)):
    if mode[i] == 0 and start is None:
        start = t[i]                                       # PI took over
    if start is not None and (mode[i] != 0 or i == len(t) - 1):
        for ax in (top, mid, bottom, cpu):
            ax.axvspan(start, t[i], color="tab:orange", alpha=0.15)
        start = None                                       # a module is back

for version, start_ms, switch_ms in events:
    for ax in (top, mid, bottom, cpu):
        ax.axvline(start_ms / 1000, color="black", ls=":", lw=1)
        ax.axvline(switch_ms / 1000, color="black", lw=1)
    top.text(switch_ms / 1000, top.get_ylim()[1], f" v{version}", va="top")
top.set_title("shaded = PI in charge, dotted = upload starts, solid = switch to the new version")

fig.tight_layout()
fig.savefig(png_file)
print(f"wrote {png_file}")

y, target, d = col("y_mv"), col("target_mv"), col("d_mv")
before, after = 5, 80                                      # 50 ms before, 800 ms after
fig, axes = plt.subplots(2, 2, sharex=True, figsize=(10, 7))
for k in range(1, len(rows) - after):
    if d[k] == d[k - 1] or k < before:
        continue                                           # not a flip
    if target[k - before] != target[k + after]:
        continue                                           # target also changed, skip
    row = 0 if target[k] < 1650 else 1
    column = 0 if d[k] > d[k - 1] else 1
    who = "PI" if mode[k] == 0 else f"v{int(mode[k])}"
    ax = axes[row][column]
    ax.plot([(j - k) * 10 for j in range(k - before, k + after)],
            [y[j] - target[j] for j in range(k - before, k + after)],
            color="tab:orange" if who == "PI" else "tab:blue", label=f"{who} (t = {t[k]:.1f} s)")
for row, volts in enumerate(["1.4 V", "1.9 V"]):
    for column, what in enumerate(["D6 goes high", "D6 goes low"]):
        ax = axes[row][column]
        ax.set_title(f"target {volts}, {what}")
        ax.axhline(0, color="black", lw=0.5); ax.grid(); ax.legend(loc="best")
        ax.set_ylabel("y - target (mV)")
for ax in axes[1]:
    ax.set_xlabel("ms after the flip")
fig.tight_layout()
fig.savefig(compare_file)
print(f"wrote {compare_file}")
