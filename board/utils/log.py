#!/usr/bin/env python3
from pathlib import Path

import csv
import sys
import time

import serial
import matplotlib
matplotlib.use("Agg")                  # draw to a file, no window needed
import matplotlib.pyplot as plt

port = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0"

build = Path(__file__).resolve().parent.parent / "build"
build.mkdir(exist_ok=True)

csv_file = build / "log.csv"
png_file = build / "log.png"
compare_file = build / "compare.png"

with serial.Serial(port, 115200, timeout=1) as s:
    print("Press RESET on the board. Recording takes 10 s, then the board sends it.")
    lines, receiving = [], False
    deadline = time.monotonic() + 120
    period_ms = 10
    while time.monotonic() < deadline:
        line = s.readline().decode(errors="replace").strip()
        if line == "# log start":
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
bottom.plot(t, col("d_hat_mv", 0.001), color="tab:purple", label="estimated disturbance (V)")
bottom.legend(loc="upper left"); bottom.grid()

cpu.plot(t, [v / (period_ms * 10) for v in col("mpc_us")], color="tab:gray", label="controller CPU use (%)")
cpu.set_ylim(0, 100); cpu.set_xlabel("time (s)"); cpu.legend(loc="upper left"); cpu.grid()

mode = col("mode")
start = None
for i in range(len(t)):
    if mode[i] == 1 and start is None:
        start = t[i]                                       # PI took over
    if start is not None and (mode[i] == 0 or i == len(t) - 1):
        for ax in (top, mid, bottom, cpu):
            ax.axvspan(start, t[i], color="tab:orange", alpha=0.15)
        start = None                                       # MPC is back
top.set_title("shaded = degraded controller (PI) in charge")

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
    who = "PI" if mode[k] == 1 else "MPC"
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
