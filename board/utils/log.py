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
build.mkdir(exist_ok=True);
csv_file, png_file = build / "log.csv", build / "log.png"

with serial.Serial(port, 115200, timeout=1) as s:
    print("Press RESET on the board. Recording takes 10 s, then the board sends it.")
    lines, receiving = [], False
    deadline = time.monotonic() + 120
    while time.monotonic() < deadline:
        line = s.readline().decode(errors="replace").strip()
        if line == "# log start":
            receiving = True
            print("receiving...")
        elif line == "# log end":
            break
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

cpu.plot(t, [v / 100 for v in col("mpc_us")], color="tab:gray", label="controller CPU use (%)")
cpu.set_ylim(0, 100); cpu.set_xlabel("time (s)"); cpu.legend(loc="upper left"); cpu.grid()

fig.tight_layout()
fig.savefig(png_file)
print(f"wrote {png_file}")
