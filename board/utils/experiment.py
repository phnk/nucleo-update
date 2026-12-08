#!/usr/bin/env python3
# Runs the v1 -> v2 update for each ROUNDS value with both strategies and compares them.
# Usage: make flash, close picocom, then: python3 utils/experiment.py
from pathlib import Path

import csv
import re
import shutil
import subprocess

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROUNDS = [10, 30, 60, 100]
STRATEGIES = {"background": [], "degrade": ["-d"]}
B_AT = 6.25                     # s after boot: the update lands between two disturbance flips
AFTER_MS = 300                  # error window: upload start .. switch + 300 ms

root = Path(__file__).resolve().parent.parent
out = root / "build" / "experiment"
out.mkdir(parents=True, exist_ok=True)
match = re.search(r"PERIOD_MS = (\d+)", (root / "include" / "config.h").read_text())
assert match, "PERIOD_MS not found in include/config.h"
period_ms = int(match.group(1))

def measure(name, stdout):
    line = next(l for l in stdout.splitlines() if "# load" in l and " B " in l)
    w = line[line.index("# load"):].split()
    if w[2] != "ok":
        print(f"{name}: {line}")
        return None
    f = dict(zip(w[5::2], map(int, w[6::2])))
    rows = list(csv.DictReader(open(out / f"{name}.csv")))
    cpu = sorted(int(r["mpc_us"]) for r in rows if r["mode"] == "1")
    e = [int(r["y_mv"]) - int(r["target_mv"]) for r in rows
         if f["start_ms"] <= int(r["t_ms"]) <= f["switch_ms"] + AFTER_MS]
    return {"run": name,
            "cpu_pct": round(cpu[len(cpu) // 2] / (period_ms * 10), 1),
            "delta_ms": f["total_us"] / 1000, "estimate_ms": f["estimate_us"] / 1000,
            "init_ms": f["init_us"] / 1000,
            "rms_mv": round((sum(v * v for v in e) / len(e)) ** 0.5, 1),
            "peak_mv": max(abs(v) for v in e)}


if __name__ == "__main__":
    results = {s: [] for s in STRATEGIES}
    for rounds in ROUNDS:
        for slot, version in [("A", 1), ("B", 2)]:
            subprocess.run(["make", "-s", "-B", f"build/mpc_{slot}.bin", f"VERSION={version}", f"ROUNDS={rounds}"],
                           cwd=root, check=True)
        for strategy, flags in STRATEGIES.items():
            name = f"rounds{rounds}_{strategy}"
            print(f"running {name} ...")
            run = subprocess.run(["python3", "utils/log.py", "--reset", *flags,
                                  "build/mpc_A.bin@3", f"build/mpc_B.bin@{B_AT}"],
                                 cwd=root, capture_output=True, text=True, check=True)
            shutil.copy(root / "build" / "log.csv", out / f"{name}.csv")
            shutil.copy(root / "build" / "log.png", out / f"{name}.png")
            r = measure(name, run.stdout)
            if r:
                results[strategy].append(r)
                print("  ", r)

    with open(out / "summary.csv", "w") as f:
        rows = [r | {"strategy": s} for s in results for r in results[s]]
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)

    fig, (top, bottom) = plt.subplots(2, 1, sharex=True, figsize=(7, 7))
    for (strategy, rs), color in zip(results.items(), ["tab:blue", "tab:orange"]):
        x = [r["cpu_pct"] for r in rs]
        top.plot(x, [r["delta_ms"] for r in rs], "o-", color=color, label=f"{strategy}: measured")
        top.plot(x, [r["estimate_ms"] for r in rs], "o--", color=color, alpha=0.6, label=f"{strategy}: estimate")
        bottom.plot(x, [r["rms_mv"] for r in rs], "o-", color=color, label=f"{strategy}: RMS")
        bottom.plot(x, [r["peak_mv"] for r in rs], "o:", color=color, label=f"{strategy}: peak")
    top.set_ylabel("Δ: upload start to switch (ms)"); top.grid(); top.legend()
    bottom.set_ylabel("|y - target| around the update (mV)"); bottom.grid(); bottom.legend()
    bottom.set_xlabel("main controller CPU share (%)")
    fig.tight_layout()
    fig.savefig(out / "summary.png")
    print(f"wrote {out / 'summary.csv'} and {out / 'summary.png'}")
