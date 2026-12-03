import matplotlib.pyplot as plt
import csv, sys
name = sys.argv[1] if len(sys.argv) > 1 else "out"
rows = list(csv.DictReader(open(name + ".csv")))
col = lambda n: [float(r[n]) for r in rows]
t = col("t")
fig, (top, mid, bottom) = plt.subplots(3, 1, sharex=True, figsize=(9, 7.5))
top.plot(t, col("y"), label="y (node 2)")
top.plot(t, col("x1"), alpha=0.5, label="x1 (node 1)")
top.plot(t, col("target"), "--", color="black", label="setpoint")
top.set_ylabel("volts"); top.legend(loc="upper left"); top.grid()
mid.plot(t, col("u"), color="tab:green", label="u (duty cycle)")
mid.legend(loc="upper left"); mid.grid()
bottom.plot(t, col("d"), ":", color="tab:red", label="real disturbance (V)")
bottom.plot(t, col("d_hat"), color="tab:purple", label="estimated disturbance (V)")
bottom.set_xlabel("time (s)"); bottom.legend(loc="upper left"); bottom.grid()
fig.tight_layout(); fig.savefig(name + ".png"); print("wrote " + name + ".png")
