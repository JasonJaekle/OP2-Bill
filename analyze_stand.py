"""Analyze stand-up servo log to diagnose ankle positioning."""
import csv, sys

logfile = sys.argv[1] if len(sys.argv) > 1 else "logs/walk_20260717_080206.csv"

with open(logfile) as f:
    lines = [l for l in f if not l.startswith("#")]

reader = csv.DictReader(lines)
rows = list(reader)
print("Total samples:", len(rows))

joints = [
    "R_HIP_P", "L_HIP_P",
    "R_KNEE", "L_KNEE",
    "R_ANK_P", "L_ANK_P",
    "R_ANK_R", "L_ANK_R",
]

print("\n=== Servo positions at key points during stand-up ===")
indices = [0, len(rows)//4, len(rows)//2, 3*len(rows)//4, len(rows)-1]
header = "Sample  Time_ms  "
for j in joints:
    header += "%s_g/a  " % j
print(header)

for i in indices:
    r = rows[i]
    line = "%5d  %7s  " % (i, r["time_ms"])
    for j in joints:
        goal = int(r[j + "_goal"])
        pos = int(r[j + "_pos"])
        g_deg = (goal - 2048) * 0.088
        p_deg = (pos - 2048) * 0.088
        line += "%6.1f/%6.1f  " % (g_deg, p_deg)
    print(line)

print("\n=== Final standing position (degrees from center) ===")
last = rows[-1]
for j in joints:
    goal = int(last[j + "_goal"])
    pos = int(last[j + "_pos"])
    g_deg = (goal - 2048) * 0.088
    p_deg = (pos - 2048) * 0.088
    err = (pos - goal) * 0.088
    print("  %-8s  goal=%7.1f  actual=%7.1f  error=%6.1f" % (j, g_deg, p_deg, err))

print("\n=== Ankle pitch range during stand-up ===")
for j in ["R_ANK_P", "L_ANK_P"]:
    goals = [int(r[j + "_goal"]) for r in rows]
    actuals = [int(r[j + "_pos"]) for r in rows]
    g_min = (min(goals) - 2048) * 0.088
    g_max = (max(goals) - 2048) * 0.088
    a_min = (min(actuals) - 2048) * 0.088
    a_max = (max(actuals) - 2048) * 0.088
    print("  %-8s  goal range: %7.1f to %7.1f  actual range: %7.1f to %7.1f" % (j, g_min, g_max, a_min, a_max))
