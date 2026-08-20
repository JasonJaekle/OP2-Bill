"""Check ankle servo load and torque behavior during stand-up."""
import csv

with open("logs/walk_20260717_080206.csv") as f:
    lines = [l for l in f if not l.startswith("#")]

reader = csv.DictReader(lines)
rows = list(reader)

joints = ["R_ANK_P", "L_ANK_P", "R_ANK_R", "L_ANK_R", "R_KNEE", "L_KNEE"]

print("=== Servo LOAD during stand-up (0=no effort, 1023=max) ===")
print("  Load bit 10 = direction (0=CCW, 1=CW), bits 0-9 = magnitude")
print()

indices = [0, len(rows)//4, len(rows)//2, len(rows)-1]
labels = ["sitting", "mid-rise", "mid-stand", "final"]

for i, label in zip(indices, labels):
    r = rows[i]
    print(f"  [{label}] sample {i}, time={r['time_ms']}ms")
    for j in joints:
        goal = int(r[j + "_goal"])
        pos = int(r[j + "_pos"])
        load_raw = int(r[j + "_load"])
        speed = int(r[j + "_speed"])
        g_deg = (goal - 2048) * 0.088
        p_deg = (pos - 2048) * 0.088
        err = (pos - goal) * 0.088
        # MX-28 load: bit 10 = direction, bits 0-9 = magnitude
        load_mag = load_raw & 0x3FF
        load_dir = "CW" if load_raw & 0x400 else "CCW"
        print(f"    {j:>8}: goal={g_deg:>7.1f} pos={p_deg:>7.1f} err={err:>6.1f}  load={load_mag:>4} ({load_dir})  speed={speed}")
    print()
