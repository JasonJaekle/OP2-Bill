"""Analyze Bill walking log CSV."""
import csv
import statistics
import sys

LOG_FILE = r'c:\.vscode\VScode projects\Robotis mini\Bill\logs\walk_20260716_101123.csv'

data = []
headers = []
with open(LOG_FILE, 'r') as f:
    for line in f:
        if line.startswith('#'):
            continue
        if line.startswith('time_ms'):
            headers = line.strip().split(',')
            continue
        data.append(line.strip().split(','))

print(f'Total samples: {len(data)}')

# Filter walking samples only
walk = [r for r in data if r[1] == '1']
idle = [r for r in data if r[1] == '0']
print(f'Walking samples: {len(walk)} ({len(walk)/10:.1f}s)')
print(f'Idle samples: {len(idle)} ({len(idle)/10:.1f}s)')
print()

# Column indices
col = {h: i for i, h in enumerate(headers)}

# --- IMU Analysis ---
print('=== IMU During Walking ===')
gyro_fb = [int(r[col['gyro_fb']]) for r in walk]
gyro_rl = [int(r[col['gyro_rl']]) for r in walk]
accel_fb = [int(r[col['accel_fb']]) for r in walk]
accel_rl = [int(r[col['accel_rl']]) for r in walk]
print(f'  Gyro FB:  mean={statistics.mean(gyro_fb):.1f}  stdev={statistics.stdev(gyro_fb):.1f}  range=[{min(gyro_fb)}, {max(gyro_fb)}]')
print(f'  Gyro RL:  mean={statistics.mean(gyro_rl):.1f}  stdev={statistics.stdev(gyro_rl):.1f}  range=[{min(gyro_rl)}, {max(gyro_rl)}]')
print(f'  Accel FB: mean={statistics.mean(accel_fb):.1f}  stdev={statistics.stdev(accel_fb):.1f}  range=[{min(accel_fb)}, {max(accel_fb)}]')
print(f'  Accel RL: mean={statistics.mean(accel_rl):.1f}  stdev={statistics.stdev(accel_rl):.1f}  range=[{min(accel_rl)}, {max(accel_rl)}]')
print()

# --- IMU at Idle for comparison ---
print('=== IMU at Idle (baseline) ===')
if idle:
    gyro_fb_i = [int(r[col['gyro_fb']]) for r in idle]
    gyro_rl_i = [int(r[col['gyro_rl']]) for r in idle]
    accel_fb_i = [int(r[col['accel_fb']]) for r in idle]
    accel_rl_i = [int(r[col['accel_rl']]) for r in idle]
    print(f'  Gyro FB:  mean={statistics.mean(gyro_fb_i):.1f}  stdev={statistics.stdev(gyro_fb_i):.1f}')
    print(f'  Gyro RL:  mean={statistics.mean(gyro_rl_i):.1f}  stdev={statistics.stdev(gyro_rl_i):.1f}')
    print(f'  Accel FB: mean={statistics.mean(accel_fb_i):.1f}  stdev={statistics.stdev(accel_fb_i):.1f}')
    print(f'  Accel RL: mean={statistics.mean(accel_rl_i):.1f}  stdev={statistics.stdev(accel_rl_i):.1f}')
print()

# --- Position Error Analysis (goal vs present) ---
print('=== Servo Position Error During Walking (goal - present) ===')
leg_joints = ['R_HIP_Y', 'L_HIP_Y', 'R_HIP_R', 'L_HIP_R', 'R_HIP_P', 'L_HIP_P',
              'R_KNEE', 'L_KNEE', 'R_ANK_P', 'L_ANK_P', 'R_ANK_R', 'L_ANK_R']
print(f'  {"Joint":<10} {"MeanErr":>8} {"Stdev":>7} {"MaxAbs":>7}')
print(f'  {"-"*10} {"-"*8} {"-"*7} {"-"*7}')
for j in leg_joints:
    gc = col[f'{j}_goal']
    pc = col[f'{j}_pos']
    errors = [int(r[gc]) - int(r[pc]) for r in walk if int(r[pc]) != -1]
    if errors:
        me = statistics.mean(errors)
        sd = statistics.stdev(errors)
        mx = max(abs(e) for e in errors)
        print(f'  {j:<10} {me:>8.1f} {sd:>7.1f} {mx:>7}')
print()

# --- Load Analysis (effort) ---
print('=== Servo Load During Walking (magnitude 0-1023) ===')
print(f'  {"Joint":<10} {"Mean":>7} {"Max":>5} {"Stdev":>7}')
print(f'  {"-"*10} {"-"*7} {"-"*5} {"-"*7}')
total_load = []
for j in leg_joints:
    lc = col[f'{j}_load']
    loads_raw = [int(r[lc]) for r in walk if int(r[lc]) != -1]
    if loads_raw:
        # bit10 = direction, bits 0-9 = magnitude (0-1023)
        magnitudes = [l & 0x3FF for l in loads_raw]
        total_load.extend(magnitudes)
        m = statistics.mean(magnitudes)
        mx = max(magnitudes)
        sd = statistics.stdev(magnitudes)
        print(f'  {j:<10} {m:>7.1f} {mx:>5} {sd:>7.1f}')

print(f'\n  Total leg load mean: {statistics.mean(total_load):.1f}  max: {max(total_load)}')
print(f'  Load as % of max torque: {statistics.mean(total_load)/1023*100:.1f}%')
print()

# --- Voltage ---
voltages = [int(r[col['voltage']]) for r in walk if int(r[col['voltage']]) > 0]
if voltages:
    print('=== Voltage ===')
    print(f'  Mean: {statistics.mean(voltages)*0.1:.1f}V  Min: {min(voltages)*0.1:.1f}V  Max: {max(voltages)*0.1:.1f}V')
    print()

# --- Walking Phase Distribution ---
print('=== Walking Phase Distribution ===')
phases = [int(r[col['phase']]) for r in walk]
for p in range(4):
    count = phases.count(p)
    pct = count / len(walk) * 100
    print(f'  Phase {p}: {count} samples ({pct:.1f}%)')
print()

# --- Walk Command Amplitudes Used ---
print('=== Walk Commands Used ===')
x_amps = sorted(set(r[col['x_amp']] for r in walk))
y_amps = sorted(set(r[col['y_amp']] for r in walk))
a_amps = sorted(set(r[col['a_amp']] for r in walk))
print(f'  X amplitudes: {x_amps}')
print(f'  Y amplitudes: {y_amps}')
print(f'  A amplitudes: {a_amps}')
print()

# --- Position tracking quality (how well servos follow commands) ---
print('=== Position Tracking Quality (RMS error in servo units) ===')
rms_errors = {}
for j in leg_joints:
    gc = col[f'{j}_goal']
    pc = col[f'{j}_pos']
    errors = [int(r[gc]) - int(r[pc]) for r in walk if int(r[pc]) != -1]
    if errors:
        rms = (sum(e**2 for e in errors) / len(errors)) ** 0.5
        rms_errors[j] = rms

# Convert to degrees (MX-28: 4096 positions = 360 degrees, so 1 unit = 0.088 deg)
print(f'  {"Joint":<10} {"RMS(units)":>10} {"RMS(deg)":>9}')
print(f'  {"-"*10} {"-"*10} {"-"*9}')
for j, rms in sorted(rms_errors.items(), key=lambda x: -x[1]):
    deg = rms * 0.088
    print(f'  {j:<10} {rms:>10.1f} {deg:>9.2f}')

print()
print('=== Summary ===')
avg_rms_deg = statistics.mean(rms * 0.088 for rms in rms_errors.values())
print(f'  Average leg servo tracking error: {avg_rms_deg:.2f} degrees')
print(f'  Average leg load: {statistics.mean(total_load)/1023*100:.1f}% of max torque')
gyro_total_stdev = (statistics.stdev(gyro_fb)**2 + statistics.stdev(gyro_rl)**2)**0.5
print(f'  Gyro instability (combined stdev): {gyro_total_stdev:.1f}')
if idle:
    gyro_idle_stdev = (statistics.stdev(gyro_fb_i)**2 + statistics.stdev(gyro_rl_i)**2)**0.5
    print(f'  Gyro at idle (combined stdev): {gyro_idle_stdev:.1f}')
    print(f'  Walking adds {gyro_total_stdev - gyro_idle_stdev:.1f} instability vs idle')
