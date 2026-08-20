"""Compare baseline vs optimized walking logs."""
import statistics

def parse_log(path):
    data = []
    params = []
    headers = []
    with open(path, 'r') as f:
        for line in f:
            if line.startswith('#'):
                params.append(line.strip())
                continue
            if line.startswith('time_ms'):
                headers = line.strip().split(',')
                continue
            data.append(line.strip().split(','))
    col = {h: i for i, h in enumerate(headers)}
    walk = [r for r in data if r[1] == '1']
    idle = [r for r in data if r[1] == '0']
    return data, walk, idle, col, params

def analyze(walk, col, label):
    print(f'\n{"="*60}')
    print(f'  {label}')
    print(f'{"="*60}')
    print(f'  Walking samples: {len(walk)} ({len(walk)/10:.1f}s)')

    leg_joints = ['R_HIP_Y', 'L_HIP_Y', 'R_HIP_R', 'L_HIP_R', 'R_HIP_P', 'L_HIP_P',
                  'R_KNEE', 'L_KNEE', 'R_ANK_P', 'L_ANK_P', 'R_ANK_R', 'L_ANK_R']

    # IMU
    gyro_fb = [int(r[col['gyro_fb']]) for r in walk]
    gyro_rl = [int(r[col['gyro_rl']]) for r in walk]
    accel_fb = [int(r[col['accel_fb']]) for r in walk]
    accel_rl = [int(r[col['accel_rl']]) for r in walk]
    gyro_combined = (statistics.stdev(gyro_fb)**2 + statistics.stdev(gyro_rl)**2)**0.5

    print(f'\n  --- IMU Stability ---')
    print(f'  Gyro FB:  stdev={statistics.stdev(gyro_fb):.1f}  range=[{min(gyro_fb)}, {max(gyro_fb)}]')
    print(f'  Gyro RL:  stdev={statistics.stdev(gyro_rl):.1f}  range=[{min(gyro_rl)}, {max(gyro_rl)}]')
    print(f'  Gyro combined stdev: {gyro_combined:.1f}')
    print(f'  Accel FB: stdev={statistics.stdev(accel_fb):.1f}')
    print(f'  Accel RL: stdev={statistics.stdev(accel_rl):.1f}')

    # Position tracking
    print(f'\n  --- Position Tracking (RMS error in degrees) ---')
    rms_errors = {}
    for j in leg_joints:
        gc = col[f'{j}_goal']
        pc = col[f'{j}_pos']
        errors = [int(r[gc]) - int(r[pc]) for r in walk if int(r[pc]) != -1]
        if errors:
            rms = (sum(e**2 for e in errors) / len(errors)) ** 0.5
            rms_errors[j] = rms * 0.088  # convert to degrees
    avg_rms = statistics.mean(rms_errors.values())
    print(f'  {"Joint":<10} {"RMS(deg)":>9}')
    print(f'  {"-"*10} {"-"*9}')
    for j in leg_joints:
        if j in rms_errors:
            print(f'  {j:<10} {rms_errors[j]:>9.2f}')
    print(f'  {"AVERAGE":<10} {avg_rms:>9.2f}')

    # Load analysis
    print(f'\n  --- Servo Load (% of max torque) ---')
    total_load = []
    load_by_joint = {}
    for j in leg_joints:
        lc = col[f'{j}_load']
        loads_raw = [int(r[lc]) for r in walk if int(r[lc]) != -1]
        if loads_raw:
            magnitudes = [l & 0x3FF for l in loads_raw]
            total_load.extend(magnitudes)
            load_by_joint[j] = (statistics.mean(magnitudes), max(magnitudes))
    print(f'  {"Joint":<10} {"Mean%":>6} {"Peak%":>6}')
    print(f'  {"-"*10} {"-"*6} {"-"*6}')
    for j in leg_joints:
        if j in load_by_joint:
            m, mx = load_by_joint[j]
            print(f'  {j:<10} {m/1023*100:>6.1f} {mx/1023*100:>6.1f}')
    avg_load = statistics.mean(total_load) / 1023 * 100
    max_load = max(total_load) / 1023 * 100
    print(f'  {"AVERAGE":<10} {avg_load:>6.1f} {max_load:>6.1f}')

    # Symmetry (left vs right load difference)
    print(f'\n  --- Left/Right Symmetry (load difference %) ---')
    pairs = [('R_HIP_Y','L_HIP_Y'), ('R_HIP_R','L_HIP_R'), ('R_HIP_P','L_HIP_P'),
             ('R_KNEE','L_KNEE'), ('R_ANK_P','L_ANK_P'), ('R_ANK_R','L_ANK_R')]
    sym_diffs = []
    for rj, lj in pairs:
        if rj in load_by_joint and lj in load_by_joint:
            rm, _ = load_by_joint[rj]
            lm, _ = load_by_joint[lj]
            diff = abs(rm - lm) / max(rm, lm) * 100 if max(rm, lm) > 0 else 0
            sym_diffs.append(diff)
            name = rj.replace('R_', '')
            print(f'  {name:<8} R={rm/1023*100:.1f}%  L={lm/1023*100:.1f}%  diff={diff:.1f}%')
    print(f'  Avg asymmetry: {statistics.mean(sym_diffs):.1f}%')

    # Voltage
    voltages = [int(r[col['voltage']]) for r in walk if int(r[col['voltage']]) > 0]
    if voltages:
        print(f'\n  --- Voltage ---')
        print(f'  Mean: {statistics.mean(voltages)*0.1:.1f}V  Min: {min(voltages)*0.1:.1f}V')

    return {
        'gyro_combined': gyro_combined,
        'avg_rms_deg': avg_rms,
        'avg_load_pct': avg_load,
        'max_load_pct': max_load,
        'avg_asymmetry': statistics.mean(sym_diffs),
        'knee_rms': (rms_errors.get('R_KNEE', 0) + rms_errors.get('L_KNEE', 0)) / 2,
    }


# --- Main ---
LOG_BASE = r'c:\.vscode\VScode projects\Robotis mini\Bill\logs\walk_20260716_101123.csv'
LOG_OPT  = r'c:\.vscode\VScode projects\Robotis mini\Bill\logs\walk_20260716_102703.csv'

_, walk_b, _, col_b, params_b = parse_log(LOG_BASE)
_, walk_o, _, col_o, params_o = parse_log(LOG_OPT)

stats_b = analyze(walk_b, col_b, "BASELINE (period=600, foot=40, swing=20)")
stats_o = analyze(walk_o, col_o, "OPTIMIZED (period=550, foot=30, swing=18)")

# --- Comparison Summary ---
print(f'\n{"="*60}')
print(f'  COMPARISON SUMMARY')
print(f'{"="*60}')
print(f'  {"Metric":<25} {"Baseline":>10} {"Optimized":>10} {"Change":>10}')
print(f'  {"-"*25} {"-"*10} {"-"*10} {"-"*10}')

def fmt_change(old, new, lower_is_better=True):
    diff = new - old
    pct = diff / old * 100 if old != 0 else 0
    arrow = "better" if (diff < 0) == lower_is_better else "worse"
    return f'{pct:+.1f}% {arrow}'

metrics = [
    ('Gyro instability', 'gyro_combined', True),
    ('Avg tracking err (deg)', 'avg_rms_deg', True),
    ('Knee tracking err (deg)', 'knee_rms', True),
    ('Avg load (%)', 'avg_load_pct', True),
    ('Peak load (%)', 'max_load_pct', True),
    ('L/R asymmetry (%)', 'avg_asymmetry', True),
]
for label, key, lower_better in metrics:
    b = stats_b[key]
    o = stats_o[key]
    change = fmt_change(b, o, lower_better)
    print(f'  {label:<25} {b:>10.2f} {o:>10.2f} {change:>10}')
