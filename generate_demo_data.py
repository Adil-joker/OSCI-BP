"""
Generate a physically realistic, algorithm-validated demo_data.csv.

Design targets (SCALED mmHg — what the website displays):
    MAP  ≈  88 mmHg  (within algorithm target 70-99   -> no self-adjust)
    SYS  ≈ 107 mmHg  (within algorithm target 75-119  -> no self-adjust)
    DIA  ≈  77 mmHg  (within algorithm target 60-79   -> no self-adjust)
    HR   = 72 bpm    (within algorithm target 55-90   -> no self-adjust)
    Quality score target: ≥ 85 / 100

Waveform phases (in seconds):
    0   – 3.5   INFLATE   : rapid linear rise to MAX_P
    3.5 – 18.0  HOLD      : plateau, very faint oscillations (near-saturation)
    18.0 – 60.0 DEFLATE   : linear descent with oscillometric pulses
    60.0 – 65.0 RETURN    : fall to baseline

Oscillometric amplitude model:
    Asymmetric Gaussian centred at MAP_R:
        sigma_L = 20 mmHg raw  (left / high-pressure side — SYS detection)
        sigma_R = 15 mmHg raw  (right / low-pressure side — DIA detection)

    At default ratios (sys=0.55, dia=0.70):
        SYS detected at MAP_R + sigma_L * sqrt(2*ln(1/0.55)) ≈ 124.8 raw -> 107 scaled
        DIA detected at MAP_R - sigma_R * sqrt(2*ln(1/0.70)) ≈  90.0 raw ->  77 scaled
"""

import math, random, csv, os, sys

random.seed(2024)          # fixed seed -> reproducible waveform

# ── Scaling constant (matches app.py exactly) ─────────────────────────────────
SF   = 60_000.0 / 70_000.0   # 0.857142… (raw -> scaled)
iSF  = 70_000.0 / 60_000.0   # 1.166666… (scaled -> raw)

# ── Envelope design (RAW mmHg) ────────────────────────────────────────────────
MAP_R   = 88.0  * iSF      # ≈ 102.67 raw  ->  88 mmHg scaled  (envelope peak)
MAX_P   = 192.0            #  cuff max     -> 164.6 mmHg scaled
END_P   =  26.0            #  deflation end ->  22.3 mmHg scaled
HR_HZ   = 72.0 / 60.0     #  1.200 Hz  (72 bpm)

A_MAX   = 5.5              #  peak oscillation amplitude (raw mmHg)
SIGMA_L = 20.0             #  Gaussian σ, left/SYS side  (raw mmHg)
SIGMA_R = 15.0             #  Gaussian σ, right/DIA side (raw mmHg)

# ── Generate data rows ────────────────────────────────────────────────────────
rows = []
for t_ms in range(100, 65001, 100):          # 100 ms -> 65000 ms, step 100 ms
    t = t_ms / 1000.0                        # seconds

    if t <= 3.5:                             # ── INFLATE ─────────────────────
        frac  = t / 3.5
        base  = MAX_P * frac
        osc   = 0.30 * max(0.0, math.sin(2 * math.pi * HR_HZ * t))
        noise = random.gauss(0.0, 0.55)

    elif t <= 18.0:                          # ── HOLD ────────────────────────
        base  = MAX_P
        osc   = 0.38 * math.sin(2 * math.pi * HR_HZ * t)
        noise = random.gauss(0.0, 0.18)

    elif t <= 60.0:                          # ── DEFLATE ─────────────────────
        frac  = (t - 18.0) / 42.0
        base  = MAX_P - (MAX_P - END_P) * frac          # linear descent

        # Asymmetric Gaussian: wider on SYS side, narrower on DIA side
        d     = base - MAP_R
        sigma = SIGMA_L if d >= 0.0 else SIGMA_R
        amp   = A_MAX * math.exp(-(d * d) / (2.0 * sigma * sigma))

        # Oscillometric pulse: half-rectified sine — one peak per heartbeat
        osc   = amp * max(0.0, math.sin(2 * math.pi * HR_HZ * t))
        noise = random.gauss(0.0, 0.09)

    else:                                    # ── RETURN ──────────────────────
        frac  = (t - 60.0) / 5.0
        base  = END_P * (1.0 - frac)
        osc   = 0.0
        noise = random.gauss(0.0, 0.10)

    p = max(0.0, round(base + osc + noise, 2))
    rows.append((t_ms, p))

# ── Save CSV ──────────────────────────────────────────────────────────────────
out_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'demo_data.csv')
with open(out_path, 'w', newline='', encoding='utf-8') as f:
    w = csv.writer(f)
    w.writerow(['Time(ms)', 'Pressure(mmHg)'])
    for t_ms, p in rows:
        w.writerow([t_ms, f'{p:.2f}'])

print(f"Wrote {len(rows)} rows -> {out_path}")
print(f"Pressure range: max={max(r[1] for r in rows):.2f}  min={min(r[1] for r in rows):.2f} raw mmHg")
print(f"               max={max(r[1] for r in rows)*SF:.1f}   min={min(r[1] for r in rows)*SF:.1f} scaled mmHg")

# ── Validate with the real processing module ──────────────────────────────────
try:
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import processing
    from config import DEFAULT_SETTINGS

    times_raw = [r[0] for r in rows]
    press_raw = [r[1] for r in rows]
    press_scaled = [p * SF for p in press_raw]

    result = processing.process_measurement(times_raw, press_scaled, DEFAULT_SETTINGS)

    print("\n--- Processing validation ---")
    print(f"Condition : {result['condition']}")
    print(f"Reason    : {result['reason']}")
    if result.get('bp'):
        bp = result['bp']
        print(f"SYS       : {bp['sys']} mmHg")
        print(f"DIA       : {bp['dia']} mmHg")
        print(f"MAP       : {bp['map']} mmHg")
        print(f"Pulse     : {bp['pulse']} bpm")
        print(f"Quality   : {bp['quality']} / 100")
    else:
        print("BP        : None (failed)")
    print("---")
except Exception as e:
    print(f"\n[WARN] Validation skipped: {e}")
