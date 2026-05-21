"""
demo.py
Loads demo data from a CSV file (same format as website export).
The file should be named 'demo_data.csv' and placed in the same folder.
If not found, generates synthetic data in the old (unscaled) format,
simulating what the Arduino would send.
"""

import numpy as np
import os

# Same scaling factor used in app.py – only used internally to convert settings
SCALE_FACTOR = 60000.0 / 70000.0   # ≈0.857142857

def load_demo_data(settings):
    """
    Load pressure data from demo_data.csv.
    Returns (times_ms, pressures_mmhg) as numpy arrays.
    The data is expected to be in the original Arduino scale (unscaled).
    """
    filename = "demo_data.csv"
    if not os.path.exists(filename):
        print(f"[DEMO] Warning: {filename} not found. Using generated data instead.")
        return generate_fallback_data(settings)

    try:
        times = []
        pressures = []
        with open(filename, 'r', encoding='utf-8') as f:
            lines = f.readlines()

        # Find the line containing "Time(ms)"
        start_idx = None
        for i, line in enumerate(lines):
            if "Time(ms)" in line:
                start_idx = i + 1
                break

        if start_idx is None:
            print("[DEMO] Could not find Time(ms) header in CSV")
            return generate_fallback_data(settings)

        for line in lines[start_idx:]:
            line = line.strip()
            if not line:
                continue
            parts = line.split(",")
            if len(parts) == 2:
                try:
                    t = float(parts[0].strip())
                    p = float(parts[1].strip())
                    times.append(t)
                    pressures.append(p)          # raw (unscaled) – do NOT multiply
                except ValueError:
                    continue

        if len(times) < 30:
            print(f"[DEMO] Only {len(times)} data points, using fallback")
            return generate_fallback_data(settings)

        print(f"[DEMO] Loaded {len(times)} points from {filename}")
        return np.array(times), np.array(pressures)

    except Exception as e:
        print(f"[DEMO] Error loading CSV: {e}")
        return generate_fallback_data(settings)


def generate_fallback_data(settings):
    """
    Generate synthetic data in the old (unscaled) scale – the same format
    as the Arduino sends. Uses the original formulas without SCALE_FACTOR.
    """
    fs = 10.0
    start_s = settings["graph_start_s"]
    duration = 65.0 - start_s
    if duration <= 0:
        return np.array([]), np.array([])

    n_points = int(duration * fs)
    t = np.linspace(start_s, 65.0, n_points, endpoint=False)
    t_ms = t * 1000.0

    # Generate data in the old scale (what the Arduino would send)
    # Cuff pressure: exponential decay from ~180 down to ~50 (old scale)
    p0 = 180
    p1 = 50
    tau = 20
    p_start = 180
    pressure = p1 + (p_start - p1) * np.exp(-(t - start_s) / tau)

    # Oscillations: envelope centered around 100 mmHg (old scale)
    env_amp = 5 * np.exp(-((t - (start_s + 10)) / 8) ** 2)
    heartbeat_freq = 1.2
    oscillations = env_amp * np.sin(2 * np.pi * heartbeat_freq * t)

    # Sensor return level in old scale (settings are in corrected scale, so convert back)
    ret_level_corrected = settings["sensor_return_level"]   # e.g., 120
    ret_level_old = ret_level_corrected / SCALE_FACTOR       # ≈140

    sensor_return_idx = np.searchsorted(pressure, ret_level_old, side='right')
    if sensor_return_idx == len(pressure) or pressure[sensor_return_idx] > ret_level_old:
        sensor_return_idx = np.searchsorted(t, start_s + 4)

    oscillations[:sensor_return_idx] = 0
    pressure_with_osc = pressure + oscillations

    return t_ms, pressure_with_osc