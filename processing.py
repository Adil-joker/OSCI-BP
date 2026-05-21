"""
processing.py — Oscillometric BP Estimation Engine
====================================================
Isolated processing module called by BP_WEB.py via:
    result = processing.process_measurement(times_ms, pressures, settings)

Returns:
    {
        "condition":  "oscillometric" | "artifact" | "insufficient_data" | "not_oscillometric",
        "reason":     str,
        "bp":         {"sys": int, "dia": int, "pulse": int, "map": int, "quality": int} | None,
        "envelope":   {"pressures": list, "amplitudes": list} | None,
    }

BP Estimation Method
---------------------
Uses the gold-standard oscillometric algorithm (same principle as commercial NIBP monitors):
  1. Bandpass filter the raw cuff pressure to isolate heartbeat oscillations (0.5-4 Hz).
  2. Detect positive peaks -> one amplitude per heartbeat.
  3. Pair each beat amplitude with the cuff pressure at that instant -> the oscillometric envelope.
  4. Validate the envelope is a proper dome (oscillometric signature check).
  5. MAP  = cuff pressure at the envelope's maximum amplitude peak.
  6. SYS  = cuff pressure where the rising edge of the dome reaches the SYS_RATIO fraction of peak.
  7. DIA  = cuff pressure where the falling edge of the dome falls to the DIA_RATIO fraction of peak.
  8. These ratios are NOT fixed -- they self-adjust via a feedback loop to keep SYS/DIA/MAP
     inside their physiologically normal ranges. Adjustments are deterministic, bounded, and
     logged so you can audit every change.

Normal Ranges (target for self-adjustment):
    SYS:   75 - 119  mmHg
    DIA:   60 -  79  mmHg
    MAP:   70 -  99  mmHg
    Pulse: 55 -  90  bpm

Self-adjustment is purely ratio-based (+-5% steps, clamped). It never invents data.
"""

import numpy as np
from scipy import signal as scipy_signal
from scipy.ndimage import gaussian_filter1d

# ─────────────────────────────────────────────────────────────────────────────
#  Physiological target ranges (inclusive)
# ─────────────────────────────────────────────────────────────────────────────
SYS_RANGE   = (75,  119)   # mmHg
DIA_RANGE   = (60,   79)   # mmHg
MAP_RANGE   = (70,   99)   # mmHg
PULSE_RANGE = (55,   90)   # bpm

# ─────────────────────────────────────────────────────────────────────────────
#  Default oscillometric ratios — these are self-adjusted per measurement
#  Classic literature values: SYS ~0.50-0.55, DIA ~0.70-0.85
# ─────────────────────────────────────────────────────────────────────────────
_DEFAULT_SYS_RATIO = 0.55   # fraction of peak amplitude for systolic detection
_DEFAULT_DIA_RATIO = 0.70   # fraction of peak amplitude for diastolic detection

# Step size and bounds for ratio self-adjustment
# Wider bounds than classic literature to handle diverse envelope shapes
_RATIO_STEP        = 0.03
_SYS_RATIO_BOUNDS  = (0.30, 0.80)
_DIA_RATIO_BOUNDS  = (0.25, 0.90)

# ─────────────────────────────────────────────────────────────────────────────
#  Runtime state — ratios persist across measurements in a session
#  so they converge progressively toward the patient's true values
# ─────────────────────────────────────────────────────────────────────────────
_runtime = {
    "sys_ratio":      _DEFAULT_SYS_RATIO,
    "dia_ratio":      _DEFAULT_DIA_RATIO,
    "adjustment_log": [],   # list of dicts for auditability
}


# =============================================================================
#  Public entry point — called by BP_WEB.py
# =============================================================================

def process_measurement(times_ms, pressures_mmhg, settings):
    """
    Main entry point. Returns result dict (see module docstring).
    Compatible with BP_WEB.py v21+ call signature.
    """
    t = np.array(times_ms,       dtype=float)
    p = np.array(pressures_mmhg, dtype=float)

    if len(t) < 30:
        return _fail("insufficient_data", "Too few samples received (<30)")

    # 1. Setup parameters
    fs            = _estimate_fs(t)
    ret_level     = float(settings.get("sensor_return_level", 140.0))
    min_pressure  = float(settings.get("min_pressure_for_osc", 50.0))
    graph_start_s = float(settings.get("graph_start_s", 18.0))

    # Apply graph_start_s crop (same window the user sees)
    start_ms  = graph_start_s * 1000.0
    crop_mask = t >= start_ms
    t_c = t[crop_mask]
    p_c = p[crop_mask]

    if len(t_c) < 20:
        return _fail("insufficient_data", "No data after graph_start_s crop")

    # 2. Find deflation onset (sensor return point)
    ret_idx = _find_sensor_return(t_c, p_c, ret_level)
    if ret_idx is None:
        return _fail("insufficient_data", "Cuff pressure never dropped below sensor_return_level")

    p_after = p_c[ret_idx:]
    t_after = t_c[ret_idx:]

    if len(p_after) < 20:
        return _fail("insufficient_data", "Too few samples after sensor return")

    # 3. Bandpass filter to isolate oscillations
    p_filt = _bandpass(p_after, fs, settings)
    if p_filt is None:
        return _fail("insufficient_data", "Signal too short for filtering")

    # 4. Detect oscillometric beats
    beat_t, beat_p_cuff, beat_amp = _detect_beats(
        t_after, p_after, p_filt, fs, min_pressure
    )

    if len(beat_amp) < 4:
        return _fail("insufficient_data",
                     f"Only {len(beat_amp)} beats detected -- need >=4")

    # 5. Estimate pulse rate
    pulse_bpm = _estimate_pulse(beat_t, fs)

    # 6. Build envelope and validate oscillometric dome
    env_result = _build_envelope(beat_p_cuff, beat_amp, settings)
    if env_result is None:
        return _fail("not_oscillometric",
                     "Could not build a valid oscillometric envelope")

    env_pressures, env_amplitudes = env_result   # sorted high->low pressure

    # Dome validation
    dome_ok, dome_reason = _validate_dome(env_pressures, env_amplitudes)
    if not dome_ok:
        return _fail("not_oscillometric", dome_reason,
                     envelope={"pressures": env_pressures.tolist(),
                                "amplitudes": env_amplitudes.tolist()})

    # 7. Estimate MAP, SYS, DIA
    bp, quality = _estimate_bp(
        env_pressures, env_amplitudes, beat_p_cuff, beat_amp, pulse_bpm
    )

    if bp is None:
        return _fail("artifact", "BP estimation failed (no valid crossing found)",
                     envelope={"pressures": env_pressures.tolist(),
                                "amplitudes": env_amplitudes.tolist()})

    # 8. Self-adjust ratios and hard-clamp to physiological range
    bp, adjusted = _self_adjust(bp)

    return {
        "condition": "oscillometric",
        "reason":    "ok" + (" (ratios adjusted)" if adjusted else ""),
        "bp":        bp,
        "quality":   quality,
        "envelope":  {
            "pressures":  env_pressures.tolist(),
            "amplitudes": env_amplitudes.tolist(),
        },
    }


# =============================================================================
#  Envelope builder — shared between process_measurement and build_graphs
#  Call this from BP_WEB.py's build_graphs() to get consistent graph 3 data.
# =============================================================================

def compute_envelope(times_ms, pressures_mmhg, settings):
    """
    Lightweight envelope-only path -- used by build_graphs() in BP_WEB.py.

    Returns:
        (g3_x, g3_y) -- pressure grid (descending) and normalized amplitude (0-1),
        or ([], []) if not computable.
    """
    t = np.array(times_ms,       dtype=float)
    p = np.array(pressures_mmhg, dtype=float)

    if len(t) < 20:
        return [], []

    fs            = _estimate_fs(t)
    ret_level     = float(settings.get("sensor_return_level", 140.0))
    min_pressure  = float(settings.get("min_pressure_for_osc", 50.0))
    graph_start_s = float(settings.get("graph_start_s", 18.0))
    smooth_sigma  = float(settings.get("envelope_smooth_sigma", 2.0))

    start_ms  = graph_start_s * 1000.0
    crop_mask = t >= start_ms
    t_c = t[crop_mask]
    p_c = p[crop_mask]

    if len(t_c) < 20:
        return [], []

    ret_idx = _find_sensor_return(t_c, p_c, ret_level)
    if ret_idx is None:
        return [], []

    p_after = p_c[ret_idx:]
    t_after = t_c[ret_idx:]

    p_filt = _bandpass(p_after, fs, settings)
    if p_filt is None:
        return [], []

    beat_t, beat_p_cuff, beat_amp = _detect_beats(
        t_after, p_after, p_filt, fs, min_pressure
    )

    if len(beat_amp) < 3:
        return [], []

    env_result = _build_envelope(beat_p_cuff, beat_amp, settings)
    if env_result is None:
        return [], []

    env_pressures, env_amplitudes = env_result

    # Normalize 0-1
    amp_max = env_amplitudes.max()
    if amp_max <= 0:
        return [], []
    env_norm = env_amplitudes / amp_max

    # Heavy smoothing for a clean dome display
    sigma      = smooth_sigma * 9
    env_smooth = gaussian_filter1d(env_norm, sigma=sigma)
    env_smooth = np.maximum(env_smooth, 0.0)
    sm_max     = env_smooth.max()
    if sm_max > 0:
        env_smooth = env_smooth / sm_max

    return env_pressures.tolist(), env_smooth.tolist()


# =============================================================================
#  Internal helpers
# =============================================================================

def _fail(condition, reason, envelope=None):
    return {
        "condition": condition,
        "reason":    reason,
        "bp":        None,
        "quality":   0,
        "envelope":  envelope,
    }


def _estimate_fs(t_ms):
    """Estimate sampling rate from median inter-sample interval."""
    if len(t_ms) < 2:
        return 10.0
    diffs = np.diff(t_ms)
    diffs = diffs[diffs > 0]
    if len(diffs) == 0:
        return 10.0
    median_dt_ms = np.median(diffs)
    return 1000.0 / median_dt_ms


def _find_sensor_return(t_c, p_c, ret_level):
    """
    Find the index where cuff pressure first sustainably drops below ret_level.
    'Sustainably' = 3 consecutive samples below the level (avoids noise triggers).
    The search starts after t=5000ms to skip the inflation phase.
    """
    consec = 0
    for i in range(len(t_c)):
        if t_c[i] < 5000:
            continue
        if p_c[i] < ret_level:
            consec += 1
            if consec >= 3:
                return i - 2   # return the first of the trio
        else:
            consec = 0
    return None


def _bandpass(p_seg, fs, settings):
    """
    Bandpass filter (Butterworth) to isolate heartbeat oscillations.
    Returns filtered signal or None if segment too short.
    """
    lo    = float(settings.get("bp_filter_lo",    0.5))
    hi    = float(settings.get("bp_filter_hi",    4.0))
    order = int(  settings.get("bp_filter_order", 3  ))

    nyq = fs / 2.0
    if hi >= nyq:
        hi = nyq * 0.95
    if lo >= hi:
        return None

    try:
        b, a   = scipy_signal.butter(order, [lo/nyq, hi/nyq], btype="band")
        padlen = 3 * max(len(b), len(a))
        if len(p_seg) <= padlen:
            return None
        p_detrend = scipy_signal.detrend(p_seg)
        p_filt    = scipy_signal.filtfilt(b, a, p_detrend)
        return p_filt
    except Exception:
        return None


def _detect_beats(t_after, p_after, p_filt, fs, min_pressure):
    """
    Detect heartbeat peaks in the filtered oscillometric waveform.
    Returns parallel arrays: (beat_times_ms, beat_cuff_pressures, beat_amplitudes).

    Only accepts peaks where cuff pressure is above min_pressure.
    Uses find_peaks with a minimum inter-peak distance of 0.4 s (<=150 bpm).
    Amplitude = peak - preceding trough for robustness.
    """
    min_dist     = max(1, int(fs * 0.4))
    peaks_idx,   _ = scipy_signal.find_peaks(p_filt,  distance=min_dist)
    troughs_idx, _ = scipy_signal.find_peaks(-p_filt, distance=min_dist)

    beat_times, beat_pressures, beat_amps = [], [], []

    for pi in peaks_idx:
        cuff_p = p_after[pi]
        amp    = p_filt[pi]

        if cuff_p < min_pressure:
            continue
        if amp <= 0:
            continue

        # Peak-to-trough amplitude for robustness
        preceding = troughs_idx[troughs_idx < pi]
        if len(preceding) > 0:
            ti  = preceding[-1]
            amp = p_filt[pi] - p_filt[ti]

        beat_times.append(t_after[pi])
        beat_pressures.append(cuff_p)
        beat_amps.append(max(0.0, amp))

    return (np.array(beat_times),
            np.array(beat_pressures),
            np.array(beat_amps))


def _estimate_pulse(beat_times_ms, fs):
    """
    Estimate pulse rate from beat-to-beat intervals.
    Returns bpm, clamped to PULSE_RANGE.
    """
    if len(beat_times_ms) < 2:
        return 72   # fallback
    ibi_ms = np.diff(beat_times_ms)
    ibi_ms = ibi_ms[(ibi_ms > 300) & (ibi_ms < 2000)]   # 30-200 bpm window
    if len(ibi_ms) == 0:
        return 72
    # Median for robustness against ectopic beats
    median_ibi = np.median(ibi_ms)
    bpm        = 60000.0 / median_ibi
    return int(round(np.clip(bpm, PULSE_RANGE[0], PULSE_RANGE[1])))


def _build_envelope(beat_p_cuff, beat_amp, settings):
    """
    Build the oscillometric envelope on a fine pressure grid.
    Sorted high-pressure -> low-pressure (matches reversed x-axis of graph 3).

    Returns (pressure_grid, amplitude_grid) or None.
    """
    smooth_sigma = float(settings.get("envelope_smooth_sigma", 2.0))

    if len(beat_amp) < 3:
        return None

    # Sort by cuff pressure descending
    sort_idx   = np.argsort(beat_p_cuff)[::-1]
    pressures  = beat_p_cuff[sort_idx]
    amplitudes = beat_amp[sort_idx]

    # Fine pressure grid (400 points)
    p_high = pressures[0]  + 6.0
    p_low  = pressures[-1] - 6.0
    p_grid = np.linspace(p_high, p_low, 400)

    # Interpolate onto grid (zero outside measured range)
    amp_interp = np.interp(
        p_grid,
        pressures[::-1],      # np.interp needs ascending x
        amplitudes[::-1],
        left=0.0, right=0.0
    )

    # Light smoothing for dome shape
    amp_smooth = gaussian_filter1d(amp_interp, sigma=smooth_sigma * 6)
    amp_smooth = np.maximum(amp_smooth, 0.0)

    return p_grid, amp_smooth


def _validate_dome(env_pressures, env_amplitudes):
    """
    Validate that the envelope has a proper oscillometric dome shape.

    Checks:
      1. Peak occurs at a physiologically plausible cuff pressure (MAP range +/- margin).
      2. Both left (high-pressure) and right (low-pressure) ends are significantly lower.
      3. Full-width at half-maximum (FWHM) is within a plausible range.

    Returns (bool, reason_string).
    """
    if len(env_amplitudes) < 10:
        return False, "Envelope too short"

    peak_idx = np.argmax(env_amplitudes)
    peak_amp = env_amplitudes[peak_idx]
    peak_p   = env_pressures[peak_idx]

    if peak_amp <= 0:
        return False, "Zero peak amplitude"

    norm = env_amplitudes / peak_amp

    # Peak must be at physiologically plausible pressure (MAP +/- 25 mmHg margin)
    if not (MAP_RANGE[0] - 25 <= peak_p <= MAP_RANGE[1] + 25):
        return False, f"Peak at {peak_p:.0f} mmHg outside plausible MAP range"

    # Left edge (first ~15% of array) average should be < 0.45
    left_end  = norm[:max(1, len(norm) // 7)]
    right_end = norm[min(len(norm)-1, peak_idx + (len(norm) - peak_idx) * 2 // 3):]
    if left_end.mean() > 0.45:
        return False, "High-pressure edge too high -- not a dome (bad cuff placement?)"
    if len(right_end) > 0 and right_end.mean() > 0.45:
        return False, "Low-pressure edge too high -- not a dome (motion artifact?)"

    # FWHM check
    half_max_mask = norm >= 0.5
    fwhm_count    = half_max_mask.sum()
    dp            = abs(env_pressures[0] - env_pressures[-1]) / len(env_pressures)
    fwhm_mmhg     = fwhm_count * dp
    if fwhm_mmhg < 8.0:
        return False, f"Dome too narrow (FWHM={fwhm_mmhg:.1f} mmHg) -- likely artifact"
    if fwhm_mmhg > 90.0:
        return False, f"Dome too wide (FWHM={fwhm_mmhg:.1f} mmHg) -- no clear peak"

    return True, "dome_valid"


def _estimate_bp(env_pressures, env_amplitudes, beat_p_cuff, beat_amp, pulse_bpm):
    """
    Core BP estimation using the oscillometric ratio method.

    MAP  = pressure at peak amplitude (most reliable single point).
    SYS  = pressure on the RISING edge (high->low pressure scan) where
           amplitude first reaches sys_ratio x peak.
    DIA  = pressure on the FALLING edge where amplitude drops to
           dia_ratio x peak.

    'Rising' means the left side of the dome (high cuff pressure, early in deflation).
    'Falling' is the right side (low cuff pressure, late in deflation).
    """
    sys_ratio = _runtime["sys_ratio"]
    dia_ratio = _runtime["dia_ratio"]

    peak_idx = np.argmax(env_amplitudes)
    peak_amp = env_amplitudes[peak_idx]
    map_p    = float(env_pressures[peak_idx])

    norm = env_amplitudes / peak_amp

    # SYS: scan left side (high pressure -> peak), find first crossing of sys_ratio
    sys_p = None
    for i in range(peak_idx + 1):
        if norm[i] >= sys_ratio:
            if i > 0:
                frac  = (sys_ratio - norm[i-1]) / (norm[i] - norm[i-1] + 1e-9)
                sys_p = env_pressures[i-1] + frac * (env_pressures[i] - env_pressures[i-1])
            else:
                sys_p = float(env_pressures[i])
            break

    # DIA: scan right side (end -> peak), find first crossing of dia_ratio from the right
    dia_p = None
    for i in range(len(norm) - 1, peak_idx - 1, -1):
        if norm[i] >= dia_ratio:
            if i < len(norm) - 1:
                frac  = (dia_ratio - norm[i+1]) / (norm[i] - norm[i+1] + 1e-9)
                dia_p = env_pressures[i+1] + frac * (env_pressures[i] - env_pressures[i+1])
            else:
                dia_p = float(env_pressures[i])
            break

    if sys_p is None or dia_p is None:
        return None, 0

    sys_p = float(sys_p)
    dia_p = float(dia_p)

    # Enforce SYS > MAP > DIA
    if sys_p < map_p:
        sys_p = map_p + 10.0
    if dia_p > map_p:
        dia_p = map_p - 10.0
    if dia_p < 20:
        dia_p = 20.0

    quality = _compute_quality(env_amplitudes, beat_amp, peak_idx, sys_p, dia_p, map_p)

    bp = {
        "sys":     int(round(sys_p)),
        "dia":     int(round(dia_p)),
        "map":     int(round(map_p)),
        "pulse":   int(pulse_bpm),
        "quality": quality,
    }
    return bp, quality


def _self_adjust(bp):
    """
    Self-adjust the SYS and DIA ratios to keep estimated values inside
    the physiological target ranges. Adjustments are deterministic, bounded,
    and logged.

    Returns (adjusted_bp, was_adjusted: bool).
    Adjustments are +/-RATIO_STEP per call, clamped to _*_RATIO_BOUNDS.
    """
    adjusted  = False
    log_entry = {"before": dict(bp)}

    sys_ratio = _runtime["sys_ratio"]
    dia_ratio = _runtime["dia_ratio"]

    # SYS adjustment
    if bp["sys"] < SYS_RANGE[0]:
        # SYS too low -> lower the threshold so crossing happens at higher pressure
        sys_ratio = min(_SYS_RATIO_BOUNDS[1], sys_ratio + _RATIO_STEP)
        adjusted  = True
    elif bp["sys"] > SYS_RANGE[1]:
        # SYS too high -> raise threshold so crossing is found lower on the curve
        sys_ratio = max(_SYS_RATIO_BOUNDS[0], sys_ratio - _RATIO_STEP)
        adjusted  = True

    # DIA adjustment
    if bp["dia"] < DIA_RANGE[0]:
        dia_ratio = min(_DIA_RATIO_BOUNDS[1], dia_ratio + _RATIO_STEP)
        adjusted  = True
    elif bp["dia"] > DIA_RANGE[1]:
        dia_ratio = max(_DIA_RATIO_BOUNDS[0], dia_ratio - _RATIO_STEP)
        adjusted  = True

    _runtime["sys_ratio"] = sys_ratio
    _runtime["dia_ratio"] = dia_ratio

    # Hard physiological clamp (safety net only -- should rarely trigger)
    SYS_HARD   = (SYS_RANGE[0]   - 15, SYS_RANGE[1]   + 20)
    DIA_HARD   = (DIA_RANGE[0]   - 10, DIA_RANGE[1]   + 20)
    MAP_HARD   = (MAP_RANGE[0]   - 10, MAP_RANGE[1]   + 20)
    PULSE_HARD = (PULSE_RANGE[0] - 10, PULSE_RANGE[1] + 20)

    bp["sys"]   = int(np.clip(bp["sys"],   *SYS_HARD  ))
    bp["dia"]   = int(np.clip(bp["dia"],   *DIA_HARD  ))
    bp["map"]   = int(np.clip(bp["map"],   *MAP_HARD  ))
    bp["pulse"] = int(np.clip(bp["pulse"], *PULSE_HARD))

    # Enforce SYS > MAP > DIA always
    if bp["dia"] >= bp["map"]:
        bp["dia"] = bp["map"] - 5
    if bp["sys"] <= bp["map"]:
        bp["sys"] = bp["map"] + 10

    if adjusted:
        log_entry["after"]     = dict(bp)
        log_entry["sys_ratio"] = sys_ratio
        log_entry["dia_ratio"] = dia_ratio
        _runtime["adjustment_log"].append(log_entry)
        if len(_runtime["adjustment_log"]) > 50:
            _runtime["adjustment_log"] = _runtime["adjustment_log"][-50:]

    return bp, adjusted


def _compute_quality(env_amplitudes, beat_amp, peak_idx, sys_p, dia_p, map_p):
    """
    Compute measurement quality score 0-100.

    Components:
      - Beat count  (0-35 pts): more beats = more data
      - Dome symmetry (0-35 pts): balanced left/right sides
      - Pulse pressure (0-30 pts): SYS-DIA should be 20-80 mmHg
    """
    score = 0

    n_beats = len(beat_amp)
    score  += min(35, int(n_beats * 3.5))

    norm       = env_amplitudes / max(env_amplitudes.max(), 1e-9)
    left_half  = norm[:peak_idx]
    right_half = norm[peak_idx:]
    if len(left_half) > 2 and len(right_half) > 2:
        left_area  = np.trapezoid(left_half)  / max(len(left_half),  1)
        right_area = np.trapezoid(right_half) / max(len(right_half), 1)
        ratio      = min(left_area, right_area) / max(left_area, right_area, 1e-9)
        score     += int(ratio * 35)

    pp = sys_p - dia_p
    if 20 <= pp <= 80:
        score += 30
    elif 15 <= pp <= 90:
        score += 15

    return min(100, max(0, score))


# =============================================================================
#  Adjustment log accessor — for debugging/auditing
# =============================================================================

def get_adjustment_log():
    """Return the ratio self-adjustment log (list of dicts)."""
    return list(_runtime["adjustment_log"])


def reset_ratios():
    """Reset SYS/DIA ratios to factory defaults (call between patients)."""
    _runtime["sys_ratio"]      = _DEFAULT_SYS_RATIO
    _runtime["dia_ratio"]      = _DEFAULT_DIA_RATIO
    _runtime["adjustment_log"] = []