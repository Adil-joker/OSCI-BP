"""
Configuration and default settings for the BP data logger.
All pressure values are now in the corrected scale (120 corresponds to original 140).
"""

DEFAULT_SETTINGS = {
    "com_port":               "COM3",   # paired with simulator on COM6 (com0com pair: COM3↔COM6)
    "baud_rate":              9600,
    "graph_start_s":          18.0,
    "graph2_amplitude_clip":  2.6,          # was 3.0, scaled by 0.85714
    "bp_filter_lo":           0.5,
    "bp_filter_hi":           4.0,
    "bp_filter_order":        3,
    "peak_prominence_factor": 0.2,
    "sensor_return_level":    120.0,        # was 140, scaled
    "sat_threshold":          171.4,        # was 200, scaled (approx)
    "min_pressure_for_osc":   42.9,         # was 50, scaled (approx)
    "smoothing_sigma":        1.0,
    "envelope_smooth_sigma":  2.0,
    "max_pressure_points":    1000,
    "demo_mode":              False,
}