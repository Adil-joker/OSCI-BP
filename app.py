"""
OSCILLOMETRIC BP DATA LOGGER - Main Flask Application
=======================================================
Handles:
- Web server and API endpoints
- Serial communication with Arduino
- State management and history persistence
- Graph building (shared with processing module)
- Pressure scaling: Arduino sends data with old calibration (60000 slope);
  we multiply every pressure by 60000/70000 to obtain corrected readings.
- Server-Sent Events (SSE) for live data streaming during measurement.
- Demo mode now streams data point-by-point to simulate real logging.
"""

import os
import threading
import time
import csv
import io
import json
from datetime import datetime
from collections import deque

import numpy as np
from scipy import signal as scipy_signal
from scipy.ndimage import gaussian_filter1d
from flask import Flask, render_template, jsonify, request, Response, stream_with_context
import serial
import serial.tools.list_ports

import processing
import demo
from config import DEFAULT_SETTINGS

app = Flask(__name__)

# ── Scaling factor to correct Arduino's wrong slope ─────────
SCALE_FACTOR = 60000.0 / 70000.0   # ≈ 0.857142857

# Global mutable settings (already in corrected scale)
user_settings = dict(DEFAULT_SETTINGS)

# Main application state
state = {
    "connection_status": "disconnected",
    "serial_port":       None,
    "serial_thread":     None,
    "measurement_id":    0,
    "pressure_data":     deque(maxlen=DEFAULT_SETTINGS["max_pressure_points"]),
    "history":           [],
    "last_result":       None,
    "caution_msg":       None,
    "cached_graphs":     None,
    "lock":              threading.Lock(),
}

# Demo mode state (isolated from live measurements)
demo_state = {
    "active":      False,
    "graphs":      None,
    "result":      None,
    "caution":     None,
    "stream_thread": None,
    "stop_stream":  threading.Event(),
}

# ── SSE clients list ─────────────────────────────────────────
sse_clients = []

# ── Persistence ─────────────────────────────────────────────
HISTORY_FILE = "measurements.json"

def save_history():
    """Save current history to JSON file."""
    with state["lock"]:
        history_to_save = []
        for entry in state["history"]:
            entry_copy = dict(entry)
            # raw_data is already list of lists, fine for JSON
            history_to_save.append(entry_copy)
    try:
        with open(HISTORY_FILE, "w") as f:
            json.dump(history_to_save, f, indent=2)
    except Exception as e:
        app.logger.error(f"Failed to save history: {e}")

def load_history():
    """Load history from JSON file on startup."""
    if not os.path.exists(HISTORY_FILE):
        return
    try:
        with open(HISTORY_FILE, "r") as f:
            loaded = json.load(f)
        with state["lock"]:
            state["history"] = loaded
        app.logger.info(f"Loaded {len(loaded)} measurements from {HISTORY_FILE}")
    except Exception as e:
        app.logger.error(f"Failed to load history: {e}")

# Load history at startup
load_history()


# ─────────────────────────────────────────────────────────────
#  Graph Builder – uses settings (including hidden ones)
# ─────────────────────────────────────────────────────────────

def build_graphs(times_ms, pressures_mmhg, s=None):
    """
    Build graph data from raw (unscaled) pressures.
    The pressures are scaled internally using SCALE_FACTOR.
    """
    if s is None:
        s = user_settings

    # Scale the incoming pressures (they are from Arduino with old slope)
    pressures_corrected = [p * SCALE_FACTOR for p in pressures_mmhg]

    t = np.array(times_ms,           dtype=float)
    p = np.array(pressures_corrected, dtype=float)
    empty = {"graph1":{"x":[],"y":[]},"graph2":{"x":[],"y":[]},"graph3":{"x":[],"y":[]}}

    if len(t) == 0:
        return empty

    start_ms  = s["graph_start_s"] * 1000.0
    crop_mask = t >= start_ms
    t_crop    = t[crop_mask]
    p_crop    = p[crop_mask]

    if len(t_crop) == 0:
        return empty

    fs             = 10.0
    ret_level      = s["sensor_return_level"]
    min_pressure   = s["min_pressure_for_osc"]
    clip_threshold = s["graph2_amplitude_clip"]   # kept for possible future use, but not used now

    sensor_return_idx = None
    for i in range(len(t_crop)):
        if t_crop[i] > 5000 and p_crop[i] < ret_level:
            sensor_return_idx = i
            break

    g1 = {"x": (t_crop / 1000.0).tolist(), "y": p_crop.tolist()}

    p_for_filter = p_crop.copy()
    p_for_filter[p_for_filter < min_pressure] = 0.0
    p_filt_full  = np.zeros(len(t_crop))

    if sensor_return_idx is not None:
        mask  = np.arange(len(t_crop)) >= sensor_return_idx
        p_seg = p_for_filter[mask]
        if len(p_seg) >= 10:
            lo    = s["bp_filter_lo"]
            hi    = s["bp_filter_hi"]
            order = int(s["bp_filter_order"])
            nyq   = fs / 2.0
            b, a  = scipy_signal.butter(order, [lo/nyq, hi/nyq], btype="band")
            padlen = 3 * max(len(b), len(a))
            if len(p_seg) > padlen:
                p_filt_full[mask] = scipy_signal.filtfilt(b, a, scipy_signal.detrend(p_seg))

    # ============= REMOVED: time‑dependent threshold and outlier interpolation =============
    # No per‑point threshold or outlier removal after 50 seconds.
    # =========================================================================================

    # Gaussian smoothing (still applied)
    sm = s.get("smoothing_sigma", 1.0)
    if sm > 0:
        p_filt_full = gaussian_filter1d(p_filt_full, sigma=sm)

    g2 = {"x": (t_crop / 1000.0).tolist(), "y": p_filt_full.tolist()}

    # Envelope via processing module — respects graph_start_s
    g3_x, g3_y = processing.compute_envelope(times_ms, pressures_corrected, s)
    g3          = {"x": g3_x, "y": g3_y}

    return {"graph1": g1, "graph2": g2, "graph3": g3}


# ─────────────────────────────────────────────────────────────
#  Serial Thread and Analysis
# ─────────────────────────────────────────────────────────────

def broadcast_sse(data):
    """Push SSE event to all connected client queues (each client is a deque)."""
    global sse_clients
    dead = []
    for q in sse_clients:
        try:
            q.append(data)          # deque.append — thread-safe single-element push
        except Exception:
            dead.append(q)
    for q in dead:
        try:
            sse_clients.remove(q)
        except ValueError:
            pass

def serial_thread_fn():
    s    = user_settings
    port = s["com_port"]
    baud = s["baud_rate"]
    try:
        ser = serial.Serial(port, baud, timeout=1)
    except Exception as e:
        app.logger.error(f"[SERIAL] Cannot open {port}: {e}")
        with state["lock"]:
            state["connection_status"] = "disconnected"
        return

    with state["lock"]:
        state["serial_port"]       = ser
        state["connection_status"] = "handshaking"

    last_hs = 0
    try:
        while True:
            with state["lock"]:
                status = state["connection_status"]
            if status == "handshaking":
                now = time.time()
                if now - last_hs > 1.5:
                    ser.write(b"HANDSHAKE:REQ\n")
                    last_hs = now
            try:
                line = ser.readline().decode("utf-8", errors="ignore").strip()
            except Exception:
                break
            if not line:
                continue
            with state["lock"]:
                status = state["connection_status"]
                if line == "HANDSHAKE:ACK":
                    state["connection_status"] = "connected"
                    broadcast_sse({"type": "status", "status": "connected"})
                elif line.startswith("MEASUREMENT:START:"):
                    mid = line.split(":")[-1]
                    state["measurement_id"]    = int(mid) if mid.isdigit() else state["measurement_id"] + 1
                    state["pressure_data"].clear()
                    state["connection_status"] = "measuring"
                    state["caution_msg"]       = None
                    state["cached_graphs"]     = None
                    broadcast_sse({"type": "status", "status": "measuring", "measurement_id": state["measurement_id"]})
                elif line == "MEASUREMENT:END":
                    state["connection_status"] = "connected"
                    broadcast_sse({"type": "status", "status": "connected"})
                    data_copy = list(state["pressure_data"])
                    threading.Thread(target=analyse_and_send, args=(ser, data_copy), daemon=True).start()
                elif line == "MEASUREMENT:ABORT":
                    state["connection_status"] = "connected"
                    broadcast_sse({"type": "status", "status": "connected"})
                elif "," in line and status == "measuring":
                    parts = line.split(",")
                    if len(parts) == 2:
                        try:
                            t = float(parts[0])
                            p = float(parts[1])
                            # Store raw (unscaled) data
                            state["pressure_data"].append([t, p])
                            # Broadcast raw point to all clients
                            broadcast_sse({"type": "new_point", "t": t, "p_raw": p})
                        except ValueError:
                            pass
    except Exception as e:
        app.logger.error(f"[SERIAL] Thread error: {e}")
    finally:
        try:
            ser.close()
        except Exception:
            pass
        with state["lock"]:
            state["connection_status"] = "disconnected"
            state["serial_port"]       = None
        broadcast_sse({"type": "status", "status": "disconnected"})


def analyse_and_send(ser, data):
    times_ms_raw = [d[0] for d in data]
    pressures_raw = [d[1] for d in data]
    pressures_scaled = [p * SCALE_FACTOR for p in pressures_raw]

    result = processing.process_measurement(times_ms_raw, pressures_scaled, user_settings)
    condition = result["condition"]
    bp = result.get("bp")

    if condition != "oscillometric" or bp is None:
        with state["lock"]:
            state["caution_msg"] = {"condition": condition, "reason": result["reason"]}
            state["cached_graphs"] = build_graphs(times_ms_raw, pressures_raw, user_settings)
        broadcast_sse({"type": "caution", "msg": result["reason"]})
        if ser:
            try:
                ser.write(b"CAUTION:PUT THE CUFF WELL!\n")
            except Exception:
                pass
        return

    graphs = build_graphs(times_ms_raw, pressures_raw, user_settings)
    entry = {
        "id":        state.get("measurement_id", len(state["history"]) + 1),
        "timestamp": datetime.now().strftime("%H:%M:%S"),
        "sys":       bp["sys"], "dia":    bp["dia"],
        "pulse":     bp["pulse"], "map":  bp.get("map", 0),
        "quality":   bp.get("quality", 0), "condition": condition,
        "reason":    result["reason"], "raw_data": data,
    }
    with state["lock"]:
        state["history"].append(entry)
        if len(state["history"]) > 100:
            state["history"] = state["history"][-100:]
        state["last_result"]   = entry
        state["cached_graphs"] = graphs
        state["caution_msg"]   = None
    save_history()
    broadcast_sse({"type": "result", "result": entry})

    if ser:
        try:
            ser.write(f"BP {bp['sys']}/{bp['dia']} mmHg\n".encode())
            time.sleep(0.05)
            ser.write(f"Pulse {bp['pulse']} /min\n".encode())
        except Exception as e:
            app.logger.error(f"[SERIAL] {e}")


# ── SSE endpoint ─────────────────────────────────────────────

@app.route("/api/stream")
def stream():
    def generate():
        q = deque()
        sse_clients.append(q)
        try:
            while True:
                if q:
                    data = q.popleft()
                    yield f"data: {json.dumps(data)}\n\n"
                else:
                    time.sleep(0.1)
        except GeneratorExit:
            sse_clients.remove(q)
    return Response(stream_with_context(generate()), mimetype="text/event-stream")


# ── Demo streaming thread ───────────────────────────────────

def demo_stream_thread(times_ms_raw, pressures_raw):
    """Simulate live streaming of demo data point by point."""
    demo_state["stop_stream"].clear()
    for i in range(len(times_ms_raw)):
        if demo_state["stop_stream"].is_set():
            break
        t = times_ms_raw[i]
        p = pressures_raw[i]
        # Broadcast raw point
        broadcast_sse({"type": "new_point", "t": t, "p_raw": p})
        # Sleep to simulate 10 Hz (100 ms)
        time.sleep(0.1)
    if not demo_state["stop_stream"].is_set():
        # All points sent – now process measurement
        times_ms_raw_list = times_ms_raw.tolist()
        pressures_raw_list = pressures_raw.tolist()
        pressures_scaled = pressures_raw * SCALE_FACTOR
        result = processing.process_measurement(times_ms_raw_list, pressures_scaled.tolist(), user_settings)
        condition = result["condition"]
        bp = result.get("bp")
        graphs = build_graphs(times_ms_raw_list, pressures_raw_list, user_settings)

        demo_state["graphs"] = graphs
        demo_state["caution"] = None if condition == "oscillometric" else {"condition": condition, "reason": result["reason"]}
        demo_state["result"]  = {
            "sys": bp["sys"], "dia": bp["dia"], "pulse": bp["pulse"],
            "map": bp.get("map",0), "quality": bp.get("quality",0), "condition": condition,
        } if bp else None
        if condition == "oscillometric" and bp:
            broadcast_sse({"type": "result", "result": demo_state["result"]})
        else:
            broadcast_sse({"type": "caution", "msg": result["reason"]})
    demo_state["active"] = False
    demo_state["stream_thread"] = None


# ── Routes ───────────────────────────────────────────────────

@app.route("/api/status")
def api_status():
    with state["lock"]:
        return jsonify({
            "connection_status": state["connection_status"],
            "measurement_id":    state["measurement_id"],
            "sample_count":      len(state["pressure_data"]),
            "caution_msg":       state["caution_msg"],
            "last_result":       {k:v for k,v in (state["last_result"] or {}).items() if k!="raw_data"},
            "demo_active":       demo_state["active"],
            "demo_result":       demo_state["result"],
            "demo_caution":      demo_state["caution"],
        })

@app.route("/api/graphs")
def api_graphs():
    with state["lock"]:
        if state["cached_graphs"] is not None:
            graphs = state["cached_graphs"]
        else:
            data = list(state["pressure_data"])
            if len(data) > 5:
                times = [d[0] for d in data]
                pres  = [d[1] for d in data]
                graphs = build_graphs(times, pres, user_settings)
            else:
                graphs = {"graph1":{"x":[],"y":[]},"graph2":{"x":[],"y":[]},"graph3":{"x":[],"y":[]}}
    return jsonify(graphs)

@app.route("/api/demo_graphs")
def api_demo_graphs():
    if demo_state["graphs"]:
        return jsonify(demo_state["graphs"])
    return jsonify({"graph1":{"x":[],"y":[]},"graph2":{"x":[],"y":[]},"graph3":{"x":[],"y":[]}})

@app.route("/api/history")
def api_history():
    with state["lock"]:
        return jsonify({"history": [{k:v for k,v in h.items() if k!="raw_data"} for h in state["history"]]})

@app.route("/api/history/<int:idx>", methods=["DELETE"])
def api_delete_measurement(idx):
    with state["lock"]:
        if 0 <= idx < len(state["history"]):
            state["history"].pop(idx)
            save_history()
            return jsonify({"ok": True})
    return jsonify({"error": "Not found"}), 404

@app.route("/api/measurement_graphs/<int:idx>")
def api_measurement_graphs(idx):
    with state["lock"]:
        if idx < 0 or idx >= len(state["history"]):
            return jsonify({"error": "Not found"}), 404
        meas = state["history"][idx]
        t_ms = [d[0] for d in meas["raw_data"]]
        pr   = [d[1] for d in meas["raw_data"]]
    return jsonify(build_graphs(t_ms, pr, user_settings))

@app.route("/api/measurement_raw/<int:idx>")
def api_measurement_raw(idx):
    """Return raw data for a history measurement (for replay)."""
    with state["lock"]:
        if idx < 0 or idx >= len(state["history"]):
            return jsonify({"error": "Not found"}), 404
        meas = state["history"][idx]
        return jsonify({"times": [d[0] for d in meas["raw_data"]],
                        "pressures": [d[1] for d in meas["raw_data"]]})

@app.route("/api/start_demo", methods=["POST"])
def api_start_demo():
    # Stop any existing demo stream
    if demo_state["stream_thread"] and demo_state["stream_thread"].is_alive():
        demo_state["stop_stream"].set()
        demo_state["stream_thread"].join(timeout=2)

    times_ms_raw, pressures_raw = demo.load_demo_data(user_settings)
    if times_ms_raw is None or len(times_ms_raw) == 0:
        return jsonify({"error": "Demo data loading failed"}), 500

    demo_state["active"] = True
    demo_state["stop_stream"].clear()
    # Start streaming thread
    thread = threading.Thread(target=demo_stream_thread, args=(times_ms_raw, pressures_raw), daemon=True)
    thread.start()
    demo_state["stream_thread"] = thread

    return jsonify({"ok": True, "data_length": len(times_ms_raw)})

@app.route("/api/stop_demo", methods=["POST"])
def api_stop_demo():
    if demo_state["stream_thread"] and demo_state["stream_thread"].is_alive():
        demo_state["stop_stream"].set()
        demo_state["stream_thread"].join(timeout=2)
    demo_state["active"]  = False
    demo_state["graphs"]  = None
    demo_state["result"]  = None
    demo_state["caution"] = None
    demo_state["stream_thread"] = None
    return jsonify({"ok": True})

@app.route("/api/connect", methods=["POST"])
def api_connect():
    body = request.get_json(silent=True) or {}
    if "com_port" in body:
        user_settings["com_port"] = body["com_port"]
    with state["lock"]:
        old = state["serial_port"]
    if old:
        try: old.close()
        except Exception: pass
    if state["serial_thread"] and state["serial_thread"].is_alive():
        state["serial_thread"].join(timeout=2)
    t = threading.Thread(target=serial_thread_fn, daemon=True)
    t.start()
    state["serial_thread"] = t
    return jsonify({"ok": True, "port": user_settings["com_port"]})

@app.route("/api/disconnect", methods=["POST"])
def api_disconnect():
    with state["lock"]:
        ser = state["serial_port"]
    if ser:
        try: ser.close()
        except Exception: pass
    with state["lock"]:
        state["connection_status"] = "disconnected"
        state["serial_port"]       = None
    return jsonify({"ok": True})

@app.route("/api/clear", methods=["POST"])
def api_clear():
    with state["lock"]:
        state["pressure_data"].clear()
        state["cached_graphs"] = None
        state["caution_msg"]   = None
        state["last_result"]   = None
    return jsonify({"ok": True})

@app.route("/api/ports")
def api_ports():
    return jsonify({"ports": [p.device for p in serial.tools.list_ports.comports()]})

@app.route("/api/settings", methods=["GET","POST"])
def api_settings():
    global user_settings
    if request.method == "POST":
        body = request.get_json(silent=True) or {}
        for k, v in body.items():
            if k in user_settings:
                orig = DEFAULT_SETTINGS[k]
                try:
                    if isinstance(orig, bool):
                        user_settings[k] = str(v).lower() in ("true","1","yes")
                    elif isinstance(orig, int):
                        user_settings[k] = int(v)
                    elif isinstance(orig, float):
                        user_settings[k] = float(v)
                    else:
                        user_settings[k] = v
                except (ValueError, KeyError):
                    pass

        with state["lock"]:
            state["cached_graphs"] = None

        # If demo mode is active, restart demo with new settings
        if demo_state["active"]:
            # Stop current demo stream
            if demo_state["stream_thread"] and demo_state["stream_thread"].is_alive():
                demo_state["stop_stream"].set()
                demo_state["stream_thread"].join(timeout=2)
            # Start new demo with updated settings
            times_ms_raw, pressures_raw = demo.load_demo_data(user_settings)
            if times_ms_raw is not None and len(times_ms_raw) > 0:
                demo_state["active"] = True
                demo_state["stop_stream"].clear()
                thread = threading.Thread(target=demo_stream_thread, args=(times_ms_raw, pressures_raw), daemon=True)
                thread.start()
                demo_state["stream_thread"] = thread

        return jsonify({"ok": True, "settings": user_settings})
    return jsonify({"settings": user_settings})

@app.route("/api/download")
def api_download():
    with state["lock"]:
        hist = list(state["history"])
    buf = io.StringIO()
    w   = csv.writer(buf)
    if not hist:
        w.writerow(["No measurements available."])
    else:
        w.writerow(["--- SUMMARY ---"])
        w.writerow(["ID","Timestamp","SYS","DIA","Pulse","MAP","Quality","Condition"])
        for h in hist:
            w.writerow([h["id"],h["timestamp"],h["sys"],h["dia"],h["pulse"],h["map"],h["quality"],h["condition"]])
        w.writerow([])
        w.writerow(["--- RAW DATA ---"])
        for h in hist:
            w.writerow([f"=== Measurement {h['id']} ==="])
            w.writerow(["Time(ms)","Pressure(mmHg)"])
            for row in (h.get("raw_data") or []):
                w.writerow(row)
            w.writerow([])
    buf.seek(0)
    return Response(buf.getvalue(), mimetype="text/csv",
                    headers={"Content-Disposition":"attachment; filename=bp_data.csv"})


# ── Main page ────────────────────────────────────────────────

@app.route("/")
def index():
    return render_template("index.html")


if __name__ == "__main__":
    import logging
    logging.basicConfig(level=logging.INFO)
    app.run(host="0.0.0.0", port=5000, debug=True, threaded=True)