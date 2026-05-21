# ============================================================
#  arduino_simulator.py
#  Exact software replica of: BP DATA LOGGER – REAL HX711 SENSOR v3.2 FINAL
#
#  Replicates the physical device precisely:
#   • Same 16×2 LCD text and centering logic as LCD_DisplayCentered()
#   • Same 5-button layout: OK | SCROLL | MEM | RESET | POWER
#   • Same menu flow, boot sequence, and state machine as arduino_codes.ino
#   • Same serial protocol (HANDSHAKE, MEASUREMENT:START/END, IDLE stream)
#   • Fake sensor data from demo_data.csv replaces the real HX711 sensor
#   • EEPROM simulated as an in-memory list (survives RESET, cleared on POWER OFF)
#
#  WIRING:
#   Simulator → COM6   (acts as Arduino)
#   app.py    → COM7   (acts as PC / website backend)
#   COM6 ↔ COM7 linked by com0com virtual null-modem cable
# ============================================================

import tkinter as tk
from tkinter import ttk, scrolledtext
import serial
import serial.tools.list_ports
import threading
import queue
import time
import csv
import os
import random
import math

# ── Arduino firmware constants (arduino_codes.ino) ────────────────────────────
MAX_MEASUREMENTS  = 15
PUMP_ON_DURATION  = 3500    # ms
MEASUREMENT_DUR   = 65000   # ms
LOG_INTERVAL_MS   = 100     # ms  → 10 Hz
PULSE_STOP_TIME   = 60000   # ms

# ── Visual constants ──────────────────────────────────────────────────────────
W, H        = 370, 440
BG          = '#0f172a'    # device body
LCD_BG      = '#001500'
LCD_FG      = '#00ff41'
LCD_BORDER  = '#15803d'
OK_COL      = '#15803d'    # green
SCROLL_COL  = '#475569'    # slate
MEM_COL     = '#1d4ed8'    # blue
RESET_COL   = '#b45309'    # amber
POWER_COL   = '#b91c1c'    # red
BTN_TXT     = '#f1f5f9'
DIM         = '#64748b'

# ── Helpers ───────────────────────────────────────────────────────────────────

def lcd_center(text: str, width: int = 16) -> str:
    """Mirrors LCD_DisplayCentered() centering math."""
    text = str(text)[:width]
    col  = max(0, (width - len(text)) // 2)
    return (' ' * col + text).ljust(width)

def load_demo_data():
    path  = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'demo_data.csv')
    rows, found = [], False
    try:
        with open(path, newline='', encoding='utf-8') as f:
            for row in csv.reader(f):
                if not found:
                    if len(row) >= 2 and row[0].strip() == 'Time(ms)':
                        found = True
                    continue
                if len(row) >= 2:
                    try:
                        rows.append((float(row[0].strip()), float(row[1].strip())))
                    except ValueError:
                        continue
    except FileNotFoundError:
        print('[WARN] demo_data.csv not found — no measurement data available')
    print(f'[INFO] Loaded {len(rows)} data points from demo_data.csv')
    return rows


# ── Main class ────────────────────────────────────────────────────────────────

class BPSimulator:

    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title('BP DATA LOGGER — Simulator v3.2')
        self.root.geometry(f'{W}x{H}')
        self.root.configure(bg=BG)
        self.root.resizable(False, False)
        self.root.protocol('WM_DELETE_WINDOW', self._on_close)

        # Serial
        self.ser       = None
        self.port_var  = tk.StringVar(value='COM6')

        # Inter-thread queues
        self.btn_queue = queue.Queue()   # button name strings
        self.rx_queue  = queue.Queue()   # stripped serial lines received

        # Simulated EEPROM ─ persists across RESET, clears on POWER OFF
        # struct Measurement { int SYS; int DIA; int PULSE; }
        self._eeprom_data  = []         # list of dicts
        self._meas_count   = 0
        self._last_stored  = 0
        self._current_id   = 0

        # Power / logic thread
        self._powered      = False
        self._stop_evt     = threading.Event()

        # Demo data (replaces HX711 sensor)
        self.data_rows = load_demo_data()

        self._build_gui()
        self._refresh_ports()

    # ─────────────────────────────────────────────────────────────────────────
    #  GUI
    # ─────────────────────────────────────────────────────────────────────────

    def _build_gui(self):
        r = self.root

        # ── Device label ─────────────────────────────────────────────────────
        tk.Label(r, text='BP DATA LOGGER',
                 font=('Courier', 13, 'bold'), bg=BG, fg='#f1f5f9').pack(pady=(12, 1))
        tk.Label(r, text='Oscillometric Meter  ·  v3.2  FINAL',
                 font=('Courier', 7), bg=BG, fg=DIM).pack()

        # ── LCD ──────────────────────────────────────────────────────────────
        lcd_outer = tk.Frame(r, bg=LCD_BORDER, padx=3, pady=3)
        lcd_outer.pack(padx=24, pady=(10, 6))
        lcd_inner = tk.Frame(lcd_outer, bg=LCD_BG, padx=12, pady=8)
        lcd_inner.pack()
        lf = ('Courier', 15, 'bold')
        self._l1 = tk.Label(lcd_inner, text=' ' * 16,
                             font=lf, bg=LCD_BG, fg=LCD_FG, width=16, anchor='w')
        self._l1.pack()
        self._l2 = tk.Label(lcd_inner, text=' ' * 16,
                             font=lf, bg=LCD_BG, fg=LCD_FG, width=16, anchor='w')
        self._l2.pack()

        # ── Control buttons: OK | SCROLL | MEM ───────────────────────────────
        row1 = tk.Frame(r, bg=BG)
        row1.pack(pady=(4, 0))
        self._btn_ok     = self._mkbtn(row1, '   OK   ', OK_COL,     'OK')
        self._btn_scroll = self._mkbtn(row1, ' SCROLL ', SCROLL_COL, 'SCROLL')
        self._btn_mem    = self._mkbtn(row1, '  MEM   ', MEM_COL,    'MEM')
        for b in (self._btn_ok, self._btn_scroll, self._btn_mem):
            b.pack(side='left', padx=7, pady=4)

        # ── Labels under control buttons ─────────────────────────────────────
        lbl_row = tk.Frame(r, bg=BG)
        lbl_row.pack()
        for txt in ('OK\n(pin 10)', 'SCROLL\n(pin 12)', 'MEM\n(pin 11)'):
            tk.Label(lbl_row, text=txt, font=('Courier', 6), bg=BG,
                     fg=DIM, width=9, justify='center').pack(side='left', padx=7)

        # ── RESET | POWER ─────────────────────────────────────────────────────
        row2 = tk.Frame(r, bg=BG)
        row2.pack(pady=(8, 2))
        self._btn_reset = self._mkbtn(row2, '  RESET  ', RESET_COL, 'RESET')
        self._btn_power = self._mkbtn(row2, '  POWER  ', POWER_COL, 'POWER')
        self._btn_reset.pack(side='left', padx=22)
        self._btn_power.pack(side='left', padx=22)

        # ── Divider ───────────────────────────────────────────────────────────
        tk.Frame(r, height=1, bg='#1e293b').pack(fill='x', padx=20, pady=(10, 6))

        # ── COM port row ──────────────────────────────────────────────────────
        prow = tk.Frame(r, bg=BG)
        prow.pack(padx=20, fill='x')
        tk.Label(prow, text='Serial Port:', font=('Courier', 8),
                 bg=BG, fg=DIM).pack(side='left')
        self._combo = ttk.Combobox(prow, textvariable=self.port_var,
                                   width=6, font=('Courier', 8))
        self._combo.pack(side='left', padx=5)
        self._conn_btn = tk.Button(prow, text='Open',
                                   font=('Courier', 8, 'bold'),
                                   bg='#0284c7', fg='white', relief='flat',
                                   padx=8, pady=2, cursor='hand2',
                                   command=self._toggle_port)
        self._conn_btn.pack(side='left')

        # ── Status ────────────────────────────────────────────────────────────
        self._status = tk.Label(r, text='○  POWER OFF',
                                font=('Courier', 8), bg=BG, fg=DIM)
        self._status.pack(pady=(4, 2))

        # ── Log ───────────────────────────────────────────────────────────────
        self._log = scrolledtext.ScrolledText(
            r, height=4, font=('Courier', 7),
            bg='#0f172a', fg='#334155', relief='flat',
            bd=1, state='disabled', wrap='none')
        self._log.pack(padx=20, pady=(0, 8), fill='x')

        # Offline display
        self._set_lcd('----------------', '----------------')

    def _mkbtn(self, parent, text, colour, name):
        return tk.Button(parent, text=text, font=('Courier', 10, 'bold'),
                         bg=colour, fg=BTN_TXT, relief='raised', bd=3,
                         padx=6, pady=7, cursor='hand2',
                         command=lambda n=name: self._on_btn(n))

    # ─────────────────────────────────────────────────────────────────────────
    #  Button handler (main thread)
    # ─────────────────────────────────────────────────────────────────────────

    def _on_btn(self, name: str):
        if name == 'POWER':
            self._toggle_power()
        elif name == 'RESET':
            self._do_reset()
        else:
            # Queue for the logic thread (OK / SCROLL / MEM)
            self.btn_queue.put(name)
            self._log_line(f'[BTN] {name}')

    def _toggle_power(self):
        if not self._powered:
            # Auto-open port if not open
            if not (self.ser and self.ser.is_open):
                self._open_port()
                if not (self.ser and self.ser.is_open):
                    self._log_line('[ERR] Open a COM port first')
                    return
            self._power_on()
        else:
            self._power_off()

    def _power_on(self):
        self._powered = True
        self._stop_evt.clear()
        self._btn_power.config(relief='sunken', text='  POWER ◉')
        self._log_line('[SYS] POWER ON')
        threading.Thread(target=self._arduino_setup_and_loop,
                         daemon=True, name='arduino-logic').start()

    def _power_off(self):
        self._powered = False
        self._stop_evt.set()
        # Clear button queue so waiting logic exits
        self._drain_btn_queue()
        self._btn_power.config(relief='raised', text='  POWER  ')
        self._set_lcd('----------------', '----------------')
        self._update_status('○  POWER OFF')
        self._log_line('[SYS] POWER OFF')

    def _do_reset(self):
        """Mirrors hardware RESET: restart logic without clearing EEPROM."""
        if not self._powered:
            return
        self._stop_evt.set()
        self._drain_btn_queue()
        time.sleep(0.1)
        self._stop_evt.clear()
        self._log_line('[SYS] RESET')
        threading.Thread(target=self._arduino_setup_and_loop,
                         daemon=True, name='arduino-logic').start()

    def _drain_btn_queue(self):
        while not self.btn_queue.empty():
            try: self.btn_queue.get_nowait()
            except queue.Empty: break

    # ─────────────────────────────────────────────────────────────────────────
    #  Serial port
    # ─────────────────────────────────────────────────────────────────────────

    def _toggle_port(self):
        if self.ser and self.ser.is_open:
            self._close_port()
        else:
            self._open_port()

    def _open_port(self):
        port = self.port_var.get().strip()
        try:
            self.ser = serial.Serial(port, 9600, timeout=0.5)
            self._conn_btn.config(text='Close', bg='#dc2626')
            self._log_line(f'[PORT] Opened {port} @ 9600 baud')
            threading.Thread(target=self._serial_rx_loop,
                             daemon=True, name='serial-rx').start()
        except serial.SerialException as e:
            self._log_line(f'[ERR] {e}')

    def _close_port(self):
        if self.ser:
            try: self.ser.close()
            except: pass
            self.ser = None
        self._conn_btn.config(text='Open', bg='#0284c7')
        self._log_line('[PORT] Closed')

    def _send(self, data: bytes):
        """Thread-safe serial write."""
        try:
            if self.ser and self.ser.is_open:
                self.ser.write(data)
        except Exception as e:
            self._log_line(f'[TX ERR] {e}')

    def _serial_rx_loop(self):
        """Background thread: read serial and push lines to rx_queue."""
        while self.ser and self.ser.is_open:
            try:
                raw  = self.ser.readline()
                line = raw.decode('utf-8', errors='ignore').strip()
                if line:
                    self.rx_queue.put(line)
            except serial.SerialException:
                break
            except Exception:
                continue

    def _refresh_ports(self):
        ports = [p.device for p in serial.tools.list_ports.comports()]
        self._combo['values'] = ports or ['COM6', 'COM7']
        if 'COM6' in ports:
            self.port_var.set('COM6')
        elif ports:
            self.port_var.set(ports[0])

    # ─────────────────────────────────────────────────────────────────────────
    #  LCD helpers (safe from any thread via root.after)
    # ─────────────────────────────────────────────────────────────────────────

    def _lcd(self, l1: str, l2: str):
        """Direct print — mirrors lcd.setCursor(0,row) + lcd.print(text)."""
        t1, t2 = l1[:16].ljust(16), l2[:16].ljust(16)
        self.root.after(0, lambda: (self._l1.config(text=t1),
                                    self._l2.config(text=t2)))

    def _lcd_c(self, l1: str, l2: str):
        """Centered — mirrors LCD_DisplayCentered()."""
        self._lcd(lcd_center(l1), lcd_center(l2))

    def _set_lcd(self, l1: str, l2: str):
        """Direct, synchronous LCD set (main thread only)."""
        self._l1.config(text=l1[:16].ljust(16))
        self._l2.config(text=l2[:16].ljust(16))

    def _update_status(self, text: str):
        self.root.after(0, lambda: self._status.config(text=text))

    # ─────────────────────────────────────────────────────────────────────────
    #  Logic thread helpers
    # ─────────────────────────────────────────────────────────────────────────

    def _stopped(self) -> bool:
        return self._stop_evt.is_set()

    def _sleep(self, seconds: float):
        """Interruptible sleep for logic thread."""
        end = time.time() + seconds
        while time.time() < end:
            if self._stopped(): return
            time.sleep(0.02)

    def _wait_btn(self, ok=False, scroll=False, mem=False,
                  timeout: float = None) -> str:
        """
        Mirrors WaitForButtonPress(bool ok, bool scroll, bool mem).
        Returns 'OK' / 'SCROLL' / 'MEM'  or  None on timeout / stop.
        """
        allowed = set()
        if ok:     allowed.add('OK')
        if scroll: allowed.add('SCROLL')
        if mem:    allowed.add('MEM')
        deadline = time.time() + timeout if timeout else None

        while not self._stopped():
            remaining = (deadline - time.time()) if deadline else 1.0
            if deadline and remaining <= 0:
                return None
            try:
                btn = self.btn_queue.get(timeout=min(remaining, 0.1))
                if btn in allowed:
                    return btn
                # Discard button not in allowed set
            except queue.Empty:
                if deadline and time.time() >= deadline:
                    return None
        return None

    def _poll_btn(self, ok=False, scroll=False, mem=False) -> str:
        """
        Mirrors PollButtons() — non-blocking check.
        Returns 'OK' / 'SCROLL' / 'MEM'  or  '\0'.
        """
        allowed = set()
        if ok:     allowed.add('OK')
        if scroll: allowed.add('SCROLL')
        if mem:    allowed.add('MEM')
        try:
            btn = self.btn_queue.get_nowait()
            return btn if btn in allowed else '\0'
        except queue.Empty:
            return '\0'

    def _wait_ok_with_stream(self) -> str:
        """
        Mirrors WaitForOKWithStream():
          • Streams IDLE,<pressure> at LOG_INTERVAL Hz while waiting
          • Returns 'O' (OK) or 'M' (MEM)
        """
        last_stream = 0.0
        while not self._stopped():
            now = time.time()
            if now - last_stream >= LOG_INTERVAL_MS / 1000.0:
                last_stream = now
                # Fake ambient pressure (sensor at rest ≈ 0–3 mmHg noise)
                p = max(0.0, round(random.gauss(1.2, 0.5), 2))
                self._send(f'IDLE,{p:.2f}\r\n'.encode())
            try:
                btn = self.btn_queue.get_nowait()
                if btn == 'OK':  return 'O'
                if btn == 'MEM': return 'M'
            except queue.Empty:
                pass
            time.sleep(0.005)  # delay(5)
        return None

    def _rx_line(self, timeout: float = 0.1) -> str:
        """Non-blocking read from rx_queue. Returns line or ''."""
        try:
            return self.rx_queue.get(timeout=timeout)
        except queue.Empty:
            return ''

    # ─────────────────────────────────────────────────────────────────────────
    #  EEPROM helpers
    # ─────────────────────────────────────────────────────────────────────────

    def _load_eeprom(self):
        """Mirrors loadFromEEPROM() — pre-populate with a few fake measurements."""
        self._eeprom_data = [
            {'SYS': 122, 'DIA': 78, 'PULSE': 74},
            {'SYS': 118, 'DIA': 74, 'PULSE': 72},
            {'SYS': 125, 'DIA': 81, 'PULSE': 76},
        ]
        self._meas_count = len(self._eeprom_data)

    def _store_measurement(self, sys_v: int, dia_v: int, pulse_v: int):
        """Mirrors storeMeasurement()."""
        entry = {'SYS': sys_v, 'DIA': dia_v, 'PULSE': pulse_v}
        if self._meas_count < MAX_MEASUREMENTS:
            self._eeprom_data.append(entry)
            self._meas_count += 1
        else:
            self._eeprom_data.pop(0)
            self._eeprom_data.append(entry)
        self._last_stored = self._current_id

    # ─────────────────────────────────────────────────────────────────────────
    #  Arduino logic thread  —  mirrors setup() + loop()
    # ─────────────────────────────────────────────────────────────────────────

    def _arduino_setup_and_loop(self):
        """
        Runs in daemon thread.  Mirrors:
          void setup() { ... }
          void loop()  { ... }
        """
        # ── setup() ──────────────────────────────────────────────────────────
        self._load_eeprom()      # loadFromEEPROM()

        # lcd.init(); lcd.backlight(); → backlight already "on" (LCD visible)
        # Serial.begin(9600); → port already open

        # LCD_DisplayCentered("Welcome", "BP Data Logger"); delay(2500)
        self._lcd_c('Welcome', 'BP Data Logger')
        self._update_status('● Starting up…')
        self._sleep(2.5)
        if self._stopped(): return

        # LCD_DisplayCentered("READY", "Press OK Start")
        self._lcd_c('READY', 'Press OK Start')
        self._update_status('● Press OK to start')

        # while (OK_LOW); while (OK_HIGH); debounce; while (OK_LOW)
        self._wait_btn(ok=True)
        if self._stopped(): return

        # ── loop() ───────────────────────────────────────────────────────────
        selection = 'MEASURING'   # enum Mode { MEASURING, MEMORY }

        while not self._stopped():
            # Build menu strings exactly as Arduino snprintf does
            if selection == 'MEASURING':
                l1, l2 = '> Measuring', '  Memory'
            else:
                l1, l2 = '  Measuring', '> Memory'

            self._lcd_c(l1, l2)
            self._update_status('● Main menu')

            btn = self._wait_btn(ok=True, scroll=True)
            if self._stopped(): return

            if btn == 'SCROLL':
                selection = 'MEMORY' if selection == 'MEASURING' else 'MEASURING'
            elif btn == 'OK':
                if selection == 'MEASURING':
                    self._measuring_mode()
                else:
                    self._memory_mode()

    # ─────────────────────────────────────────────────────────────────────────
    #  MeasuringMode()
    # ─────────────────────────────────────────────────────────────────────────

    def _measuring_mode(self):
        """Mirrors MeasuringMode() exactly."""

        # LCD_DisplayCentered("Entering", "Measure Mode"); delay(1200)
        self._lcd_c('Entering', 'Measure Mode')
        self._sleep(1.2)
        if self._stopped(): return

        # ── Handshake ─────────────────────────────────────────────────────
        self._lcd_c('Waiting for', 'PC Connection...')
        self._update_status('● HANDSHAKING…')
        connected  = False
        hs_start   = time.time()

        while not connected and time.time() - hs_start < 60.0:
            if self._stopped(): return

            # if (MEM button) → MemoryMode(); return
            b = self._poll_btn(mem=True)
            if b == 'MEM':
                self._memory_mode()
                return

            # if (Serial.available()) → read HANDSHAKE:REQ
            line = self._rx_line(timeout=0.05)
            if line:
                self._log_line(f'[RECV] {line}')
                if line == 'HANDSHAKE:REQ':
                    self._send(b'HANDSHAKE:ACK\r\n')
                    self._log_line('[SENT] HANDSHAKE:ACK')
                    connected = True

        if not connected:
            self._lcd_c('No PC found!', 'Check BT/port')
            self._sleep(2.5)
            return

        # LCD_DisplayCentered("Connected!", ""); delay(1000)
        self._lcd_c('Connected!', '')
        self._update_status('● CONNECTED')
        self._sleep(1.0)
        if self._stopped(): return

        # ── Main measurement loop ──────────────────────────────────────────
        while not self._stopped():

            # LCD_DisplayCentered("Put cuff on arm", "then press OK")
            self._lcd_c('Put cuff on arm', 'then press OK')
            self._update_status('● Waiting for OK…')

            # WaitForOKWithStream() — streams IDLE data
            btn = self._wait_ok_with_stream()
            if self._stopped(): return

            if btn == 'M':
                self._memory_mode()
                return

            # ── Measurement ───────────────────────────────────────────────
            self._lcd_c('MEASURING...', 'Please wait')
            self._current_id = self._meas_count + 1
            self._update_status(f'● MEASURING #{self._current_id}')

            # initSynth() → we use CSV data instead of real ADC
            abort = self._stream_measurement()

            if abort:
                continue   # loop back to "Put cuff on arm"

            # ── Wait for result ───────────────────────────────────────────
            self._lcd_c('Analysing...', 'Waiting result')
            self._update_status('● ANALYSING…')
            result = self._wait_for_result()

            if result == 'CAUTION':
                self._lcd_c('PUT CUFF WELL!', '')
                self._update_status('⚠ CAUTION')
                self._sleep(3.0)
                continue

            if result is None:
                self._lcd('No response', 'from server')
                self._update_status('⚠ No server response')
                self._sleep(3.0)
                continue

            if result == 'GOTO_MEMORY':
                self._memory_mode()
                return

            sys_v, dia_v, pulse_v = result

            # storeMeasurement(sys, dia, pulse)
            if self._current_id != self._last_stored:
                self._store_measurement(sys_v, dia_v, pulse_v)

            # LCD_DisplayCentered(l1, l2)
            self._lcd(f'BP {sys_v}/{dia_v} mmHg', f'Pulse {pulse_v} /min')
            self._update_status(f'✓ BP {sys_v}/{dia_v} · P {pulse_v}')

            # Serial.println("RESULT:ACK")
            self._send(b'RESULT:ACK\r\n')
            self._log_line('[SENT] RESULT:ACK')

            # Display result for up to 10 seconds
            # while (millis() - dispStart < 10000UL) { PollButtons }
            disp_start = time.time()
            while time.time() - disp_start < 10.0:
                if self._stopped(): return
                b = self._poll_btn(ok=True, mem=True)
                if b == 'OK':
                    break
                if b == 'MEM':
                    self._memory_mode()
                    return
                time.sleep(0.02)

    # ─────────────────────────────────────────────────────────────────────────
    #  Measurement data stream
    # ─────────────────────────────────────────────────────────────────────────

    def _stream_measurement(self) -> bool:
        """
        Mirrors the 65-second measurement while() loop.
        Returns True if aborted (MEM button), False if completed normally.
        """
        # Serial.println("~~~ Oscillometric Logger ~~~")
        # Serial.print("MEASUREMENT:START:"); Serial.println(id)
        # Serial.println("Time(ms),Pressure(mmHg)")
        self._send(b'~~~ Oscillometric Logger ~~~\r\n')
        self._send(f'MEASUREMENT:START:{self._current_id}\r\n'.encode())
        self._send(b'Time(ms),Pressure(mmHg)\r\n')
        self._log_line(f'[SENT] MEASUREMENT:START:{self._current_id}')

        for t_ms, pressure in self.data_rows:
            if self._stopped():
                self._send(b'MEASUREMENT:ABORT\r\n')
                return True

            # if (MEM button) → abort
            b = self._poll_btn(mem=True)
            if b == 'MEM':
                self._send(b'MEASUREMENT:ABORT\r\n')
                self._log_line('[SENT] MEASUREMENT:ABORT')
                self._lcd_c('Measurement', 'Aborted!')
                self._sleep(1.5)
                return True

            # Serial.print(elapsed); Serial.print(","); Serial.println(p, 2)
            self._send(f'{int(t_ms)},{pressure:.2f}\r\n'.encode())

            # Update status with current phase
            if t_ms < 3500:
                phase = 'INFLATING'
            elif t_ms < 18000:
                phase = 'STABILISING'
            elif t_ms < 60000:
                phase = 'CAPTURING'
            else:
                phase = 'FINALISING'
            self._update_status(f'● {phase}  {int(t_ms/1000)}s')

            time.sleep(0.1)   # LOG_INTERVAL = 100 ms

        # Serial.println("MEASUREMENT:END")
        self._send(b'MEASUREMENT:END\r\n')
        self._log_line('[SENT] MEASUREMENT:END')
        return False

    # ─────────────────────────────────────────────────────────────────────────
    #  Wait for result from app.py
    # ─────────────────────────────────────────────────────────────────────────

    def _wait_for_result(self):
        """
        Mirrors the result-waiting loop (up to 35 s).
        Returns:
          (sys, dia, pulse)  on success
          'CAUTION'          on cuff error
          'GOTO_MEMORY'      if MEM pressed
          None               on timeout
        """
        got_bp    = False
        sys_v = dia_v = pulse_v = 0
        start = time.time()

        while time.time() - start < 35.0:
            if self._stopped(): return None

            b = self._poll_btn(mem=True)
            if b == 'MEM':
                return 'GOTO_MEMORY'

            line = self._rx_line(timeout=0.05)
            if not line:
                continue

            self._log_line(f'[RECV] {line}')

            # if (msg.startsWith("CAUTION"))
            if line.startswith('CAUTION'):
                return 'CAUTION'

            # else if (msg.startsWith("BP"))
            # sscanf(msg.c_str(), "BP %d/%d", &s, &d)
            elif line.startswith('BP'):
                try:
                    body = line.replace('BP ', '').replace(' mmHg', '')
                    s, d = body.split('/')
                    sys_v, dia_v = int(s.strip()), int(d.strip())
                    got_bp = True
                except Exception:
                    pass

            # else if (msg.startsWith("Pulse"))
            # sscanf(msg.c_str(), "Pulse %d", &p)
            elif line.startswith('Pulse'):
                try:
                    pulse_v = int(line.split()[1])
                    if got_bp:
                        return (sys_v, dia_v, pulse_v)
                except Exception:
                    pass

        return None   # timeout

    # ─────────────────────────────────────────────────────────────────────────
    #  MemoryMode()
    # ─────────────────────────────────────────────────────────────────────────

    def _memory_mode(self):
        """Mirrors MemoryMode()."""
        view_sel = True   # True = "> View history"

        while not self._stopped():
            if view_sel:
                self._lcd('> View history', '  Clear history')
            else:
                self._lcd('  View history', '> Clear history')

            btn = self._wait_btn(ok=True, scroll=True, mem=True)
            if self._stopped() or btn is None: return

            if btn == 'SCROLL':
                view_sel = not view_sel

            elif btn == 'MEM':
                return

            elif btn == 'OK':
                if view_sel:
                    self._view_history()
                else:
                    self._lcd_c('Clearing past', 'Measurements...')
                    self._sleep(1.5)
                    if self._stopped(): return
                    self._eeprom_data.clear()
                    self._meas_count = 0
                    self._lcd_c('MEASUREMENTS', 'CLEARED')
                    self._sleep(1.5)

    # ─────────────────────────────────────────────────────────────────────────
    #  ViewHistory()
    # ─────────────────────────────────────────────────────────────────────────

    def _view_history(self):
        """Mirrors ViewHistory()."""
        if not self._eeprom_data:
            self._lcd_c('NO MEASUREMENT', 'TAKEN YET!')
            self._wait_btn(ok=True, mem=True)
            return

        idx    = len(self._eeprom_data) - 1
        detail = False

        while not self._stopped():
            m = self._eeprom_data[idx]
            if not detail:
                l1 = f'Measurement-{idx+1:02d}'
                l2 = f'BP {m["SYS"]}/{m["DIA"]} mmHg'
            else:
                l1 = f'BP {m["SYS"]}/{m["DIA"]} mmHg'
                l2 = f'Pulse {m["PULSE"]}/min'

            self._lcd(l1, l2)

            btn = self._wait_btn(ok=True, scroll=True, mem=True)
            if self._stopped() or btn is None: return

            if btn == 'SCROLL':
                idx -= 1
                if idx < 0:
                    idx = len(self._eeprom_data) - 1
                detail = False
            elif btn == 'OK':
                detail = not detail
            elif btn == 'MEM':
                return

    # ─────────────────────────────────────────────────────────────────────────
    #  Serial log
    # ─────────────────────────────────────────────────────────────────────────

    def _log_line(self, msg: str):
        """Thread-safe: schedule log write on main thread via root.after."""
        self.root.after(0, lambda m=msg: self._do_log(m))

    def _do_log(self, msg: str):
        try:
            self._log.config(state='normal')
            self._log.insert('end', msg + '\n')
            self._log.see('end')
            n = int(self._log.index('end-1c').split('.')[0])
            if n > 60:
                self._log.delete('1.0', f'{n-60}.0')
            self._log.config(state='disabled')
        except tk.TclError:
            pass

    # ─────────────────────────────────────────────────────────────────────────
    #  Window close
    # ─────────────────────────────────────────────────────────────────────────

    def _on_close(self):
        self._stop_evt.set()
        if self.ser:
            try: self.ser.close()
            except: pass
        self.root.destroy()


# ── Entry point ───────────────────────────────────────────────────────────────

if __name__ == '__main__':
    root = tk.Tk()
    BPSimulator(root)
    root.mainloop()
