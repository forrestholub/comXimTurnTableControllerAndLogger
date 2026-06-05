"""ComXim Turntable Controller with Position Logger"""

import tkinter as tk
from tkinter import ttk, filedialog, messagebox, scrolledtext
import threading
import time
import math
import re
import serial
import serial.tools.list_ports
import csv
import os
from datetime import datetime

COMMON_BAUDS = ['9600', '115200', ]
# Estimated round-trip time (seconds) for one CT+ command at typical USB-serial latency.
# Increase this if your hardware is slower; decrease if responses as faster.
SERIAL_LATENCY = 0.4
# How many CT+TURNSINGLE units equal one physical degree.
# Set to 2 if the turntable only reaches half the expected angle (0.5°/unit firmware).
STEPS_PER_DEGREE = 2
PROFILES = ['Pendulum', 'CW-360', 'CCW-360', 'Half-Pendulum']

# Total steps for one full cycle per profile
CYCLE_STEPS = {
    'Pendulum': 720,      # 4 legs × 180°
    'CW-360': 360,
    'CCW-360': 360,
    'Half-Pendulum': 360, # 4 legs × 90°
}

# (direction, num_steps) per leg; direction 0=CW(+), 1=CCW(-)
LEGS = {
    'Pendulum':     [(0, 180), (1, 180), (1, 180), (0, 180)],
    'CW-360':       [(0, 360)],
    'CCW-360':      [(1, 360)],
    'Half-Pendulum': [(0, 90), (1, 90), (1, 90), (0, 90)],
}


def compute_step_angle(profile, cycle_time, serial_latency=SERIAL_LATENCY):
    """Return the finest step angle (degrees) that keeps serial latency from being the bottleneck.

    The returned angle is the smallest integer degree value >= the minimum needed
    that divides evenly into every leg in the profile, so total rotation is exact.
    Also returns (step_angle, num_commands, pause_per_cmd).
    """
    total_degrees = CYCLE_STEPS[profile]
    max_commands = cycle_time / serial_latency           # real limit set by hardware
    min_angle = total_degrees / max_commands             # smallest angle that fits

    leg_sizes = [n for _, n in LEGS[profile]]
    gcd = leg_sizes[0]
    for s in leg_sizes[1:]:
        gcd = math.gcd(gcd, s)                          # all legs share this GCD

    # Find the smallest divisor of gcd that is >= min_angle.
    # A divisor of gcd is also a divisor of every leg, so rotation is always exact.
    # Cap at gcd itself — if min_angle exceeds gcd the hardware is the hard limit
    # and we send one command per leg (gcd degrees each).
    step_angle = min(gcd, max(1, math.ceil(min_angle)))
    while gcd % step_angle != 0:
        step_angle += 1

    num_commands = total_degrees // step_angle
    pause = max(0.0, cycle_time / num_commands - serial_latency)
    return step_angle, num_commands, pause


def to_0_360(deg):
    return deg % 360


def quadrant(deg_0_360):
    if deg_0_360 < 90:
        return 1
    elif deg_0_360 < 180:
        return 2
    elif deg_0_360 < 270:
        return 3
    else:
        return 4


# ── Serial ────────────────────────────────────────────────────────────────────

class SerialManager:
    def __init__(self, log_cb=None):
        self._port = None
        self._lock = threading.Lock()
        self._log_cb = log_cb  # callable(direction, text) or None

    def set_log_cb(self, cb):
        self._log_cb = cb

    def _log(self, direction, text):
        if self._log_cb:
            ts = datetime.now().strftime('%H:%M:%S.%f')[:-3]
            self._log_cb('[{}] {} {}'.format(ts, direction, text))

    @property
    def connected(self):
        return self._port is not None and self._port.is_open

    def connect(self, port_name, baud):
        # Open with DTR de-asserted so the reset pulse is deliberate, not accidental.
        self._port = serial.Serial(port_name, int(baud), timeout=2.0, dsrdtr=False)
        self._port.dtr = False
        self._log('---', 'Port opened: {} @ {}'.format(port_name, baud))
        self._log('---', 'Config: bytesize={} parity={} stopbits={} xonxoff={} rtscts={} dsrdtr={}'.format(
            self._port.bytesize, self._port.parity, self._port.stopbits,
            self._port.xonxoff, self._port.rtscts, self._port.dsrdtr,
        ))
        self._log('---', 'Lines on open: CTS={} DSR={} CD={} RI={}'.format(
            self._port.cts, self._port.dsr, self._port.cd, self._port.ri,
        ))
        # Pulse DTR high → low to trigger MCU reset, then wait for boot.
        self._log('---', 'Pulsing DTR to reset MCU…')
        self._port.dtr = True
        time.sleep(0.15)
        self._port.dtr = False
        time.sleep(3.0)
        self._log('---', 'Lines after reset+boot: CTS={} DSR={} CD={} RI={}'.format(
            self._port.cts, self._port.dsr, self._port.cd, self._port.ri,
        ))
        boot_n = self._port.in_waiting
        if boot_n:
            boot_raw = self._port.read(boot_n)
            self._log('---', 'Boot data ({} bytes): {} hex={}'.format(
                boot_n,
                repr(boot_raw.decode('latin-1', errors='ignore')),
                boot_raw.hex(),
            ))
        else:
            self._log('---', 'No boot data received during boot wait')
        self._port.reset_input_buffer()

    def disconnect(self):
        with self._lock:
            if self._port and self._port.is_open:
                self._port.close()
                self._log('---', 'Port closed')
            self._port = None

    def flush_input(self):
        with self._lock:
            if self._port and self._port.is_open:
                n = self._port.in_waiting
                if n:
                    flushed = self._port.read(n).decode('latin-1', errors='ignore')
                    self._log('FLS', 'Flushed {} bytes: {}'.format(n, repr(flushed)))
                self._port.reset_input_buffer()

    def _exchange(self, cmd, timeout=2.0):
        """Send cmd, return (ok, raw_buf). Caller must hold _lock."""
        self._port.reset_input_buffer()
        raw_cmd = (cmd + '\r\n').encode('latin-1')
        self._log('SND', '{!r}  hex={}'.format(cmd, raw_cmd.hex()))
        n_written = self._port.write(raw_cmd)
        if n_written != len(raw_cmd):
            self._log('ERR', 'Short write: sent {} of {} bytes'.format(n_written, len(raw_cmd)))
        # Use blocking read(1) with a short port timeout rather than polling
        # in_waiting, which is unreliable on many Windows USB-serial drivers.
        prev_timeout = self._port.timeout
        self._port.timeout = 0.05  # 50 ms per read() call
        deadline = time.time() + timeout
        buf = ''
        checked_waiting = False
        try:
            while time.time() < deadline:
                raw = self._port.read(256)
                if not raw:
                    if not checked_waiting and (time.time() - (deadline - timeout)) > 0.15:
                        self._log('DBG', 'in_waiting after 150ms: {} — Lines: CTS={} DSR={} CD={}'.format(
                            self._port.in_waiting, self._port.cts, self._port.dsr, self._port.cd,
                        ))
                        checked_waiting = True
                    continue
                chunk = raw.decode('latin-1', errors='ignore')
                # Heartbeat '#' bytes are normal background noise — log separately.
                hb = chunk.count('#')
                if hb:
                    self._log('HBT', 'x{}'.format(hb))
                chunk = chunk.replace('#', '')
                if chunk:
                    buf += chunk
                    self._log('RCV', repr(chunk))
                if 'CR+OK;' in buf:
                    return True, buf
                if 'CR+ERR=' in buf:
                    return False, buf
        finally:
            self._port.timeout = prev_timeout
        self._log('TMO', 'Timeout after {:.1f}s — buf so far: {}'.format(timeout, repr(buf)))
        return False, buf

    def send_raw(self, raw_bytes):
        """Write bytes directly without waiting for a response. Used for blind init commands."""
        with self._lock:
            if self._port and self._port.is_open:
                self._log('SND', '(raw) ' + repr(raw_bytes.strip()))
                self._port.write(raw_bytes.encode('latin-1') if isinstance(raw_bytes, str) else raw_bytes)

    def send(self, cmd, timeout=2.0):
        with self._lock:
            if not self.connected:
                self._log('ERR', 'send() called while disconnected')
                return False, 'not connected'
            return self._exchange(cmd, timeout)

    def query_offset(self, timeout=2.0):
        """Return signed offset degrees from CT+GETOFFSETANGLE(), or None."""
        with self._lock:
            if not self.connected:
                return None
            ok, raw = self._exchange('CT+GETOFFSETANGLE();', timeout)
            if not ok:
                return None
            m = re.search(r'OffsetAngle\s*=\s*([+-]?\d+\.?\d*)', raw)
            return float(m.group(1)) if m else None


# ── Motion ────────────────────────────────────────────────────────────────────

class MotionController:
    def __init__(self, serial_mgr, get_pos, set_pos):
        self._serial = serial_mgr
        self._get_pos = get_pos
        self._set_pos = set_pos
        self._stop = threading.Event()
        self._thread = None

    @property
    def running(self):
        return self._thread is not None and self._thread.is_alive()

    def start(self, profile, cycle_time):
        self._stop.clear()
        self._thread = threading.Thread(
            target=self._run, args=(profile, float(cycle_time)), daemon=True
        )
        self._thread.start()

    def stop(self):
        self._stop.set()
        threading.Thread(
            target=self._serial.send, args=('CT+SETSTOP();',), kwargs={'timeout': 1.0}, daemon=True
        ).start()

    def _step(self, direction, step_angle, step_budget):
        """Send one step of step_angle degrees, sleep remainder of step_budget. Returns False if stopped."""
        if self._stop.is_set():
            return False
        t0 = time.time()
        ok, _ = self._serial.send(
            'CT+TURNSINGLE({},{:.1f});'.format(direction, step_angle * STEPS_PER_DEGREE),
            timeout=max(2.0, step_budget),
        )
        if ok:
            delta = step_angle if direction == 0 else -step_angle
            self._set_pos(self._get_pos() + delta)
        end = t0 + step_budget
        while time.time() < end:
            if self._stop.is_set():
                return False
            time.sleep(min(0.02, end - time.time()))
        return True

    def _run(self, profile, cycle_time):
        step_angle, num_commands, pause = compute_step_angle(profile, cycle_time)
        step_budget = cycle_time / num_commands  # serial + sleep budget per command
        reset_after = profile in ('CW-360', 'CCW-360')
        while not self._stop.is_set():
            for direction, n_degrees in LEGS[profile]:
                for _ in range(n_degrees // step_angle):
                    if not self._step(direction, step_angle, step_budget):
                        return
            if reset_after:
                self._set_pos(0.0)


# ── Logger ────────────────────────────────────────────────────────────────────

class Logger:
    FIELDS = [
        'date', 'time', 'datetime',
        'position_sw', 'position_getoffset',
        'degrees_0_360_sw', 'degrees_0_360_getoffset',
        'quadrant_sw', 'quadrant_getoffset',
        'rotation_profile', 'cycle_time_sec',
    ]

    def __init__(self):
        self._file = None
        self._writer = None
        self._timer = None
        self._running = False
        self.filepath = ''
        self.recent_rows = []
        self._serial = None
        self._get_pos = None
        self._profile = ''
        self._cycle_time = 0.0
        self._on_row = None

    def start(self, log_dir, serial_mgr, get_pos, profile, cycle_time, on_row_cb):
        os.makedirs(log_dir, exist_ok=True)
        fname = datetime.now().strftime('%Y-%m-%d_%H-%M-%S.csv')
        self.filepath = os.path.join(log_dir, fname)
        self._file = open(self.filepath, 'w', newline='', encoding='utf-8')
        self._writer = csv.DictWriter(self._file, fieldnames=self.FIELDS)
        self._writer.writeheader()
        self._serial = serial_mgr
        self._get_pos = get_pos
        self._profile = profile
        self._cycle_time = cycle_time
        self._on_row = on_row_cb
        self._running = True
        self.recent_rows = []
        self._schedule()

    def stop(self):
        self._running = False
        if self._timer:
            self._timer.cancel()
            self._timer = None
        if self._file:
            self._file.close()
            self._file = None

    def _schedule(self):
        self._timer = threading.Timer(1.0, self._tick)
        self._timer.daemon = True
        self._timer.start()

    def _tick(self):
        if not self._running:
            return
        now = datetime.now()
        pos_sw = self._get_pos()
        pos_off = self._serial.query_offset()

        d360_sw = round(to_0_360(pos_sw), 2)
        d360_off = round(to_0_360(pos_off), 2) if pos_off is not None else ''

        row = {
            'date': now.strftime('%Y-%m-%d'),
            'time': now.strftime('%H:%M:%S'),
            'datetime': now.strftime('%Y-%m-%d %H:%M:%S'),
            'position_sw': round(pos_sw, 2),
            'position_getoffset': round(pos_off, 2) if pos_off is not None else '',
            'degrees_0_360_sw': d360_sw,
            'degrees_0_360_getoffset': d360_off,
            'quadrant_sw': quadrant(d360_sw),
            'quadrant_getoffset': quadrant(float(d360_off)) if d360_off != '' else '',
            'rotation_profile': self._profile,
            'cycle_time_sec': self._cycle_time,
        }
        self._writer.writerow(row)
        self._file.flush()
        self.recent_rows.append(row)
        if len(self.recent_rows) > 10:
            self.recent_rows.pop(0)
        if self._on_row:
            self._on_row(row)
        if self._running:
            self._schedule()


# ── GUI ───────────────────────────────────────────────────────────────────────

class App(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title('ComXim Turntable Controller')
        self.resizable(False, False)

        self._serial = SerialManager()
        self._pos_sw = 0.0
        self._pos_lock = threading.Lock()
        self._motion = MotionController(self._serial, self._get_pos, self._set_pos)
        self._logger = Logger()

        self._build_ui()
        self._serial.set_log_cb(self._on_serial_log)
        self._refresh_ports()
        self._set_ui_state('disconnected')
        self.protocol('WM_DELETE_WINDOW', self._on_close)

    def _get_pos(self):
        with self._pos_lock:
            return self._pos_sw

    def _set_pos(self, val):
        with self._pos_lock:
            self._pos_sw = val

    # ── build ─────────────────────────────────────────────────────────────────

    def _build_ui(self):
        pad = {'padx': 10, 'pady': 5}

        # CONNECTION
        cf = ttk.LabelFrame(self, text='Connection', padding=8)
        cf.grid(row=0, column=0, sticky='ew', **pad)

        ttk.Label(cf, text='Port:').grid(row=0, column=0, sticky='w')
        self._port_var = tk.StringVar()
        self._port_cb = ttk.Combobox(cf, textvariable=self._port_var, width=10, state='readonly')
        self._port_cb.grid(row=0, column=1, padx=(2, 12))

        ttk.Label(cf, text='Baud:').grid(row=0, column=2, sticky='w')
        self._baud_var = tk.StringVar(value='115200')
        ttk.Combobox(
            cf, textvariable=self._baud_var, values=COMMON_BAUDS, width=9, state='readonly'
        ).grid(row=0, column=3, padx=(2, 12))

        ttk.Button(cf, text='Refresh', command=self._refresh_ports).grid(row=0, column=4, padx=(0, 6))
        self._connect_btn = ttk.Button(cf, text='Connect', command=self._toggle_connect, width=12)
        self._connect_btn.grid(row=0, column=5)

        self._status_var = tk.StringVar(value='● Disconnected')
        self._status_lbl = ttk.Label(cf, textvariable=self._status_var, foreground='red')
        self._status_lbl.grid(row=1, column=0, columnspan=6, sticky='w', pady=(4, 0))

        # CONTROL
        ctrl = ttk.LabelFrame(self, text='Control', padding=8)
        ctrl.grid(row=1, column=0, sticky='ew', **pad)

        ttk.Label(ctrl, text='Profile:').grid(row=0, column=0, sticky='w')
        self._profile_var = tk.StringVar(value='Pendulum')
        self._profile_cb = ttk.Combobox(
            ctrl, textvariable=self._profile_var, values=PROFILES, width=14, state='readonly'
        )
        self._profile_cb.grid(row=0, column=1, padx=(2, 16))

        ttk.Label(ctrl, text='Cycle time:').grid(row=0, column=2, sticky='w')
        self._cycle_var = tk.StringVar(value='200')
        self._cycle_entry = ttk.Entry(ctrl, textvariable=self._cycle_var, width=7)
        self._cycle_entry.grid(row=0, column=3, padx=2)
        ttk.Label(ctrl, text='s').grid(row=0, column=4, sticky='w')

        bf = ttk.Frame(ctrl)
        bf.grid(row=1, column=0, columnspan=5, pady=(8, 4))
        self._start_btn = ttk.Button(bf, text='Start', command=self._on_start, width=10)
        self._start_btn.grid(row=0, column=0, padx=4)
        self._stop_btn = ttk.Button(bf, text='Stop', command=self._on_stop, width=10)
        self._stop_btn.grid(row=0, column=1, padx=4)
        self._reset_btn = ttk.Button(bf, text='Reset', command=self._on_reset, width=10)
        self._reset_btn.grid(row=0, column=2, padx=4)

        self._step_info_var = tk.StringVar(value='')
        ttk.Label(bf, textvariable=self._step_info_var, foreground='gray').grid(
            row=0, column=3, padx=(12, 4), sticky='w'
        )

        # Update step info whenever profile or cycle time changes
        self._profile_var.trace_add('write', lambda *_: self._update_step_info())
        self._cycle_var.trace_add('write', lambda *_: self._update_step_info())
        self.after(100, self._update_step_info)

        pf = ttk.Frame(ctrl)
        pf.grid(row=2, column=0, columnspan=5, sticky='ew', pady=(6, 2))
        ttk.Label(pf, text='position_sw:').grid(row=0, column=0, sticky='w', padx=(0, 6))
        self._pos_sw_lbl = ttk.Label(pf, text='--', width=28, relief='sunken', anchor='w')
        self._pos_sw_lbl.grid(row=0, column=1, padx=(0, 16))
        ttk.Label(pf, text='position_getoffset:').grid(row=0, column=2, sticky='w', padx=(0, 6))
        self._pos_off_lbl = ttk.Label(pf, text='--', width=28, relief='sunken', anchor='w')
        self._pos_off_lbl.grid(row=0, column=3)

        # LOG
        lf = ttk.LabelFrame(self, text='Log', padding=8)
        lf.grid(row=2, column=0, sticky='ew', **pad)
        lf.columnconfigure(1, weight=1)

        default_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'logs')
        self._log_dir_var = tk.StringVar(value=default_dir)
        ttk.Label(lf, text='Save to:').grid(row=0, column=0, sticky='w')
        ttk.Entry(lf, textvariable=self._log_dir_var, width=52).grid(
            row=0, column=1, sticky='ew', padx=6
        )
        ttk.Button(lf, text='Browse…', command=self._browse_log_dir).grid(row=0, column=2)

        self._file_lbl = ttk.Label(lf, text='No active log.', foreground='gray')
        self._file_lbl.grid(row=1, column=0, columnspan=3, sticky='w', pady=(2, 6))

        cols = ('time', 'pos_sw', 'pos_off', 'sw_360', 'off_360', 'q_sw', 'q_off')
        hdrs = ('Time', 'SW°', 'Offset°', 'SW 0-360', 'Off 0-360', 'Q(SW)', 'Q(Off)')
        widths = [74, 68, 74, 82, 82, 56, 56]
        self._tree = ttk.Treeview(lf, columns=cols, show='headings', height=10)
        for col, hdr, w in zip(cols, hdrs, widths):
            self._tree.heading(col, text=hdr)
            self._tree.column(col, width=w, anchor='center', stretch=False)
        self._tree.grid(row=2, column=0, columnspan=3, sticky='ew')
        vsb = ttk.Scrollbar(lf, orient='vertical', command=self._tree.yview)
        vsb.grid(row=2, column=3, sticky='ns')
        self._tree.configure(yscrollcommand=vsb.set)

        # SERIAL DEBUG LOG
        df = ttk.LabelFrame(self, text='Serial Debug Log', padding=8)
        df.grid(row=3, column=0, sticky='ew', **pad)
        df.columnconfigure(0, weight=1)

        self._debug_txt = scrolledtext.ScrolledText(
            df, height=8, state='disabled', font=('Courier', 8), wrap='none'
        )
        self._debug_txt.grid(row=0, column=0, sticky='ew')
        self._debug_txt.tag_configure('SND', foreground='#0066cc')
        self._debug_txt.tag_configure('RCV', foreground='#008800')
        self._debug_txt.tag_configure('TMO', foreground='#cc0000')
        self._debug_txt.tag_configure('ERR', foreground='#cc0000')
        self._debug_txt.tag_configure('DRP', foreground='#ff8800')
        self._debug_txt.tag_configure('FLS', foreground='#888888')
        self._debug_txt.tag_configure('---', foreground='#888888')

        ttk.Button(df, text='Clear', command=self._clear_debug).grid(
            row=1, column=0, sticky='e', pady=(4, 0)
        )

    # ── helpers ───────────────────────────────────────────────────────────────

    def _on_serial_log(self, line):
        """Receive a serial log line from any thread and append to the debug widget."""
        self.after(0, self._append_debug, line)

    def _append_debug(self, line):
        tag = line[10:13] if len(line) > 13 else ''
        self._debug_txt.configure(state='normal')
        self._debug_txt.insert('end', line + '\n', tag)
        self._debug_txt.see('end')
        # Keep at most 500 lines
        lines = int(self._debug_txt.index('end-1c').split('.')[0])
        if lines > 500:
            self._debug_txt.delete('1.0', '{}.0'.format(lines - 500))
        self._debug_txt.configure(state='disabled')

    def _clear_debug(self):
        self._debug_txt.configure(state='normal')
        self._debug_txt.delete('1.0', 'end')
        self._debug_txt.configure(state='disabled')

    def _refresh_ports(self):
        ports = [p.device for p in serial.tools.list_ports.comports()]
        self._port_cb['values'] = ports
        if ports and not self._port_var.get():
            self._port_var.set(ports[0])

    def _set_ui_state(self, state):
        if state == 'disconnected':
            self._connect_btn.configure(text='Connect')
            self._status_var.set('● Disconnected')
            self._status_lbl.configure(foreground='red')
            self._start_btn.state(['disabled'])
            self._stop_btn.state(['disabled'])
            self._reset_btn.state(['disabled'])
            self._profile_cb.state(['!disabled'])
            self._cycle_entry.state(['!disabled'])
        elif state == 'connected':
            self._connect_btn.configure(text='Disconnect')
            self._status_var.set('● Connected')
            self._status_lbl.configure(foreground='green')
            self._start_btn.state(['!disabled'])
            self._stop_btn.state(['disabled'])
            self._reset_btn.state(['!disabled'])
            self._profile_cb.state(['!disabled'])
            self._cycle_entry.state(['!disabled'])
        elif state == 'running':
            self._start_btn.state(['disabled'])
            self._stop_btn.state(['!disabled'])
            self._reset_btn.state(['disabled'])
            self._profile_cb.state(['disabled'])
            self._cycle_entry.state(['disabled'])

    def _update_step_info(self):
        try:
            ct = float(self._cycle_var.get())
            if ct <= 0:
                raise ValueError
        except ValueError:
            self._step_info_var.set('')
            return
        profile = self._profile_var.get()
        step_angle, num_commands, pause = compute_step_angle(profile, ct)
        self._step_info_var.set(
            'step={}°  cmds={}  sleep/cmd={:.3f}s'.format(step_angle, num_commands, pause)
        )

    @staticmethod
    def _fmt_pos(signed_deg):
        d360 = to_0_360(signed_deg)
        return '{:+.1f}°   ({:.1f}°)   Q{}'.format(signed_deg, d360, quadrant(d360))

    # ── actions ───────────────────────────────────────────────────────────────

    def _toggle_connect(self):
        if self._serial.connected:
            self._disconnect()
        else:
            self._connect()

    def _connect(self):
        port = self._port_var.get()
        baud = self._baud_var.get()
        if not port:
            messagebox.showerror('Error', 'Select a COM port first.')
            return
        try:
            self._serial.connect(port, int(baud))
        except Exception as e:
            messagebox.showerror('Connection Error', str(e))
            return

        # Use GETFWV as the handshake — it always returns a readable string + CR+OK;
        # Retry up to 3 times in case the first response is dropped on port open
        ok = False
        for _ in range(3):
            ok, _ = self._serial.send('CT+GETFWV();', timeout=3.0)
            if ok:
                break
            time.sleep(0.3)

        if not ok:
            self._serial.disconnect()
            messagebox.showerror(
                'Error', 'No response from turntable.\nCheck COM port and baud rate.\n\nSee Serial Debug Log for details.'
            )
            return

        self._serial.send('CT+HEARTBEAT(0);')
        self._serial.send('CT+SPKMUTE(1);')
        self._serial.send('CT+SETSPEED(127);')
        self._serial.send('CT+SETZERO();')
        self._set_pos(0.0)
        self._pos_sw_lbl.configure(text=self._fmt_pos(0.0))
        self._set_ui_state('connected')

    def _disconnect(self):
        if self._motion.running:
            self._on_stop()
        self._serial.disconnect()
        self._set_ui_state('disconnected')
        self._pos_sw_lbl.configure(text='--')
        self._pos_off_lbl.configure(text='--')

    def _on_start(self):
        try:
            cycle_time = float(self._cycle_var.get())
            if cycle_time <= 0:
                raise ValueError
        except ValueError:
            messagebox.showerror('Error', 'Cycle time must be a positive number.')
            return
        profile = self._profile_var.get()
        self._set_pos(0.0)
        self._motion.start(profile, cycle_time)
        self._logger.start(
            log_dir=self._log_dir_var.get(),
            serial_mgr=self._serial,
            get_pos=self._get_pos,
            profile=profile,
            cycle_time=cycle_time,
            on_row_cb=self._on_log_row,
        )
        self._file_lbl.configure(
            text='Saving: {}'.format(self._logger.filepath), foreground='black'
        )
        self._set_ui_state('running')

    def _on_stop(self):
        self._motion.stop()
        self._logger.stop()
        self._file_lbl.configure(
            text='Saved:  {}'.format(self._logger.filepath), foreground='gray'
        )
        self._set_ui_state('connected')

    def _on_reset(self):
        self._serial.send('CT+TOZERO();', timeout=5.0)
        self._set_pos(0.0)
        self._pos_sw_lbl.configure(text=self._fmt_pos(0.0))
        self._pos_off_lbl.configure(text='--')

    def _browse_log_dir(self):
        d = filedialog.askdirectory(initialdir=self._log_dir_var.get())
        if d:
            self._log_dir_var.set(d)

    def _on_log_row(self, row):
        self.after(0, self._update_ui_from_row, row)

    def _update_ui_from_row(self, row):
        pos_sw = row['position_sw']
        pos_off = row['position_getoffset']
        d360_sw = row['degrees_0_360_sw']
        d360_off = row['degrees_0_360_getoffset']

        self._pos_sw_lbl.configure(
            text='{:+.1f}°   ({:.1f}°)   Q{}'.format(pos_sw, d360_sw, row['quadrant_sw'])
        )
        if pos_off != '':
            self._pos_off_lbl.configure(
                text='{:+.1f}°   ({:.1f}°)   Q{}'.format(
                    pos_off, float(d360_off), row['quadrant_getoffset']
                )
            )
        else:
            self._pos_off_lbl.configure(text='N/A')

        tree_vals = (
            row['time'],
            '{:+.2f}'.format(pos_sw),
            '{:+.2f}'.format(pos_off) if pos_off != '' else '',
            '{:.2f}'.format(d360_sw),
            '{:.2f}'.format(float(d360_off)) if d360_off != '' else '',
            row['quadrant_sw'],
            row['quadrant_getoffset'],
        )
        self._tree.insert('', 'end', values=tree_vals)
        children = self._tree.get_children()
        if len(children) > 10:
            self._tree.delete(children[0])
        self._tree.yview_moveto(1.0)

    def _on_close(self):
        if self._motion.running:
            self._on_stop()
        if self._serial.connected:
            self._serial.disconnect()
        self.destroy()


if __name__ == '__main__':
    App().mainloop()
