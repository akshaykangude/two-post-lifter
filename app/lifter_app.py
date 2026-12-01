#!/usr/bin/env python3
"""
TWO-POST LIFTER — Control & Animation App
=========================================
Talks to the lifter controller (ESP32 Wi-Fi bridge -> Arduino Mega 2560)
over Wi-Fi (TCP, port 5000). Default address: lifter.local
Tick "Simulator" to run everything with no hardware.

Requires only the Python standard library (tkinter). Python 3.8+.
    python lifter_app.py
"""
import json
import math
import os
import queue
import socket
import subprocess
import threading
import time
import tkinter as tk
from tkinter import ttk, messagebox, filedialog

from lifter_sim import SimLink, DEFAULT_PARAMS

# Windows: switch the Mobile Hotspot on if it is off (Windows turns it off by itself after
# a few minutes with no device connected, e.g. while the lifter is powered down)
HOTSPOT_PS = r"""
$ErrorActionPreference='Stop'
try {
 Add-Type -AssemblyName System.Runtime.WindowsRuntime
 $m=([System.WindowsRuntimeSystemExtensions].GetMethods()|?{$_.Name -eq 'AsTask' -and $_.GetParameters().Count -eq 1 -and $_.GetParameters()[0].ParameterType.Name -eq 'IAsyncOperation`1'})[0]
 function Await($op,$t){$k=$m.MakeGenericMethod($t).Invoke($null,@($op));$k.Wait(-1)|Out-Null;$k.Result}
 $null=[Windows.Networking.Connectivity.NetworkInformation,Windows.Networking.Connectivity,ContentType=WindowsRuntime]
 $null=[Windows.Networking.NetworkOperators.NetworkOperatorTetheringManager,Windows.Networking.NetworkOperators,ContentType=WindowsRuntime]
 $p=[Windows.Networking.Connectivity.NetworkInformation]::GetInternetConnectionProfile()
 if(-not $p){$p=[Windows.Networking.Connectivity.NetworkInformation]::GetConnectionProfiles()|?{$_.GetNetworkConnectivityLevel() -ne 0}|select -First 1}
 if(-not $p){'NOSRC';exit}
 $tm=[Windows.Networking.NetworkOperators.NetworkOperatorTetheringManager]::CreateFromConnectionProfile($p)
 if($tm.TetheringOperationalState -eq 1){'ON';exit}
 $r=Await ($tm.StartTetheringAsync()) ([Windows.Networking.NetworkOperators.NetworkOperatorTetheringOperationResult])
 if($r.Status -eq 0){'STARTED'}else{'FAIL '+$r.Status+' '+$r.AdditionalErrorMessage}
} catch {'ERR '+$_.Exception.Message}
"""

APP_DIR = os.path.dirname(os.path.abspath(__file__))
PARAM_FILE = os.path.join(APP_DIR, "lifter_params.json")

# ------------------------------------------------------------------ colours
C = dict(
    bg="#0d1117", panel="#161b22", panel2="#1c2330", grid="#222b36", line="#30363d",
    text="#e6edf3", dim="#8b949e", accent="#58a6ff",
    post="#56677a", steel="#8b98a5", chrome="#d0d7de", carriage="#f0883e",
    fork="#e3b341", rail="#3b4452", motor="#388bfd", driver="#a371f7",
    ok="#2ea043", trip="#f85149", byp="#d29922", off="#2d333b",
    hyd="#1f6feb", oil="#bc4c00", board="#0e7a6d", mega="#00979d",
)
FORK_NAMES = ["P1 FRONT", "P1 REAR", "P2 FRONT", "P2 REAR"]   # FRONT = operator side of the pallet

# machine geometry (mm) — animation is drawn to scale from these
GEO_DEF = {"post_gap": 2700.0, "post_w": 250.0, "post_h": 2400.0, "lift_h": 1500.0, "fork_min_h": 60.0,
           "car_h": 450.0, "car_d": 150.0, "fork_closed": 500.0, "fork_open": 1000.0,
           "fork_w": 120.0, "fork_t": 45.0, "fork_spacing": 600.0,
           "pal_l": 1200.0, "pal_w": 1000.0, "pal_h": 144.0}
GEO_FIELDS = [("post_gap", "Distance between posts (inner faces)"),
              ("post_w", "Post width"), ("post_h", "Post height"),
              ("lift_h", "Lifting height (hydraulic stroke)"),
              ("fork_min_h", "Fork height from floor at bottom"),
              ("car_h", "Carriage height"), ("car_d", "Carriage depth (post face to fork root)"),
              ("fork_closed", "Fork length — compressed (closed)"),
              ("fork_open", "Fork length — fully open"),
              ("fork_w", "Fork width"), ("fork_t", "Fork thickness"),
              ("fork_spacing", "Front–rear fork spacing (centre to centre)"),
              ("pal_l", "Pallet length (between posts)"), ("pal_w", "Pallet width (front–rear)"),
              ("pal_h", "Pallet height")]

# Mega pin map: every value is the real Mega pin number (D2-D53, A0-A15 = 54-69), 255 = none
PIN_IN = [("top", "Lift TOP limit SW"), ("bot", "Lift BOTTOM limit SW"),
          ("mf", "Master FWD button / selector FWD"), ("mb", "Master BACK button / selector BACK"),
          ("estop", "E-STOP")] + \
         [(f"f{i+1}{t}", f"F{i+1} {FORK_NAMES[i]} {'front LS (open)' if t == 'f' else 'back LS (closed/home)'}")
          for i in range(4) for t in ("f", "b")]
PIN_OUT = [("up", "Lift UP relay"), ("dn", "Lift DOWN relay"), ("up2", "UP mirror (2nd valve)"),
           ("dn2", "DOWN mirror (2nd valve)"), ("pump", "Pump contactor"), ("ready", "READY lamp"),
           ("lr", "RED lamp (stop / fault)"), ("lg", "GREEN lamp (ready)"), ("lb", "BLUE lamp (operating)")]
PIN_MOT = [(f"{t}{i+1}", f"F{i+1} {FORK_NAMES[i]} motor {'PWM' if t == 'p' else 'DIR'}")
           for i in range(4) for t in ("p", "d")]
RESERVED = {0, 1, 13, 18, 19}                  # USB serial, status LED, ESP32 link
ALL_PINS = [p for p in range(2, 70) if p not in RESERVED]
PWM_PINS = list(range(2, 13)) + [44, 45, 46]


def pin_txt(c):
    c = int(c)
    if c == 255:
        return "none"
    return f"A{c - 54}" if c >= 54 else f"D{c}"


PIN_CHOICES = [pin_txt(p) for p in ALL_PINS] + ["none"]
PWM_CHOICES = [pin_txt(p) for p in PWM_PINS] + ["none"]


def txt_pin(t):
    t = t.strip().upper()
    if t in ("NONE", ""):
        return 255
    if t.startswith("A"):
        return 54 + int(t[1:])
    if t.startswith("D"):
        return int(t[1:])
    raise ValueError(t)


def migrate_pins(pins):
    """old files stored offsets (inputs from D38, outputs from D22); convert to real pin numbers"""
    if not pins or "p1" in pins:
        return pins
    new = dict(pins)
    for k, _l in PIN_IN:
        if k in new and int(new[k]) < 16:
            new[k] = int(new[k]) + 38
    for k, _l in PIN_OUT:
        if k in new and int(new[k]) < 16:
            new[k] = int(new[k]) + 22
    for k, v in DEFAULT_PARAMS["pin"].items():
        new.setdefault(k, v)
    return new


def shade(hexc, f):
    r, g, b = int(hexc[1:3], 16), int(hexc[3:5], 16), int(hexc[5:7], 16)
    r, g, b = [max(0, min(255, int(v * f))) for v in (r, g, b)]
    return f"#{r:02x}{g:02x}{b:02x}"


# ================================================================== TCP link
def cs_add(line):
    """append the link checksum ' *HH' (XOR of all characters)"""
    c = 0
    for ch in line.encode():
        c ^= ch
    return f"{line} *{c:02X}"


def cs_check(line):
    """verify + strip ' *HH'. Returns the bare line, or None if damaged. Lines without one pass (simulator)."""
    if len(line) >= 4 and line[-4] == " " and line[-3] == "*":
        body = line[:-4]
        c = 0
        for ch in body.encode(errors="replace"):
            c ^= ch
        try:
            return body if c == int(line[-2:], 16) else None
        except ValueError:
            return None
    return line


class TcpLink:
    PACE_S = 0.012                     # gap between lines: the Mega's 64-byte input buffer never overflows

    def __init__(self, host, port, rx_queue):
        self.q = rx_queue
        self.sock = socket.create_connection((host, port), timeout=4)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)   # send each command at once
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)   # notice a dead hotspot / ESP32
        if hasattr(socket, "SIO_KEEPALIVE_VALS"):                         # Windows: probe after 3 s idle
            try:
                self.sock.ioctl(socket.SIO_KEEPALIVE_VALS, (1, 3000, 1000))
            except OSError:
                pass
        self.sock.settimeout(0.5)
        self.alive = True
        self.bad = 0                                   # damaged lines received
        self.txq = []
        self.tx_cv = threading.Condition()
        self.th = threading.Thread(target=self._run, daemon=True)
        self.th.start()
        self.tx = threading.Thread(target=self._sender, daemon=True)
        self.tx.start()

    def send(self, line):
        line = line.strip()
        with self.tx_cv:
            if line.upper().startswith(("STOP", "FSTOP")):
                self.txq.insert(0, line)               # stops jump the queue
            elif line == "PING" and "PING" in self.txq:
                return
            else:
                self.txq.append(line)
            self.tx_cv.notify()

    def _sender(self):
        while self.alive:
            with self.tx_cv:
                while self.alive and not self.txq:
                    self.tx_cv.wait(0.2)
                if not self.alive:
                    break
                line = self.txq.pop(0)
            try:
                self._send_raw((cs_add(line) + "\n").encode())
            except OSError as e:
                if self.alive:
                    self.q.put(f"X send failed: {e}")
                self.alive = False
                break
            time.sleep(self.PACE_S)

    def _send_raw(self, data, give_up_s=4.0):
        """Send all bytes; a short Wi-Fi stall is waited out instead of killing the link."""
        t0 = time.monotonic()
        while data and self.alive:
            try:
                n = self.sock.send(data)
                data = data[n:]
                t0 = time.monotonic()
            except socket.timeout:
                if time.monotonic() - t0 > give_up_s:
                    raise OSError("controller not accepting data for 4 s")

    def _run(self):
        buf = b""
        while self.alive:
            try:
                data = self.sock.recv(4096)
                if not data:
                    self.q.put("X controller closed the connection")
                    break
                buf += data
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    ok = cs_check(line.decode(errors="replace").strip())
                    if ok is None:
                        self.bad += 1
                        if self.bad % 20 == 1:
                            self.q.put(f"X {self.bad} damaged line(s) from the controller dropped - check TX/RX/GND wiring")
                        continue
                    self.q.put(ok)
            except socket.timeout:
                continue
            except OSError as e:
                if self.alive:
                    self.q.put(f"X link error: {e}")
                break
        self.alive = False

    def close(self):
        if self.alive:
            try:                                       # last word: STOP, sent directly
                self.sock.sendall((cs_add("STOP") + "\n").encode())
            except OSError:
                pass
        self.alive = False
        with self.tx_cv:
            self.tx_cv.notify_all()
        try:
            self.sock.close()
        except OSError:
            pass


# ================================================================== widgets
class HoldButton(tk.Button):
    """Sends on_hold repeatedly while pressed (dead-man), on_release when let go."""

    def __init__(self, master, on_hold, on_release, period=150, **kw):
        super().__init__(master, **kw)
        self.on_hold, self.on_release, self.period = on_hold, on_release, period
        self.held, self.job = False, None
        self.bind("<ButtonPress-1>", self._press)
        self.bind("<ButtonRelease-1>", self._release)
        self.bind("<Leave>", self._release)

    def _press(self, _e):
        self.held = True
        self.on_hold()
        self.job = self.after(self.period, self._repeat)

    def _repeat(self):
        if self.held:
            self.on_hold()
            self.job = self.after(self.period, self._repeat)

    def _release(self, _e):
        if self.held:
            self.held = False
            if self.job:
                self.after_cancel(self.job)
            self.on_release()


def btn(parent, text, cmd=None, bg=None, fg="white", w=None, **kw):
    b = tk.Button(parent, text=text, command=cmd, bg=bg or C["panel2"], fg=fg,
                  activebackground=shade(bg or C["panel2"], 1.3), activeforeground=fg,
                  relief="flat", bd=0, padx=6, pady=4, font=("Segoe UI", 9, "bold"),
                  highlightthickness=0, cursor="hand2", **kw)
    if w:
        b.config(width=w)
    return b


def hbtn(parent, text, on_hold, on_release, bg=None, w=None):
    b = HoldButton(parent, on_hold, on_release, text=text, bg=bg or C["panel2"], fg="white",
                   activebackground=shade(bg or C["panel2"], 1.4), activeforeground="white",
                   relief="flat", bd=0, padx=6, pady=4, font=("Segoe UI", 9, "bold"),
                   highlightthickness=0, cursor="hand2")
    if w:
        b.config(width=w)
    return b


class SelectorSwitch(tk.Canvas):
    """3-position selector for ALL forks: BACK/CLOSE · STOP · FORWARD/OPEN."""

    def __init__(self, master, on_change):
        super().__init__(master, width=440, height=74, bg=C["panel"], highlightthickness=0, cursor="hand2")
        self.on_change, self.pos, self.lit = on_change, "S", (False, False)
        self.bind("<Button-1>", self._click)
        self._draw()

    def set(self, pos):
        self.pos = pos
        self._draw()

    def lamps(self, at_back, at_front):
        if (at_back, at_front) != self.lit:
            self.lit = (at_back, at_front)
            self._draw()

    def _click(self, e):
        pos = "B" if e.x < 170 else ("F" if e.x > 270 else "S")
        self.on_change(pos)

    def _draw(self):
        self.delete("all")
        cx = {"B": 150, "S": 220, "F": 290}[self.pos]
        self.create_text(220, 9, text="ALL FORKS SELECTOR", fill=C["dim"], font=("Segoe UI", 8, "bold"))
        self.create_rectangle(120, 24, 320, 60, fill="#0b0f14", outline=C["line"], width=2)
        for x, lab in ((150, "BACK"), (220, "STOP"), (290, "FWD")):
            self.create_line(x, 26, x, 30, fill=C["dim"])
        col = {"B": "#8957e5", "S": "#b62324", "F": C["ok"]}[self.pos]
        self.create_oval(cx - 17, 25, cx + 17, 59, fill=col, outline="white", width=2)
        self.create_line(cx, 30, cx, 54, fill="white", width=4)
        lb, lf = self.lit
        self.create_oval(18, 30, 42, 54, fill="#8957e5" if lb else C["off"], outline=C["line"])
        self.create_text(48, 34, text="BACK / CLOSE", anchor="w", fill="white" if self.pos == "B" else C["dim"],
                         font=("Segoe UI", 8, "bold"))
        self.create_text(48, 48, text="all on back LS" if lb else "", anchor="w", fill=C["dim"], font=("Segoe UI", 7))
        self.create_oval(398, 30, 422, 54, fill=C["ok"] if lf else C["off"], outline=C["line"])
        self.create_text(392, 34, text="FWD / OPEN", anchor="e", fill="white" if self.pos == "F" else C["dim"],
                         font=("Segoe UI", 8, "bold"))
        self.create_text(392, 48, text="all on front LS" if lf else "", anchor="e", fill=C["dim"], font=("Segoe UI", 7))
        self.create_text(220, 68, text="click a side to run all forks to their limit switches", fill=C["dim"],
                         font=("Segoe UI", 7))


# ================================================================== app
class LifterApp(tk.Tk):
    SILENT_S = 6.0                     # no status for this long -> reconnect (Wi-Fi stalls of 1-3 s are normal)
    def __init__(self):
        super().__init__()
        self.title("Two-Post Lifter — ESP32 + Mega Control")
        self.geometry("1480x900")
        self.minsize(1200, 760)
        self.configure(bg=C["bg"])

        self.rxq = queue.Queue()
        self.link = None
        self.st = None
        self.st_time = 0.0
        self.conn_time = 0.0
        self._want_online = False                      # operator pressed CONNECT (keep retrying)
        self._connecting = False
        self._conn_result = None
        self._fail_n = 0
        self._mode_cache = "hw"
        self.params = json.loads(json.dumps(DEFAULT_PARAMS))
        self.app_cfg = {"host": "192.168.137.50", "port": 5000, "stroke_s": 30.0, "geo": dict(GEO_DEF)}
        self.h_est = [0.0, 0.0]
        self.phase = [0.0] * 4
        self.pump_phase = 0.0
        self.dash = 0.0
        self.front_ls_mm = [None] * 4
        self.last_ping = 0.0
        self.last_frame = time.monotonic()
        self._load_file(PARAM_FILE, quiet=True)

        self._style()
        self._build()
        self.bind_all("<Escape>", lambda e: self.stop_all())
        self.protocol("WM_DELETE_WINDOW", self.on_close)
        self._wcache = {}
        self._last_sig = None
        self.after(30, self._poll)
        self.after(50, self._animate)
        if self.app_cfg.get("auto_connect"):          # was connected last time -> connect again by itself
            self.after(400, self.toggle_connect)
        if os.name == "nt":                            # keep the PC Mobile Hotspot switched on
            threading.Thread(target=self._hotspot_keeper, daemon=True).start()

    # ------------------------------------------------------------------ style
    def _style(self):
        s = ttk.Style(self)
        try:
            s.theme_use("clam")
        except tk.TclError:
            pass
        s.configure(".", background=C["panel"], foreground=C["text"], fieldbackground=C["panel2"])
        s.configure("TNotebook", background=C["bg"], borderwidth=0)
        s.configure("TNotebook.Tab", background=C["panel2"], foreground=C["dim"], padding=(14, 6))
        s.map("TNotebook.Tab", background=[("selected", C["panel"])], foreground=[("selected", C["text"])])
        s.configure("TFrame", background=C["panel"])
        s.configure("TLabelframe", background=C["panel"], foreground=C["accent"], bordercolor=C["line"])
        s.configure("TLabelframe.Label", background=C["panel"], foreground=C["accent"],
                    font=("Segoe UI", 10, "bold"))
        s.configure("TLabel", background=C["panel"], foreground=C["text"])
        s.configure("Dim.TLabel", foreground=C["dim"])
        s.configure("TCheckbutton", background=C["panel"], foreground=C["text"])
        s.map("TCheckbutton", background=[("active", C["panel"])])
        s.configure("TRadiobutton", background=C["panel"], foreground=C["text"])
        s.map("TRadiobutton", background=[("active", C["panel"])])
        s.configure("TEntry", fieldbackground=C["panel2"], foreground=C["text"], insertcolor=C["text"])
        s.configure("TCombobox", fieldbackground=C["panel2"], foreground=C["text"], background=C["panel2"],
                    arrowcolor=C["text"])
        s.map("TCombobox", fieldbackground=[("readonly", C["panel2"])], foreground=[("readonly", C["text"])],
              selectbackground=[("readonly", C["panel2"])], selectforeground=[("readonly", C["text"])])

    # ------------------------------------------------------------------ layout
    def _build(self):
        left = tk.Frame(self, bg=C["bg"])
        left.pack(side="left", fill="both", expand=True, padx=(8, 4), pady=8)
        self.cv = tk.Canvas(left, bg=C["bg"], highlightthickness=0)
        self.cv.pack(fill="both", expand=True)
        self.sys = tk.Canvas(left, bg=C["panel"], height=215, highlightthickness=0)
        self.sys.pack(fill="x", pady=(6, 0))

        right = tk.Frame(self, bg=C["panel"], width=520)
        right.pack(side="right", fill="y", padx=(4, 8), pady=8)
        right.pack_propagate(False)
        nb = ttk.Notebook(right)
        nb.pack(fill="both", expand=True)
        self.tab_op = self._scrollable(nb)
        self.tab_par = self._scrollable(nb)
        self.tab_io = ttk.Frame(nb)
        self.tab_log = ttk.Frame(nb)
        nb.add(self.tab_op.outer, text="  Operate  ")
        nb.add(self.tab_par.outer, text="  Parameters  ")
        nb.add(self.tab_io, text="  I/O  ")
        nb.add(self.tab_log, text="  Log  ")
        self._build_operate(self.tab_op)
        self._build_params(self.tab_par)
        self._apply_pin_lock()
        self._build_io(self.tab_io)
        self._build_log(self.tab_log)

    def _scrollable(self, parent):
        outer = ttk.Frame(parent)
        cv = tk.Canvas(outer, bg=C["panel"], highlightthickness=0)
        sb = ttk.Scrollbar(outer, orient="vertical", command=cv.yview)
        inner = ttk.Frame(cv)
        inner.bind("<Configure>", lambda e: cv.configure(scrollregion=cv.bbox("all")))
        win = cv.create_window((0, 0), window=inner, anchor="nw")
        cv.bind("<Configure>", lambda e: cv.itemconfigure(win, width=e.width))
        cv.configure(yscrollcommand=sb.set)
        cv.pack(side="left", fill="both", expand=True)
        sb.pack(side="right", fill="y")

        def wheel(e):
            delta = -1 if (getattr(e, "num", 0) == 4 or e.delta > 0) else 1
            cv.yview_scroll(delta * 2, "units")
        inner.bind("<Enter>", lambda e: (cv.bind_all("<MouseWheel>", wheel),
                                         cv.bind_all("<Button-4>", wheel), cv.bind_all("<Button-5>", wheel)))
        inner.bind("<Leave>", lambda e: (cv.unbind_all("<MouseWheel>"),
                                         cv.unbind_all("<Button-4>"), cv.unbind_all("<Button-5>")))
        inner.outer = outer
        return inner

    # ------------------------------------------------------------------ operate tab
    def _build_operate(self, f):
        # connection
        lf = ttk.LabelFrame(f, text="Connection")
        lf.pack(fill="x", padx=6, pady=6)
        self.v_mode = tk.StringVar(value="hw")
        ttk.Radiobutton(lf, text="Controller (Wi-Fi)", variable=self.v_mode, value="hw").grid(row=0, column=0, sticky="w", padx=4)
        ttk.Radiobutton(lf, text="Simulator", variable=self.v_mode, value="sim").grid(row=0, column=1, sticky="w")
        ttk.Label(lf, text="IP").grid(row=1, column=0, sticky="w", padx=4)
        self.v_host = tk.StringVar(value=self.app_cfg["host"])
        ttk.Entry(lf, textvariable=self.v_host, width=16).grid(row=1, column=1, sticky="w")
        ttk.Label(lf, text="Port").grid(row=1, column=2, sticky="e")
        self.v_port = tk.StringVar(value=str(self.app_cfg["port"]))
        ttk.Entry(lf, textvariable=self.v_port, width=6).grid(row=1, column=3, sticky="w", padx=4)
        self.b_conn = btn(lf, "CONNECT", self.toggle_connect, bg=C["accent"], w=12)
        self.b_conn.grid(row=0, column=2, columnspan=2, sticky="e", padx=4, pady=4)
        self.l_conn = ttk.Label(lf, text="● Disconnected", foreground=C["trip"])
        self.l_conn.grid(row=2, column=0, columnspan=4, sticky="w", padx=4, pady=(2, 4))

        # safety
        sf = ttk.Frame(f)
        sf.pack(fill="x", padx=6, pady=2)
        btn(sf, "■  STOP ALL  (Esc)", self.stop_all, bg="#b62324").pack(side="left", fill="x", expand=True, ipady=8)
        btn(sf, "RESET E-STOP", lambda: self.send("RESET"), bg=C["panel2"]).pack(side="left", padx=(6, 0), ipady=8)

        # hydraulics — both posts are ONE unit
        hf = ttk.LabelFrame(f, text="Hydraulic lift (both posts together)")
        hf.pack(fill="x", padx=6, pady=6)
        hbtn(hf, "▲ UP (hold)", lambda: self.send("HYD B U H"), lambda: self.send("HYD B S"),
             bg="#1f6feb", w=13).grid(row=0, column=0, padx=3, pady=3, ipady=4)
        hbtn(hf, "▼ DOWN (hold)", lambda: self.send("HYD B D H"), lambda: self.send("HYD B S"),
             bg="#1f6feb", w=13).grid(row=0, column=1, padx=3, pady=3, ipady=4)
        btn(hf, "■ STOP LIFT", lambda: self.send("HYD B S"), bg="#b62324", w=13).grid(row=0, column=2, padx=3, pady=3, ipady=4)
        btn(hf, "⤒ to TOP", lambda: self.send("HYD B U L"), w=13).grid(row=1, column=0, padx=3, pady=2)
        btn(hf, "⤓ to BOTTOM", lambda: self.send("HYD B D L"), w=13).grid(row=1, column=1, padx=3, pady=2)
        self.v_byp = [tk.IntVar()]
        tk.Checkbutton(hf, text="Bypass limit SW", variable=self.v_byp[0],
                       command=lambda: self.toggle_bypass(0), bg=C["panel"], fg=C["byp"],
                       selectcolor=C["panel2"], activebackground=C["panel"],
                       activeforeground=C["byp"], font=("Segoe UI", 9, "bold")).grid(row=1, column=2, pady=2)
        self.l_hyd = [ttk.Label(hf, text="TOP LS ○    BOTTOM LS ○", style="Dim.TLabel")]
        self.l_hyd[0].grid(row=2, column=0, columnspan=2, pady=(2, 4))
        ttk.Label(hf, text="Bypass = hold-to-run only", style="Dim.TLabel").grid(row=2, column=2)
        for c in range(3):
            hf.columnconfigure(c, weight=1)

        # forks master
        mf = ttk.LabelFrame(f, text="Forks — master")
        mf.pack(fill="x", padx=6, pady=6)
        self.selector = SelectorSwitch(mf, self._selector_changed)
        self.selector.grid(row=0, column=0, columnspan=4, pady=(4, 6))
        btn(mf, "⇇ ⇉  ALL FORWARD / OPEN", lambda: self._selector_changed("F"), bg=C["ok"]).grid(
            row=1, column=0, columnspan=2, sticky="ew", padx=3, pady=3, ipady=6)
        btn(mf, "⇉ ⇇  ALL BACK / CLOSE", lambda: self._selector_changed("B"), bg="#8957e5").grid(
            row=1, column=2, columnspan=2, sticky="ew", padx=3, pady=3, ipady=6)
        btn(mf, "⌂ HOME ALL", lambda: self.send("HOME A")).grid(row=2, column=0, sticky="ew", padx=3, pady=2)
        btn(mf, "P1 open", lambda: self.send("SEEK P1 F")).grid(row=2, column=1, sticky="ew", padx=3, pady=2)
        btn(mf, "P1 close", lambda: self.send("SEEK P1 B")).grid(row=2, column=2, sticky="ew", padx=3, pady=2)
        btn(mf, "■ STOP FORKS", lambda: self._selector_changed("S"), bg="#b62324").grid(row=2, column=3, sticky="ew", padx=3, pady=2)
        btn(mf, "P2 open", lambda: self.send("SEEK P2 F")).grid(row=3, column=1, sticky="ew", padx=3, pady=2)
        btn(mf, "P2 close", lambda: self.send("SEEK P2 B")).grid(row=3, column=2, sticky="ew", padx=3, pady=2)
        for c in range(4):
            mf.columnconfigure(c, weight=1)

        # individual forks
        ff = ttk.LabelFrame(f, text="Forks — individual")
        ff.pack(fill="x", padx=6, pady=6)
        self.l_fork, self.v_goto = [], []
        for i in range(4):
            r = i * 3
            ttk.Label(ff, text=f"F{i+1}  {FORK_NAMES[i]}", font=("Segoe UI", 10, "bold"),
                      foreground=C["fork"]).grid(row=r, column=0, columnspan=2, sticky="w", padx=4, pady=(6, 0))
            lab = ttk.Label(ff, text="— mm", font=("Consolas", 10))
            lab.grid(row=r, column=2, columnspan=5, sticky="w", pady=(6, 0))
            self.l_fork.append(lab)
            n = i + 1
            hbtn(ff, "◀ jog", lambda n=n: self.send(f"JOG {n} B"), lambda n=n: self.send(f"JOG {n} S"), w=5).grid(row=r + 1, column=0, padx=2, pady=2)
            hbtn(ff, "jog ▶", lambda n=n: self.send(f"JOG {n} F"), lambda n=n: self.send(f"JOG {n} S"), w=5).grid(row=r + 1, column=1, padx=2, pady=2)
            btn(ff, "|◀ close", lambda n=n: self.send(f"SEEK {n} B"), w=6).grid(row=r + 1, column=2, padx=2)
            btn(ff, "open ▶|", lambda n=n: self.send(f"SEEK {n} F"), w=6).grid(row=r + 1, column=3, padx=2)
            btn(ff, "⌂ home", lambda n=n: self.send(f"HOME {n}"), w=6).grid(row=r + 1, column=4, padx=2)
            btn(ff, "■", lambda n=n: self.send(f"FSTOP {n}"), bg="#b62324", w=3).grid(row=r + 1, column=5, padx=2)
            v = tk.StringVar(value="100")
            self.v_goto.append(v)
            ttk.Label(ff, text="go to mm:", style="Dim.TLabel").grid(row=r + 2, column=0, columnspan=2, sticky="e")
            e = ttk.Entry(ff, textvariable=v, width=8)
            e.grid(row=r + 2, column=2, sticky="w", padx=2)
            e.bind("<Return>", lambda _e, n=n: self.goto(n))
            btn(ff, "GO", lambda n=n: self.goto(n), bg=C["accent"], w=6).grid(row=r + 2, column=3, padx=2, pady=2)
            btn(ff, "zero here", lambda n=n: self.send(f"ZERO {n}"), w=8).grid(row=r + 2, column=4, columnspan=2, padx=2)

        # simulator inputs
        self.simf = ttk.LabelFrame(f, text="Simulator — physical inputs")
        self.simf.pack(fill="x", padx=6, pady=6)
        self.v_sim_estop = tk.IntVar()
        tk.Checkbutton(self.simf, text="E-STOP pressed", variable=self.v_sim_estop, command=self._sim_inputs,
                       bg=C["panel"], fg=C["trip"], selectcolor=C["panel2"], activebackground=C["panel"]
                       ).grid(row=0, column=0, padx=4, sticky="w")
        hbtn(self.simf, "Master FWD button", lambda: self._sim_mb(0, True), lambda: self._sim_mb(0, False), w=16).grid(row=0, column=1, padx=3, pady=3)
        hbtn(self.simf, "Master BACK button", lambda: self._sim_mb(1, True), lambda: self._sim_mb(1, False), w=16).grid(row=0, column=2, padx=3, pady=3)

    # ------------------------------------------------------------------ params tab
    PF = [("max", "Travel back LS → front LS (mm)", float),
          ("mms", "Speed at PWM 255 (mm/s, auto-learned)", float),
          ("spd", "Run speed (PWM 0-255)", int),
          ("slow", "Approach speed (PWM 0-255)", int),
          ("dinv", "Invert motor direction (0/1)", int)]
    PG = [("homespd", "Homing speed (PWM 0-255)", int),
          ("hydto", "Hydraulic max run time (s)", int),
          ("pump", "Pump output: 0=off 1=UP 2=UP+DOWN", int),
          ("hydnc", "Hydraulic limit SW are NC (1) / NO (0)", int),
          ("forknc", "Fork limit SW are NC (1) / NO (0)", int),
          ("estopnc", "E-stop is NC (1) / NO (0)", int),
          ("estopuse", "Use E-stop input (1/0)", int),
          ("msel", "Master inputs: 0 = 2 push-buttons, 1 = 3-pos selector", int)]

    def _build_params(self, f):
        top = ttk.LabelFrame(f, text="Settings file")
        top.pack(fill="x", padx=6, pady=6)
        btn(top, "⬇ DOWNLOAD PARAMS", self.save_params, bg=C["accent"]).pack(side="left", padx=3, pady=4, ipady=3)
        btn(top, "⬆ LOAD PARAMS", self.load_params, bg="#8957e5").pack(side="left", padx=3, pady=4, ipady=3)
        btn(top, "✔ APPLY & SAVE", self.apply_params, bg=C["ok"]).pack(side="left", padx=3, pady=4, ipady=3)
        ttk.Label(f, text="Loaded / applied settings become the active settings: kept after restart and "
                          "sent to the controller on every connect.", style="Dim.TLabel",
                  justify="left", wraplength=440).pack(anchor="w", padx=8)
        lf = ttk.LabelFrame(f, text="Fork parameters")
        lf.pack(fill="x", padx=6, pady=6)
        for i in range(4):
            ttk.Label(lf, text=f"F{i+1}\n{FORK_NAMES[i]}", justify="center",
                      foreground=C["fork"]).grid(row=0, column=i + 1, padx=2)
        self.v_pf = [[None] * len(self.PF) for _ in range(4)]
        for r, (k, label, _t) in enumerate(self.PF):
            ttk.Label(lf, text=label, wraplength=150).grid(row=r + 1, column=0, sticky="w", padx=4, pady=2)
            for i in range(4):
                v = tk.StringVar()
                ttk.Entry(lf, textvariable=v, width=7).grid(row=r + 1, column=i + 1, padx=2, pady=2)
                self.v_pf[i][r] = v
        ttk.Label(lf, text="No encoders: position = speed x run time.\n"
                           "BACK LS = 0 mm, FRONT LS = travel. The speed is\n"
                           "learned on every full stroke and saved automatically.",
                  style="Dim.TLabel", justify="left").grid(row=len(self.PF) + 1, column=0, columnspan=5, sticky="w", padx=4, pady=4)
        row = ttk.Frame(lf)
        row.grid(row=len(self.PF) + 2, column=0, columnspan=5, sticky="w", padx=4, pady=4)
        btn(row, "Copy F1 → all", self._copy_f1).pack(side="left")

        gf = ttk.LabelFrame(f, text="General")
        gf.pack(fill="x", padx=6, pady=6)
        self.v_pg = []
        for r, (k, label, _t) in enumerate(self.PG):
            ttk.Label(gf, text=label).grid(row=r, column=0, sticky="w", padx=4, pady=2)
            v = tk.StringVar()
            ttk.Entry(gf, textvariable=v, width=8).grid(row=r, column=1, padx=4, pady=2)
            self.v_pg.append(v)
        ttk.Label(gf, text="Animation: full lift stroke time (s)").grid(row=len(self.PG), column=0, sticky="w", padx=4, pady=2)
        self.v_stroke = tk.StringVar(value=str(self.app_cfg["stroke_s"]))
        ttk.Entry(gf, textvariable=self.v_stroke, width=8).grid(row=len(self.PG), column=1, padx=4, pady=2)

        # ---- pin assignment (any free Mega pin; saved in the Mega's EEPROM)
        pf = ttk.LabelFrame(f, text="Pin assignment (Mega) — change here, not the wiring")
        pf.pack(fill="x", padx=6, pady=6)
        self.v_pin = {}
        self.find_btn = {}
        self.pin_widgets = []
        lk = tk.Frame(pf, bg=C["panel"])
        lk.grid(row=0, column=0, columnspan=4, sticky="ew", padx=4, pady=(4, 2))
        self.l_lock = tk.Label(lk, text="", bg=C["panel"], font=("Segoe UI", 9, "bold"))
        self.l_lock.pack(side="left")
        self.b_lock = tk.Button(lk, text="", relief="flat", bd=0, padx=10, cursor="hand2", command=self._toggle_pin_lock)
        self.b_lock.pack(side="right")
        ttk.Label(pf, text="Not sure where a switch is wired? Click 'find', then press that switch by hand.",
                  style="Dim.TLabel", wraplength=380, justify="left").grid(row=99, column=0, columnspan=3, sticky="w", padx=4)
        r = 1
        for title, group, choices in (("INPUTS (switch between pin and GND)", PIN_IN, PIN_CHOICES),
                                      ("OUTPUTS (relay module)", PIN_OUT, PIN_CHOICES)):
            ttk.Label(pf, text=title, style="Dim.TLabel").grid(row=r, column=0, columnspan=3, sticky="w", padx=4, pady=(6, 1))
            r += 1
            for key, label in group:
                ttk.Label(pf, text=label).grid(row=r, column=0, sticky="w", padx=4, pady=1)
                v = tk.StringVar()
                cb = ttk.Combobox(pf, textvariable=v, values=choices, width=6, state="readonly")
                cb.grid(row=r, column=1, padx=4, pady=1)
                self.pin_widgets.append(cb)
                self.v_pin[key] = v
                if group is PIN_IN:
                    b = tk.Button(pf, text="find", bg=C["panel"], fg=C["accent"], relief="flat", bd=0, padx=6,
                                  activebackground=C["accent"], cursor="hand2",
                                  command=lambda k=key: self._find_start(k))
                    b.grid(row=r, column=2, padx=4, pady=1)
                    self.find_btn[key] = b
                    self.pin_widgets.append(b)
                r += 1
        ttk.Label(pf, text="FORK MOTORS (Cytron)", style="Dim.TLabel").grid(row=r, column=0, sticky="w", padx=4, pady=(6, 1))
        ttk.Label(pf, text="PWM", style="Dim.TLabel").grid(row=r, column=1, pady=(6, 1))
        ttk.Label(pf, text="DIR", style="Dim.TLabel").grid(row=r, column=2, pady=(6, 1))
        ttk.Label(pf, text="invert", style="Dim.TLabel").grid(row=r, column=3, pady=(6, 1))
        r += 1
        dinv_idx = [k for k, _l, _t in self.PF].index("dinv")
        for i in range(4):
            ttk.Label(pf, text=f"F{i+1} {FORK_NAMES[i]}").grid(row=r, column=0, sticky="w", padx=4, pady=1)
            for col, (t, choices) in enumerate((("p", PWM_CHOICES), ("d", PIN_CHOICES))):
                v = tk.StringVar()
                cb = ttk.Combobox(pf, textvariable=v, values=choices, width=6, state="readonly")
                cb.grid(row=r, column=1 + col, padx=4, pady=1)
                self.pin_widgets.append(cb)
                self.v_pin[f"{t}{i+1}"] = v
            ck = ttk.Checkbutton(pf, variable=self.v_pf[i][dinv_idx], onvalue="1", offvalue="0")
            ck.grid(row=r, column=3, padx=4)
            self.pin_widgets.append(ck)
            r += 1
        ttk.Label(pf, text="Click ✔ APPLY & SAVE to send. The Mega stops everything, switches the pins and\n"
                           "stores them in its EEPROM. Reserved: D0/D1 (USB), D13 (LED), D18/D19 (ESP32).\n"
                           "Motor PWM must be a PWM pin: D2–D12 or D44–D46.",
                  style="Dim.TLabel", justify="left", wraplength=380).grid(row=r, column=0, columnspan=4, sticky="w", padx=4, pady=4)

        # ---- machine geometry
        gm = ttk.LabelFrame(f, text="Machine geometry (mm) — animation drawn to scale")
        gm.pack(fill="x", padx=6, pady=6)
        self.v_geo = {}
        for r, (key, label) in enumerate(GEO_FIELDS):
            ttk.Label(gm, text=label).grid(row=r, column=0, sticky="w", padx=4, pady=1)
            v = tk.StringVar()
            ttk.Entry(gm, textvariable=v, width=8).grid(row=r, column=1, padx=4, pady=1)
            v.trace_add("write", lambda *_a: self._geo_live())
            self.v_geo[key] = v
        self.l_geo = tk.Label(gm, text="", bg=C["panel"], fg=C["dim"], justify="left", anchor="w",
                              font=("Consolas", 9))
        self.l_geo.grid(row=len(GEO_FIELDS), column=0, columnspan=2, sticky="w", padx=4, pady=6)

        bf = ttk.Frame(f)
        bf.pack(fill="x", padx=6, pady=8)
        btn(bf, "APPLY TO CONTROLLER", self.apply_params, bg=C["ok"]).pack(side="left", padx=2, ipady=4)
        btn(bf, "Read from controller", lambda: self.send("GETP")).pack(side="left", padx=2, ipady=4)
        bf2 = ttk.Frame(f)
        bf2.pack(fill="x", padx=6, pady=2)
        btn(bf2, "⬇ Download params", self.save_params).pack(side="left", padx=2)
        btn(bf2, "⬆ Load params", self.load_params).pack(side="left", padx=2)
        ttk.Label(f, text="Parameters are saved next to this script and pushed to the\n"
                          "controller automatically every time you connect.",
                  style="Dim.TLabel", justify="left").pack(anchor="w", padx=8, pady=6)
        self._params_to_ui()

    def _copy_f1(self):
        for r in range(len(self.PF)):
            for i in range(1, 4):
                self.v_pf[i][r].set(self.v_pf[0][r].get())

    def _params_to_ui(self):
        for i in range(4):
            for r, (k, _l, t) in enumerate(self.PF):
                v = self.params["f"][i].get(k, DEFAULT_PARAMS["f"][i].get(k, 0))
                self.v_pf[i][r].set(f"{v:g}" if t is float else str(int(v)))
        for r, (k, _l, _t) in enumerate(self.PG):
            self.v_pg[r].set(str(int(self.params.get(k, 0))))
        pins = self.params.get("pin", {})
        for key, _l in PIN_IN + PIN_OUT + PIN_MOT:
            self.v_pin[key].set(pin_txt(int(pins.get(key, 255))))
        if hasattr(self, "v_geo"):
            for key, _l in GEO_FIELDS:
                self.v_geo[key].set(f"{self.app_cfg['geo'][key]:g}")
            self.v_stroke.set(str(self.app_cfg["stroke_s"]))
        if hasattr(self, "io_names"):
            self._refresh_io_names()

    def _read_geo(self):
        g = {}
        for key, label in GEO_FIELDS:
            v = float(self.v_geo[key].get())
            if v < 0 or (v == 0 and key not in ("fork_min_h",)):
                raise ValueError(f"Geometry: '{label}' must be > 0")
            g[key] = v
        if g["fork_open"] < g["fork_closed"]:
            raise ValueError("Geometry: fork open length must be ≥ compressed length")
        return g

    def _geo_report(self, g):
        xf = g["post_gap"] / 2 - g["car_d"]                      # fork root from centre
        clear = xf - g["fork_closed"] - g["pal_l"] / 2
        gap = 2 * (xf - g["fork_open"])
        ins = g["fork_open"] - (xf - g["pal_l"] / 2)
        travel = g["fork_open"] - g["fork_closed"]
        lane_out = g["fork_spacing"] / 2 + g["fork_w"] / 2
        maxes = [self.params["f"][i]["max"] for i in range(4)]
        lines, bad = [], False
        lines.append(f"Fork travel (open − closed) : {travel:7.0f} mm")
        if any(abs(m - travel) > 1 for m in maxes):
            lines.append(f"  ⚠ fork 'Max travel' params = {', '.join(f'{m:g}' for m in maxes)}")
        lines.append(f"Clearance to pallet, closed : {clear:7.0f} mm per side" + ("   ⚠ HITS PALLET" if clear < 0 else ""))
        lines.append(f"Insertion into pallet, open : {ins:7.0f} mm per side" + ("   ⚠ does not reach" if ins <= 0 else ""))
        lines.append(f"Gap between fork tips, open : {gap:7.0f} mm" + ("   ⚠ FORKS COLLIDE" if gap < 0 else ""))
        if lane_out > g["pal_w"] / 2:
            lines.append("  ⚠ forks are wider apart than the pallet")
        top = g["fork_min_h"] + g["lift_h"] + g["car_h"]
        if top > g["post_h"]:
            lines.append(f"  ⚠ post too short (needs ≥ {top:.0f} mm)")
        bad = clear < 0 or gap < 0 or ins <= 0 or lane_out > g["pal_w"] / 2 or top > g["post_h"]
        return "\n".join(lines), bad

    def _geo_live(self):
        try:
            g = self._read_geo()
        except (ValueError, KeyError) as e:
            self.l_geo.config(text=str(e), fg=C["trip"])
            return
        self.app_cfg["geo"] = g                    # live preview in the animation
        txt, bad = self._geo_report(g)
        self.l_geo.config(text=txt, fg=C["byp"] if bad else C["ok"])

    def _ui_to_params(self):
        p = json.loads(json.dumps(self.params))
        for i in range(4):
            for r, (k, label, t) in enumerate(self.PF):
                try:
                    p["f"][i][k] = t(float(self.v_pf[i][r].get()))
                except ValueError:
                    raise ValueError(f"F{i+1}: '{label}' is not a number")
        for r, (k, label, t) in enumerate(self.PG):
            try:
                p[k] = int(float(self.v_pg[r].get()))
            except ValueError:
                raise ValueError(f"'{label}' is not a number")
        try:
            self.app_cfg["stroke_s"] = max(1.0, float(self.v_stroke.get()))
        except ValueError:
            pass
        for i in range(4):
            if p["f"][i]["mms"] <= 0 or p["f"][i]["max"] <= 0:
                raise ValueError(f"F{i+1}: travel and speed must be > 0")
        pins = {}
        used = {}
        for key, label in PIN_IN + PIN_OUT + PIN_MOT:
            c = txt_pin(self.v_pin[key].get())
            pins[key] = c
            if c == 255:
                continue
            if c in used:
                raise ValueError(f"Pin conflict: {pin_txt(c)} is used by both '{used[c]}' and '{label}'")
            used[c] = label
        for i in range(4):
            if pins[f"p{i+1}"] not in PWM_PINS + [255]:
                raise ValueError(f"F{i+1} motor PWM must be a PWM pin (D2–D12, D44–D46)")
        p["pin"] = pins
        self.app_cfg["geo"] = self._read_geo()
        return p

    def _merge_params(self, p):
        """take the controller's values key by key - a missing key never deletes ours"""
        for k, v in p.items():
            if k == "pin" and isinstance(v, dict):
                self.params.setdefault("pin", {}).update(v)
            elif k == "f" and isinstance(v, list) and len(v) == 4:
                for i in range(4):
                    self.params["f"][i].update(v[i])
            else:
                self.params[k] = v

    @staticmethod
    def _push_mismatch(want, got):
        """SET commands whose value the controller does not report back"""
        miss = []
        for i in range(4):
            for k, v in want["f"][i].items():
                g = got.get("f", [{}] * 4)[i].get(k)
                if k == "mms" or g is None:
                    continue
                if abs(float(g) - float(v)) > 0.02:
                    miss.append(f"SET f{i+1}.{k} {v}")
        for k, v in want.items():
            if k in ("f", "pin") or not isinstance(v, (int, float)) or k not in got:
                continue
            if abs(float(got[k]) - float(v)) > 0.02:
                miss.append(f"SET {k} {v}")
        pins = [k for k, v in want.get("pin", {}).items() if k in got.get("pin", {}) and int(got["pin"][k]) != int(v)]
        miss += [f"SET pin.{k} 255" for k in pins] + [f"SET pin.{k} {want['pin'][k]}" for k in pins if int(want["pin"][k]) != 255]
        return miss

    def _push_params(self, p):
        self._pushed = json.loads(json.dumps(p))
        self._push_tries = 0
        for i in range(4):
            for k, _l, _t in self.PF:
                self.send(f"SET f{i+1}.{k} {p['f'][i][k]}", log=False)
        for k, _l, _t in self.PG:
            self.send(f"SET {k} {p[k]}", log=False)
        self._pin_want = dict(p.get("pin", {}))       # applied when the controller's map arrives (P)
        self.send("GETP", log=False)

    def apply_params(self):
        try:
            p = self._ui_to_params()
        except ValueError as e:
            messagebox.showerror("Parameters", str(e))
            return
        self.params = p
        self._save_file(PARAM_FILE)
        self._refresh_io_names()
        if self.link:
            self._push_params(p)
            self.log("Parameters applied to controller and saved")
        else:
            self.log("Parameters saved (not connected — will be sent on connect)")

    def save_params(self):
        try:
            self.params = self._ui_to_params()
        except ValueError as e:
            messagebox.showerror("Parameters", str(e))
            return
        path = filedialog.asksaveasfilename(defaultextension=".json", initialfile="lifter_params.json",
                                            filetypes=[("JSON", "*.json")])
        if path:
            self._save_file(path)
            self._save_file(PARAM_FILE)
            self.log(f"Parameters downloaded to {path}")

    def load_params(self):
        path = filedialog.askopenfilename(filetypes=[("JSON", "*.json")])
        if path and self._load_file(path):
            self._params_to_ui()
            self._save_file(PARAM_FILE)              # becomes the active settings (survives restart)
            if self.link:
                self._push_params(self.params)
            self.log(f"Loaded {os.path.basename(path)} — now the active settings"
                     + (" (sent to controller)" if self.link else ""))

    def _save_file(self, path):
        self.app_cfg["host"] = self.v_host.get() if hasattr(self, "v_host") else self.app_cfg["host"]
        try:
            self.app_cfg["port"] = int(self.v_port.get()) if hasattr(self, "v_port") else self.app_cfg["port"]
        except ValueError:
            pass
        with open(path, "w") as fh:
            json.dump({"controller": self.params, "app": self.app_cfg}, fh, indent=2)

    def _load_file(self, path, quiet=False):
        try:
            with open(path) as fh:
                d = json.load(fh)
            ctl = d.get("controller", {})
            if "pin" in ctl:
                ctl["pin"] = migrate_pins(ctl["pin"])
            pins = dict(self.params.get("pin", {}))
            pins.update(ctl.get("pin", {}))
            self.params.update(ctl)
            self.params["pin"] = pins
            app = d.get("app", {})
            geo = dict(GEO_DEF)
            geo.update(app.get("geo", {}))
            self.app_cfg.update(app)
            self.app_cfg["geo"] = geo
            return True
        except (OSError, ValueError) as e:
            if not quiet:
                messagebox.showerror("Load", str(e))
            return False

    # ------------------------------------------------------------------ io tab
    def _build_io(self, f):
        self.io_leds, self.io_names = {}, {}
        for col, (title, key, group) in enumerate((("Inputs", "in", PIN_IN), ("Outputs", "out", PIN_OUT))):
            lf = ttk.LabelFrame(f, text=title)
            lf.grid(row=0, column=col, sticky="nw", padx=4, pady=6)
            for i, (_k, _l) in enumerate(group):
                led = tk.Label(lf, text="●", fg=C["off"], bg=C["panel"], font=("Segoe UI", 12))
                led.grid(row=i, column=0, padx=(4, 2))
                lab = ttk.Label(lf, text="")
                lab.grid(row=i, column=1, sticky="w", padx=(0, 6))
                self.io_leds[(key, i)] = led
                self.io_names[(key, i)] = lab
        mf = ttk.LabelFrame(f, text="Motors")
        mf.grid(row=1, column=1, sticky="nw", padx=4, pady=6)
        self.io_mot = ttk.Label(mf, text="", justify="left")
        self.io_mot.grid(row=0, column=0, sticky="w", padx=4, pady=2)
        self.io_closed = ttk.Label(f, text="Closed right now: –", style="Accent.TLabel" if False else "TLabel")
        self.io_closed.grid(row=2, column=0, columnspan=2, sticky="w", padx=8, pady=(0, 6))
        self._refresh_io_names()
        ttk.Label(f, text="LED = contact closed (pin pulled to GND).\nNO switches: LED ON = pressed.\n"
                          "Change any pin in Parameters → Pin assignment.",
                  style="Dim.TLabel", justify="left", wraplength=220).grid(row=1, column=0, sticky="nw", padx=8, pady=8)

    def _refresh_io_names(self):
        pins = self.params.get("pin", {})
        for (key, i), lab in self.io_names.items():
            k, label = (PIN_IN if key == "in" else PIN_OUT)[i]
            c = int(pins.get(k, 255))
            lab.config(text=f"{pin_txt(c):>4}  {label}" if c != 255 else f"none  {label}")
        if hasattr(self, "io_mot"):
            inv = [str(self.params["f"][i].get("dinv", 0)) == "1" for i in range(4)]
            self.io_mot.config(text="\n".join(
                f"F{i+1}  PWM {pin_txt(pins.get(f'p{i+1}', 255))}  DIR {pin_txt(pins.get(f'd{i+1}', 255))}"
                + ("  (inverted)" if inv[i] else "") for i in range(4)))

    # ------------------------------------------------------------------ log tab
    def _build_log(self, f):
        self.txt = tk.Text(f, bg=C["bg"], fg=C["text"], font=("Consolas", 9), relief="flat", wrap="word")
        self.txt.pack(fill="both", expand=True, padx=4, pady=4)
        self.txt.tag_config("warn", foreground=C["byp"])
        self.txt.tag_config("err", foreground=C["trip"])
        self.txt.tag_config("tx", foreground=C["dim"])
        btn(f, "Clear", lambda: self.txt.delete("1.0", "end")).pack(anchor="e", padx=4, pady=4)

    def log(self, text, tag=None):
        if tag is None:
            low = text.lower()
            tag = "err" if any(w in low for w in ("e-stop", "lost", "fail", "error", "refused", "rejected")) else \
                  "warn" if any(w in low for w in ("bypass", "timeout", "limit", "not homed")) else None
        self.txt.insert("end", time.strftime("%H:%M:%S  ") + text + "\n", tag)
        self.txt.see("end")
        if int(self.txt.index("end-1c").split(".")[0]) > 2000:
            self.txt.delete("1.0", "500.0")

    # ------------------------------------------------------------------ actions
    def toggle_connect(self, quiet=False):
        """CONNECT: keep the app connected (retries forever, in the background).
        DISCONNECT: stop and stay disconnected."""
        self.conn_time = time.monotonic()
        if self.link or self._want_online:            # operator pressed DISCONNECT / STOP TRYING
            self._want_online = False
            self.app_cfg["auto_connect"] = False
            self.disconnect()
            self._save_file_quiet()
            return
        if self.v_mode.get() == "sim":
            self.link = SimLink(self.rxq)
            self.l_conn.config(text="● Simulator running", foreground=C["byp"])
            self._on_connected()
            return
        self._want_online = True
        self.app_cfg["auto_connect"] = True           # reconnect by itself next time the app starts
        self._save_file_quiet()
        self._fail_n = 0
        self.b_conn.config(text="DISCONNECT", bg=C["trip"])
        self._start_attempt()

    def _start_attempt(self):
        if not self._want_online or self.link or self._connecting or self.v_mode.get() == "sim":
            return
        try:
            host, port = self.v_host.get().strip(), int(self.v_port.get())
        except ValueError:
            self.l_conn.config(text="● Bad port number", foreground=C["trip"])
            return
        self._connecting = True
        self.l_conn.config(text=f"… connecting {host}:{port}" +
                           (f"   (try {self._fail_n + 1})" if self._fail_n else ""), foreground=C["dim"])

        def work():
            try:
                self._conn_result = ("ok", TcpLink(host, port, self.rxq), f"{host}:{port}")
            except OSError as e:
                self._conn_result = ("err", e, f"{host}:{port}")
        threading.Thread(target=work, daemon=True).start()

    def _conn_done(self):
        """Called from _poll when a background connect attempt finished."""
        res, self._conn_result = self._conn_result, None
        self._connecting = False
        kind, obj, where = res
        if kind == "ok":
            if not self._want_online or self.link:   # operator gave up meanwhile
                obj.close()
                return
            self.link = obj
            self.conn_time = time.monotonic()
            self.l_conn.config(text=f"● Connected {where}", foreground=C["ok"])
            if self._fail_n:
                self.log(f"Connected after {self._fail_n} retr{'y' if self._fail_n == 1 else 'ies'}")
            self._fail_n = 0
            self._on_connected()
            return
        self._fail_n += 1
        wait = 2000 if self._fail_n < 30 else 5000
        self.l_conn.config(text=f"● Waiting for the lifter at {where} — retry {self._fail_n} "
                                f"(is the PC Mobile Hotspot ON and the ESP32 powered?)", foreground=C["byp"])
        if self._fail_n == 1 or self._fail_n % 30 == 0:
            self.log(f"Lifter not reachable at {where} ({obj}) - keeps retrying by itself. "
                     "Check: PC Mobile Hotspot ON, ESP32 powered (its LED blinks fast = no Wi-Fi).", "warn")
        self.after(wait, self._start_attempt)

    def _on_connected(self):
        self.b_conn.config(text="DISCONNECT", bg=C["trip"])
        self.log("Connected")
        if os.path.exists(PARAM_FILE):
            self._push_params(self.params)
            self.log("Saved parameters pushed to controller")
        else:
            self.send("GETP", log=False)
        self._save_file(PARAM_FILE)

    def _link_lost(self, why):
        """Connection dropped while the operator wants to be online -> reconnect quietly."""
        self.log(f"{why} - reconnecting", "warn")
        if self.link:
            self.link.close()
        self.link = None
        self.st = None
        self.l_conn.config(text="… reconnecting", foreground=C["byp"])
        self.after(1000, self._start_attempt)

    def _hotspot_keeper(self):
        """Background thread (Windows): while the app wants the lifter but gets no data,
        make sure the PC Mobile Hotspot is ON, and switch it on if Windows turned it off."""
        last = None
        while True:
            time.sleep(15)
            try:
                if not self._want_online or self._mode_cache == "sim":
                    continue
                if self.link and time.monotonic() - self.st_time < 5:
                    continue                           # data is flowing -> hotspot is obviously on
                out = subprocess.run(["powershell", "-NoProfile", "-NonInteractive", "-ExecutionPolicy", "Bypass",
                                      "-Command", HOTSPOT_PS], capture_output=True, text=True, timeout=40,
                                     creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0)).stdout.strip()
            except Exception as e:                     # never let the keeper die
                out = f"ERR {e}"
            if out == "STARTED":
                self.rxq.put("H PC Mobile Hotspot was OFF - switched it ON again (the ESP32 rejoins within ~10 s)")
            elif out == "NOSRC":
                if last != out:
                    self.rxq.put("H Mobile Hotspot cannot start: this PC has no network to share "
                                 "(connect the PC to Wi-Fi/LAN, or start the hotspot by hand)")
            elif out and out != "ON" and out != last:
                self.rxq.put(f"H Could not switch the Mobile Hotspot on automatically ({out}) - switch it on by hand")
            last = out

    def _save_file_quiet(self):
        try:
            self._save_file(PARAM_FILE)
        except OSError:
            pass

    def _reconnect(self):                              # kept for older callers
        self._start_attempt()

    def disconnect(self):
        if self.link:
            try:
                self.link.send("STOP")
            except Exception:
                pass
            self.link.close()
        self.link = None
        self.st = None
        self._want_online = False
        self.b_conn.config(text="CONNECT", bg=C["accent"])
        self.l_conn.config(text="● Disconnected", foreground=C["trip"])
        self.log("Disconnected")

    def send(self, line, log=True):
        if not self.link:
            if log:
                self.log("Not connected", "err")
            return
        self.link.send(line)
        if log and not line.startswith(("JOG", "HYD")) or (log and line.endswith(" L")):
            self.log("> " + line, "tx")

    def stop_all(self):
        self.send("STOP")
        if hasattr(self, "selector"):
            self.selector.set("S")

    def _selector_changed(self, pos):
        self.selector.set(pos)
        if pos == "F":
            self.send("MASTER F")
        elif pos == "B":
            self.send("MASTER B")
        else:
            self.send("FSTOP A")

    def goto(self, n):
        try:
            mm = float(self.v_goto[n - 1].get())
        except ValueError:
            messagebox.showerror("Go to", "Enter a number in mm")
            return
        self.send(f"GOTO {n} {mm:.1f}")

    def toggle_bypass(self, p):
        on = self.v_byp[p].get()
        if on:
            ok = messagebox.askyesno(
                "Bypass hydraulic limit switches",
                "LIFT: the TOP and BOTTOM limit switches will be IGNORED.\n\n"
                "• Only hold-to-run UP/DOWN will work\n• Auto 'to TOP / to BOTTOM' is blocked\n"
                "• Bypass turns OFF automatically if the app disconnects\n\nEnable bypass?", icon="warning")
            if not ok:
                self.v_byp[p].set(0)
                return
        self.send(f"BYP 1 {1 if on else 0}")

    def _sim_inputs(self):
        if isinstance(self.link, SimLink):
            with self.link.lock:
                self.link.sim.sim_estop = bool(self.v_sim_estop.get())

    def _sim_mb(self, i, state):
        if isinstance(self.link, SimLink):
            with self.link.lock:
                self.link.sim.sim_mb[i] = state

    def on_close(self):
        self.disconnect()
        self.destroy()

    # ------------------------------------------------------------------ rx
    def _poll(self):
        try:
            while True:
                line = self.rxq.get_nowait()
                self._handle_line(line)
        except queue.Empty:
            pass
        now = time.monotonic()
        if self.link and now - self.last_ping > 0.3:
            self.last_ping = now
            self.link.send("PING")
        self._mode_cache = self.v_mode.get()          # for the background threads (no Tk calls there)
        if self._conn_result is not None:
            self._conn_done()
        if self.link and isinstance(self.link, TcpLink) and not self.link.alive:
            self._link_lost("Connection lost")
        elif self.link and isinstance(self.link, TcpLink) and now - max(self.st_time, self.conn_time) > self.SILENT_S:
            self._link_lost(f"No data from the controller for {self.SILENT_S:g} s")
        self.after(30, self._poll)

    def _handle_line(self, line):
        if not line:
            return
        kind, _, body = line.partition(" ")
        if kind == "S":
            try:
                new = json.loads(body)
                if not all(k in new for k in ("t", "hyd", "fork", "fin", "fout")) or len(new["fork"]) != 4 or \
                        any(any(k not in f for k in ("pos", "homed", "limF", "limB", "pwm", "mode", "tgt")) for f in new["fork"]):
                    return                             # incomplete frame -> skip
                if self.st and self.link and "sim" not in new and new["t"] + 500 < self.st.get("t", 0):
                    self.log("CONTROLLER REBOOTED — usually a 5 V power dip (relays / ESP32 on the Mega's 5 V). "
                             "See the 'Controller booted (...)' line for the reason.", "err")
                self.st = new
                self.st_time = time.monotonic()
                self._update_status_widgets()
            except (ValueError, KeyError, TypeError):
                pass
        elif kind == "P":
            try:
                p = json.loads(body)
                pw = getattr(self, "_pin_want", None)
                if pw is not None and self.link and "pin" in p:
                    self._pin_want = None
                    cur = p["pin"]
                    changed = [k for k, v in pw.items() if k in cur and int(cur[k]) != int(v)]
                    if changed:
                        # step 1: release every pin that moves, step 2: assign the new pins
                        # -> swaps (e.g. front <-> back switch) never collide
                        for k in changed:
                            self.send(f"SET pin.{k} 255", log=False)
                        for k in changed:
                            if int(pw[k]) != 255:
                                self.send(f"SET pin.{k} {pw[k]}", log=False)
                        self.log("Pins changed: " + ", ".join(f"{k} {pin_txt(cur[k])}→{pin_txt(pw[k])}" for k in changed))
                    self.send("GETP", log=False)
                    return
                want = getattr(self, "_pushed", None)
                if want and isinstance(self.link, TcpLink):
                    miss = self._push_mismatch(want, p)
                    self._push_tries = getattr(self, "_push_tries", 0) + 1
                    if miss and self._push_tries <= 3:
                        self.log(f"{len(miss)} setting(s) did not arrive - sending again", "warn")
                        for cmd in miss:
                            self.send(cmd, log=False)
                        self.send("GETP", log=False)
                        return                         # keep the app's values until confirmed
                    if miss:
                        self.log("Some settings were not confirmed by the controller: " + ", ".join(miss), "err")
                    else:
                        self.log("All settings confirmed by the controller")
                    self._pushed = None
                self._merge_params(p)
                self._params_to_ui()
            except (ValueError, KeyError, TypeError):
                pass
        elif kind == "L":                          # L <fork 1-4> <mm/s>: speed learned on the controller
            try:
                i, v = body.split()
                i, v = int(i) - 1, float(v)
                self.params["f"][i]["mms"] = v
                self._params_to_ui()
                self._save_file(PARAM_FILE)
            except (ValueError, IndexError, KeyError):
                pass
        elif kind == "I":
            self.log(body)
        elif kind == "H":                          # hotspot keeper
            self.log(body, "warn")
        elif kind == "X":
            self.log(body, "err")

    def _set(self, w, **kw):
        """configure a widget only when something actually changed (keeps Tk fast)"""
        key = id(w)
        if self._wcache.get(key) != kw:
            self._wcache[key] = kw
            w.config(**kw)

    # ---- pin lock --------------------------------------------------------------
    def _apply_pin_lock(self):
        locked = bool(self.app_cfg.get("pins_locked", True))
        for w in self.pin_widgets:
            if isinstance(w, tk.Button):
                w.config(state="disabled" if locked else "normal")
            elif isinstance(w, ttk.Combobox):
                w.config(state="disabled" if locked else "readonly")
            else:
                w.state(["disabled"] if locked else ["!disabled"])
        self.l_lock.config(text="🔒 PIN MAP LOCKED — final machine wiring" if locked else "🔓 Pin map UNLOCKED — editing allowed",
                           fg=C["ok"] if locked else C["byp"])
        self.b_lock.config(text="Unlock to edit" if locked else "🔒 Lock", bg=C["accent"] if locked else C["ok"], fg="white")

    def _toggle_pin_lock(self):
        if self.app_cfg.get("pins_locked", True):
            if not messagebox.askyesno("Unlock pin map",
                                       "The pin map matches the machine wiring.\n\nUnlock it for editing?\n"
                                       "(Changes only take effect after ✔ APPLY & SAVE.)"):
                return
            self.app_cfg["pins_locked"] = False
        else:
            self.app_cfg["pins_locked"] = True
        self._save_file(PARAM_FILE)
        self._apply_pin_lock()

    # ---- pin finder ------------------------------------------------------------
    def _closed_pins(self, st):
        """every Mega pin that is closed to GND right now (switch bank D38-D53 + assigned inputs)"""
        pins = self.params.get("pin", {})
        closed = set()
        try:
            rw = int(st.get("rw", "0"), 16)
            closed |= {38 + b for b in range(16) if rw >> b & 1}
        except (TypeError, ValueError):
            pass
        for (k, _l), v in zip(PIN_IN, st.get("fin", [])):
            if v and int(pins.get(k, 255)) != 255:
                closed.add(int(pins[k]))
        return closed

    def _find_start(self, key):
        if not (self.st and self.link):
            messagebox.showinfo("Find pin", "Connect to the controller first.")
            return
        self._finding = (key, self._closed_pins(self.st), time.monotonic())
        for k, b in self.find_btn.items():
            b.config(text="PRESS SWITCH…" if k == key else "find", bg=C["byp"] if k == key else C["panel"],
                     fg="black" if k == key else C["accent"])
        self.log(f"Pin finder: press the switch for '{dict(PIN_IN)[key]}' now (10 s)")

    def _find_tick(self, st):
        f = getattr(self, "_finding", None)
        if not f:
            return
        key, base, t0 = f
        new = self._closed_pins(st) - base
        if new or time.monotonic() - t0 > 10:
            self._finding = None
            self.find_btn[key].config(text="find", bg=C["panel"], fg=C["accent"])
            if not new:
                self.log("Pin finder: no new switch closed within 10 s (is it wired between a pin in D38–D53 and GND?)", "warn")
                return
            pin = min(new)
            old = self.v_pin[key].get()
            other = [k for k, _l in PIN_IN if k != key and self.v_pin[k].get() == pin_txt(pin)]
            self.v_pin[key].set(pin_txt(pin))
            msg = f"Pin finder: '{dict(PIN_IN)[key]}' is wired to {pin_txt(pin)}"
            if other:                                  # that pin belonged to another switch -> swap them
                self.v_pin[other[0]].set(old)
                msg += f" (swapped with '{dict(PIN_IN)[other[0]]}', which now gets {old})"
            self.log(msg + " - click ✔ APPLY & SAVE to send it to the controller")

    def _update_status_widgets(self):
        st = self.st
        self._find_tick(st)
        h = st["hyd"][0]
        self.v_byp[0].set(h["byp"])
        self._set(self.l_hyd[0], text=f"TOP LS {'●' if h['limU'] else '○'}    BOTTOM LS {'●' if h['limD'] else '○'}",
                  foreground=C["byp"] if h["byp"] else C["dim"])
        for i in range(4):
            fk = st["fork"][i]
            if fk["limF"]:
                self.front_ls_mm[i] = fk["pos"] if fk["homed"] else self.front_ls_mm[i]
            hm = "" if fk["homed"] else "  NOT HOMED"
            tg = f" → {fk['tgt']:.0f}" if fk["mode"] == "GOTO" else ""
            self._set(self.l_fork[i], text=f"{fk['pos']:8.1f} mm  {fk['mode']}{tg}{hm}",
                      foreground=C["trip"] if not fk["homed"] else C["text"])
        self.selector.lamps(all(f["limB"] for f in st["fork"]), all(f["limF"] for f in st["fork"]))
        if hasattr(self, "io_closed"):
            cl = sorted(self._closed_pins(st))
            self._set(self.io_closed, text="Closed right now: " + (", ".join(pin_txt(p) for p in cl) if cl else "none")
                      + "     (press any switch to see its pin)")
        pins = self.params.get("pin", {})
        for key, sk, group in (("in", "fin", PIN_IN), ("out", "fout", PIN_OUT)):
            for i, v in enumerate(st.get(sk, [])):
                led = self.io_leds.get((key, i))
                if i < len(group) and int(pins.get(group[i][0], 255)) == 255:
                    v = 0                             # function has no pin -> always grey
                if led:
                    self._set(led, fg=(C["ok"] if key == "in" else C["accent"]) if v else C["off"])

    # ================================================================== animation
    def _animate(self):
        now = time.monotonic()
        dt = min(0.1, now - self.last_frame)
        self.last_frame = now
        st = self.st if (self.st and now - self.st_time < 1.5) else None
        if st:
            stroke = max(1.0, float(self.app_cfg.get("stroke_s", 30)))
            for p in range(2):
                h = st["hyd"][p]
                if h["cmd"] == "U":
                    self.h_est[p] += dt / stroke
                if h["cmd"] == "D":
                    self.h_est[p] -= dt / stroke
                if h["limU"]:
                    self.h_est[p] = max(self.h_est[p], 1.0)
                if h["limD"]:
                    self.h_est[p] = min(self.h_est[p], 0.0)
                self.h_est[p] = max(-0.03, min(1.03, self.h_est[p]))
                if not h["limU"] and self.h_est[p] >= 1.0 and not h["byp"]:
                    self.h_est[p] = 0.985
                if not h["limD"] and self.h_est[p] <= 0.0 and not h["byp"]:
                    self.h_est[p] = 0.015
            for i in range(4):
                self.phase[i] += st["fork"][i]["pwm"] / 255.0 * dt * 14
            if st["hyd"][0]["cmd"] != "S":
                self.pump_phase += dt * 20
            self.dash += dt * 40
        moving = bool(st) and (st["hyd"][0]["cmd"] != "S" or any(f["pwm"] for f in st["fork"]))
        sig = (json.dumps({k: v for k, v in st.items() if k not in ("t", "msg")}, sort_keys=True) if st else None,
               self.cv.winfo_width(), self.cv.winfo_height(), self.sys.winfo_width(), self.sys.winfo_height(),
               json.dumps(self.app_cfg.get("geo")), bool(self.link))
        if moving or sig != self._last_sig:          # nothing changed -> keep the last frame
            self._last_sig = sig
            for draw, canvas in ((self._draw_scene, self.cv), (self._draw_system, self.sys)):
                try:
                    draw(st)
                except Exception as e:                # never let one bad frame freeze the display
                    if not self.winfo_exists():
                        return
                    self._last_sig = None             # retry next frame
                    msg = f"display error in {draw.__name__}: {type(e).__name__}: {e}"
                    if msg != getattr(self, "_last_draw_err", None):
                        self._last_draw_err = msg
                        self.log(msg, "err")
        self.after(50 if moving else 100, self._animate)

    # ---- oblique projection helpers -----------------------------------------
    def P(self, x, y, z):
        return (self.ox + self.s * (x + z * self.kx), self.oy - self.s * (y + z * self.ky))

    def poly(self, pts, fill, outline=None, width=1):
        flat = []
        for p in pts:
            flat += self.P(*p)
        self.cv.create_polygon(flat, fill=fill, outline=outline or shade(fill, 0.55), width=width)

    def box(self, x, y, z, w, h, d, col, glow=False):
        x1, y1, z1 = x + w, y + h, z + d
        self.poly([(x1, y, z), (x1, y, z1), (x1, y1, z1), (x1, y1, z)], shade(col, 0.68))   # right
        self.poly([(x, y1, z), (x1, y1, z), (x1, y1, z1), (x, y1, z1)], shade(col, 1.18))   # top
        self.poly([(x, y, z), (x1, y, z), (x1, y1, z), (x, y1, z)], col,                    # front
                  outline="#ffffff" if glow else None, width=2 if glow else 1)

    def text(self, x, y, z, t, col=None, size=9, bold=False, anchor="center"):
        sx, sy = self.P(x, y, z)
        self.cv.create_text(sx, sy, text=t, fill=col or C["text"], anchor=anchor,
                            font=("Segoe UI", max(7, int(size * self.fs)), "bold" if bold else "normal"))

    def line3(self, a, b, col, w=1, dash=None, offset=0):
        kw = dict(fill=col, width=max(1, w * self.fs))
        if dash:
            kw.update(dash=dash, dashoffset=int(offset))
        self.cv.create_line(*self.P(*a), *self.P(*b), **kw)

    def ls_col(self, tripped, byp=False):
        return C["byp"] if byp else (C["trip"] if tripped else C["ok"])

    # ---- main 3D scene ----------------------------------------------------------
    def _draw_scene(self, st):
        cv = self.cv
        cv.delete("all")
        W, H = max(cv.winfo_width(), 400), max(cv.winfo_height(), 300)
        g = self.app_cfg.get("geo", GEO_DEF)
        G, pw, ph = g["post_gap"], g["post_w"], g["post_h"]
        fs, fw, ft = g["fork_spacing"], g["fork_w"], g["fork_t"]
        carZ = fs / 2 + fw / 2 + 60                 # carriage half-width (z)
        packW = max(500.0, 0.2 * G)
        ang = math.radians(36)
        self.kx, self.ky = 0.95 * math.cos(ang), 0.95 * math.sin(ang)
        self.fs = max(0.8, min(1.6, H / 700.0))
        # fit the whole machine (pack on the left) into the canvas
        xmin, xmax = -(G / 2 + pw + packW + 250), G / 2 + pw + 150
        zmin, zmax = -max(carZ + 150, g["pal_w"] / 2 + 50), max(carZ + 400, g["pal_w"] / 2 + 50)
        ymin, ymax = -420.0, ph + 330
        sxr = (xmax + zmax * self.kx) - (xmin + zmin * self.kx)
        syr = (ymax + zmax * self.ky) - (ymin + zmin * self.ky)
        self.s = min((W - 30) / sxr, (H - 50) / syr)
        self.ox = 15 - self.s * (xmin + zmin * self.kx) + ((W - 30) - self.s * sxr) / 2
        self.oy = H - 10 + self.s * (ymin + zmin * self.ky)

        hyd = st["hyd"] if st else [dict(cmd="S", limU=0, limD=0, byp=0)] * 2
        forks = st["fork"] if st else [dict(pos=0, homed=0, limF=0, limB=0, pwm=0, mode="IDLE", tgt=0, cnt=0)] * 4
        out = st.get("fout", [0] * 9) if st else [0] * 9
        pins = self.params.get("pin", {})
        o = lambda key: (lambda k: out[k] if k < len(out) else 0)([kk for kk, _l in PIN_OUT].index(key))
        h = hyd[0]
        frac = max(-0.03, min(1.03, self.h_est[0]))
        fy = g["fork_min_h"] + frac * g["lift_h"]   # fork underside height (both posts together)
        travel = max(0.0, g["fork_open"] - g["fork_closed"])
        xf = G / 2 - g["car_d"]                      # fork root distance from centre

        # ---- floor grid
        step = 500
        gx0, gx1 = int(xmin // step) * step, int(xmax // step + 1) * step
        gz0, gz1 = int(zmin // step) * step, int(zmax // step + 1) * step
        for gx in range(gx0, gx1 + 1, step):
            self.line3((gx, 0, gz0), (gx, 0, gz1), C["grid"])
        for gz in range(gz0, gz1 + 1, step):
            self.line3((gx0, 0, gz), (gx1, 0, gz), C["grid"])
        # dimension: distance between posts
        dz = -carZ - 120
        self.line3((-G / 2, 0, dz), (G / 2, 0, dz), C["dim"], 1)
        for x in (-G / 2, G / 2):
            self.line3((x, 0, dz - 40), (x, 0, dz + 40), C["dim"], 1)
        self.text(0, 0, dz - 70, f"{G:.0f} mm between posts", C["dim"], 8)

        # ---- power pack on the LEFT side + hoses
        px1 = -(G / 2 + pw + 200)
        px0 = px1 - packW
        self.line3((px1, 60, 0), (-(G / 2 + pw / 2), 60, 0), C["oil"], 3)
        zh = carZ + 250
        self.line3((px1, 40, 120), (px1 + 100, 40, zh), C["oil"], 3)
        self.line3((px1 + 100, 40, zh), (G / 2 + pw / 2, 40, zh), C["oil"], 3)
        self.line3((G / 2 + pw / 2, 40, zh), (G / 2 + pw / 2, 40, 0), C["oil"], 3)
        self._draw_powerpack(px0, px1, out, o)

        # ---- base plates (both posts, on the floor)
        for p in range(2):
            cx = (-1 if p == 0 else 1) * (G / 2 + pw / 2)
            self.box(cx - pw / 2 - 100, 0, -carZ - 60, pw + 200, 30, 2 * carZ + 120, "#3a4350")

        # ---- post 1 (left) first: its forks come out of its inner (visible) face
        self._draw_post(0, g, fy, h, carZ)

        # ---- pallet + forks, painter order far -> near
        engaged = all((g["fork_closed"] + max(0.0, min(travel, forks[i]["pos"]))) >= (xf - g["pal_l"] / 2 + 50)
                      for i in range(4))
        deck_bot = g["pal_h"] - 22
        lift = max(0.0, fy + ft - deck_bot) if engaged else 0.0
        above = (fy >= g["pal_h"] + lift - 1)        # forks fully above the pallet top
        PL, PW, PH = g["pal_l"], g["pal_w"], g["pal_h"]
        wood = "#a0703c"
        bw = min(145.0, PL / 6)
        bd = min(100.0, PW / 8)

        def blocks(z):
            for bx in (-PL / 2, -bw / 2, PL / 2 - bw):
                self.box(bx, lift + 22, z, bw, PH - 44, bd, wood)

        lanes = {0: -fs / 2, 1: fs / 2}               # j=0 FRONT (near), j=1 REAR (far)
        self.box(-PL / 2, lift, -PW / 2, PL, 22, PW, shade(wood, 0.8))      # bottom deck
        blocks(PW / 2 - bd)                                                 # far row
        if not above:
            for i in (1, 3):
                self._draw_fork(i, g, fy, forks[i], lanes[1], travel)
        blocks(-bd / 2)                                                     # middle row
        if not above:
            for i in (0, 2):
                self._draw_fork(i, g, fy, forks[i], lanes[0], travel)
        blocks(-PW / 2)                                                     # near row
        nb = 7                                                              # top deck boards with gaps
        bwid = PL / (nb * 1.6)
        for k in range(nb):
            bx = -PL / 2 + k * (PL - bwid) / (nb - 1)
            self.box(bx, lift + PH - 22, -PW / 2, bwid, 22, PW, shade(wood, 1.1))
        self.text(0, lift + PH - 11, -PW / 2, "PALLET" + ("  ▲ LIFTED" if lift > 2 else ""), "#2a1a08", 8, True)
        if above:
            for i in (1, 3, 0, 2):
                self._draw_fork(i, g, fy, forks[i], lanes[i % 2], travel)

        # ---- post 2 (right) last: its column/carriage hide its fork roots
        self._draw_post(1, g, fy, h, carZ)

        # ---- fork readouts under each post
        for p in range(2):
            cx = (-1 if p == 0 else 1) * (G / 2 + pw / 2)
            for j in range(2):
                i = p * 2 + j
                fk = forks[i]
                self.text(cx, -150 - 130 * j, -carZ - 60,
                          f"F{i+1} {FORK_NAMES[i]}  {fk['pos']:.0f} mm" + ("" if fk["homed"] else "  ?"),
                          C["fork"] if fk["homed"] else C["trip"], 9, True)

        # banners
        if not self.link:
            self._banner("NOT CONNECTED — choose Controller or Simulator and press CONNECT", C["dim"])
        elif not st:
            self._banner("WAITING FOR DATA FROM CONTROLLER…", C["byp"])
        elif st["estop"]:
            pulse = 0.75 + 0.25 * math.sin(time.monotonic() * 7)
            self._banner("⚠  E-STOP ACTIVE  —  release E-stop, then RESET", shade(C["trip"], pulse * 1.8))
        elif not st["link"]:
            self._banner("MEGA LINK DOWN — fork motors disabled", C["trip"])
        if st and h["byp"]:
            cv.create_text(10, H - 10, anchor="sw", text="⚠ HYDRAULIC LIMIT BYPASS ON — hold-to-run only",
                           fill=C["byp"], font=("Segoe UI", 11, "bold"))

    def _draw_post(self, p, g, fy, h, carZ):
        G, pw, ph = g["post_gap"], g["post_w"], g["post_h"]
        sg = -1 if p == 0 else 1
        cx = sg * (G / 2 + pw / 2)
        # column + cap
        self.box(cx - pw / 2, 30, -pw / 2, pw, ph - 30, pw, C["post"])
        self.box(cx - pw / 2 - 20, ph, -pw / 2 - 20, pw + 40, 40, pw + 40, shade(C["post"], 0.8))
        # hydraulic cylinder on the column front face
        cb = g["fork_min_h"] - 40
        zf = -pw / 2 - 1
        bwid = pw * 0.18
        btop = 40 + g["lift_h"] * 0.55
        self.poly([(cx - bwid, 40, zf), (cx + bwid, 40, zf), (cx + bwid, btop, zf), (cx - bwid, btop, zf)], "#2b3a55")
        rtop = max(btop, fy - 40 + g["car_h"] * 0.5)
        self.poly([(cx - bwid / 2.5, btop, zf), (cx + bwid / 2.5, btop, zf),
                   (cx + bwid / 2.5, rtop, zf), (cx - bwid / 2.5, rtop, zf)], C["chrome"])
        # lift limit switches (one pair, on post 1 outer edge)
        if p == 0:
            ls = 90
            top_y = g["fork_min_h"] - 40 + g["lift_h"] + g["car_h"]
            lx = cx - pw / 2 - ls
            self.box(lx, top_y, -pw / 2, ls, ls, ls, self.ls_col(h["limU"], h["byp"]), glow=bool(h["limU"]))
            self.box(lx, cb + 20, -pw / 2, ls, ls, ls, self.ls_col(h["limD"], h["byp"]), glow=bool(h["limD"]))
            self.text(lx - 20, top_y + ls / 2, -pw / 2, "TOP LS" + (" BYP" if h["byp"] else ""), C["dim"], 8, anchor="e")
            self.text(lx - 20, cb + 20 + ls / 2, -pw / 2, "BOT LS" + (" BYP" if h["byp"] else ""), C["dim"], 8, anchor="e")
        # carriage on the inner face (towards the pallet)
        xa = -G / 2 if p == 0 else G / 2 - g["car_d"]
        self.box(xa, fy - 40, -carZ, g["car_d"], g["car_h"], 2 * carZ, C["carriage"])
        self.text(xa + g["car_d"] / 2, fy - 40 + g["car_h"] / 2, -carZ, f"P{p+1}", "#1b1f24", 10, True)
        # titles + motion arrow
        self.text(cx, ph + 260, 0, f"POST {p+1}", C["text"], 12, True)
        mode = {"U": "LIFTING", "D": "LOWERING"}.get(h["cmd"], "HOLD")
        self.text(cx, ph + 130, 0, mode, C["accent"] if h["cmd"] != "S" else C["dim"], 9, True)
        if h["cmd"] in ("U", "D"):
            pulse = 0.6 + 0.4 * math.sin(time.monotonic() * 8)
            ay = fy - 40 + (g["car_h"] + 220 if h["cmd"] == "U" else -220)
            self.text(xa + g["car_d"] / 2, ay, -carZ, "▲" if h["cmd"] == "U" else "▼",
                      shade(C["accent"], pulse + 0.4), 22, True)

    def _banner(self, text, col):
        W = self.cv.winfo_width()
        self.cv.create_rectangle(0, 0, W, 30, fill=shade(col, 0.35), outline="")
        self.cv.create_text(W / 2, 15, text=text, fill="white", font=("Segoe UI", 11, "bold"))

    def _draw_powerpack(self, x0, x1, out, o):
        wdt = x1 - x0
        self.box(x0, 0, -300, wdt, 520, 600, "#2f3b4a")                              # tank
        mx = (x0 + x1) / 2
        on = o("pump")
        self.box(mx - 170, 520, -170, 340, 260, 340, C["motor"] if on else shade(C["motor"], 0.6))   # motor
        sx, sy = self.P(mx, 650, -170)
        r = 60 * self.s
        for k in range(3):
            a = self.pump_phase + k * 2.094
            self.cv.create_line(sx, sy, sx + r * math.cos(a), sy + r * math.sin(a), fill="white", width=2)
        self.text(mx, 830, 0, "PUMP MOTOR", C["dim"], 8)
        for k, (key, lab) in enumerate((("up", "UP"), ("dn", "DOWN"))):
            bx = x0 + wdt * (0.18 + 0.42 * k)
            v = o(key)
            self.box(bx, 220, -310, wdt * 0.24, 160, 10, "#ffd33d" if v else "#3d444d", glow=bool(v))
            self.text(bx + wdt * 0.12, 160, -310, lab, C["text"] if v else C["dim"], 8, True)
        self.text(mx, 450, -300, "HYDRAULIC POWER PACK", C["dim"], 8, True)

    def _xbox(self, xa, xb, y, z, h, d, col, glow=False):
        """box spanning x between xa and xb in either order"""
        x0, x1 = min(xa, xb), max(xa, xb)
        self.box(x0, y, z, x1 - x0, h, d, col, glow)

    def _draw_fork(self, i, g, fy, fk, lane, travel):
        """Telescopic fork: fixed outer section (compressed length) + inner tine that slides out by 'pos'."""
        p = i // 2
        sg = 1 if p == 0 else -1
        xr = sg * -(g["post_gap"] / 2 - g["car_d"])     # fork root (carriage face)
        X = lambda d: xr + sg * d
        L, fw, ft = g["fork_closed"], g["fork_w"], g["fork_t"]
        e = max(0.0, min(travel, fk["pos"]))
        z0 = lane - fw / 2
        fixed_col = shade(C["fork"], 0.62) if fk["homed"] else shade(C["fork"], 0.45)
        tine_col = C["fork"] if fk["homed"] else shade(C["fork"], 0.7)
        moving = fk["mode"] != "IDLE"

        def tine():
            if e > 1:
                self._xbox(X(L), X(L + e), fy + 6, z0 + 8, ft - 12, fw - 16, tine_col, glow=moving)

        def fixed():
            self._xbox(X(0), X(L), fy, z0, ft, fw, fixed_col)

        if sg > 0:
            fixed(); tine()
        else:
            tine(); fixed()
        # motor on top of the fixed section, at the carriage
        ml = min(180.0, L * 0.35)
        mcol = C["motor"] if fk["pwm"] else shade(C["motor"], 0.65)
        self._xbox(X(0), X(ml), fy + ft, z0 + 12, 80, fw - 24, mcol)
        mx, my = self.P(X(ml / 2), fy + ft + 40, z0 + 12)
        r = 22 * self.s + 2
        a = self.phase[i]
        self.cv.create_line(mx - r * math.cos(a), my - r * math.sin(a), mx + r * math.cos(a), my + r * math.sin(a),
                            fill="white", width=2)
        # stud (lead screw) along the top, with rotation stripes, and the nut riding on it
        sy, sz = fy + ft + 18, lane
        self.line3((X(ml), sy, sz), (X(L), sy, sz), C["chrome"], 3)
        self.line3((X(ml), sy, sz), (X(L), sy, sz), "#6e7681", 3, dash=(2, 4), offset=self.phase[i] * 6)
        nut = ml + 10 + (e / travel if travel > 0 else 0) * max(0.0, L - ml - 60)
        self._xbox(X(nut), X(nut + 40), fy + ft, lane - 20, 40, 40, "#57606a")
        # target ghost (where the tip will stop)
        if fk["mode"] == "GOTO" and fk["homed"]:
            tx = X(L + max(0.0, min(travel, fk["tgt"])))
            self.line3((tx, fy, z0 - 30), (tx, fy, z0 + fw + 30), C["accent"], 2, dash=(3, 2))
        # limit switches on the near side of the fixed section: back (closed) at root, front (open) at tip
        lz = z0 - 45
        self._xbox(X(30), X(100), fy, lz, ft, 45, self.ls_col(fk["limB"]), glow=bool(fk["limB"]))
        self._xbox(X(L - 100), X(L - 30), fy, lz, ft, 45, self.ls_col(fk["limF"]), glow=bool(fk["limF"]))

    # ---- system diagram -----------------------------------------------------
    def _draw_system(self, st):
        c = self.sys
        c.delete("all")
        W, H = max(c.winfo_width(), 600), c.winfo_height()
        sx = W / 1000.0
        X = lambda v: v * sx
        connected = bool(self.link and st)
        mega_ok = bool(st and st["link"])
        out = st.get("fout", [0] * 9) if st else [0] * 9
        fin = st.get("fin", [0] * 13) if st else [0] * 13
        forks = st["fork"] if st else [dict(pwm=0, limF=0, limB=0)] * 4

        def block(x0, y0, x1, y1, col, title, sub=""):
            c.create_rectangle(X(x0), y0, X(x1), y1, fill=shade(col, 0.45), outline=col, width=2)
            c.create_text(X((x0 + x1) / 2), y0 + 12, text=title, fill="white", font=("Segoe UI", 9, "bold"))
            if sub:
                c.create_text(X((x0 + x1) / 2), y0 + 26, text=sub, fill=C["dim"], font=("Segoe UI", 7))

        def link(x0, y0, x1, y1, ok, label=""):
            col = C["ok"] if ok else C["line"]
            c.create_line(X(x0), y0, X(x1), y1, fill=col, width=3,
                          dash=(6, 4) if ok else (2, 4), dashoffset=-int(self.dash) if ok else 0)
            if label:
                c.create_text(X((x0 + x1) / 2), (y0 + y1) / 2 - 9, text=label, fill=C["dim"], font=("Segoe UI", 7))

        # PC app
        block(10, 70, 110, 140, C["accent"], "PYTHON APP", "this PC")
        # wifi arcs
        for k in range(3):
            r = 10 + k * 9
            col = C["ok"] if connected and (int(self.dash / 8) % 3) >= k else C["line"]
            c.create_arc(X(140) - r, 105 - r, X(140) + r, 105 + r, start=-45, extent=90, style="arc",
                         outline=col, width=2)
        c.create_text(X(60), 158, text="Wi-Fi  TCP :5000", fill=C["dim"], font=("Segoe UI", 7))
        link(110, 105, 128, 105, connected)
        link(172, 105, 190, 105, connected)

        # ESP32 bridge
        block(190, 60, 285, 150, C["accent"], "ESP32", "Wi-Fi bridge")
        c.create_text(X(237), 112, text="lifter.local\n:5000", fill="white", font=("Segoe UI", 7), justify="center")
        link(285, 105, 315, 105, connected, "UART")

        # Mega = brain
        block(315, 12, 700, 203, C["mega"], "ARDUINO MEGA 2560", "brain: logic, limit switches, relays, motors")

        pins = self.params.get("pin", {})

        def leds(x, y, vals, lab, colon, group):
            c.create_text(X(x), y, text=lab, fill=C["dim"], font=("Segoe UI", 7, "bold"), anchor="w")
            k2 = 0
            for k, v in enumerate(vals):
                if k >= len(group) or int(pins.get(group[k][0], 255)) == 255:
                    continue                          # only assigned functions
                cx = X(x + 40 + k2 * 21)
                k2 += 1
                c.create_oval(cx - 6, y - 6, cx + 6, y + 6, fill=colon if v else C["off"], outline="")
                c.create_text(cx, y + 13, text=pin_txt(pins[group[k][0]]).lstrip("D"), fill=C["dim"], font=("Segoe UI", 6))
        leds(325, 70, fin, "IN", C["ok"], PIN_IN)
        leds(325, 118, out, "OUT", C["accent"], PIN_OUT)
        mot = "  ".join(f"F{i+1} {pin_txt(pins.get(f'p{i+1}', 255))}/{pin_txt(pins.get(f'd{i+1}', 255))}" for i in range(4))
        c.create_text(X(507), 170, text=f"motors PWM/DIR: {mot}\nall pins changeable in Parameters → Pin assignment",
                      fill=C["dim"], font=("Segoe UI", 7), justify="center")
        # indicator lamp tower (state of the RED / GREEN / BLUE lamp outputs)
        for k, (key, col) in enumerate((("lr", "#f85149"), ("lg", "#2ea043"), ("lb", "#388bfd"))):
            on = out[[kk for kk, _l in PIN_OUT].index(key)] if len(out) == len(PIN_OUT) else 0
            cy = 62 + k * 30
            c.create_oval(X(684) - 8, cy - 8, X(684) + 8, cy + 8, fill=col if on else C["off"],
                          outline=col, width=2)
        c.create_text(X(684), 160, text="LAMPS", fill=C["dim"], font=("Segoe UI", 6, "bold"))
        c.create_text(X(690), 24, text="APP LINK OK" if mega_ok else "NO LINK", anchor="e",
                      fill=C["ok"] if mega_ok else C["trip"], font=("Segoe UI", 8, "bold"))

        # 4 Cytron drivers + motors
        for i in range(4):
            y0 = 14 + i * 49
            pwm = forks[i]["pwm"]
            link(700, 105, 740, y0 + 20, mega_ok and pwm != 0)
            c.create_rectangle(X(740), y0, X(860), y0 + 40, fill=shade(C["driver"], 0.35), outline=C["driver"], width=2)
            c.create_text(X(746), y0 + 9, text=f"CYTRON {i+1}", fill="white", font=("Segoe UI", 7, "bold"), anchor="w")
            bw = (X(850) - X(746)) * abs(pwm) / 255
            c.create_rectangle(X(746), y0 + 20, X(850), y0 + 32, fill=C["off"], outline="")
            c.create_rectangle(X(746), y0 + 20, X(746) + bw, y0 + 32,
                               fill=C["ok"] if pwm > 0 else C["byp"], outline="")
            arrow = "▶ FWD" if pwm > 0 else ("◀ REV" if pwm < 0 else "■ OFF")
            c.create_text(X(855), y0 + 9, text=f"{arrow} {abs(pwm)}", fill=C["dim"], font=("Segoe UI", 7), anchor="e")
            # motor
            mx, my, r = X(905), y0 + 20, 16
            link(860, y0 + 20, 889, y0 + 20, pwm != 0)
            c.create_oval(mx - r, my - r, mx + r, my + r, fill=shade(C["motor"], 0.5 if pwm == 0 else 0.9), outline=C["motor"], width=2)
            a = self.phase[i]
            for k in range(3):
                aa = a + k * 2.094
                c.create_line(mx, my, mx + (r - 3) * math.cos(aa), my + (r - 3) * math.sin(aa), fill="white", width=2)
            c.create_text(X(935), my - 6, text=f"M{i+1}", fill="white", font=("Segoe UI", 8, "bold"), anchor="w")
            lf, lb = forks[i]["limF"], forks[i]["limB"]
            c.create_text(X(935), my + 8, text=f"{'F●' if lf else 'F○'} {'B●' if lb else 'B○'}",
                          fill=C["trip"] if (lf or lb) else C["dim"], font=("Segoe UI", 7), anchor="w")


if __name__ == "__main__":
    LifterApp().mainloop()
