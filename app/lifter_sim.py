"""
lifter_sim.py — software twin of portenta_lifter.ino + mega_fork_driver.ino

Speaks exactly the same line protocol as the real Portenta, so the GUI can be
tested end-to-end with no hardware: hydraulics, limit switches, bypass,
encoders, homing, go-to-mm, master forward/back, E-stop, link timeouts.
"""
import copy
import json
import threading
import time

DEFAULT_PARAMS = {
    "f": [{"mmrev": 5.0, "cpr": 600.0, "max": 500.0, "spd": 200, "slow": 70,
           "dinv": 0, "einv": 0, "mms": 10.0} for _ in range(4)],
    "homespd": 120, "hydnc": 0, "forknc": 0, "estopnc": 1, "estopuse": 0,
    "hydto": 60, "pump": 0, "msel": 0,
    # real Mega pin numbers (D2-D53, A0-A15 = 54-69); 255 = not used
    # FINAL MACHINE PIN MAP (locked 18-11-2026)
    "pin": {"top": 42, "bot": 43, "mf": 255, "mb": 255, "estop": 255,
            "f1f": 51, "f1b": 52, "f2f": 50, "f2b": 53, "f3f": 46, "f3b": 45, "f4f": 47, "f4b": 44,
            "up": 22, "dn": 23, "up2": 255, "dn2": 255, "pump": 68, "ready": 255,
            "lr": 24, "lg": 25, "lb": 26,                # lamps RED / GREEN / BLUE
            "p1": 5, "d1": 4, "p2": 7, "d2": 6, "p3": 9, "d3": 8, "p4": 11, "d4": 10},
}
PIN_IN_KEYS = ["top", "bot", "mf", "mb", "estop", "f1f", "f1b", "f2f", "f2b", "f3f", "f3b", "f4f", "f4b"]
PIN_OUT_KEYS = ["up", "dn", "up2", "dn2", "pump", "ready", "lr", "lg", "lb"]
PIN_MOT_KEYS = ["p1", "d1", "p2", "d2", "p3", "d3", "p4", "d4"]

HOLD_KEEP_MS = 400
GOTO_TOL_MM = 0.5
SLOW_ZONE_MM = 15.0
ACCEL_STEP = 12
FMODES = ["IDLE", "JOG", "GOTO", "SEEK", "HOME"]


class SimController:
    HYD_STROKE = 1800.0      # mm, bottom LS -> top LS
    HYD_SPEED = 60.0         # mm/s
    FORK_MMS = 40.0          # mm/s at pwm 255
    FRONT_X = [488.0, 492.0, 485.0, 495.0]   # physical front-LS position (mm)

    def __init__(self):
        self.cfg = copy.deepcopy(DEFAULT_PARAMS)
        self.t0 = time.monotonic()
        self.h = [0.0, 0.0]
        self.x = [120.0, 80.0, 150.0, 60.0]      # true fork positions (unknown to controller)
        self.raw = [0.0] * 4
        self.f = [dict(mode="IDLE", dir=0, target=0.0, offset=0.0, homed=False, pwm=0,
                       tkeep=0, app=False, master=False, prevLimB=False) for _ in range(4)]
        self.hyd = [dict(cmd="S", src="-", tStart=0, tKeep=0, byp=False) for _ in range(2)]
        self.estop_latched = False
        self.sim_estop = False                 # simulated E-stop pressed
        self.sim_mb = [False, False]           # simulated physical master buttons
        self.prev_mb = [False, False]
        self.out = [0] * 16
        self.msg = "Simulator booted"
        self.events = ["I Simulator booted"]

    # ---------------------------------------------------------------- helpers
    def now(self):
        return int((time.monotonic() - self.t0) * 1000)

    def evt(self, text):
        self.msg = text
        self.events.append("I " + text)

    def lims(self):
        limU = [h >= self.HYD_STROKE - 0.5 for h in self.h]
        limD = [h <= 0.5 for h in self.h]
        limF = [self.x[i] >= self.FRONT_X[i] for i in range(4)]
        limB = [self.x[i] <= 0.0 for i in range(4)]
        return limU, limD, limF, limB

    def pos(self, i):
        c = self.cfg["f"][i]
        cnt = -self.raw[i] if c["einv"] else self.raw[i]
        off = -self.f[i]["offset"] if c["einv"] else self.f[i]["offset"]
        return (cnt - off) / c["cpr"] * c["mmrev"] if c["cpr"] > 0 else 0.0

    def estop_in(self):
        return bool(self.cfg["estopuse"]) and self.sim_estop

    # ---------------------------------------------------------------- hydraulics
    def hyd_stop(self, p, why=None):
        if self.hyd[p]["cmd"] != "S" and why:
            self.evt(f"Lift hydraulic stop: {why}")
        self.hyd[p]["cmd"] = "S"
        self.hyd[p]["src"] = "-"

    def hyd_cmd(self, p, d, src):
        if d == "S":
            self.hyd_stop(p)
            return
        if self.estop_latched:
            self.evt("Lift rejected: E-STOP latched")
            return
        h = self.hyd[p]
        limU, limD, _, _ = self.lims()
        if src == "L" and h["byp"]:
            self.evt("Lift: auto move not allowed with bypass ON (use hold)")
            return
        if d == "U" and not h["byp"] and limU[p]:
            self.evt("Lift already at TOP")
            return
        if d == "D" and not h["byp"] and limD[p]:
            self.evt("Lift already at BOTTOM")
            return
        if h["cmd"] != d:
            h["tStart"] = self.now()
            if src == "L":
                self.evt(f"Lift auto {'UP' if d == 'U' else 'DOWN'}")
        h["cmd"], h["src"], h["tKeep"] = d, src, self.now()

    # ---------------------------------------------------------------- forks
    def fork_stop(self, i, why=None):
        f = self.f[i]
        if f["mode"] != "IDLE" and why:
            self.evt(f"F{i+1} stop: {why}")
        f.update(mode="IDLE", pwm=0, dir=0, master=False)

    def stop_all(self, forks_only=False):
        for i in range(4):
            self.fork_stop(i)
        if not forks_only:
            self.hyd_stop(0)
            self.hyd_stop(1)

    def can_start(self, i):
        if self.estop_latched:
            self.evt(f"F{i+1} rejected: E-STOP latched")
            return False
        return True

    def jog(self, i, d):
        f = self.f[i]
        if d == 0:
            self.fork_stop(i)
            return
        if not self.can_start(i):
            return
        _, _, limF, limB = self.lims()
        if d > 0 and limF[i]:
            self.evt(f"F{i+1} at FRONT limit")
            return
        if d < 0 and limB[i]:
            self.evt(f"F{i+1} at BACK limit")
            return
        if f["mode"] != "JOG" or f["dir"] != d:
            f["pwm"] = 0
        f.update(mode="JOG", dir=d, tkeep=self.now(), app=True, master=False)

    def seek(self, i, d, master=False):
        if not self.can_start(i):
            return
        _, _, limF, limB = self.lims()
        f = self.f[i]
        if d > 0 and limF[i]:
            return
        if d < 0 and limB[i]:
            f["offset"], f["homed"] = self.raw[i], True
            return
        f.update(mode="SEEK", dir=d, pwm=0, app=True, master=master)

    def home(self, i):
        if not self.can_start(i):
            return
        _, _, _, limB = self.lims()
        f = self.f[i]
        if limB[i]:
            f["offset"], f["homed"] = self.raw[i], True
            self.evt(f"F{i+1} homed (already on back LS)")
            return
        f.update(mode="HOME", dir=-1, pwm=0, app=True, master=False)

    def goto(self, i, mm):
        if not self.can_start(i):
            return
        f = self.f[i]
        if not f["homed"]:
            self.evt(f"F{i+1} not homed - home first")
            return
        mm = max(0.0, min(mm, self.cfg["f"][i]["max"]))
        f.update(target=mm, mode="GOTO", pwm=0, app=True, master=False)

    def try_reset(self):
        if self.estop_in():
            self.evt("Reset refused: E-stop input still active")
            return
        self.estop_latched = False
        self.evt("E-STOP reset")

    # ---------------------------------------------------------------- protocol
    @staticmethod
    def sel(s):
        if s is None:
            return 0
        s = s.upper()
        if s in ("A", "ALL"):
            return 0xF
        if s == "P1":
            return 0x3
        if s == "P2":
            return 0xC
        try:
            n = int(s)
        except ValueError:
            return 0
        return 1 << (n - 1) if 1 <= n <= 4 else 0

    def set_param(self, k, v):
        try:
            fv = float(v)
        except (TypeError, ValueError):
            return False
        iv = int(fv)
        k = k.lower()
        if k.startswith("pin."):
            key = k[4:]
            ok_pin = iv == 255 or (2 <= iv <= 69 and iv not in (13, 18, 19))
            if key.startswith("p") and key in PIN_MOT_KEYS and iv != 255:
                ok_pin = ok_pin and (2 <= iv <= 12 or 44 <= iv <= 46)
            if key in PIN_IN_KEYS + PIN_OUT_KEYS + PIN_MOT_KEYS and ok_pin:
                if self.cfg["pin"][key] != iv:
                    self.stop_all()
                    self.cfg["pin"][key] = iv
                return True
            return False
        if k == "msel":
            self.cfg[k] = 1 if iv else 0
            return True
        if len(k) > 3 and k[0] == "f" and k[1] in "1234" and k[2] == ".":
            c = self.cfg["f"][int(k[1]) - 1]
            s = k[3:]
            if s in ("mmrev", "cpr", "max", "mms"):
                if fv > 0:
                    c[s] = fv
            elif s in ("spd", "slow"):
                c[s] = max(0, min(255, iv))
            elif s in ("dinv", "einv"):
                c[s] = 1 if iv else 0
            else:
                return False
            return True
        if k == "homespd":
            self.cfg[k] = max(0, min(255, iv))
        elif k in ("hydnc", "forknc", "estopnc", "estopuse"):
            self.cfg[k] = 1 if iv else 0
        elif k == "hydto":
            self.cfg[k] = max(1, min(600, iv))
        elif k == "pump":
            self.cfg[k] = max(0, min(2, iv))
        else:
            return False
        return True

    def handle(self, line):
        """Process one command line; returns list of reply lines."""
        self.events = []
        tok = line.strip().split()
        if not tok:
            return []
        cmd = tok[0].upper()
        a = tok[1:] + [None, None, None]
        if cmd == "PING":
            pass
        elif cmd == "STOP":
            self.stop_all()
            self.evt("STOP ALL")
        elif cmd == "RESET":
            self.try_reset()
        elif cmd == "GETP":
            self.events.append(self.params_line())
        elif cmd == "HYD" and a[0] and a[1]:
            d = a[1][0].upper()
            src = "L" if (a[2] and a[2][0].upper() == "L") else "H"
            self.hyd_cmd(0, d, src)                 # posts are one unit
        elif cmd == "BYP" and a[0] and a[1]:
            p = 0
            on = a[1] != "0"
            if self.hyd[p]["byp"] != on:
                self.hyd[p]["byp"] = on
                self.hyd_stop(p)
                self.evt(f"Lift hydraulic limit BYPASS {'ON - hold-to-run only' if on else 'OFF'}")
        elif cmd == "SET":
            if not self.set_param(a[0] or "", a[1]):
                self.evt(f"Bad SET {a[0]}")
        else:
            s = self.sel(a[0])
            idx = [i for i in range(4) if s & (1 << i)]
            if cmd == "JOG" and idx and a[1]:
                d = {"F": 1, "B": -1}.get(a[1][0].upper(), 0)
                for i in idx:
                    self.jog(i, d)
            elif cmd == "GOTO" and idx and a[1]:
                for i in idx:
                    self.goto(i, float(a[1]))
            elif cmd == "SEEK" and idx and a[1]:
                d = 1 if a[1][0].upper() == "F" else -1
                for i in idx:
                    self.seek(i, d, master=(s == 0xF))
            elif cmd == "MASTER" and a[0]:
                d = 1 if a[0][0].upper() == "F" else -1
                self.evt(f"Master {'FORWARD' if d > 0 else 'BACK/CLOSE'} (app)")
                for i in range(4):
                    self.seek(i, d, master=True)
            elif cmd == "HOME" and idx:
                for i in idx:
                    self.home(i)
            elif cmd == "FSTOP" and idx:
                for i in idx:
                    self.fork_stop(i)
            elif cmd == "ZERO" and idx:
                for i in idx:
                    self.f[i]["offset"], self.f[i]["homed"] = self.raw[i], True
                    self.evt(f"F{i+1} zero set manually")
            else:
                self.evt(f"Unknown cmd: {cmd}")
        out, self.events = self.events, []
        return out

    def client_lost(self):
        for i in range(4):
            if self.f[i]["app"] and self.f[i]["mode"] != "IDLE":
                self.fork_stop(i, "app disconnected")
        self.hyd_stop(0)
        self.hyd[0]["byp"] = False
        self.hyd[1] = dict(self.hyd[0])

    # ---------------------------------------------------------------- physics + logic tick
    def step(self, dt):
        now = self.now()
        limU, limD, limF, limB = self.lims()

        # E-stop
        if self.estop_in() and not self.estop_latched:
            self.estop_latched = True
            self.stop_all()
            self.evt("E-STOP ACTIVE")

        # physical master buttons (rising edge)
        mf, mb = self.sim_mb
        any_master = any(f["master"] and f["mode"] != "IDLE" for f in self.f)
        if self.cfg["msel"]:                        # maintained 3-position selector
            if mf and not self.prev_mb[0]:
                self.evt("Selector: ALL FORWARD")
                for i in range(4):
                    self.seek(i, 1, True)
                    self.f[i]["app"] = False
            if mb and not self.prev_mb[1]:
                self.evt("Selector: ALL BACK")
                for i in range(4):
                    self.seek(i, -1, True)
                    self.f[i]["app"] = False
            if ((not mf and self.prev_mb[0]) or (not mb and self.prev_mb[1])) and any_master:
                self.stop_all(True)
                self.evt("Selector: centre - STOP")
            mf = mb = False                         # skip push-button logic below
            self.prev_mb = list(self.sim_mb)
        if mf and not self.prev_mb[0] and not mb:
            if any_master:
                self.stop_all(True)
                self.evt("Master: STOP")
            else:
                self.evt("Master button: FORWARD")
                for i in range(4):
                    self.seek(i, 1, True)
                    self.f[i]["app"] = False
        if mb and not self.prev_mb[1] and not mf:
            if any_master:
                self.stop_all(True)
                self.evt("Master: STOP")
            else:
                self.evt("Master button: BACK/CLOSE")
                for i in range(4):
                    self.seek(i, -1, True)
                    self.f[i]["app"] = False
        if not self.cfg["msel"]:
            self.prev_mb = [mf, mb]

        # hydraulics logic
        for p in range(1):                      # single lift unit = hyd[0]
            h = self.hyd[p]
            if h["cmd"] == "S":
                continue
            if self.estop_latched:
                self.hyd_stop(p, "E-STOP")
            elif h["cmd"] == "U" and not h["byp"] and limU[p]:
                self.hyd_stop(p, "TOP limit")
            elif h["cmd"] == "D" and not h["byp"] and limD[p]:
                self.hyd_stop(p, "BOTTOM limit")
            elif h["src"] == "H" and now - h["tKeep"] > HOLD_KEEP_MS:
                self.hyd_stop(p)
            elif now - h["tStart"] > self.cfg["hydto"] * 1000:
                self.hyd_stop(p, "run timeout")
        self.hyd[1] = dict(self.hyd[0])          # mirror
        up = [self.hyd[p]["cmd"] == "U" for p in range(2)]
        dn = [self.hyd[p]["cmd"] == "D" for p in range(2)]
        pump = (self.cfg["pump"] >= 1 and any(up)) or (self.cfg["pump"] >= 2 and any(dn))
        self.out = [0] * len(PIN_OUT_KEYS)                 # per output function
        pm = self.cfg["pin"]
        moving = any(up) or any(dn) or any(f["pwm"] != 0 for f in self.f)
        red = self.estop_latched or self.hyd[0]["byp"]
        for key, val in (("up", up[0]), ("dn", dn[0]), ("up2", up[1]), ("dn2", dn[1]),
                         ("pump", pump), ("ready", not self.estop_latched),
                         ("lr", red), ("lb", moving), ("lg", not red and not moving)):
            if pm.get(key, 255) != 255 and val:
                self.out[PIN_OUT_KEYS.index(key)] = 1

        # forks logic (same as firmware forkTick)
        for i in range(4):
            f, c = self.f[i], self.cfg["f"][i]
            if limB[i] and not f["prevLimB"]:
                f["offset"] = self.raw[i]
                if not f["homed"]:
                    self.evt(f"F{i+1} homed on back LS")
                f["homed"] = True
            f["prevLimB"] = limB[i]
            pos = self.pos(i)
            want = 0
            m = f["mode"]
            if m == "JOG":
                if now - f["tkeep"] > HOLD_KEEP_MS:
                    self.fork_stop(i)
                else:
                    want = f["dir"] * c["spd"]
            elif m == "SEEK":
                if (f["dir"] > 0 and limF[i]) or (f["dir"] < 0 and limB[i]):
                    self.fork_stop(i)
                    self.evt(f"F{i+1} reached {'FRONT' if f['dir'] > 0 else 'BACK'} LS")
                else:
                    want = f["dir"] * c["spd"]
            elif m == "HOME":
                if limB[i]:
                    self.fork_stop(i)
                    f["offset"], f["homed"] = self.raw[i], True
                    self.evt(f"F{i+1} homed")
                else:
                    want = -self.cfg["homespd"]
            elif m == "GOTO":
                err = f["target"] - pos
                if abs(err) <= GOTO_TOL_MM:
                    self.fork_stop(i)
                    self.evt(f"F{i+1} at {f['target']:.0f} mm")
                else:
                    k = min(1.0, abs(err) / SLOW_ZONE_MM)
                    s = c["slow"] + int((c["spd"] - c["slow"]) * k)
                    want = s if err > 0 else -s
            if want > 0 and limF[i]:
                want = 0
                if f["mode"] != "IDLE":
                    self.fork_stop(i, None if f["mode"] == "SEEK" else "FRONT LS")
            if want < 0 and limB[i]:
                want = 0
                self.fork_stop(i)
            if want > 0 and f["homed"] and pos >= c["max"]:
                want = 0
                self.fork_stop(i, "soft max travel")
            if self.estop_latched:
                if f["mode"] != "IDLE":
                    self.fork_stop(i, "E-STOP")
                want = 0
            if want == 0:
                f["pwm"] = 0
            elif f["pwm"] != 0 and ((want > 0) != (f["pwm"] > 0)):
                f["pwm"] = 0
            else:
                f["pwm"] += max(-ACCEL_STEP, min(ACCEL_STEP, want - f["pwm"]))

        # physics: Mega applies mask (motor direction), motors move forks
        for i in range(4):
            c = self.cfg["f"][i]
            mp = -self.f[i]["pwm"] if c["dinv"] else self.f[i]["pwm"]
            fwd_block = limB[i] if c["dinv"] else limF[i]
            rev_block = limF[i] if c["dinv"] else limB[i]
            if self.estop_latched or (mp > 0 and fwd_block) or (mp < 0 and rev_block):
                mp = 0
            dx = mp / 255.0 * self.FORK_MMS * dt
            nx = max(-2.0, min(self.FRONT_X[i] + 4.0, self.x[i] + dx))
            dx = nx - self.x[i]
            self.x[i] = nx
            self.raw[i] += dx / c["mmrev"] * c["cpr"]
        for p in range(2):
            v = (self.HYD_SPEED if up[p] else 0) - (self.HYD_SPEED if dn[p] else 0)
            self.h[p] = max(-5.0, min(self.HYD_STROKE + 25.0, self.h[p] + v * dt))

    # ---------------------------------------------------------------- output
    def status_line(self):
        limU, limD, limF, limB = self.lims()
        nc_h, nc_f = self.cfg["hydnc"], self.cfg["forknc"]
        elec = lambda tripped, nc: int((not tripped) if nc else tripped)
        pm = self.cfg["pin"]
        sig = {"top": elec(limU[0], nc_h), "bot": elec(limD[0], nc_h),
               "mf": int(self.sim_mb[0]), "mb": int(self.sim_mb[1]),
               "estop": elec(self.sim_estop, self.cfg["estopnc"])}
        for i in range(4):
            sig[f"f{i+1}f"] = elec(limF[i], nc_f)
            sig[f"f{i+1}b"] = elec(limB[i], nc_f)
        fin = [int(sig[k]) if pm.get(k, 255) != 255 else 0 for k in PIN_IN_KEYS]   # per input function
        st = {
            "t": self.now(), "link": 1, "estop": int(self.estop_latched),
            "estopIn": int(self.estop_in()), "mb": [int(b) for b in self.sim_mb],
            "fout": self.out, "fin": fin,
            "rw": "%04X" % sum(1 << (pm[k] - 38) for k, v in zip(PIN_IN_KEYS, fin) if v and 38 <= pm.get(k, 255) <= 53),
            "hyd": [{"cmd": self.hyd[p]["cmd"], "src": self.hyd[p]["src"],
                     "limU": int(limU[p]), "limD": int(limD[p]), "byp": int(self.hyd[p]["byp"]),
                     "run": 0 if self.hyd[p]["cmd"] == "S" else (self.now() - self.hyd[p]["tStart"]) / 1000}
                    for p in range(2)],
            "fork": [{"pos": round(self.pos(i), 2), "cnt": int(self.raw[i]), "homed": int(self.f[i]["homed"]),
                      "limF": int(limF[i]), "limB": int(limB[i]), "pwm": self.f[i]["pwm"],
                      "mode": self.f[i]["mode"], "tgt": self.f[i]["target"]} for i in range(4)],
            "msg": self.msg,
            "sim": {"h": [round(v, 1) for v in self.h]},
        }
        return "S " + json.dumps(st)

    def params_line(self):
        return "P " + json.dumps(self.cfg)


class SimLink:
    """Drop-in replacement for the TCP link: same send()/close(), lines go to rx_queue."""

    def __init__(self, rx_queue):
        self.q = rx_queue
        self.sim = SimController()
        self.lock = threading.Lock()
        self.alive = True
        self.q.put(self.sim.params_line())
        self.q.put("I Simulator connected (no hardware)")
        self.th = threading.Thread(target=self._run, daemon=True)
        self.th.start()

    def send(self, line):
        with self.lock:
            for r in self.sim.handle(line):
                self.q.put(r)

    def _run(self):
        last = time.monotonic()
        last_status = 0.0
        while self.alive:
            time.sleep(0.02)
            now = time.monotonic()
            with self.lock:
                self.sim.step(now - last)
                for e in self.sim.events:
                    self.q.put(e)
                self.sim.events = []
                if now - last_status >= 0.1:
                    last_status = now
                    self.q.put(self.sim.status_line())
            last = now

    def close(self):
        self.alive = False
        with self.lock:
            self.sim.client_lost()
