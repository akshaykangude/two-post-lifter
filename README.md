# Two-Post Lifter Controller: ESP32 + Arduino Mega 2560 + Python app

```
 PC app (lifter_app.py) ──Wi-Fi TCP:5000──► ESP32 (Wi-Fi bridge) ──UART 115200──► ARDUINO MEGA 2560 (controller)
                                                                                 │ D44–D53  limit switches
                                                                                 │ D22/D23  lift UP / DOWN relays
                                                                                 │ D24–D26  RED / GREEN / BLUE lamp relays
                                                                                 └ D4–D11   4× Cytron → 4 fork motors
```

* **Mega = brain.** It reads every switch, drives the relays and the motors, and runs all the logic: limits, homing, go-to-mm, all-forks, hydraulics, bypass, timeouts.
* **ESP32 = Wi-Fi bridge only.** It passes text lines between the app and the Mega. If the Wi-Fi or the ESP32 drops, the Mega stops everything the app started; every limit switch keeps working.
* Limit switches are checked on **every loop pass** (a few µs), independently of the 50 Hz fork control loop, so a tripped switch cuts its motor immediately.
* **The forks have no encoders.** Position = speed × run time. BACK LS = 0 mm, FRONT LS = travel. Each fork learns its speed on every full stroke and the app saves it.

---

## 1. Folder contents

| File | Upload to / run on |
|---|---|
| `lifter_mega/lifter_mega.ino` | Arduino Mega 2560 (board: *Arduino Mega or Mega 2560*) |
| `esp32_bridge/esp32_bridge.ino` | ESP32 DevKit (board: *ESP32 Dev Module*, core "esp32 by Espressif Systems") |
| `app/lifter_app.py` + `app/lifter_sim.py` | Your PC. Double-click **`START_APP.bat`** or run `python lifter_app.py` (Python 3.8+, standard library only) |
| `app/lifter_params.json` | Saved settings. Sent to the controller on every connect |
| `WIRING_DIAGRAM.html` / `.png` | Complete wiring diagram and pin tables (open the .html in a browser to print) |

No extra Arduino libraries are needed. Both sketches only use what comes with the board packages.

---

## 2. Mega wiring (defaults — every pin can be changed from the app)

**Changing a pin without rewiring:** app → **Parameters → Pin assignment**. Every input, output and motor PWM/DIR pin has a dropdown, and each motor has an **invert direction** tick box. Click **✔ APPLY & SAVE**. The Mega stops everything, switches to the new pins and **stores them in its EEPROM**, so they survive a power cycle. It refuses a pin that is already in use, a reserved pin (D0/D1 USB, D13 LED, D18/D19 ESP32 link) or a motor PWM pin without PWM (only D2–D12 and D44–D46 have PWM). The **I/O** tab always shows the current pin of every function.

**Finding where a switch is wired:** in Parameters → Pin assignment, click **find** next to the function, then press that switch by hand within 10 s. The app fills in the pin it closed (if that pin belonged to another switch, the two are swapped). The **I/O** tab also shows "Closed right now: …" live, so pressing any switch shows its pin. The finder scans the switch bank **D38–D53** (all free pins there have a pull-up); outputs and motor pins are never pulled up.

**Swapping pins** (e.g. a fork's front and back switch wired the other way round) works in one Apply: the app first releases every pin that moves, then assigns the new ones, and checks that the controller confirms each value.

**🔒 Final machine pin map — locked 18-11-2026.** The tables below are this final map. It is built into `lifter_mega.ino` as the default (so it holds even if the Mega's EEPROM is erased), it is in `app/lifter_params.json`, and the app's pin editor is **locked**: the dropdowns and *find* buttons are greyed out. To change a pin later, click **Unlock to edit** at the top of *Pin assignment* (it asks for confirmation), make the change, **✔ APPLY & SAVE**, then **🔒 Lock** again.

### Inputs: limit switches (`INPUT_PULLUP`, wire each switch between the pin and **GND**)
| Pin | Function |
|---|---|
| D51 / D52 | F1 = Post-1 FRONT fork: front LS (closed) / back LS (open, home) |
| D50 / D53 | F2 = Post-1 REAR fork: front / back |
| D46 / D45 | F3 = Post-2 FRONT fork: front / back |
| D47 / D44 | F4 = Post-2 REAR fork: front / back |
| D42 | Lift **TOP** limit switch |
| D43 | Lift **BOTTOM** limit switch |
| D38–D41, D48, D49 | spare (master FWD/BACK buttons or an E-stop can be assigned here in the app) |

* **Never put 24 V on a Mega pin.** The switches are plain contacts to GND. For 24 V sensors or long, noisy cables, put a 24 V→5 V opto-input board (PC817) in between.
* **Your switches are NO** (normally open): pressed = closed = tripped. The controller and the app are set to NO (`hydnc` / `forknc` = 0). If you ever fit NC switches, set them to 1 in the app.
* The forks on the two posts **face each other**. **Front = into the pallet**, **back = retracted to the post**.

### Outputs: 2-channel 5 V relay module
| Pin | Relay | Contacts |
|---|---|---|
| D22 | IN1, lift **UP** | K1 COM ← +24 V, K1 NO → UP valve (or your existing K1 coil) |
| D23 | IN2, lift **DOWN** | K2 COM ← +24 V, K2 NO → DOWN valve (or your existing K2 coil) |
| D24 | IN1, **RED** lamp | COM ← +24 V, NO → lamp + (lamp − → 0 V) |
| D25 | IN2, **GREEN** lamp | same |
| D26 | IN3, **BLUE** lamp | same |
| A14 | pump contactor relay | ON while lifting UP when *Pump output* = 1 or 2 |
| D27–D37 | spare | |

### Indicator lamps
| Lamp | ON when |
|---|---|
| 🔴 RED | **Stop / attention:** E-stop latched, a fault (lift run timeout, or the app dropped while something was moving), or the lift limit **bypass** is ON. A fault clears with **RESET** or the next command. |
| 🟢 GREEN | **Ready:** no fault and nothing moving. |
| 🔵 BLUE | **Operating:** the lift or any fork is moving. RED + BLUE together = moving with the limit bypass ON. |
| all three | For 1 s at power-up (lamp test: checks the bulbs and relays). |

The lamps are driven through relays, so they are always steady, never blinking (blinking would wear a relay out within days). The app shows the same three lamps in its system diagram, and you can move them to other pins in **Parameters → I/O pin assignment**.

Relay modules are usually **active-LOW**. If yours switches on with a HIGH input, set `#define RELAY_ACTIVE_LOW 0` in `lifter_mega.ino`. The outputs are held OFF during boot.

### Fork motors (Cytron MD10C / MD13S / MDD10A)
| Fork | PWM | DIR |
|---|---|---|
| F1 (motor 1) | D5 | D4 |
| F2 (motor 2) | D7 | D6 |
| F3 (motor 3) | D9 | D8 |
| F4 (motor 4) | D11 | D10 |

Connect Cytron GND to Mega GND. The motor supply is your 12 V DC. PWM runs at about 3.9 kHz.

### Mega ↔ ESP32 (Serial1, 115200 baud, checksum on every line)
| Mega | Between | ESP32 |
|---|---|---|
| D18 TX1 | **1 kΩ in series, then 2 kΩ to GND** (5 V → 3.3 V), or a logic-level converter module | GPIO16 (RX2) |
| D19 RX1 | direct | GPIO17 (TX2) |
| GND | direct | GND |
| 5V | direct | VIN (or power the ESP32 from its own USB) |

The ESP32 is a 3.3 V chip. With only the 1 kΩ in series (no 2 kΩ) it works for commissioning, but it is out of the ESP32's rating; add the 2 kΩ or a level converter for the finished machine.

---

## 3. Arduino IDE setup

1. **Mega:** board *Arduino Mega or Mega 2560*, open `lifter_mega/lifter_mega.ino`, then upload.
2. **ESP32:** in *Boards Manager* install **esp32 by Espressif Systems**. Select *ESP32 Dev Module*, open `esp32_bridge/esp32_bridge.ino`, check `STA_SSID` / `STA_PASS` at the top, then upload.
   * If the upload hangs at "Connecting…", hold the **BOOT** button on the ESP32 until it starts writing.
   * **Disconnect the ESP32's GPIO16/17 wires while uploading to the Mega and vice versa** if you see upload errors. Normally it isn't needed.
3. Open the ESP32 Serial Monitor (115200). Every 10 s it prints `[bridge] YOUR_HOTSPOT_SSID: 192.168.137.50   port 5000   client: …`.

**Bench test without Wi-Fi:** open the **Mega's** Serial Monitor (115200, newline) and type commands directly, for example `JOG 1 F` (runs fork 1 for 0.4 s), `HYD 0 U L` (lift to TOP), `STOP`.

---

## 4. First start-up

1. Power up. The Mega LED blinks slowly (waiting for the app). The ESP32 LED blinks slowly once it's on Wi-Fi.
2. Turn ON this PC's **Mobile Hotspot** (Settings → Network & internet → Mobile hotspot), band **2.4 GHz**. The ESP32 joins it at the fixed IP **192.168.137.50**.
3. Run the app (**`START_APP.bat`**). Select **Controller (Wi-Fi)**, address **`192.168.137.50`**, then click **CONNECT**. The Mega LED goes solid.
4. Open the **I/O** tab and press each switch by hand. Check that the right D-pin LED changes (F1 back = D53 … lift BOTTOM = D44).
5. **Parameters** tab: set **Travel back LS → front LS (mm)** for each fork, then click **✔ APPLY & SAVE**.
6. Jog each fork forward with **jog ▶**. If it moves backward, set *Invert motor direction* = 1.
7. **HOME ALL**, then **ALL FORWARD / CLOSE** once. Each fork learns its speed (`F1 speed learned: … mm/s` in the log). The app saves it to `lifter_params.json` and sends it back after every power-up, so this only needs repeating if the mechanics change.

### Wi-Fi that recovers by itself (no power cycle needed)

- The ESP32 joins **only** your PC's Mobile Hotspot. It never opens its own hotspot. If the hotspot is off or out of range it keeps retrying every 10 s, resets its radio every 5 min, and restarts itself after 30 min without Wi-Fi. When you come back hours later and the hotspot is on, it rejoins within ~10 s.
- The app: once you press **CONNECT** it stays "online". If the link drops it reconnects by itself, forever, without freezing the window, until you press **DISCONNECT**. If it was connected when you closed it, it connects again by itself when you start it.
- A Wi-Fi stall of up to 6 s does not reconnect. The Mega still stops any running motion after 1.5 s without commands, for safety, and logs `Wi-Fi stall > 1.5 s`.
- **Windows switches the Mobile Hotspot off** after a few minutes with no device connected (for example while the lifter is powered down). The app switches it back on by itself while it is waiting for the lifter (log: `PC Mobile Hotspot was OFF - switched it ON again`). To stop Windows doing this at all, open **Settings → Network & internet → Mobile hotspot** and turn **Power saving** OFF ("When no devices are connected, automatically turn off mobile hotspot"). Also keep the PC from sleeping while you use the lifter, because the hotspot stops when the PC sleeps.
- Mega ↔ ESP32: the ESP32 sends a heartbeat `#H` every second. If it stops for 4 s, the Mega reports `ESP32 bridge silent` on its USB Serial Monitor and treats the app as gone. A hardware watchdog restarts the ESP32 if it ever hangs.
- ESP32 Serial Monitor (115200), every 10 s: IP, client, number of joins and drops, last disconnect reason, and signal strength (RSSI). If RSSI is worse than about −75 dBm, move the PC closer.

Always use the fixed IP **192.168.137.50** in the app (`lifter.local` needs mDNS, which Windows hotspots don't always pass). The ESP32 is **2.4 GHz only**: set the hotspot band to 2.4 GHz.

---

## 5. How each function behaves

| Function | Behaviour |
|---|---|
| Hydraulic lift | Both posts are **one unit**: one UP, one DOWN, one TOP switch and one BOTTOM switch. |
| **UP/DOWN (hold)** | Runs only while the button is held. The app refreshes it every 150 ms, and the Mega stops it if no refresh arrives within 400 ms. |
| **to TOP / to BOTTOM** | Runs automatically until the limit switch, or until the run timeout (`hydto`, 60 s). |
| **Bypass limit SW** | Ignores the lift TOP/BOTTOM switches. Hold-to-run only. Turns OFF on app disconnect or reboot. |
| **ALL FORKS selector** | **FWD/CLOSE**: all 4 forks to their front LS. **BACK/OPEN**: all to their back LS (also re-homes them). |
| Individual fork | Jog (hold), seek front/back switch, home, **go to X mm** (needs homing), zero-here, stop. |
| Fork limits | Can **never** be bypassed, in any mode (jog, go-to, home, all-forward, master buttons). Checked on every loop pass, plus the soft max travel for jog / go-to. **Even if the motor direction or the front/back switch pins are swapped**, any switch that closes while the fork moves stops it, and only the opposite direction is then allowed. If the fork runs for 2 s while sitting on a switch and the switch never releases (it is pushing into it), it also stops. Both cases turn the lamp RED and log `F1 ran FWD into BACK LS!` or `F1 … LS not released`. Fix it with *Invert motor direction* for that fork, or by swapping its front/back LS pins, then press RESET. |
| App disconnect / Wi-Fi drop | Everything started from the app stops within 1.5 s, and bypass goes OFF. |
| E-STOP | No input fitted. **STOP ALL** (or Esc) in the app stops everything. A real mushroom E-stop that directly cuts the 24 V valve supply and the 12 V motor supply is strongly recommended. You can assign an E-stop input to a spare pin (D32–D41) and set *Use E-stop input* = 1. |

**Simulator:** select **Simulator** in the app to try everything without hardware.

---

## 6. Parameters tab

* **⬇ DOWNLOAD PARAMS** / **⬆ LOAD PARAMS**: save or load all settings (forks, general, pin map, geometry, connection) to or from a `.json` file.
* **✔ APPLY & SAVE**: sends the values to the controller and saves them as the active settings.
* **Pin assignment:** any function can be moved to any free Mega pin (see section 2). The app refuses two functions on the same pin.
* **Machine geometry (mm):** drives the to-scale animation and the clearance/collision check.

---

## 7. Protocol (for reference)

App → controller, one line each: `PING`, `STOP`, `RESET`, `GETP`, `HYD 0 U|D|S [H|L]`, `BYP 0 0|1`, `JOG n F|B|S`, `SEEK n|P1|P2|A F|B`, `MASTER F|B`, `HOME n|A`, `GOTO n|A <mm>`, `FSTOP n|A`, `ZERO n|A`, `SET <key> <value>`.
Every line in both directions ends with a checksum ` *HH` (XOR of all characters before it). Damaged lines are dropped, never executed; the Log reports how many. The app sends lines 12 ms apart (STOP jumps the queue), checks that the controller confirms every setting and re-sends what is missing, and reconnects by itself if data stops for 6 s.
Controller → app: `S {json status}` 10×/s, `P {json params}`, `I <event text>`, `L <fork> <mm/s>` (learned speed).
ESP32 → Mega: `#C1` app connected, `#C0` app disconnected.
