/*
  ============================================================================
   TWO-POST LIFTER CONTROLLER  —  Arduino Mega 2560  (the "brain")
  ============================================================================
   The Mega does everything the Portenta used to do:
     - Reads ALL inputs: 8 fork limit switches + lift TOP/BOTTOM limit switches
       (+ optional master buttons / E-stop).
     - Drives the lift UP / DOWN relays (+ optional pump / ready lamp).
     - Drives the 4 Cytron fork motor drivers directly (PWM + DIR).
     - Runs all fork logic: jog, go-to-mm, homing, seek-to-limit, all-forks.
     - Talks to the PC app through the ESP32 Wi-Fi bridge on Serial1.
   Safety lives HERE, not in the ESP32: if Wi-Fi or the ESP32 drops, every
   limit switch and every timeout still works.

   Forks have NO encoders: fork position is estimated from run time. It is set
   to 0 mm at the back LS and to max travel at the front LS, and each fork
   learns its speed on every full stroke (back LS -> front LS or back).

   ------------------------------- I/O MAP (defaults; remappable from the app) ---
   EVERY pin below (inputs, outputs, motor PWM/DIR) can be changed from the app
   (Parameters -> Pin assignment) to ANY free Mega pin. The map is saved in the
   Mega's EEPROM, so it survives a reboot. Defaults:

   INPUTS  (INPUT_PULLUP, via the opto board: closed = pin pulled to GND)
     D51  F1 front LS     D52  F1 back LS      (F1 = Post-1 FRONT fork)
     D50  F2 front LS     D53  F2 back LS      (F2 = Post-1 REAR fork)
     D46  F3 front LS     D45  F3 back LS      (F3 = Post-2 FRONT fork)
     D47  F4 front LS     D44  F4 back LS      (F4 = Post-2 REAR fork)
     D42  Lift TOP limit  D43  Lift BOTTOM limit
     D38-D41, D48, D49 spare
     front = open / extended into pallet, back = closed / home.
     Limit switches are NO (closed = pressed = tripped). For NC set hydnc/forknc = 1 in the app.

   OUTPUTS (to a 5 V relay module, active-LOW by default — see RELAY_ACTIVE_LOW)
     D22  Lift UP relay     D23  Lift DOWN relay
     D24  RED lamp relay    D25  GREEN lamp relay    D26  BLUE lamp relay
     A14  Pump contactor (runs during UP when the 'pump' parameter is 1 or 2)
     D27-D37 spare

   INDICATOR LAMPS (steady only - relays must not blink):
     RED   = stop / attention: E-stop latched, fault (lift run timeout or app
             lost while moving) or limit bypass ON.  Cleared by RESET or the
             next command.
     GREEN = ready: healthy and nothing moving.
     BLUE  = operating: lift or any fork moving.   (RED+BLUE = moving with bypass)
     All three ON for 1 s at power-up = lamp test.
   Only assigned pins are touched; every unassigned pin stays a plain input.

   FORK MOTORS (Cytron)
     F1: DIR D4  PWM D5     F2: DIR D6  PWM D7
     F3: DIR D8  PWM D9     F4: DIR D10 PWM D11

   ESP32 LINK: Serial1  TX1 = D18 -> (1k/2k divider) -> ESP32 GPIO16 (RX2)
                        RX1 = D19 <- ESP32 GPIO17 (TX2),   GND common
               115200 baud.  Every line carries a checksum " *HH" (XOR of the
               characters before it); damaged lines are dropped, never executed.
               "#C1" / "#C0" from the ESP32 = app connected / disconnected,
               "#H" every 1 s = ESP32 heartbeat (silent > 4 s is reported on USB).
   USB Serial (115200): the same commands work from the Serial Monitor for
               bench tests (e.g. "JOG 1 F" , "HYD 0 U L", "STOP").
  ============================================================================
*/
#include <stdarg.h>
#include <EEPROM.h>

// ============================ USER CONFIG ===================================
#define LINK               Serial1      // to ESP32
#define LINK_BAUD          115200       // must match esp32_bridge.ino (robust over the resistor divider)
#define USB_BAUD           115200
#define RELAY_ACTIVE_LOW   1            // 1 = typical opto relay board (IN low = relay ON)
#define FORK_MMS_DEFAULT   10.0f        // fork speed at PWM 255 (mm/s) until learned
#define FORK_TICK_MS       20           // fork control loop 50 Hz
#define STATUS_MS          100          // status to app 10 Hz
#define APP_TIMEOUT_MS     1500         // no line from app -> treat as lost
#define HOLD_KEEP_MS       400          // hold-to-run must be refreshed
#define LIMIT_DEBOUNCE_MS  5
#define LS_LEAVE_MS        10000        // running off a closed limit switch must release it within this time (slow forks!)
#define LS_REARM_MS        500          // a switch must be open this long before closing again counts as "ran into it" (ignores bounce when leaving it)
#define BUTTON_DEBOUNCE_MS 30
#define GOTO_TOL_MM        0.5f
#define SLOW_ZONE_MM       15.0f
#define ACCEL_STEP         12           // pwm units per tick (ramp up)
#define LED_PIN            13

// ===========================================================================

// ---------------- remappable pin map (set from the app: SET pin.<key> <Mega pin>) ----------
// Every value is a real Mega pin number (2-69, A0-A15 = 54-69). 255 = not used.
// Not allowed: 0/1 (USB), 18/19 (ESP32 link), 13 (status LED). PWM pins must be PWM-capable.
#define PIN_NONE   255
#define EE_MAGIC   0x4C46                           // "LF" - pin map stored in EEPROM
struct LifterPins {
  // ---- FINAL MACHINE PIN MAP (locked 18-11-2026) ----
  uint8_t top = 42, bot = 43;                       // lift TOP / BOTTOM limit
  uint8_t mf = PIN_NONE, mb = PIN_NONE, estop = PIN_NONE;
  uint8_t fF[4] = { 51, 50, 46, 47 };               // fork front LS  F1..F4
  uint8_t fB[4] = { 52, 53, 45, 44 };               // fork back LS   F1..F4
  uint8_t up = 22, dn = 23;                         // lift UP / DOWN relay
  uint8_t up2 = PIN_NONE, dn2 = PIN_NONE, pump = 68, ready = PIN_NONE;   // pump contactor = A14
  uint8_t lr = 24, lg = 25, lb = 26;                // lamps RED / GREEN / BLUE
  uint8_t pwm[4] = { 5, 7, 9, 11 };                 // Cytron PWM  F1..F4
  uint8_t dir[4] = { 4, 6, 8, 10 };                 // Cytron DIR  F1..F4
} pm;

// function tables (same order as the app): 13 inputs, 9 outputs
enum { I_TOP, I_BOT, I_MF, I_MB, I_ESTOP, I_F1F };          // I_F1F + 2*i = fork i front, +1 = back
enum { O_UP, O_DN, O_UP2, O_DN2, O_PUMP, O_READY, O_LR, O_LG, O_LB };
#define N_FIN  13
#define N_FOUT 9
uint8_t* const IN_PTR[N_FIN] = { &pm.top, &pm.bot, &pm.mf, &pm.mb, &pm.estop,
  &pm.fF[0], &pm.fB[0], &pm.fF[1], &pm.fB[1], &pm.fF[2], &pm.fB[2], &pm.fF[3], &pm.fB[3] };
uint8_t* const OUT_PTR[N_FOUT] = { &pm.up, &pm.dn, &pm.up2, &pm.dn2, &pm.pump, &pm.ready, &pm.lr, &pm.lg, &pm.lb };

bool pinAllowed(uint8_t p) { return p >= 2 && p <= 69 && p != 13 && p != 18 && p != 19; }
bool pwmCapable(uint8_t p) { return (p >= 2 && p <= 12) || (p >= 44 && p <= 46); }
// who uses Mega pin p (other than the slot 'self')? -> name, or nullptr if free
const char* pinUser(uint8_t p, const uint8_t* self) {
  if (p == PIN_NONE) return nullptr;
  for (uint8_t k = 0; k < N_FIN; k++)  if (IN_PTR[k] != self && *IN_PTR[k] == p) return "an input";
  for (uint8_t k = 0; k < N_FOUT; k++) if (OUT_PTR[k] != self && *OUT_PTR[k] == p) return "an output";
  for (uint8_t k = 0; k < 4; k++) {
    if (&pm.pwm[k] != self && pm.pwm[k] == p) return "a motor PWM";
    if (&pm.dir[k] != self && pm.dir[k] == p) return "a motor DIR";
  }
  return nullptr;
}

// ------------------------------ debounce ------------------------------------
struct Deb {
  bool st = false, last = false, init = false; uint32_t t = 0;
  bool update(bool raw, uint32_t now, uint16_t ms) {
    if (!init) { st = last = raw; init = true; t = now; return st; }
    if (raw != last) { last = raw; t = now; }
    else if (raw != st && (now - t) >= ms) st = raw;
    return st;
  }
};
Deb debIn[N_FIN];
bool fin[N_FIN];                         // per input function: true = contact closed (pin pulled LOW)

// ------------------------------ parameters ----------------------------------
struct ForkCfg { float mmRev = 5.0f; float cpr = 600.0f; float maxMM = 500.0f;
                 int spd = 200; int slow = 70; bool dinv = false; bool einv = false;
                 float mms = FORK_MMS_DEFAULT; };
struct Cfg {
  ForkCfg f[4];
  int  homeSpd = 120;
  bool hydNC = false, forkNC = false, estopNC = true, estopUse = false;   // limit switches are NO
  int  hydTO = 60;      // s, max continuous hydraulic run
  int  pump  = 0;       // 0 = never, 1 = during UP, 2 = during UP and DOWN
  bool msel  = false;   // master inputs: false = 2 push-buttons, true = 3-pos selector
} cfg;

// ------------------------------ hydraulics ----------------------------------
struct Hyd { char cmd = 'S'; char src = '-'; uint32_t tStart = 0, tKeep = 0;
             bool limU = false, limD = false, byp = false;
             char blkU = 'U', blkD = 'D';               // direction each switch blocks (learned if wired the other way)
             bool sU = false, sD = false; uint32_t tOnSw = 0;
             uint32_t tRelU = 0, tRelD = 0;             // when each switch last opened (bounce filter)
             // true = the lift may NOT run in direction d ('U'/'D') because a tripped switch blocks it
             // (member function: Arduino's auto-prototypes can not break it)
             bool blocks(char d) const { return !byp && ((limU && blkU == d) || (limD && blkD == d)); } };
Hyd hyd[2];
#define HYD_LS_LEAVE_MS 10000                          // lift running off a closed limit must release it within this time

// ------------------------------ forks ---------------------------------------
enum FMode : uint8_t { F_IDLE, F_JOG, F_GOTO, F_SEEK, F_HOME };
const char* const FMODE_TXT[] = { "IDLE", "JOG", "GOTO", "SEEK", "HOME" };
struct Fork {
  FMode mode = F_IDLE; int8_t dir = 0; float target = 0;
  bool homed = false;
  int pwm = 0; uint32_t tKeep = 0; bool app = false; bool master = false;
  bool limF = false, limB = false, prevLimB = false, prevLimF = false;
  float est = 0; uint32_t tLast = 0;               // time-based position
  float stroke = 0; int8_t strokeDir = 0;          // full-stroke speed learning
  int out = 0;                                     // pwm actually on the motor
  int8_t blkF = +1, blkB = -1;                     // direction each switch blocks (learned if wired the other way)
  bool sF = false, sB = false;                     // switch state seen by the safety layer
  uint32_t tOnSw = 0;                              // running while a switch stays closed, since
  uint32_t tRelF = 0, tRelB = 0;                   // when each switch last opened (bounce filter)
};
Fork fk[4];
// true = this fork may NOT run in direction d (+1 fwd / -1 back) because a switch blocks it
void lsLearnReset() {                                 // wiring fixed / RESET -> normal switch rules
  for (int i = 0; i < 4; i++) { fk[i].blkF = +1; fk[i].blkB = -1; fk[i].tOnSw = 0; }
  hyd[0].blkU = 'U'; hyd[0].blkD = 'D'; hyd[0].tOnSw = 0;   // lift too
}
bool limBlocks(int i, int8_t d) {
  return (fk[i].limF && fk[i].blkF == d) || (fk[i].limB && fk[i].blkB == d);
}

// ------------------------------ system --------------------------------------
bool estopIn = false, estopLatched = false;
bool faultLatched = false;               // RED lamp: fault until RESET or the next command
bool outState[N_FOUT];                   // per output function
char lastMsg[80] = "boot";
bool clientActive = false; uint32_t tAppRx = 0;
bool bridgeClient = false;               // ESP32 says an app TCP connection is open (#C1 / #C0)
uint32_t tEspRx = 0; bool espSilent = false;   // ESP32 heartbeat "#H" every 1 s
#define LINK_UP (clientActive || bridgeClient)  // keep status flowing while the app is connected
char linkBuf[96]; uint8_t linkLen = 0;
char usbBuf[96];  uint8_t usbLen = 0;

// ------------------------------ non-blocking TX ring -------------------------
// Everything to the app goes through this buffer so the control loop never
// waits for the serial port (limit switches are checked every pass).
#define TXQ 1536
char txq[TXQ]; uint16_t txHead = 0, txTail = 0;
uint16_t txFree() { return (uint16_t)(TXQ - 1 - ((txHead - txTail + TXQ) % TXQ)); }
void txPut(const char* s, uint16_t n) {
  if (n > txFree()) return;                            // drop rather than block
  for (uint16_t i = 0; i < n; i++) { txq[txHead] = s[i]; txHead = (txHead + 1) % TXQ; }
}
void txDrain() {
  int room = LINK.availableForWrite();
  while (room-- > 0 && txTail != txHead) { LINK.write(txq[txTail]); txTail = (txTail + 1) % TXQ; }
}
char wb[112];
uint8_t txCs = 0;                                      // running XOR of the line being sent
void W(const char* fmt, ...) {                         // formatted write into the TX ring
  va_list ap; va_start(ap, fmt); int n = vsnprintf(wb, sizeof wb, fmt, ap); va_end(ap);
  if (n > (int)sizeof wb - 1) n = sizeof wb - 1;
  int start = 0;
  for (int i = 0; i < n; i++) {
    if (wb[i] == '\n') {                               // end of line -> append " *HH"
      if (i > start) txPut(wb + start, i - start);
      char t[6]; snprintf(t, sizeof t, " *%02X\n", txCs);
      txPut(t, 5); txCs = 0; start = i + 1;
    } else txCs ^= (uint8_t)wb[i];
  }
  if (n > start) txPut(wb + start, n - start);
}

// ============================================================================
//                               helpers
// ============================================================================
static long rnd(float v) { return (long)(v < 0 ? v - 0.5f : v + 0.5f); }
static char* f2s(char* o, float v) {
  long x = rnd(v * 100.0f); bool neg = x < 0; if (neg) x = -x;
  sprintf(o, "%s%ld.%02ld", neg ? "-" : "", x / 100, x % 100); return o;
}

void evt(const char* fmt, ...) {
  va_list ap; va_start(ap, fmt); vsnprintf(lastMsg, sizeof lastMsg, fmt, ap); va_end(ap);
  for (char* c = lastMsg; *c; c++) if (*c == '"' || *c == '\\') *c = '\'';
  if (Serial.availableForWrite() > 40) { Serial.print(F("[EVT] ")); Serial.println(lastMsg); }
  if (LINK_UP) W("I %s\n", lastMsg);
}

float posMM(int i) { return fk[i].est; }

void setOut(uint8_t k, bool on) {                       // k = output function O_xxx
  if (outState[k] == on) return;
  outState[k] = on;
  uint8_t p = *OUT_PTR[k];
  if (p != PIN_NONE) digitalWrite(p, (on ^ (RELAY_ACTIVE_LOW != 0)) ? HIGH : LOW);
}

// configure every assigned pin: inputs pulled up, outputs held OFF, motors stopped
#define SCAN_FIRST 38                                // pin finder bank: D38-D53 (the switch bank)
#define SCAN_LAST  53
bool isDriven(uint8_t p) {                           // assigned as an output or a motor pin?
  for (uint8_t k = 0; k < N_FOUT; k++) if (*OUT_PTR[k] == p) return true;
  for (uint8_t i = 0; i < 4; i++) if (pm.pwm[i] == p || pm.dir[i] == p) return true;
  return false;
}
void applyPinModes() {
  // switch bank: every pin that is not an output/motor gets a pull-up, so the app's
  // pin finder can see a switch wherever it is wired in D38-D53
  for (uint8_t p = SCAN_FIRST; p <= SCAN_LAST; p++) if (!isDriven(p)) pinMode(p, INPUT_PULLUP);
  for (uint8_t k = 0; k < N_FIN; k++) if (*IN_PTR[k] != PIN_NONE) pinMode(*IN_PTR[k], INPUT_PULLUP);
  for (uint8_t k = 0; k < N_FOUT; k++) {
    uint8_t p = *OUT_PTR[k];
    outState[k] = false;
    if (p != PIN_NONE) { digitalWrite(p, RELAY_ACTIVE_LOW ? HIGH : LOW); pinMode(p, OUTPUT); }
  }
  for (uint8_t i = 0; i < 4; i++) {
    if (pm.dir[i] != PIN_NONE) { digitalWrite(pm.dir[i], LOW); pinMode(pm.dir[i], OUTPUT); }
    if (pm.pwm[i] != PIN_NONE) { digitalWrite(pm.pwm[i], LOW); pinMode(pm.pwm[i], OUTPUT); }
  }
}

// ---- pin map + motor direction kept in EEPROM ----
struct EeData { uint16_t magic; LifterPins pins; bool dinv[4]; };
void saveMap();
bool loadMap();

void setMotor(uint8_t i, int v) {
  v = constrain(v, -255, 255);
  if (fk[i].out == v) return;
  fk[i].out = v;
  if (pm.dir[i] != PIN_NONE) digitalWrite(pm.dir[i], v >= 0 ? HIGH : LOW);
  if (pm.pwm[i] != PIN_NONE) analogWrite(pm.pwm[i], abs(v));
}

void stopAll(bool forksOnly);

// ============================================================================
//                               inputs
// ============================================================================
void readInputs(uint32_t now) {
  for (uint8_t k = 0; k < N_FIN; k++) {
    uint8_t p = *IN_PTR[k];
    bool closed = p != PIN_NONE && digitalRead(p) == LOW;   // pull-up: contact closed = LOW
    uint16_t db = (k == I_MF || k == I_MB) ? BUTTON_DEBOUNCE_MS : LIMIT_DEBOUNCE_MS;
    fin[k] = debIn[k].update(closed, now, db);
  }
  // tripped = switch actuated. NC: actuated -> contact opens
  auto trip = [](bool v, bool nc) { return nc ? !v : v; };
  hyd[0].limU = pm.top != PIN_NONE && trip(fin[I_TOP], cfg.hydNC);
  hyd[0].limD = pm.bot != PIN_NONE && trip(fin[I_BOT], cfg.hydNC);
  for (int i = 0; i < 4; i++) {
    fk[i].limF = pm.fF[i] != PIN_NONE && trip(fin[I_F1F + 2 * i], cfg.forkNC);
    fk[i].limB = pm.fB[i] != PIN_NONE && trip(fin[I_F1F + 2 * i + 1], cfg.forkNC);
  }
  estopIn = cfg.estopUse && pm.estop != PIN_NONE && trip(fin[I_ESTOP], cfg.estopNC);
  if (estopIn && !estopLatched) { estopLatched = true; stopAll(false); evt("E-STOP ACTIVE"); }
}

// ============================================================================
//                               hydraulics
// ============================================================================
void hydStop(int p, const char* why) {
  if (hyd[p].cmd != 'S' && why) evt("Lift hydraulic stop: %s", why);
  if (hyd[p].cmd != 'S' && why && !strcmp(why, "run timeout")) faultLatched = true;
  hyd[p].cmd = 'S'; hyd[p].src = '-';
}

void hydCommand(int p, char dir, char src) {
  if (dir == 'S') { hydStop(p, nullptr); return; }
  if (estopLatched) { evt("Lift rejected: E-STOP latched"); return; }
  Hyd& h = hyd[p];
  if (src == 'L' && h.byp) { evt("Lift: auto move not allowed with bypass ON (use hold)"); return; }
  if (h.blocks(dir)) {                            // only a switch blocking THIS direction refuses it
    evt("Lift at %s LS - can not go %s", (h.limU && h.blkU == dir) ? "TOP" : "BOTTOM", dir == 'U' ? "UP" : "DOWN");
    return;
  }
  uint32_t now = millis();
  faultLatched = false;                               // operator acted -> fault acknowledged
  if (h.cmd != dir) { h.tStart = now; if (src == 'L') evt("Lift auto %s", dir == 'U' ? "UP" : "DOWN"); }
  h.cmd = dir; h.src = src; h.tKeep = now;
}

void hydTick(uint32_t now) {
  Hyd& h = hyd[0];                                    // posts are one unit: only hyd[0] is real
  // a switch that closes while the lift runs ALWAYS stops it - even if TOP/BOTTOM pins or
  // UP/DOWN relays are swapped. Then only the opposite direction is allowed (same as forks).
  if (h.cmd != 'S' && !h.byp) {
    const char* dn = h.cmd == 'U' ? "UP" : "DOWN";
    if (h.limU && !h.sU && h.blkU != h.cmd && now - h.tRelU > LS_REARM_MS) { h.blkU = h.cmd; faultLatched = true;
      evt("Lift ran %s into TOP LS! Swap TOP/BOTTOM pins or UP/DOWN relays", dn); }
    if (h.limD && !h.sD && h.blkD != h.cmd && now - h.tRelD > LS_REARM_MS) { h.blkD = h.cmd; faultLatched = true;
      evt("Lift ran %s into BOTTOM LS! Swap TOP/BOTTOM pins or UP/DOWN relays", dn); }
    // already ON a switch and running "away" but it never releases -> really driving into it
    if (h.limU || h.limD) {
      if (!h.tOnSw) h.tOnSw = now | 1;
      else if (now - h.tOnSw > HYD_LS_LEAVE_MS) {
        if (h.limU) h.blkU = h.cmd; else h.blkD = h.cmd;
        faultLatched = true; h.tOnSw = 0;
        evt("Lift %s LS not released - driving into it! Swap TOP/BOTTOM pins or UP/DOWN relays", h.limU ? "TOP" : "BOTTOM");
      }
    } else h.tOnSw = 0;
  } else h.tOnSw = 0;
  if (!h.limU && h.sU) h.tRelU = now;                 // switch just opened
  if (!h.limD && h.sD) h.tRelD = now;
  if (!h.limU) h.blkU = 'U';                          // switch released -> normal rule again
  if (!h.limD) h.blkD = 'D';
  h.sU = h.limU; h.sD = h.limD;
  if (h.cmd != 'S') {
    if (estopLatched)                            hydStop(0, "E-STOP");
    else if (h.blocks(h.cmd))                hydStop(0, (h.limU && h.blkU == h.cmd) ? "TOP limit" : "BOTTOM limit");
    else if (h.src == 'H' && now - h.tKeep > HOLD_KEEP_MS) hydStop(0, nullptr);
    else if (now - h.tStart > (uint32_t)cfg.hydTO * 1000UL) hydStop(0, "run timeout");
  }
  hyd[1] = hyd[0];                                    // mirror for status / app
  bool up = hyd[0].cmd == 'U', dn = hyd[0].cmd == 'D';
  setOut(O_UP, up); setOut(O_DN, dn);
  setOut(O_UP2, up); setOut(O_DN2, dn);
  setOut(O_PUMP, (cfg.pump >= 1 && up) || (cfg.pump >= 2 && dn));
  setOut(O_READY, !estopLatched);
}

// ============================================================================
//                               forks
// ============================================================================
void forkStop(int i, const char* why) {
  static const char* lastWhy[4]; static uint32_t tWhy[4];   // same reason again within 2 s -> say it once
  if (fk[i].mode != F_IDLE && why) {
    uint32_t n = millis();
    if (why != lastWhy[i] || n - tWhy[i] > 2000) evt("F%d stop: %s", i + 1, why);
    lastWhy[i] = why; tWhy[i] = n;
  }
  fk[i].mode = F_IDLE; fk[i].pwm = 0; fk[i].dir = 0; fk[i].master = false;
}

void stopAll(bool forksOnly) {
  for (int i = 0; i < 4; i++) forkStop(i, nullptr);
  if (!forksOnly) { hydStop(0, nullptr); hydStop(1, nullptr); }
}

bool forkCanStart(int i) {
  if (estopLatched) { evt("F%d rejected: E-STOP latched", i + 1); return false; }
  faultLatched = false;                               // operator acted -> fault acknowledged
  return true;
}

void forkJog(int i, int8_t dir, bool app) {
  if (dir == 0) { forkStop(i, nullptr); return; }
  if (!forkCanStart(i)) return;
  static uint32_t tSaid[4];                           // say it once per press, not every 150 ms
  if (limBlocks(i, dir)) { uint32_t n = millis(); bool say = n - tSaid[i] > 2000; tSaid[i] = n;
    if (say) evt("F%d at %s limit - can not jog %s", i + 1,
                                (fk[i].limF && fk[i].blkF == dir) ? "FRONT" : "BACK", dir > 0 ? "forward" : "back");
    return; }
  if (fk[i].mode != F_JOG || fk[i].dir != dir) fk[i].pwm = 0;
  fk[i].mode = F_JOG; fk[i].dir = dir; fk[i].tKeep = millis(); fk[i].app = app; fk[i].master = false;
}

void forkSeek(int i, int8_t dir, bool app, bool master) {
  if (!forkCanStart(i)) return;
  // only a switch that blocks THIS direction stops a seek - a fork sitting on a limit
  // can always seek away from it (also when that switch was learned as wired swapped)
  if (limBlocks(i, dir)) {
    if (dir > 0 && fk[i].limF && fk[i].blkF == 1) return;                                    // already closed
    if (dir < 0 && fk[i].limB && fk[i].blkB == -1) { fk[i].est = 0; fk[i].homed = true; return; }  // already home
    evt("F%d blocked by a limit switch", i + 1); return;
  }
  fk[i].mode = F_SEEK; fk[i].dir = dir; fk[i].pwm = 0; fk[i].app = app; fk[i].master = master;
}

void forkHome(int i, bool app) {
  if (!forkCanStart(i)) return;
  if (fk[i].limB && fk[i].blkB == -1) { fk[i].est = 0; fk[i].homed = true; evt("F%d homed (already on back LS)", i + 1); return; }
  fk[i].mode = F_HOME; fk[i].dir = -1; fk[i].pwm = 0; fk[i].app = app; fk[i].master = false;
}

void forkGoto(int i, float mm, bool app) {
  if (!forkCanStart(i)) return;
  if (!fk[i].homed) { evt("F%d not homed - home first", i + 1); return; }
  if (mm < 0) mm = 0;
  if (mm > cfg.f[i].maxMM) mm = cfg.f[i].maxMM;
  fk[i].target = mm; fk[i].mode = F_GOTO; fk[i].pwm = 0; fk[i].app = app; fk[i].master = false;
}

void learned(int i) {                                 // speed learned on a full stroke
  char t[16];
  evt("F%d speed learned: %ld mm/s @255", i + 1, rnd(cfg.f[i].mms));
  if (LINK_UP) W("L %d %s\n", i + 1, f2s(t, cfg.f[i].mms));   // app saves it
}

void forkTick(uint32_t now) {
  for (int i = 0; i < 4; i++) {
    Fork& f = fk[i]; ForkCfg& c = cfg.f[i];

    // ---- time-based position: integrate the commanded speed since last tick ----
    float dt = f.tLast ? (now - f.tLast) / 1000.0f : 0; f.tLast = now;
    if (dt > 0.2f) dt = 0.2f;
    float run = f.pwm / 255.0f * dt;                  // "full-speed seconds", + = forward
    f.est += run * c.mms;
    if (f.strokeDir && run != 0 && ((run > 0) == (f.strokeDir > 0))) f.stroke += fabs(run);
    else if (f.strokeDir && f.pwm != 0) f.strokeDir = 0;   // reversed -> not a clean stroke
    if (!f.limB && f.prevLimB && f.pwm > 0) { f.strokeDir = +1; f.stroke = 0; }
    if (!f.limF && f.prevLimF && f.pwm < 0) { f.strokeDir = -1; f.stroke = 0; }
    if (f.limF && !f.prevLimF && f.strokeDir > 0 && f.stroke > 0.5f) {
      c.mms = c.maxMM / f.stroke; f.strokeDir = 0; learned(i); }
    if (f.limB && !f.prevLimB && f.strokeDir < 0 && f.stroke > 0.5f) {
      c.mms = c.maxMM / f.stroke; f.strokeDir = 0; learned(i); }
    if (f.limB) f.est = 0;                            // switches are the true references
    if (f.limF && f.homed) f.est = c.maxMM;
    if (f.est < 0) f.est = 0;
    if (f.est > c.maxMM) f.est = c.maxMM;

    // back limit = zero reference
    if (f.limB && !f.prevLimB) { if (!f.homed) evt("F%d homed on back LS", i + 1); f.homed = true; }
    f.prevLimB = f.limB; f.prevLimF = f.limF;

    float pos = posMM(i);
    int want = 0;
    switch (f.mode) {
      case F_IDLE: break;
      case F_JOG:
        if (now - f.tKeep > HOLD_KEEP_MS) { forkStop(i, nullptr); break; }
        want = f.dir * c.spd; break;
      case F_SEEK:
        if (limBlocks(i, f.dir)) { bool fr = f.limF && f.blkF == f.dir; forkStop(i, nullptr);
          evt("F%d reached %s LS", i + 1, fr ? "FRONT" : "BACK"); break; }
        want = f.dir * c.spd; break;
      case F_HOME:
        if (f.limB) { forkStop(i, nullptr); f.est = 0; f.homed = true; evt("F%d homed", i + 1); break; }
        want = -cfg.homeSpd; break;
      case F_GOTO: {
        float err = f.target - pos;
        if (fabs(err) <= GOTO_TOL_MM) { forkStop(i, nullptr); evt("F%d at %ld mm", i + 1, rnd(f.target)); break; }
        float k = fabs(err) / SLOW_ZONE_MM; if (k > 1) k = 1;
        int s = c.slow + (int)((c.spd - c.slow) * k);
        want = err > 0 ? s : -s; break;
      }
    }

    // ---- hard safety: limits, soft max, estop ----
    if (want != 0 && limBlocks(i, want > 0 ? 1 : -1)) {      // a tripped switch blocks this direction (any mode)
      bool front = f.limF && f.blkF == (want > 0 ? 1 : -1);
      want = 0; if (f.mode != F_IDLE) forkStop(i, f.mode == F_SEEK ? nullptr : (front ? "FRONT LS" : "BACK LS"));
    }
    // soft max: only for jog / go-to. A seek runs to the switch itself (the real reference),
    // so an unlearned speed estimate can never stop it short of the front LS.
    if (want > 0 && f.homed && pos >= c.maxMM && f.mode != F_SEEK && !(f.limF && f.blkF != 1)) { want = 0; forkStop(i, "soft max travel"); }
    if (estopLatched) { if (f.mode != F_IDLE) forkStop(i, "E-STOP"); want = 0; }

    // ---- ramp (stops are immediate) ----
    if (want == 0) f.pwm = 0;
    else if (f.pwm != 0 && ((want > 0) != (f.pwm > 0))) f.pwm = 0;
    else { int d = want - f.pwm; if (d > ACCEL_STEP) d = ACCEL_STEP; if (d < -ACCEL_STEP) d = -ACCEL_STEP; f.pwm += d; }
  }
}

// Second, independent safety layer: runs on EVERY loop pass, straight from the
// switches. A tripped limit cuts its motor within microseconds, before forkTick.
void motorsApply() {
  for (int i = 0; i < 4; i++) {
    Fork& f = fk[i];
    int8_t run = f.out == 0 ? 0 : (f.pwm > 0 ? 1 : f.pwm < 0 ? -1 : 0);   // direction the motor is running
    // a switch that closes while the motor runs ALWAYS stops it - even if motor direction
    // or the front/back pins are swapped. Then only the opposite direction is allowed.
    if (!f.limF && f.sF) f.tRelF = millis();          // switch just opened
    if (!f.limB && f.sB) f.tRelB = millis();
    if (f.limF && !f.sF && run && f.blkF != run && millis() - f.tRelF > LS_REARM_MS) {
      f.blkF = run; faultLatched = true;
      evt("F%d ran %s into FRONT LS! Set Invert dir or swap F%df/F%db pins", i + 1, run > 0 ? "FWD" : "BACK", i + 1, i + 1);
    }
    if (f.limB && !f.sB && run && f.blkB != run && millis() - f.tRelB > LS_REARM_MS) {
      f.blkB = run; faultLatched = true;
      evt("F%d ran %s into BACK LS! Set Invert dir or swap F%df/F%db pins", i + 1, run > 0 ? "FWD" : "BACK", i + 1, i + 1);
    }
    // already ON a switch and running "away" but the switch never releases -> it is
    // really driving INTO it (wiring swapped): stop and block that direction too
    if (run && (f.limF || f.limB)) {
      if (!f.tOnSw) f.tOnSw = millis() | 1;
      else if (millis() - f.tOnSw > LS_LEAVE_MS) {
        if (f.limF) f.blkF = run; else f.blkB = run;
        faultLatched = true; f.tOnSw = 0;
        evt("F%d %s LS not released - pushing into it! Set Invert dir or swap F%df/F%db", i + 1,
            f.limF ? "FRONT" : "BACK", i + 1, i + 1);
      }
    } else f.tOnSw = 0;
    if (!f.limF) f.blkF = +1;                         // switch released -> normal rule again
    if (!f.limB) f.blkB = -1;
    f.sF = f.limF; f.sB = f.limB;
    int v = f.pwm;
    if (v != 0 && limBlocks(i, v > 0 ? 1 : -1)) v = 0;   // forkTick stops the mode on its next tick
    if (estopLatched) v = 0;
    setMotor(i, cfg.f[i].dinv ? -v : v);
  }
}

// ============================================================================
//                               indicator lamps
// ============================================================================
void lampsTick(uint32_t now) {
  if (now < 1000) { setOut(O_LR, true); setOut(O_LG, true); setOut(O_LB, true); return; }   // lamp test
  bool moving = hyd[0].cmd != 'S';
  for (int i = 0; i < 4; i++) if (fk[i].pwm != 0) moving = true;
  bool red = estopLatched || faultLatched || hyd[0].byp;
  setOut(O_LR, red);
  setOut(O_LB, moving);
  setOut(O_LG, !red && !moving);
}

// ============================================================================
//                               physical buttons
// ============================================================================
bool prevMF = false, prevMB = false; uint32_t tBoth = 0;
bool anyMaster() { for (int i = 0; i < 4; i++) if (fk[i].master && fk[i].mode != F_IDLE) return true; return false; }
void tryReset() {
  faultLatched = false;
  lsLearnReset();
  if (estopIn) { evt("Reset refused: E-stop input still active"); return; }
  estopLatched = false; evt("E-STOP reset");
}

void buttonsTick(uint32_t now) {
  bool mf = pm.mf != PIN_NONE && fin[I_MF], mb = pm.mb != PIN_NONE && fin[I_MB];
  if (cfg.msel) {                                    // maintained 3-position selector switch
    if (mf && !prevMF) { evt("Selector: ALL FORWARD"); for (int i = 0; i < 4; i++) forkSeek(i, +1, false, true); }
    if (mb && !prevMB) { evt("Selector: ALL BACK");    for (int i = 0; i < 4; i++) forkSeek(i, -1, false, true); }
    if (((!mf && prevMF) || (!mb && prevMB)) && anyMaster()) { stopAll(true); evt("Selector: centre - STOP"); }
    prevMF = mf; prevMB = mb; return;
  }
  if (mf && mb) {                                    // hold both 2 s = E-stop reset
    if (!tBoth) tBoth = now;
    if (now - tBoth > 2000 && estopLatched) { tryReset(); tBoth = now + 100000; }
  } else tBoth = 0;
  if (mf && !prevMF && !mb) {
    if (anyMaster()) { stopAll(true); evt("Master: STOP"); }
    else { evt("Master button: FORWARD"); for (int i = 0; i < 4; i++) forkSeek(i, +1, false, true); }
  }
  if (mb && !prevMB && !mf) {
    if (anyMaster()) { stopAll(true); evt("Master: STOP"); }
    else { evt("Master button: BACK/CLOSE"); for (int i = 0; i < 4; i++) forkSeek(i, -1, false, true); }
  }
  prevMF = mf; prevMB = mb;
}

// ============================================================================
//                               app protocol
// ============================================================================
bool paramsPending = false;
void sendParams() { paramsPending = true; }          // sent from loop() once the whole message fits
void sendParamsNow() {
  if (!LINK_UP) { paramsPending = false; return; }
  if (txFree() < 900) return;                         // never send it in pieces
  paramsPending = false;
  char a[16], m[16], x[16], v[16];
  W("P {\"f\":[");
  for (int i = 0; i < 4; i++) {
    const ForkCfg& c = cfg.f[i];
    W("%s{\"mmrev\":%s,\"cpr\":%s,\"max\":%s,\"spd\":%d,\"slow\":%d,\"dinv\":%d,\"einv\":%d,\"mms\":%s}",
      i ? "," : "", f2s(a, c.mmRev), f2s(m, c.cpr), f2s(x, c.maxMM), c.spd, c.slow, c.dinv, c.einv, f2s(v, c.mms));
  }
  W("],\"homespd\":%d,\"hydnc\":%d,\"forknc\":%d,\"estopnc\":%d,", cfg.homeSpd, cfg.hydNC, cfg.forkNC, cfg.estopNC);
  W("\"estopuse\":%d,\"hydto\":%d,\"pump\":%d,\"msel\":%d,", cfg.estopUse, cfg.hydTO, cfg.pump, cfg.msel);
  W("\"pin\":{\"top\":%d,\"bot\":%d,\"mf\":%d,\"mb\":%d,\"estop\":%d,", pm.top, pm.bot, pm.mf, pm.mb, pm.estop);
  W("\"up\":%d,\"dn\":%d,\"up2\":%d,\"dn2\":%d,\"pump\":%d,\"ready\":%d", pm.up, pm.dn, pm.up2, pm.dn2, pm.pump, pm.ready);
  W(",\"lr\":%d,\"lg\":%d,\"lb\":%d", pm.lr, pm.lg, pm.lb);
  for (int i = 0; i < 4; i++) W(",\"p%d\":%d,\"d%d\":%d", i + 1, pm.pwm[i], i + 1, pm.dir[i]);
  for (int i = 0; i < 4; i++) W(",\"f%df\":%d,\"f%db\":%d", i + 1, pm.fF[i], i + 1, pm.fB[i]);
  W("}}\n");
}

void sendStatus(uint32_t now) {
  if (!LINK_UP || txFree() < 1100) return;      // never block: skip a frame if the link is busy
  char t1[16], t2[16];
  W("S {\"t\":%lu,\"link\":1,\"estop\":%d,\"estopIn\":%d,\"mb\":[%d,%d],\"fout\":[",
    (unsigned long)now, estopLatched, estopIn, fin[I_MF], fin[I_MB]);
  for (int i = 0; i < N_FOUT; i++) W("%s%d", i ? "," : "", outState[i]);
  W("],\"fin\":[");
  for (int i = 0; i < N_FIN; i++) W("%s%d", i ? "," : "", fin[i]);
  W("],\"hyd\":[");
  for (int p = 0; p < 2; p++) {
    const Hyd& h = hyd[p];
    float run = h.cmd == 'S' ? 0 : (now - h.tStart) / 1000.0f;
    W("%s{\"cmd\":\"%c\",\"src\":\"%c\",\"limU\":%d,\"limD\":%d,\"byp\":%d,\"run\":%s}",
      p ? "," : "", h.cmd, h.src, h.limU, h.limD, h.byp, f2s(t1, run));
  }
  W("],\"fork\":[");
  for (int i = 0; i < 4; i++) {
    const Fork& f = fk[i];
    W("%s{\"pos\":%s,\"cnt\":0,\"homed\":%d,\"limF\":%d,\"limB\":%d,\"pwm\":%d,\"mode\":\"%s\",\"tgt\":%s}",
      i ? "," : "", f2s(t1, posMM(i)), f.homed, f.limF, f.limB, f.pwm, FMODE_TXT[f.mode], f2s(t2, f.target));
  }
  uint16_t rw = 0;                                     // pin finder: closed pins in D38-D53
  for (uint8_t p = SCAN_FIRST; p <= SCAN_LAST; p++) if (!isDriven(p) && digitalRead(p) == LOW) rw |= 1u << (p - SCAN_FIRST);
  W("],\"rw\":\"%04X\",\"msg\":\"%s\"}\n", rw, lastMsg);
}

uint8_t forkSel(const char* s) {
  if (!s) return 0;
  if (!strcasecmp(s, "A") || !strcasecmp(s, "ALL")) return 0x0F;
  if (!strcasecmp(s, "P1")) return 0x03;
  if (!strcasecmp(s, "P2")) return 0x0C;
  int n = atoi(s); return (n >= 1 && n <= 4) ? (1 << (n - 1)) : 0;
}

bool setPin(const char* k, int v) {
  uint8_t* t = nullptr; bool isPwm = false;
  if (!strcasecmp(k, "top")) t = &pm.top;        else if (!strcasecmp(k, "bot")) t = &pm.bot;
  else if (!strcasecmp(k, "mf")) t = &pm.mf;     else if (!strcasecmp(k, "mb")) t = &pm.mb;
  else if (!strcasecmp(k, "estop")) t = &pm.estop;
  else if (k[0] == 'f' && k[1] >= '1' && k[1] <= '4' && (k[2] == 'f' || k[2] == 'b') && !k[3])
    t = k[2] == 'f' ? &pm.fF[k[1] - '1'] : &pm.fB[k[1] - '1'];
  else if ((k[0] == 'p' || k[0] == 'd') && k[1] >= '1' && k[1] <= '4' && !k[2]) {   // motor PWM / DIR
    isPwm = k[0] == 'p';
    t = isPwm ? &pm.pwm[k[1] - '1'] : &pm.dir[k[1] - '1'];
  }
  else if (!strcasecmp(k, "up")) t = &pm.up;     else if (!strcasecmp(k, "dn")) t = &pm.dn;
  else if (!strcasecmp(k, "up2")) t = &pm.up2;   else if (!strcasecmp(k, "dn2")) t = &pm.dn2;
  else if (!strcasecmp(k, "pump")) t = &pm.pump; else if (!strcasecmp(k, "ready")) t = &pm.ready;
  else if (!strcasecmp(k, "lr")) t = &pm.lr;     else if (!strcasecmp(k, "lg")) t = &pm.lg;
  else if (!strcasecmp(k, "lb")) t = &pm.lb;
  if (!t) return false;
  if (*t == (uint8_t)v) return true;
  if (v != PIN_NONE) {
    if (v < 0 || v > 255 || !pinAllowed(v)) { evt("Pin %d not allowed for %s (0,1,13,18,19 are reserved)", v, k); return true; }
    if (isPwm && !pwmCapable(v))          { evt("Pin %d has no PWM - motor PWM needs D2-D12 or D44-D46", v); return true; }
    const char* u = pinUser(v, t);
    if (u) { evt("Pin %d is already used as %s", v, u); return true; }
  }
  stopAll(false);                                  // re-wiring while moving is never safe
  for (uint8_t i = 0; i < N_FOUT; i++) setOut(i, false);
  for (uint8_t i = 0; i < 4; i++) setMotor(i, 0);
  if (*t != PIN_NONE) { digitalWrite(*t, LOW); pinMode(*t, INPUT); }   // release the old pin
  *t = (uint8_t)v;
  for (uint8_t i = 0; i < 4; i++) fk[i].out = 1;   // force setMotor to rewrite the (new) pins
  applyPinModes();
  for (uint8_t i = 0; i < 4; i++) setMotor(i, 0);
  saveMap();
  lsLearnReset();
  evt("Pin %s = %d saved", k, v);
  return true;
}

bool setParam(const char* k, const char* v) {
  if (!k || !v) return false;
  float fv = atof(v); int iv = atoi(v);
  if ((k[0] == 'f' || k[0] == 'F') && k[1] >= '1' && k[1] <= '4' && k[2] == '.') {
    ForkCfg& c = cfg.f[k[1] - '1']; const char* s = k + 3;
    if (!strcasecmp(s, "mmrev") && fv > 0) c.mmRev = fv;
    else if (!strcasecmp(s, "cpr") && fv > 0) c.cpr = fv;
    else if (!strcasecmp(s, "max") && fv > 0) c.maxMM = fv;
    else if (!strcasecmp(s, "spd"))  c.spd  = constrain(iv, 0, 255);
    else if (!strcasecmp(s, "slow")) c.slow = constrain(iv, 0, 255);
    else if (!strcasecmp(s, "dinv")) { if (c.dinv != (iv != 0)) { stopAll(true); c.dinv = iv != 0; saveMap(); lsLearnReset(); } }
    else if (!strcasecmp(s, "einv")) c.einv = iv != 0;
    else if (!strcasecmp(s, "mms") && fv > 0) c.mms = fv;
    else return false;
    return true;
  }
  if (!strncasecmp(k, "pin.", 4)) return setPin(k + 4, iv);
  if (!strcasecmp(k, "msel")) { cfg.msel = iv != 0; return true; }
  if (!strcasecmp(k, "homespd")) cfg.homeSpd = constrain(iv, 0, 255);
  else if (!strcasecmp(k, "hydnc"))    cfg.hydNC = iv != 0;
  else if (!strcasecmp(k, "forknc"))   cfg.forkNC = iv != 0;
  else if (!strcasecmp(k, "estopnc"))  cfg.estopNC = iv != 0;
  else if (!strcasecmp(k, "estopuse")) cfg.estopUse = iv != 0;
  else if (!strcasecmp(k, "hydto"))    cfg.hydTO = constrain(iv, 1, 600);
  else if (!strcasecmp(k, "pump"))     cfg.pump = constrain(iv, 0, 2);
  else return false;
  return true;
}

void onClientLost() {
  // anything started from the app stops; bypass always drops back to OFF
  bool wasMoving = hyd[0].cmd != 'S';
  for (int i = 0; i < 4; i++) if (fk[i].app && fk[i].mode != F_IDLE) wasMoving = true;
  if (wasMoving) faultLatched = true;                 // RED: motion was cut by a lost connection
  for (int i = 0; i < 4; i++) if (fk[i].app && fk[i].mode != F_IDLE) forkStop(i, "app disconnected");
  hydStop(0, "app disconnected"); hyd[1] = hyd[0];
  hyd[0].byp = hyd[1].byp = false;
  if (bridgeClient) evt(wasMoving ? "Wi-Fi stall > 1.5 s - motion stopped (still connected)" : "Wi-Fi stall > 1.5 s (still connected)");
  else evt("App disconnected");
}

void handleCmd(char* line) {
  char* cmd = strtok(line, " ");
  if (!cmd) return;
  char* a1 = strtok(nullptr, " ");
  char* a2 = strtok(nullptr, " ");
  char* a3 = strtok(nullptr, " ");

  if (!strcasecmp(cmd, "PING")) return;
  if (!strcasecmp(cmd, "STOP")) { stopAll(false); evt("STOP ALL"); return; }
  if (!strcasecmp(cmd, "RESET")) { tryReset(); return; }
  if (!strcasecmp(cmd, "GETP")) { sendParams(); return; }

  if (!strcasecmp(cmd, "HYD") && a1 && a2) {          // HYD <any> U|D|S [H|L]  -> whole lift
    char d = toupper(a2[0]); char src = a3 ? toupper(a3[0]) : 'H';
    if (src != 'L') src = 'H';
    hydCommand(0, d, src);
    return;
  }
  if (!strcasecmp(cmd, "BYP") && a1 && a2) {          // BYP <any> 0|1  -> whole lift
    bool on = atoi(a2) != 0;
    if (hyd[0].byp != on) { hyd[0].byp = on; hydStop(0, nullptr);
      evt("Lift hydraulic limit BYPASS %s", on ? "ON - hold-to-run only" : "OFF"); }
    return;
  }
  if (!strcasecmp(cmd, "SET")) {
    if (!setParam(a1, a2)) evt("Bad SET %s", a1 ? a1 : "?");
    return;
  }
  uint8_t sel = forkSel(a1);
  if (!strcasecmp(cmd, "JOG") && sel && a2) {          // JOG n F|B|S   (repeat to keep alive)
    char d = toupper(a2[0]); int8_t dir = d == 'F' ? 1 : d == 'B' ? -1 : 0;
    for (int i = 0; i < 4; i++) if (sel & (1 << i)) forkJog(i, dir, true);
    return;
  }
  if (!strcasecmp(cmd, "GOTO") && sel && a2) {
    float mm = atof(a2);
    for (int i = 0; i < 4; i++) if (sel & (1 << i)) forkGoto(i, mm, true);
    return;
  }
  if (!strcasecmp(cmd, "SEEK") && sel && a2) {         // SEEK n|P1|P2|A F|B
    int8_t dir = toupper(a2[0]) == 'F' ? 1 : -1;
    for (int i = 0; i < 4; i++) if (sel & (1 << i)) forkSeek(i, dir, true, sel == 0x0F);
    return;
  }
  if (!strcasecmp(cmd, "MASTER") && a1) {             // MASTER F|B  (all forks)
    int8_t dir = toupper(a1[0]) == 'F' ? 1 : -1;
    evt("All forks %s (app)", dir > 0 ? "FORWARD/OPEN" : "BACK/CLOSE");
    for (int i = 0; i < 4; i++) forkSeek(i, dir, true, true);
    return;
  }
  if (!strcasecmp(cmd, "HOME") && sel) { for (int i = 0; i < 4; i++) if (sel & (1 << i)) forkHome(i, true); return; }
  if (!strcasecmp(cmd, "FSTOP") && sel) { for (int i = 0; i < 4; i++) if (sel & (1 << i)) forkStop(i, nullptr); return; }
  if (!strcasecmp(cmd, "ZERO") && sel) {
    for (int i = 0; i < 4; i++) if (sel & (1 << i)) { fk[i].est = 0; fk[i].homed = true; evt("F%d zero set manually", i + 1); }
    return;
  }
  evt("Unknown cmd: %s", cmd);
}

// " *HH" at the end of a line: verify and strip. Returns false if missing or wrong.
uint16_t csErrors = 0;
bool checkCs(char* s) {
  int n = strlen(s);
  if (n < 4 || s[n - 4] != ' ' || s[n - 3] != '*') return false;
  uint8_t want = (uint8_t)strtoul(s + n - 2, nullptr, 16), got = 0;
  for (int i = 0; i < n - 4; i++) got ^= (uint8_t)s[i];
  if (got != want) return false;
  s[n - 4] = 0;
  return true;
}

// one complete line from the ESP32 (app) or from USB
void onLine(char* s, bool fromLink, uint32_t now) {
  if (fromLink && s[0] == '#') {                      // bridge control lines
    if (s[1] == 'C' && s[2] == '1') {
      if (clientActive) onClientLost();
      bridgeClient = true; clientActive = true; tAppRx = now; evt("App connected"); sendParams();
    } else if (s[1] == 'C' && s[2] == '0') {
      bridgeClient = false;
      if (clientActive) { clientActive = false; onClientLost(); }
    }                                                 // "#H" = ESP32 heartbeat (tEspRx already updated)
    return;
  }
  if (fromLink && !checkCs(s)) {                      // damaged on the wire -> never execute
    if ((++csErrors & 0x0F) == 1) evt("Link: %u damaged line(s) dropped - check the TX/RX/GND wires", csErrors);
    return;
  }
  if (!fromLink) { int n = strlen(s); if (n >= 4 && s[n - 4] == ' ' && s[n - 3] == '*') checkCs(s); }  // USB: checksum optional
  if (fromLink) {
    tAppRx = now;
    if (!clientActive) { clientActive = true; evt(bridgeClient ? "App link OK again" : "App connected"); if (!bridgeClient) sendParams(); }
  }
  handleCmd(s);
}

void readPort(Stream& s, char* buf, uint8_t& len, bool fromLink, uint32_t now) {
  uint8_t budget = 64;                                // bounded work per pass
  while (s.available() && budget--) {
    char ch = (char)s.read();
    if (ch == '\n') { buf[len] = 0; if (len) onLine(buf, fromLink, now); len = 0; }
    else if (ch != '\r') { if (len < 95) buf[len++] = ch; else len = 0; }
  }
}

void saveMap() {
  EeData d; d.magic = EE_MAGIC; d.pins = pm;
  for (uint8_t i = 0; i < 4; i++) d.dinv[i] = cfg.f[i].dinv;
  EEPROM.put(0, d);                                  // only changed bytes are written
}
bool loadMap() {
  EeData d; EEPROM.get(0, d);
  if (d.magic != EE_MAGIC) return false;
  // sanity: every stored pin must be allowed and unique, else keep the defaults
  LifterPins keep = pm; pm = d.pins;
  bool ok = true;
  for (uint8_t k = 0; k < N_FIN && ok; k++)  if (*IN_PTR[k] != PIN_NONE && (!pinAllowed(*IN_PTR[k]) || pinUser(*IN_PTR[k], IN_PTR[k]))) ok = false;
  for (uint8_t k = 0; k < N_FOUT && ok; k++) if (*OUT_PTR[k] != PIN_NONE && (!pinAllowed(*OUT_PTR[k]) || pinUser(*OUT_PTR[k], OUT_PTR[k]))) ok = false;
  for (uint8_t i = 0; i < 4 && ok; i++) {
    if (pm.pwm[i] != PIN_NONE && (!pwmCapable(pm.pwm[i]) || pinUser(pm.pwm[i], &pm.pwm[i]))) ok = false;
    if (pm.dir[i] != PIN_NONE && (!pinAllowed(pm.dir[i]) || pinUser(pm.dir[i], &pm.dir[i]))) ok = false;
  }
  if (!ok) { pm = keep; return false; }
  for (uint8_t i = 0; i < 4; i++) cfg.f[i].dinv = d.dinv[i];
  return true;
}

// reset cause, captured before anything else runs (helps find power dips)
uint8_t resetCause __attribute__((section(".noinit")));
void grabResetCause() __attribute__((naked, used, section(".init3")));
void grabResetCause() { resetCause = MCUSR; MCUSR = 0; }

// ============================================================================
//                               setup / loop
// ============================================================================
void setup() {
  bool fromEeprom = loadMap();                        // pin map saved from the app, if any
  applyPinModes();                                    // outputs held OFF, inputs pulled up, motors stopped
  // PWM ~3.9 kHz on every PWM pin except D4/D13 (Timer0 = millis) — quieter, Cytron-safe
  TCCR1B = (TCCR1B & 0xF8) | 0x02;   // D11, D12
  TCCR2B = (TCCR2B & 0xF8) | 0x02;   // D9, D10
  TCCR3B = (TCCR3B & 0xF8) | 0x02;   // D2, D3, D5
  TCCR4B = (TCCR4B & 0xF8) | 0x02;   // D6, D7, D8
  TCCR5B = (TCCR5B & 0xF8) | 0x02;   // D44, D45, D46
  pinMode(LED_PIN, OUTPUT);

  Serial.begin(USB_BAUD);
  LINK.begin(LINK_BAUD);
  delay(20);
  readInputs(millis());
  Serial.println(F("Lifter controller (Mega) ready. Commands: JOG 1 F | HYD 0 U L | STOP | GETP"));
  const char* why = (resetCause & _BV(BORF)) ? "POWER DIP (brown-out) - check the 5 V supply" :
                    (resetCause & _BV(WDRF)) ? "watchdog" :
                    (resetCause & _BV(EXTRF)) ? "reset button / USB" :
                    (resetCause & _BV(PORF)) ? "power on" : "unknown";
  evt("Controller booted (%s), pin map %s", why, fromEeprom ? "from EEPROM" : "default");
}

uint32_t tFork = 0, tStatus = 0;

void loop() {
  uint32_t now = millis();
  readInputs(now);
  motorsApply();                                      // limit -> motor off, immediately

  if (LINK.available()) {
    tEspRx = now;
    if (espSilent) { espSilent = false; Serial.println(F("[EVT] ESP32 bridge OK again")); }
  } else if (!espSilent && now - tEspRx > 4000) {    // no heartbeat: ESP32 off / rebooting / wire loose
    espSilent = true; bridgeClient = false;
    Serial.println(F("[EVT] ESP32 bridge silent (no heartbeat) - check ESP32 power and the D18/D19/GND wires"));
  }
  readPort(LINK, linkBuf, linkLen, true, now);
  readPort(Serial, usbBuf, usbLen, false, now);
  if (clientActive && now - tAppRx > APP_TIMEOUT_MS) { clientActive = false; onClientLost(); }

  if (now - tFork >= FORK_TICK_MS) { tFork = now; forkTick(now); motorsApply(); }
  hydTick(now);
  lampsTick(now);
  buttonsTick(now);
  if (paramsPending) sendParamsNow();
  if (now - tStatus >= STATUS_MS) { tStatus = now; sendStatus(now); }
  txDrain();

  // LED: solid = app connected, slow blink = waiting, fast blink = E-stop latched
  digitalWrite(LED_PIN, estopLatched ? ((now / 100) & 1) : clientActive ? HIGH : ((now / 500) & 1));
}
