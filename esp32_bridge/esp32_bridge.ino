/*
  ============================================================================
   TWO-POST LIFTER  —  ESP32 Wi-Fi BRIDGE
  ============================================================================
   The ESP32 only moves text lines between the PC app (Wi-Fi, TCP port 5000)
   and the Arduino Mega (UART). All machine logic and all safety live on the
   Mega, so a Wi-Fi drop or an ESP32 reset can never leave a motor running:
   the Mega stops everything that the app started.

   Board  : any ESP32 DevKit (ESP32-WROOM-32), "ESP32 Dev Module" in the IDE
            (Boards Manager: "esp32 by Espressif Systems", v2.x or v3.x)
   Wiring : ESP32 GPIO17 (TX2) ──────────────────► Mega D19 (RX1)
            ESP32 GPIO16 (RX2) ◄── 1k ──┬── Mega D18 (TX1)      (5 V -> 3.3 V divider)
                                       2k
                                        └── GND
            ESP32 GND ──────────────────────────── Mega GND
            ESP32 VIN (5V) ◄────────────────────── Mega 5V  (or power the ESP32 from USB)

   Network: joins ONLY STA_SSID (this PC's Mobile Hotspot) at the FIXED IP
            192.168.137.50. It never opens its own hotspot. If the PC hotspot
            is off / out of range it simply keeps trying, forever (every 10 s,
            radio reset every 5 min, full ESP32 restart after 30 min without
            Wi-Fi) — so it rejoins by itself even hours later, no power cycle.
   Robust : - the app is dropped only if it is really gone (no bytes for 8 s
              or the socket closed) - a slow Wi-Fi moment never kicks it out
            - a new app connection always replaces a stale one
            - hardware watchdog: if the ESP32 ever hangs it reboots itself
            - heartbeat "#H" to the Mega every second (Mega reports a silent bridge)
   Serial Monitor (115200): status line every 10 s.
   LED    : GPIO2  solid = app connected, slow blink = Wi-Fi OK / waiting for app,
            fast blink = no Wi-Fi (waiting for the PC hotspot).
  ============================================================================
*/
#include <WiFi.h>
#include <ESPmDNS.h>
#include <esp_task_wdt.h>

// ============================ USER CONFIG ===================================
// This PC's Windows Mobile Hotspot (Settings > Network & internet > Mobile hotspot)
const char* STA_SSID = "YOUR_HOTSPOT_SSID";      // set your network name
const char* STA_PASS = "YOUR_HOTSPOT_PASSWORD";  // set your network password
// Fixed IP, so the app address never changes. Windows Mobile Hotspot always uses 192.168.137.x
#define USE_STATIC_IP 1
IPAddress STATIC_IP(192, 168, 137, 50);
IPAddress GATEWAY  (192, 168, 137, 1);
IPAddress SUBNET   (255, 255, 255, 0);
const char* HOSTNAME = "lifter";           // -> lifter.local
const uint16_t TCP_PORT = 5000;

#define MEGA_RX_PIN   16                   // ESP32 RX2  <- Mega TX1 (D18) via divider
#define MEGA_TX_PIN   17                   // ESP32 TX2  -> Mega RX1 (D19)
#define MEGA_BAUD     115200               // must match lifter_mega.ino
#define LED_PIN       2

#define WIFI_RETRY_MS      10000UL         // re-try joining the PC hotspot every 10 s
#define WIFI_RADIO_RESET_MS (5UL * 60000UL) // radio off/on after 5 min without Wi-Fi
#define WIFI_REBOOT_MS     (30UL * 60000UL) // ESP32 restart after 30 min without Wi-Fi
#define CLIENT_IDLE_MS     8000UL          // app sends PING every 0.3 s -> 8 s silent = gone
#define WRITE_GIVEUP_MS    3000UL          // app not reading for 3 s -> drop it
#define HEARTBEAT_MS       1000UL          // "#H" to the Mega
#define WDT_TIMEOUT_S      15              // hardware watchdog
// ===========================================================================

HardwareSerial& MEGA = Serial2;
WiFiServer server(TCP_PORT);
WiFiClient client;
bool haveClient = false;
bool wifiUp = false;                       // last seen Wi-Fi state (for edge detection)
uint32_t tInfo = 0, tTry = 0, tLost = 0, tRadio = 0, tClientRx = 0, tBeat = 0;
uint32_t joins = 0, drops = 0;
volatile uint8_t lastReason = 0;           // last Wi-Fi disconnect reason code

bool megaMidLine = false;                  // app->Mega stream is in the middle of a line
uint8_t m2w[1024];                          // Mega -> Wi-Fi chunk
uint8_t w2m[256];                           // Wi-Fi -> Mega chunk

// control line to the Mega, always on its own line (never inside a half-sent app line)
void megaCtl(const char* s) {
  if (megaMidLine) MEGA.print('\n');       // ends the broken line: the Mega drops it (bad checksum)
  MEGA.print(s);
  megaMidLine = false;
}

void printInfo() {
  bool sta = WiFi.status() == WL_CONNECTED;
  uint32_t off = sta ? 0 : (millis() - tLost) / 1000;
  Serial.printf("[bridge] %s: %s   port %u   client: %s   joins %u  drops %u  last reason %u  RSSI %d  up %lus\n",
                STA_SSID, sta ? WiFi.localIP().toString().c_str() : "NOT JOINED (waiting for PC hotspot)",
                TCP_PORT, haveClient ? "connected" : "none", joins, drops, lastReason,
                sta ? WiFi.RSSI() : 0, millis() / 1000);
  if (!sta) Serial.printf("[bridge]   no Wi-Fi for %lu s - is the PC Mobile Hotspot ON?\n", off);
}

void onWiFiEvent(WiFiEvent_t event, WiFiEventInfo_t info) {
#if ESP_ARDUINO_VERSION_MAJOR >= 2
  if (event == ARDUINO_EVENT_WIFI_STA_DISCONNECTED) lastReason = info.wifi_sta_disconnected.reason;
#endif
}

void wifiBegin() {
  WiFi.disconnect(false, false);            // clear a half-finished attempt
  delay(20);
#if USE_STATIC_IP
  WiFi.config(STATIC_IP, GATEWAY, SUBNET, GATEWAY);
#endif
  WiFi.begin(STA_SSID, STA_PASS);
}

void radioReset() {
  Serial.println("[bridge] radio reset");
  WiFi.mode(WIFI_OFF);
  delay(200);
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(HOSTNAME);
  WiFi.setSleep(false);
  wifiBegin();
}

void startWiFi() {
  WiFi.persistent(false);                   // never write Wi-Fi settings to flash
  WiFi.mode(WIFI_STA);                      // station only: NO own hotspot, ever
  WiFi.setHostname(HOSTNAME);
  WiFi.setSleep(false);                     // no modem sleep = low, steady latency
  WiFi.setAutoReconnect(false);             // we reconnect ourselves (more reliable with a static IP)
  WiFi.onEvent(onWiFiEvent);
  wifiBegin();
  tTry = tLost = tRadio = millis();
  Serial.printf("[bridge] joining %s (fixed IP %s) ...\n", STA_SSID, STATIC_IP.toString().c_str());
}

void startServices() {                       // after every (re)join
  server.end();
  server.begin();
  server.setNoDelay(true);
  MDNS.end();
  if (MDNS.begin(HOSTNAME)) MDNS.addService("lifter", "tcp", TCP_PORT);
}

void setup() {
  pinMode(LED_PIN, OUTPUT);
  Serial.begin(115200);
  MEGA.setRxBufferSize(4096);               // must be set before begin()
  MEGA.begin(MEGA_BAUD, SERIAL_8N1, MEGA_RX_PIN, MEGA_TX_PIN);
  delay(100);
  megaCtl("#C0\n");                         // tell the Mega: no app yet
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  esp_task_wdt_config_t wc = { .timeout_ms = WDT_TIMEOUT_S * 1000, .idle_core_mask = 0, .trigger_panic = true };
  esp_task_wdt_reconfigure(&wc);
#else
  esp_task_wdt_init(WDT_TIMEOUT_S, true);
#endif
  esp_task_wdt_add(NULL);
  startWiFi();
}

void dropClient(const char* why) {
  if (haveClient) {
    client.stop(); haveClient = false;
    megaCtl("#C0\n");
    Serial.printf("[bridge] app disconnected (%s)\n", why);
  }
}

// write everything, waiting while Wi-Fi is momentarily slow; false = app is gone
bool writeAll(const uint8_t* p, size_t n) {
  uint32_t t0 = millis();
  while (n) {
    size_t w = client.write(p, n);
    if (w) { p += w; n -= w; t0 = millis(); continue; }
    if (!client.connected() || millis() - t0 > WRITE_GIVEUP_MS) return false;
    delay(2);
    esp_task_wdt_reset();
  }
  return true;
}

void wifiTick(uint32_t now) {
  bool up = WiFi.status() == WL_CONNECTED;
  if (up && !wifiUp) {                       // just joined
    joins++;
    startServices();
    Serial.printf("[bridge] JOINED %s  IP %s  (RSSI %d)\n", STA_SSID, WiFi.localIP().toString().c_str(), WiFi.RSSI());
    printInfo();
  }
  if (!up && wifiUp) {                       // just lost
    drops++;
    tLost = tTry = tRadio = now;
    dropClient("Wi-Fi lost");
    Serial.printf("[bridge] Wi-Fi LOST (reason %u) - retrying every %lu s\n", lastReason, WIFI_RETRY_MS / 1000);
  }
  wifiUp = up;
  if (up) return;

  if (now - tLost > WIFI_REBOOT_MS) {        // last resort, nothing is moving without the app anyway
    Serial.println("[bridge] no Wi-Fi for 30 min - restarting ESP32");
    megaCtl("#C0\n"); MEGA.flush(); delay(50);
    ESP.restart();
  }
  if (now - tRadio > WIFI_RADIO_RESET_MS) { tRadio = tTry = now; radioReset(); return; }
  if (now - tTry > WIFI_RETRY_MS) { tTry = now; wifiBegin(); }
}

void loop() {
  esp_task_wdt_reset();
  uint32_t now = millis();
  wifiTick(now);

  // ---- new app connection (a new one replaces the old one) ----
  if (wifiUp) {
    WiFiClient nc = server.available();
    if (nc) {
      if (haveClient) dropClient("replaced by new connection");
      client = nc; client.setNoDelay(true); haveClient = true; tClientRx = now;
      while (MEGA.available()) MEGA.read();  // drop stale Mega output
      megaCtl("#C1\n");
      Serial.printf("[bridge] app connected from %s\n", client.remoteIP().toString().c_str());
    }
  }
  if (haveClient && !client.connected()) dropClient("closed");
  if (haveClient && now - tClientRx > CLIENT_IDLE_MS) dropClient("app silent for 8 s");

  // ---- app -> Mega ----
  if (haveClient) {
    int n = client.available();
    if (n > 0) {
      n = client.read(w2m, n > (int)sizeof w2m ? sizeof w2m : n);
      if (n > 0) { MEGA.write(w2m, n); megaMidLine = w2m[n - 1] != '\n'; tClientRx = now; }
    }
  }

  // ---- Mega -> app ----
  int m = MEGA.available();
  if (m > 0) {
    m = MEGA.readBytes(m2w, m > (int)sizeof m2w ? sizeof m2w : m);
    if (haveClient && m > 0 && !writeAll(m2w, m)) dropClient("app not reading");
  }

  // ---- housekeeping ----
  if (now - tBeat >= HEARTBEAT_MS) { tBeat = now; if (!megaMidLine) megaCtl("#H\n"); }
  digitalWrite(LED_PIN, haveClient ? HIGH : (wifiUp ? (now / 500) & 1 : (now / 100) & 1));
  if (now - tInfo > 10000) { tInfo = now; printInfo(); }
}
