// Internet Speedometer — polls the local site's pfSense WAN interface via
// SNMPv2c, computes live throughput (bps) and packet rate (pps) smoothed
// over several time constants in parallel (see PERIOD_* in config.h), and
// renders it as a six-arc round gauge on the onboard GC9A01 display.
//
// Target board: ESP32-S3-N16R8, 1.28" round GC9A01 touch display, vendor
// part "ESP32S3-NxxRxx-128SPIT" ("jxi"-branded). Display pin mapping is
// vendor-confirmed via the seller's resource pack — see vendor_docs/ in
// this project folder and the comment on PIN_LCD_* in config.h.
//
// Multi-site: scans for whichever known WiFi network is in range (see
// config.h, same pattern as welcome_sign/config.h) and polls that site's
// pfSense accordingly. Confirmed sites/OIDs as of 2026-07-10:
//   - airlie (home, SG-1100): fully verified, SNMP live, WAN ifIndex 12
//   - kook (kookIoT): WAN OIDs known from the LAN side, but reachability
//     from the kookIoT VLAN to the firewall's LAN IP is UNVERIFIED — may
//     need a firewall rule. See config.h for details.
//
// Gauge visual design (six colour-coded arc pairs, log scale, peak-hold,
// no needle) is a direct port of speedometer_sim.pde's approved v3 design
// (2026-07-10) — see that file for the original prototyping history.
//
// Uses the Arduino_SNMP_Manager library (shortbloke/Arduino_SNMP_Manager,
// "SNMP Manager" 1.1.13 in Library Manager). Running on hardware since July
// 2026. Verified against the library's actual header/example (2026-07-22)
// to fix two bugs in the original draft:
// addCounter64Handler()'s first argument is an IPAddress, not a hostname
// string; and the draft never actually built/sent an SNMPGet request, so
// it would have sat listening forever without polling anything.

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <esp_ota_ops.h>
#include <esp_task_wdt.h>
#include <Arduino_SNMP_Manager.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_GC9A01A.h>
#include <math.h>
#include "config.h"

// ── Display ──────────────────────────────────────────────────────────────
// Custom SPI pins require a dedicated SPIClass instance bound in setup();
// the 4-arg Adafruit_GC9A01A(SPIClass*, dc, cs, rst) constructor then rides
// on top of it. A GFXcanvas16 framebuffer is drawn to off-screen and pushed
// to the display in one burst each frame (drawRGBBitmap) to avoid flicker —
// same idea as Processing's own double-buffered draw() loop.
SPIClass tftSPI(HSPI);
Adafruit_GC9A01A tft(&tftSPI, PIN_LCD_DC, PIN_LCD_CS, PIN_LCD_RST);
GFXcanvas16 canvas(240, 240);

const int GAUGE_CX = 120, GAUGE_CY = 120;
const int GAUGE_RADIUS = 120 - 12;
const float GAUGE_START_ANGLE = 135.0f * DEG_TO_RAD;
const float GAUGE_END_ANGLE   = (135.0f + 270.0f) * DEG_TO_RAD;

uint16_t period565[PERIOD_COUNT], period565Dim[PERIOD_COUNT];
uint16_t period565Out[PERIOD_COUNT], period565DimOut[PERIOD_COUNT];

// color565 lives on Adafruit_SPITFT (display driver classes), not on the
// plain GFXcanvas16 framebuffer — this standalone helper avoids depending
// on either and works for both.
static inline uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b) {
  return ((uint16_t)(r & 0xF8) << 8) | ((uint16_t)(g & 0xFC) << 3) | (b >> 3);
}

static void initGaugeColors() {
  for (int p = 0; p < PERIOD_COUNT; p++) {
    period565[p]    = rgb565(PERIOD_COLOR_RGB[p][0], PERIOD_COLOR_RGB[p][1], PERIOD_COLOR_RGB[p][2]);
    period565Dim[p]  = rgb565(PERIOD_COLOR_RGB[p][0] / 2, PERIOD_COLOR_RGB[p][1] / 2, PERIOD_COLOR_RGB[p][2] / 2);
    period565Out[p] = rgb565(PERIOD_COLOR_RGB_OUT[p][0], PERIOD_COLOR_RGB_OUT[p][1], PERIOD_COLOR_RGB_OUT[p][2]);
    period565DimOut[p] = rgb565(PERIOD_COLOR_RGB_OUT[p][0] / 2, PERIOD_COLOR_RGB_OUT[p][1] / 2, PERIOD_COLOR_RGB_OUT[p][2] / 2);
  }
}

// ── WiFi / site selection ───────────────────────────────────────────────

static const WifiNetwork *activeSite = nullptr;
static IPAddress pfsenseIP;

static bool connectWiFi() {
  WiFi.mode(WIFI_STA); // MAC address not readable before this call

  // Scan and pick the first known network in range
  int found = WiFi.scanNetworks();
  int chosen = -1;
  for (int i = 0; i < found && chosen < 0; i++)
    for (int j = 0; j < NETWORK_COUNT; j++)
      if (WiFi.SSID(i) == NETWORKS[j].ssid) { chosen = j; break; }
  WiFi.scanDelete();

  if (chosen < 0) {
    Serial.println("No known WiFi found");
    return false;
  }

  Serial.printf("Connecting to %s (%s)\n", NETWORKS[chosen].ssid, NETWORKS[chosen].label);
  WiFi.begin(NETWORKS[chosen].ssid, NETWORKS[chosen].password);
  for (int i = 0; i < 40 && WiFi.status() != WL_CONNECTED; i++) delay(500);

  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("WiFi connect failed");
    return false;
  }

  activeSite = &NETWORKS[chosen];
  pfsenseIP.fromString(activeSite->pfsenseHost);
  Serial.printf("Connected: %s  site: %s  pfSense: %s\n",
                WiFi.localIP().toString().c_str(), activeSite->label, activeSite->pfsenseHost);
  esp_ota_mark_app_valid_cancel_rollback();
  return true;
}

// ── SNMP ─────────────────────────────────────────────────────────────────

WiFiUDP udp;
SNMPManager snmp = SNMPManager(SNMP_COMMUNITY);
SNMPGet snmpRequest = SNMPGet(SNMP_COMMUNITY, 1); // 1 = SNMPv2c

// Raw SNMP counters. Octets give bandwidth; unicast packet counts give
// packet rate (pps) — useful because a pps spike without a matching bps
// spike usually means small-packet traffic (e.g. gaming, DNS floods, ACKs)
// rather than a genuine bulk-transfer "speed" event. (Tracked for parity
// with the original polling design; the gauge itself only displays bps,
// matching speedometer_sim.pde.)
uint64_t wanInOctets = 0, wanOutOctets = 0;
uint64_t wanInPkts = 0, wanOutPkts = 0;
ValueCallback *cbInOctets, *cbOutOctets, *cbInPkts, *cbOutPkts;

uint64_t prevWanInOctets = 0, prevWanOutOctets = 0;
uint64_t prevWanInPkts = 0, prevWanOutPkts = 0;
unsigned long prevPollMillis = 0;
bool havePrevSample = false;

// Staleness heuristic: if the in-octets counter hasn't moved since the last
// poll, assume the last request timed out rather than genuinely reporting
// zero traffic (home network background chatter makes a true zero-delta
// vanishingly unlikely over a 3s window). Imperfect but simple — matches
// the "verify empirically" spirit of the rest of this unflashed sketch.
uint64_t lastObservedInOctets = 0;
bool haveObserved = false;
bool snmpOk = false;
const char *snmpStatus = "connecting...";

// When fresh SNMP data (a moving in-octets counter) last arrived; drives the
// STALE_DATA_RESTART_MS application watchdog in loop().
unsigned long lastFreshDataMillis = 0;

// Instantaneous rates for the most recent poll interval (~3s, noisy).
double wanInPps = 0, wanOutPps = 0;

// Exponential moving averages, one per PERIOD_* time constant. Despite the
// "bps"-derived naming carried over from the original draft, these store
// Mbps directly (matching speedometer_sim.pde) since that's what the gauge
// math (fracForValue/floorMbps, scaled 1..1000) expects.
// Starts pre-initialized at 0 (rather than "first sample wins outright")
// so a slightly noisy or bursty first reading eases in via the normal
// alpha-blend instead of instantly becoming the value — matters most for
// the slow periods (10s/1m), which otherwise latch onto whatever their
// first sample happened to be for a long time.
struct Ewma {
  double value = 0;
  bool initialized = true;
  void update(double sample, double dtSeconds, double tauSeconds) {
    if (!initialized || dtSeconds <= 0) {
      value = sample;
      initialized = true;
      return;
    }
    double alpha = 1.0 - exp(-dtSeconds / tauSeconds);
    value += (sample - value) * alpha;
  }
};

// Tell-tale peak hold, same idiom as an analog tachometer's max needle:
// holds the highest sample seen for `holdSeconds`, then — if nothing new
// beats it in that window — releases and starts tracking fresh from the
// current value. Ported from speedometer_sim.pde's PeakHold class.
// Also starts pre-initialized at 0, same reasoning as Ewma above — the
// peak then rises naturally with real traffic instead of snapping to
// whatever the first raw sample happened to be.
struct PeakHold {
  double peak = 0;
  double holdSeconds = 0;
  double ageSeconds = 0;
  bool initialized = true;

  void begin(double holdSecondsIn) { holdSeconds = holdSecondsIn; }

  void update(double sample, double dtSeconds) {
    if (!initialized) {
      peak = sample;
      ageSeconds = 0;
      initialized = true;
      return;
    }
    if (sample >= peak) {
      peak = sample;
      ageSeconds = 0;
    } else {
      ageSeconds += dtSeconds;
      if (ageSeconds >= holdSeconds) {
        peak = sample;
        ageSeconds = 0;
      }
    }
  }
};

Ewma mbpsInAvg[PERIOD_COUNT], mbpsOutAvg[PERIOD_COUNT];
Ewma ppsInAvg[PERIOD_COUNT], ppsOutAvg[PERIOD_COUNT];
PeakHold peakInAvg[PERIOD_COUNT], peakOutAvg[PERIOD_COUNT];

// Visual-only smoothing layer on top of the 1s data average, so the fastest
// band moves continuously instead of jumping once per 3s poll.
float smoothed1sMbpsIn = 0, smoothed1sMbpsOut = 0;
unsigned long lastFrameMillis = 0;

// OID buffers built at connect time from activeSite->wanIfIndex, since the
// interface index differs per site.
char oidWanInOctets[48];
char oidWanOutOctets[48];
char oidWanInPkts[48];
char oidWanOutPkts[48];

static void registerSnmpHandlers() {
  // IF-MIB ifXTable: ifHCInOctets=.6, ifHCOutOctets=.10,
  // ifHCInUcastPkts=.7, ifHCOutUcastPkts=.11 (all 64-bit counters).
  snprintf(oidWanInOctets, sizeof(oidWanInOctets), ".1.3.6.1.2.1.31.1.1.1.6.%d", activeSite->wanIfIndex);
  snprintf(oidWanOutOctets, sizeof(oidWanOutOctets), ".1.3.6.1.2.1.31.1.1.1.10.%d", activeSite->wanIfIndex);
  snprintf(oidWanInPkts, sizeof(oidWanInPkts), ".1.3.6.1.2.1.31.1.1.1.7.%d", activeSite->wanIfIndex);
  snprintf(oidWanOutPkts, sizeof(oidWanOutPkts), ".1.3.6.1.2.1.31.1.1.1.11.%d", activeSite->wanIfIndex);

  cbInOctets  = snmp.addCounter64Handler(pfsenseIP, oidWanInOctets, &wanInOctets);
  cbOutOctets = snmp.addCounter64Handler(pfsenseIP, oidWanOutOctets, &wanOutOctets);
  cbInPkts    = snmp.addCounter64Handler(pfsenseIP, oidWanInPkts, &wanInPkts);
  cbOutPkts   = snmp.addCounter64Handler(pfsenseIP, oidWanOutPkts, &wanOutPkts);
}

// Builds and sends one SNMP GetRequest covering all four counters. The
// response arrives asynchronously and is written into wanInOctets etc. by
// the library's callback machinery the next time snmp.loop() processes an
// incoming packet — see the continuous snmp.loop() call in loop() below.
//
// Request IDs cycle 1..127 (fixed 2026-09-26). Arduino_SNMP_Manager 1.1.12
// takes the ID as a signed short and its IntegerType encoder is only correct
// for values <= 0x7F. A uint16_t counter went negative after 32768 polls
// (~27.5h at 3s), which the encoder turned into a 5-byte INTEGER; pfSense's
// bsnmpd counted each as an ASN parse error and silently dropped it, so the
// gauge sat on "no reply" for ~27.5h until the counter wrapped. The library
// doesn't match responses by ID, so reusing small IDs is harmless.
static void sendSnmpRequest() {
  static uint8_t requestId = 0;
  if (++requestId > 127) requestId = 1;
  snmpRequest.addOIDPointer(cbInOctets);
  snmpRequest.addOIDPointer(cbOutOctets);
  snmpRequest.addOIDPointer(cbInPkts);
  snmpRequest.addOIDPointer(cbOutPkts);
  snmpRequest.setIP(WiFi.localIP());
  snmpRequest.setUDP(&udp);
  snmpRequest.setRequestID(requestId);
  snmpRequest.sendTo(pfsenseIP);
  snmpRequest.clearOIDList();
}

// Generic counter delta -> rate/sec, guarding against counter resets (e.g.
// an interface flap zeroing the counter) by discarding negative deltas.
double ratePerSecFromDelta(uint64_t prevCount, uint64_t currCount, double intervalSeconds) {
  if (currCount < prevCount || intervalSeconds <= 0) {
    return 0.0;
  }
  uint64_t delta = currCount - prevCount;
  return delta / intervalSeconds;
}

void pollSnmp() {
  unsigned long now = millis();
  double intervalSeconds = (now - prevPollMillis) / 1000.0;

  // wanInOctets/wanOutOctets are only ever written by the SNMP library's
  // async response callback — if the very first GetRequest's reply hasn't
  // landed yet by the time this fixed 3s timer fires, they're still at
  // their power-on default of 0. Snapshotting that as the baseline would
  // make the *next* poll compute a delta of "0 -> real multi-billion-
  // octet counter" over ~3 seconds, i.e. an astronomical, gauge-pinning
  // Mbps figure that then seeds every period's average simultaneously.
  // Guard against that by only trusting a reading once at least one
  // nonzero counter has actually been observed (a real WAN interface's
  // octet counters are effectively never legitimately zero).
  bool countersReady = havePrevSample || wanInOctets != 0 || wanOutOctets != 0;

  bool changed = !haveObserved || (wanInOctets != lastObservedInOctets);
  if (haveObserved && changed) lastFreshDataMillis = now;
  snmpOk = changed;
  snmpStatus = changed ? "live" : (countersReady ? "no reply" : "waiting for first reply");
  lastObservedInOctets = wanInOctets;
  haveObserved = true;

  if (havePrevSample && countersReady) {
    double wanInMbps = ratePerSecFromDelta(prevWanInOctets, wanInOctets, intervalSeconds) * 8.0 / 1e6;
    double wanOutMbps = ratePerSecFromDelta(prevWanOutOctets, wanOutOctets, intervalSeconds) * 8.0 / 1e6;
    wanInPps = ratePerSecFromDelta(prevWanInPkts, wanInPkts, intervalSeconds);
    wanOutPps = ratePerSecFromDelta(prevWanOutPkts, wanOutPkts, intervalSeconds);

    for (int p = 0; p < PERIOD_COUNT; p++) {
      mbpsInAvg[p].update(wanInMbps, intervalSeconds, PERIOD_TAU_SEC[p]);
      mbpsOutAvg[p].update(wanOutMbps, intervalSeconds, PERIOD_TAU_SEC[p]);
      ppsInAvg[p].update(wanInPps, intervalSeconds, PERIOD_TAU_SEC[p]);
      ppsOutAvg[p].update(wanOutPps, intervalSeconds, PERIOD_TAU_SEC[p]);
      peakInAvg[p].update(mbpsInAvg[p].value, intervalSeconds);
      peakOutAvg[p].update(mbpsOutAvg[p].value, intervalSeconds);
    }

    Serial.printf("[%s] %s  in: %6.2f Mbps %6.0f pps  out: %6.2f Mbps %6.0f pps\n",
                  activeSite->label, snmpStatus, wanInMbps, wanInPps, wanOutMbps, wanOutPps);
  }

  if (!countersReady) {
    // Don't advance the baseline/timer yet — wait for a genuine first
    // reply so the eventual first delta is computed between two real
    // readings instead of from this all-zeros placeholder state.
    sendSnmpRequest();
    return;
  }

  prevWanInOctets = wanInOctets;
  prevWanOutOctets = wanOutOctets;
  prevWanInPkts = wanInPkts;
  prevWanOutPkts = wanOutPkts;
  prevPollMillis = now;
  havePrevSample = true;

  sendSnmpRequest();
}

// ── Gauge rendering (ported from speedometer_sim.pde) ───────────────────

// A value at or under the scale floor (1 Mbps) maps to exactly frac=0 —
// a zero-length arc, i.e. invisible. GAUGE_MIN_VISIBLE_FRAC keeps a small
// sliver showing instead, so idle/near-zero traffic still reads as
// "present at the floor" rather than the gauge appearing to have died.
float fracForValue(double mbps) {
  if (mbps <= GAUGE_MIN_MBPS) return GAUGE_MIN_VISIBLE_FRAC;
  float frac = (float)(log(mbps / GAUGE_MIN_MBPS) / log(GAUGE_MAX_MBPS / GAUGE_MIN_MBPS));
  return constrain(frac, GAUGE_MIN_VISIBLE_FRAC, 1.0f);
}

// For text readouts: anything under the scale floor displays as "1" rather
// than its true (tiny) value, matching what the arc shows — so the number
// and the sliver never disagree.
float floorMbps(double mbps) {
  return (float) max(mbps, (double) GAUGE_MIN_MBPS);
}

// Concentric arc band approximated as overlapping filled circles stepped
// ~1px apart along the arc's circumference — Adafruit_GFX has no native
// arc primitive, this is the standard cheap embedded substitute.
void drawArcBand(float bandRadius, uint16_t col, double mbps) {
  float frac = fracForValue(mbps);
  float aEnd = GAUGE_START_ANGLE + (GAUGE_END_ANGLE - GAUGE_START_ANGLE) * frac;
  float angleStep = 1.0f / bandRadius;
  int strokeRadiusPx = (int) (GAUGE_ARC_STROKE_PX / 2.0f);
  for (float a = GAUGE_START_ANGLE; a <= aEnd; a += angleStep) {
    int x = GAUGE_CX + (int) roundf(cosf(a) * bandRadius);
    int y = GAUGE_CY + (int) roundf(sinf(a) * bandRadius);
    canvas.fillCircle(x, y, strokeRadiusPx, col);
  }
}

// Draws one period's band: a half-brightness arc out to its peak-hold,
// then a full-brightness arc on top out to its current reading. Since
// peak >= current, the bright arc sits inside the dim one and only the
// "how much higher did it recently get" tail stays dim.
void drawArcPair(float bandRadius, uint16_t brightCol, uint16_t dimCol, double currentMbps, double peakMbps) {
  drawArcBand(bandRadius, dimCol, peakMbps);
  drawArcBand(bandRadius, brightCol, currentMbps);
}

void printCentered(int cx, int cy, const char *str, uint16_t color, uint8_t textSize) {
  canvas.setTextSize(textSize);
  int16_t bx, by;
  uint16_t bw, bh;
  canvas.getTextBounds(str, 0, 0, &bx, &by, &bw, &bh);
  canvas.setTextColor(color);
  canvas.setCursor(cx - bw / 2, cy - bh / 2);
  canvas.print(str);
}

// Static legend explaining what each ring means — colour identifies the
// ring, text says which direction/period it is. No live numbers here (the
// big digital readout above covers the current instantaneous value); this
// is purely "what am I looking at", one line per ring, ordered outer to
// inner to match the physical ring layout.
void drawLegend(int startY, int lineHeight) {
  int y = startY;
  for (int p = 0; p < PERIOD_COUNT; p++) {
    char buf[24];
    snprintf(buf, sizeof(buf), "Download (%s)", PERIOD_LABEL[p]);
    printCentered(GAUGE_CX, y, buf, period565[p], 1);
    y += lineHeight;
  }
  for (int p = 0; p < PERIOD_COUNT; p++) {
    char buf[24];
    snprintf(buf, sizeof(buf), "Upload (%s)", PERIOD_LABEL[p]);
    printCentered(GAUGE_CX, y, buf, period565Out[p], 1);
    y += lineHeight;
  }
}

void drawTicks() {
  const float tickValues[] = { 1, 10, 100, 1000 };
  for (int i = 0; i < 4; i++) {
    float t = fracForValue(tickValues[i]);
    float a = GAUGE_START_ANGLE + (GAUGE_END_ANGLE - GAUGE_START_ANGLE) * t;
    int x1 = GAUGE_CX + (int) roundf(cosf(a) * (GAUGE_RADIUS - 8));
    int y1 = GAUGE_CY + (int) roundf(sinf(a) * (GAUGE_RADIUS - 8));
    int x2 = GAUGE_CX + (int) roundf(cosf(a) * GAUGE_RADIUS);
    int y2 = GAUGE_CY + (int) roundf(sinf(a) * GAUGE_RADIUS);
    canvas.drawLine(x1, y1, x2, y2, rgb565(120, 120, 120));

    char buf[6];
    snprintf(buf, sizeof(buf), "%d", (int) tickValues[i]);
    int lx = GAUGE_CX + (int) roundf(cosf(a) * (GAUGE_RADIUS - 20));
    int ly = GAUGE_CY + (int) roundf(sinf(a) * (GAUGE_RADIUS - 20));
    printCentered(lx, ly, buf, rgb565(160, 160, 160), 1);
  }
}

void drawGauge() {
  canvas.fillScreen(GC9A01A_BLACK);
  canvas.drawCircle(GAUGE_CX, GAUGE_CY, GAUGE_RADIUS, rgb565(60, 60, 60));
  drawTicks();

  for (int p = 0; p < PERIOD_COUNT; p++) {
    double cur = (p == PERIOD_NEEDLE) ? smoothed1sMbpsIn : mbpsInAvg[p].value;
    drawArcPair(PERIOD_RADIUS[p], period565[p], period565Dim[p], cur, peakInAvg[p].peak);
  }
  for (int p = 0; p < PERIOD_COUNT; p++) {
    double cur = (p == PERIOD_NEEDLE) ? smoothed1sMbpsOut : mbpsOutAvg[p].value;
    drawArcPair(PERIOD_RADIUS_OUT[p], period565Out[p], period565DimOut[p], cur, peakOutAvg[p].peak);
  }

  char buf[24];
  snprintf(buf, sizeof(buf), "%.1f", floorMbps(smoothed1sMbpsIn));
  printCentered(GAUGE_CX, GAUGE_CY + 40, buf, rgb565(255, 255, 255), 2);
  snprintf(buf, sizeof(buf), "Mbps in (%s avg)", PERIOD_LABEL[PERIOD_NEEDLE]);
  printCentered(GAUGE_CX, GAUGE_CY + 55, buf, rgb565(150, 150, 150), 1);

  drawLegend(GAUGE_CY + 62, 8);

  printCentered(GAUGE_CX, GAUGE_CY + 4, snmpStatus, snmpOk ? rgb565(0, 220, 0) : rgb565(220, 0, 0), 1);

  tft.drawRGBBitmap(0, 0, canvas.getBuffer(), 240, 240);
}

// Advances the 1s bands' visual glide toward the latest data average every
// render frame, decoupled from the 3s SNMP poll cadence so motion looks
// continuous instead of jumping once per poll — same technique as the
// sim's needleAngleDisplayed/smoothed1sMbps.
void updateGlide(unsigned long nowMillis) {
  double dt = (nowMillis - lastFrameMillis) / 1000.0;
  lastFrameMillis = nowMillis;
  if (dt <= 0) return;
  float smoothing = 1.0f - exp(-dt / GAUGE_NEEDLE_SMOOTH_TAU);
  smoothed1sMbpsIn += ((float) mbpsInAvg[PERIOD_NEEDLE].value - smoothed1sMbpsIn) * smoothing;
  smoothed1sMbpsOut += ((float) mbpsOutAvg[PERIOD_NEEDLE].value - smoothed1sMbpsOut) * smoothing;
}

// ── Recovery: watchdogs and WiFi supervision ─────────────────────────────

// Puts the loop task under the ESP-IDF task watchdog. The Arduino core
// normally initialises the TWDT already (then only its timeout/panic
// behaviour needs changing); init it ourselves if it hasn't been.
static void startWatchdog() {
  const esp_task_wdt_config_t wdtConfig = {
    .timeout_ms = WDT_TIMEOUT_MS,
    .idle_core_mask = 0,   // watch this task only, not the idle tasks
    .trigger_panic = true, // panic => reboot, rather than just logging
  };
  esp_err_t err = esp_task_wdt_reconfigure(&wdtConfig);
  if (err == ESP_ERR_INVALID_STATE) err = esp_task_wdt_init(&wdtConfig);
  if (err == ESP_OK) err = esp_task_wdt_add(NULL);
  Serial.printf("Task watchdog %s (%lus)\n", err == ESP_OK ? "armed" : "FAILED", (unsigned long) WDT_TIMEOUT_MS / 1000);
}

// Non-blocking WiFi supervision. On a dropout the gauge keeps rendering
// (with "WiFi lost" status) while a fresh WiFi.begin() for the same site is
// issued every WIFI_RETRY_MS — the original blocking reconnect loop froze
// the display on its last frame, indefinitely if reconnection kept failing.
// Returns true while connected.
static bool superviseWiFi(unsigned long now) {
  static bool wasConnected = true;
  static unsigned long lastRetry = 0;

  if (WiFi.status() == WL_CONNECTED) {
    if (!wasConnected) {
      wasConnected = true;
      Serial.printf("WiFi reconnected: %s\n", WiFi.localIP().toString().c_str());
      snmpStatus = "reconnected";
      sendSnmpRequest(); // re-prime; the next poll re-establishes the baseline
    }
    return true;
  }

  if (wasConnected) {
    wasConnected = false;
    Serial.println("WiFi dropped, reconnecting...");
    havePrevSample = false; // don't compute a rate across the gap
    haveObserved = false;
    snmpOk = false;
    snmpStatus = "WiFi lost";
    lastRetry = now;
  }
  if (now - lastRetry >= WIFI_RETRY_MS) {
    lastRetry = now;
    WiFi.disconnect();
    WiFi.begin(activeSite->ssid, activeSite->password);
  }
  return false;
}

// ── Arduino entry points ─────────────────────────────────────────────────

void setup() {
  Serial.begin(115200);

  pinMode(PIN_LCD_BL, OUTPUT);
  digitalWrite(PIN_LCD_BL, HIGH);
  tftSPI.begin(PIN_LCD_SCK, -1 /* MISO unused, write-only display */, PIN_LCD_MOSI, PIN_LCD_CS);
  tft.begin();
  tft.setRotation(2);
  canvas.setTextWrap(false);
  initGaugeColors();
  canvas.fillScreen(GC9A01A_BLACK);
  tft.drawRGBBitmap(0, 0, canvas.getBuffer(), 240, 240);

  for (int p = 0; p < PERIOD_COUNT; p++) {
    peakInAvg[p].begin(10.0 * PERIOD_TAU_SEC[p]);
    peakOutAvg[p].begin(10.0 * PERIOD_TAU_SEC[p]);
  }

  while (!connectWiFi()) {
    Serial.println("Retrying WiFi in 5s...");
    delay(5000);
  }

  snmp.setUDP(&udp); // binds the shared UDP socket (port 162) and starts listening
  // Handlers are registered once only: the site and pfSense IP can't change
  // without a reboot, and re-registering on every WiFi reconnect (as this
  // sketch originally did) leaked four duplicate handlers per dropout.
  registerSnmpHandlers();
  sendSnmpRequest();

  prevPollMillis = millis();
  lastFrameMillis = millis();
  lastFreshDataMillis = millis();

  startWatchdog();
}

void loop() {
  static unsigned long lastPoll = 0;
  static unsigned long lastRender = 0;
  unsigned long now = millis();

  esp_task_wdt_reset();

  if (superviseWiFi(now)) {
    snmp.loop(); // service incoming SNMP responses continuously, not just at poll time

    if (now - lastPoll >= POLL_INTERVAL_MS) {
      lastPoll = now;
      pollSnmp();
    }
  }

  // Fresh millis(), not `now`: pollSnmp() stamps lastFreshDataMillis with its
  // own later millis(), and `now - lastFreshDataMillis` would then underflow
  // to ~4e9 and trigger a false restart (seen on hardware 2026-09-26).
  if (millis() - lastFreshDataMillis >= STALE_DATA_RESTART_MS) {
    Serial.println("No fresh SNMP data for too long, restarting");
    delay(100); // let the message drain
    ESP.restart();
  }

  if (now - lastRender >= 33) { // ~30fps
    lastRender = now;
    updateGlide(now);
    drawGauge();
  }
}
