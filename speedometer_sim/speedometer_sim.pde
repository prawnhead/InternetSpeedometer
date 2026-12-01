// Internet Speedometer — Processing simulator for the round GC9A01 gauge.
//
// Renders at 240x240 (the panel's native resolution) so the layout ports
// directly. The framebuffer is square; on the real board the corners are
// simply hidden under the round bezel, same as here.
//
// LIVE DATA: polls the real pfSense over SNMP by shelling out to the system
// `snmpget` on a background thread (every POLL_INTERVAL_MS), rather than
// pulling in a Java SNMP library — this machine already has snmpget and it's
// proven working against both firewalls. Hardcoded to firewall.airlie.home.arpa
// (192.168.100.1, WAN ifIndex 12 = mvneta0.4090) since that's this Mac's
// network; unlike the firmware there's no WiFi-scan equivalent here to pick
// a site automatically. Update SNMP_HOST/WAN_IFINDEX if run somewhere else.
//
// SCALE: logarithmic, 1-10-100-1000 Mbps. Linear didn't work once the real
// WAN turned out to do 400+ Mbps — anything under ~50 Mbps was invisible
// crammed near zero. Log gives even resolution across the whole idle-to-Gbps
// range instead. Anything at or under the 1 Mbps floor reads/draws as if it
// were exactly 1 (see MIN_VISIBLE_FRAC / floorMbps()) rather than a
// zero-length arc — otherwise idle traffic makes the gauges look dead.
//
// SIX ARCS, no needle: one concentric band per period (1s/10s/1m) per
// direction (in/out), each drawn twice at the same radius — a half-
// brightness arc for that period's peak-hold, and a full-brightness arc on
// top for its current reading. Colour (not position) identifies which
// reading is which. Download sits at the outer three radii (yellow/orange/
// red, heat gradient); upload continues inward (green/blue/purple). Each
// direction's 1s band still glides smoothly frame-to-frame (see
// smoothed1sMbps/Out in draw()) since real data only refreshes every
// POLL_INTERVAL_MS (3s) and would otherwise jump. Each period's peak-hold
// keeps its highest recent reading for 10x that period's own time constant
// before releasing (see PeakHold).
//
// The averaging math (Ewma, PERIOD_TAU_SEC) is a direct port of
// internet_speedometer.ino / config.h, updated with real measured deltas
// between polls rather than per-frame synthetic samples.
//
// Controls: SPACE forces an immediate extra poll (useful for testing without
// waiting out the normal interval).

import java.io.BufferedReader;
import java.io.InputStreamReader;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

final int SIZE = 240;
float minMbps = 1;    // gauge scale floor (log scale) — anything below pins at the start
float maxMbps = 1000; // gauge scale ceiling — airlie WAN measured 400+ Mbps live (2026-07-10)

// Periods: fastest (needle target) to slowest (second bar).
final float[] PERIOD_TAU_SEC = { 1.0, 10.0, 60.0 };
final String[] PERIOD_LABEL = { "1s", "10s", "1m" };
final int PERIOD_NEEDLE = 0, PERIOD_BAR_10S = 1, PERIOD_BAR_1M = 2;

// Visual-only smoothing layer on top of the 1s data average, so the fastest
// arc moves continuously instead of jumping once per poll.
final float NEEDLE_SMOOTH_TAU = 0.2;

// Per-period arc colours (bright = current reading; dim = peak-hold, derived
// from these at draw time). Yellow outermost (1s) through orange (10s) to
// red innermost (1m) — a heat gradient rather than the earlier arbitrary
// red/amber/blue mapping. Download bands sit at the outer three radii;
// upload continues the same 14px-spaced ring sequence further inward in a
// green/blue/purple family so the two directions are never confused.
final color PERIOD_COLOR_BRIGHT[] = { color(255, 220, 0), color(255, 140, 0), color(255, 70, 70) };
final float PERIOD_RADIUS[] = { 92, 78, 64 };
final color PERIOD_COLOR_BRIGHT_OUT[] = { color(40, 220, 90), color(60, 140, 255), color(180, 70, 220) };
final float PERIOD_RADIUS_OUT[] = { 50, 36, 22 };

// ── SNMP target ──────────────────────────────────────────────────────────
final String SNMP_HOST = "192.168.100.1"; // firewall.airlie.home.arpa
final String SNMP_COMMUNITY = "public";
final int WAN_IFINDEX = 12; // mvneta0.4090, confirmed via snmpwalk 2026-07-10
final String OID_IN = "1.3.6.1.2.1.31.1.1.1.6." + WAN_IFINDEX;  // ifHCInOctets
final String OID_OUT = "1.3.6.1.2.1.31.1.1.1.10." + WAN_IFINDEX; // ifHCOutOctets
final int POLL_INTERVAL_MS = 3000;

class Ewma {
  double value = 0;
  boolean initialized = false;
  void update(double sample, double dtSeconds, double tauSeconds) {
    if (!initialized || dtSeconds <= 0) {
      value = sample;
      initialized = true;
      return;
    }
    double alpha = 1.0 - Math.exp(-dtSeconds / tauSeconds);
    value += (sample - value) * alpha;
  }
}

// Tell-tale peak hold, same idiom as an analog tachometer's max needle: holds
// the highest sample seen for `holdSeconds`, then — if nothing new beats it
// in that window — releases and starts tracking fresh from the current value.
class PeakHold {
  double peak = 0;
  double holdSeconds;
  double ageSeconds = 0;
  boolean initialized = false;

  PeakHold(double holdSeconds) {
    this.holdSeconds = holdSeconds;
  }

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
}

Ewma[] bpsInAvg = new Ewma[PERIOD_TAU_SEC.length];
Ewma[] bpsOutAvg = new Ewma[PERIOD_TAU_SEC.length];

// One peak-hold per displayed period, held for 10x that period's own time
// constant (e.g. the 1s-avg peak holds for 10s, the 1m-avg peak holds for
// 10 minutes) — set up in setup() once PERIOD_TAU_SEC is available.
PeakHold[] peakInAvg = new PeakHold[PERIOD_TAU_SEC.length];
PeakHold[] peakOutAvg = new PeakHold[PERIOD_TAU_SEC.length];

// Poll-thread state. Only pollSnmpOnce() (always on the background thread)
// writes these; draw() only reads them. Not formally synchronized — fine
// for a visualization where a rare torn read just means one skipped frame.
long prevWanInOctets = -1, prevWanOutOctets = -1;
long prevPollNanos = 0;
boolean havePrevSample = false;
volatile boolean snmpOk = false;
volatile String snmpStatus = "connecting...";

// Frame-to-frame timing, used only for the 1s arcs' visual glide.
long lastFrameNanos;
float smoothed1sMbps;
float smoothed1sMbpsOut;

float startAngle, endAngle;

void setup() {
  size(240, 240);
  for (int i = 0; i < PERIOD_TAU_SEC.length; i++) {
    bpsInAvg[i] = new Ewma();
    bpsOutAvg[i] = new Ewma();
    peakInAvg[i] = new PeakHold(10 * PERIOD_TAU_SEC[i]);
    peakOutAvg[i] = new PeakHold(10 * PERIOD_TAU_SEC[i]);
  }
  startAngle = radians(135);
  endAngle = radians(135 + 270);
  lastFrameNanos = System.nanoTime();
  thread("pollLoop");
}

// A value at or under the scale floor (1 Mbps) maps to exactly frac=0 —
// a zero-length arc, i.e. invisible. MIN_VISIBLE_FRAC keeps a small sliver
// showing instead, so idle/near-zero traffic still reads as "present at
// the floor" rather than the gauge appearing to have died.
final float MIN_VISIBLE_FRAC = 0.015;

// Maps a Mbps value to 0..1 across the log-scaled minMbps..maxMbps range.
float fracForValue(double mbps) {
  if (mbps <= minMbps) return MIN_VISIBLE_FRAC;
  float frac = (float) (Math.log(mbps / minMbps) / Math.log(maxMbps / minMbps));
  return constrain(frac, MIN_VISIBLE_FRAC, 1);
}

// For text readouts: anything under the scale floor displays as "1" rather
// than its true (tiny) value, matching what the arc shows — so the number
// and the sliver never disagree.
float floorMbps(double mbps) {
  return (float) Math.max(mbps, minMbps);
}

void draw() {
  long nowNanos = System.nanoTime();
  float frameDt = (nowNanos - lastFrameNanos) / 1e9;
  lastFrameNanos = nowNanos;

  float smoothing = 1 - exp(-frameDt / NEEDLE_SMOOTH_TAU);
  smoothed1sMbps += ((float) bpsInAvg[PERIOD_NEEDLE].value - smoothed1sMbps) * smoothing;
  smoothed1sMbpsOut += ((float) bpsOutAvg[PERIOD_NEEDLE].value - smoothed1sMbpsOut) * smoothing;

  drawGauge();
}

void pollLoop() {
  while (true) {
    pollSnmpOnce();
    try {
      Thread.sleep(POLL_INTERVAL_MS);
    } catch (InterruptedException e) {
      return;
    }
  }
}

void keyPressed() {
  if (key == ' ') thread("pollSnmpOnce");
}

double rateFromDelta(long prevCount, long currCount, double dtSeconds) {
  if (currCount < prevCount || dtSeconds <= 0) return 0;
  return (currCount - prevCount) / dtSeconds;
}

void pollSnmpOnce() {
  try {
    ProcessBuilder pb = new ProcessBuilder(
      "/usr/bin/snmpget", "-v2c", "-c", SNMP_COMMUNITY, "-t", "2", "-r", "1",
      SNMP_HOST, OID_IN, OID_OUT
    );
    pb.redirectErrorStream(true);
    Process proc = pb.start();
    BufferedReader reader = new BufferedReader(new InputStreamReader(proc.getInputStream()));
    Pattern counterPattern = Pattern.compile("Counter64:\\s*(\\d+)");
    long[] parsed = new long[2];
    int found = 0;
    String line;
    while ((line = reader.readLine()) != null && found < 2) {
      Matcher m = counterPattern.matcher(line);
      if (m.find()) parsed[found++] = Long.parseLong(m.group(1));
    }
    proc.waitFor();

    if (found < 2) {
      snmpOk = false;
      snmpStatus = "no reply";
      return;
    }

    long inOctets = parsed[0], outOctets = parsed[1];
    long now = System.nanoTime();

    if (havePrevSample) {
      double dtSeconds = (now - prevPollNanos) / 1e9;
      double inMbps = rateFromDelta(prevWanInOctets, inOctets, dtSeconds) * 8.0 / 1e6;
      double outMbps = rateFromDelta(prevWanOutOctets, outOctets, dtSeconds) * 8.0 / 1e6;
      for (int i = 0; i < PERIOD_TAU_SEC.length; i++) {
        bpsInAvg[i].update(inMbps, dtSeconds, PERIOD_TAU_SEC[i]);
        bpsOutAvg[i].update(outMbps, dtSeconds, PERIOD_TAU_SEC[i]);
        peakInAvg[i].update(bpsInAvg[i].value, dtSeconds);
        peakOutAvg[i].update(bpsOutAvg[i].value, dtSeconds);
      }
    }
    prevWanInOctets = inOctets;
    prevWanOutOctets = outOctets;
    prevPollNanos = now;
    havePrevSample = true;
    snmpOk = true;
    snmpStatus = "live";
  } catch (Exception e) {
    snmpOk = false;
    snmpStatus = "error";
    println("SNMP poll failed: " + e);
  }
}

// Concentric arc band, same idea as the needle sweep but at a fixed inner
// radius — used for the slower 10s/1m averages so they read as context
// against the needle without needing separate bar-graph chrome.
void drawArcBand(float bandRadius, int col, double mbps) {
  float frac = fracForValue(mbps);
  noFill();
  stroke(col);
  strokeWeight(6);
  arc(0, 0, bandRadius * 2, bandRadius * 2, startAngle, lerp(startAngle, endAngle, frac));
}

// Draws one period's band: a half-brightness arc out to its peak-hold, then
// a full-brightness arc on top out to its current reading. Since peak >=
// current (peak tracks the max), the bright arc sits inside the dim one and
// only the "how much higher did it recently get" tail stays dim.
void drawArcPair(float bandRadius, color brightCol, double currentMbps, double peakMbps) {
  color dimCol = color(red(brightCol) / 2, green(brightCol) / 2, blue(brightCol) / 2);
  drawArcBand(bandRadius, dimCol, peakMbps);
  drawArcBand(bandRadius, brightCol, currentMbps);
}

// One key line: a neutral period prefix ("1s: "), then the download reading
// in its arc colour, then the upload reading in its arc colour — manually
// measured and positioned so the whole line (all three pieces, two colours)
// comes out centred as a unit, which text(..., CENTER, ...) can't do across
// multiple fill() calls on its own.
void drawPeriodLine(float y, String prefix, String downStr, color downCol, String upStr, color upCol) {
  textAlign(LEFT, CENTER);
  float spaceW = textWidth(" ");
  float prefixW = textWidth(prefix);
  float downW = textWidth(downStr);
  float upW = textWidth(upStr);
  float x = -(prefixW + downW + spaceW + upW) / 2.0;

  fill(150);
  text(prefix, x, y);
  x += prefixW;
  fill(downCol);
  text(downStr, x, y);
  x += downW + spaceW;
  fill(upCol);
  text(upStr, x, y);
}

void drawGauge() {
  background(0);
  pushMatrix();
  translate(SIZE / 2.0, SIZE / 2.0);

  float radius = SIZE / 2.0 - 12;

  // Bezel
  noFill();
  stroke(60);
  strokeWeight(2);
  ellipse(0, 0, radius * 2, radius * 2);

  // Log-scale ticks at each decade: 1 / 10 / 100 / 1000
  float[] tickValues = { 1, 10, 100, 1000 };
  textAlign(CENTER, CENTER);
  textSize(9);
  for (float v : tickValues) {
    float t = fracForValue(v);
    float a = lerp(startAngle, endAngle, t);
    float x1 = cos(a) * (radius - 8), y1 = sin(a) * (radius - 8);
    float x2 = cos(a) * radius, y2 = sin(a) * radius;
    stroke(120);
    strokeWeight(1);
    line(x1, y1, x2, y2);
    noStroke();
    fill(160);
    text(nf(v, 0, 0), cos(a) * (radius - 20), sin(a) * (radius - 20));
  }

  // Three concentric bands per direction — bright arc = current, dim arc =
  // recent peak. smoothed1sMbps/Out (not the raw Ewma) drives each 1s band's
  // bright arc so it glides instead of jumping every poll. Download (yellow/
  // orange/red) sits at the outer three radii; upload (green/blue/purple)
  // continues inward.
  drawArcPair(PERIOD_RADIUS[PERIOD_NEEDLE], PERIOD_COLOR_BRIGHT[PERIOD_NEEDLE], smoothed1sMbps, peakInAvg[PERIOD_NEEDLE].peak);
  drawArcPair(PERIOD_RADIUS[PERIOD_BAR_10S], PERIOD_COLOR_BRIGHT[PERIOD_BAR_10S], bpsInAvg[PERIOD_BAR_10S].value, peakInAvg[PERIOD_BAR_10S].peak);
  drawArcPair(PERIOD_RADIUS[PERIOD_BAR_1M], PERIOD_COLOR_BRIGHT[PERIOD_BAR_1M], bpsInAvg[PERIOD_BAR_1M].value, peakInAvg[PERIOD_BAR_1M].peak);

  drawArcPair(PERIOD_RADIUS_OUT[PERIOD_NEEDLE], PERIOD_COLOR_BRIGHT_OUT[PERIOD_NEEDLE], smoothed1sMbpsOut, peakOutAvg[PERIOD_NEEDLE].peak);
  drawArcPair(PERIOD_RADIUS_OUT[PERIOD_BAR_10S], PERIOD_COLOR_BRIGHT_OUT[PERIOD_BAR_10S], bpsOutAvg[PERIOD_BAR_10S].value, peakOutAvg[PERIOD_BAR_10S].peak);
  drawArcPair(PERIOD_RADIUS_OUT[PERIOD_BAR_1M], PERIOD_COLOR_BRIGHT_OUT[PERIOD_BAR_1M], bpsOutAvg[PERIOD_BAR_1M].value, peakOutAvg[PERIOD_BAR_1M].peak);

  // Digital readout — the instantaneous (1s avg) reading. Floored to 1 so it
  // never shows e.g. "0.2" while the arc's sliver sits pinned at the "1" tick.
  textAlign(CENTER, CENTER);
  fill(255);
  textSize(22);
  text(nf(floorMbps(smoothed1sMbps), 0, 1), 0, 40);
  textSize(10);
  fill(150);
  text("Mbps in (" + PERIOD_LABEL[PERIOD_NEEDLE] + " avg)", 0, 55);

  // Key: one line per period, download reading then upload reading, each in
  // its own arc colour so the numbers read unambiguously against the six
  // arcs above. All values floored to 1 so the key text always agrees with
  // what the arcs show — nothing reads as a value the gauge can't display.
  textSize(7);
  drawPeriodLine(68, "1s: ",
    nf(floorMbps(smoothed1sMbps), 0, 1) + " pk " + nf(floorMbps(peakInAvg[PERIOD_NEEDLE].peak), 0, 1) + " (down)", PERIOD_COLOR_BRIGHT[PERIOD_NEEDLE],
    nf(floorMbps(smoothed1sMbpsOut), 0, 1) + " pk " + nf(floorMbps(peakOutAvg[PERIOD_NEEDLE].peak), 0, 1) + " (up)", PERIOD_COLOR_BRIGHT_OUT[PERIOD_NEEDLE]);
  drawPeriodLine(80, "10s: ",
    nf(floorMbps(bpsInAvg[PERIOD_BAR_10S].value), 0, 1) + " pk " + nf(floorMbps(peakInAvg[PERIOD_BAR_10S].peak), 0, 1) + " (down)", PERIOD_COLOR_BRIGHT[PERIOD_BAR_10S],
    nf(floorMbps(bpsOutAvg[PERIOD_BAR_10S].value), 0, 1) + " pk " + nf(floorMbps(peakOutAvg[PERIOD_BAR_10S].peak), 0, 1) + " (up)", PERIOD_COLOR_BRIGHT_OUT[PERIOD_BAR_10S]);
  drawPeriodLine(92, "1m: ",
    nf(floorMbps(bpsInAvg[PERIOD_BAR_1M].value), 0, 1) + " pk " + nf(floorMbps(peakInAvg[PERIOD_BAR_1M].peak), 0, 1) + " (down)", PERIOD_COLOR_BRIGHT[PERIOD_BAR_1M],
    nf(floorMbps(bpsOutAvg[PERIOD_BAR_1M].value), 0, 1) + " pk " + nf(floorMbps(peakOutAvg[PERIOD_BAR_1M].peak), 0, 1) + " (up)", PERIOD_COLOR_BRIGHT_OUT[PERIOD_BAR_1M]);

  // Live/status indicator — centred inside the bezel. This used to sit at
  // (-radius+6, -radius+6), the literal square corner, which is outside the
  // round bezel's radius entirely (~144px from centre vs a 108px radius) —
  // invisible on the real round display. Upload numbers now live in the key
  // above, so this corner only needs the connection status.
  textSize(8);
  textAlign(CENTER, CENTER);
  fill(snmpOk ? color(0, 220, 0) : color(220, 0, 0));
  text(snmpStatus, 0, 24);

  popMatrix();
}
