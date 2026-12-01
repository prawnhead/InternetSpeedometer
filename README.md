# Internet Speedometer

An ESP32-S3 WAN-bandwidth gauge. It polls the local site's pfSense WAN
interface over SNMPv2c, computes live throughput smoothed over several time
constants in parallel, and renders it as a six-arc round gauge on a 1.28"
GC9A01 display.

## Hardware

- **Board:** ESP32-S3-N16R8 with 1.28" round GC9A01 display
  (vendor part "ESP32S3-NxxRxx-128SPIT").
- **Display pins:** see `PIN_LCD_*` in `config.h.example`.

## How it works

- Scans for whichever known WiFi network is in range (multi-site) and polls
  that site's pfSense accordingly.
- Reads WAN interface counters via SNMPv2c and derives throughput (bps) and
  packet rate (pps).
- Keeps three exponential moving averages in parallel (1 s / 10 s / 1 min),
  the same trick as the Unix load average, so bursts and sustained load are
  both visible at once.
- Draws six colour-coded arc pairs on a log scale (idle ~1 Mbps to a gigabit
  burst on one dial), with peak-hold and no needle.
- Watchdogs: a hardware task watchdog for genuine hangs plus an
  application-level watchdog that reboots if SNMP data goes stale.

## Setup

1. Copy `config.h.example` to `config.h` and fill in your WiFi credentials,
   pfSense SNMP targets, and WAN `ifIndex` values. `config.h` is git-ignored
   because it holds real credentials.
2. Find your WAN `ifIndex` with:
   ```
   snmpwalk -v2c -c <community> <pfsenseHost> IF-MIB::ifName
   ```
3. Build and flash with the Arduino IDE / arduino-cli.

## Dependencies (Arduino libraries)

- `Arduino_SNMP_Manager` (shortbloke/Arduino_SNMP_Manager — "SNMP Manager")
- `Adafruit_GFX`
- `Adafruit_GC9A01A`

## Repository layout

- `internet_speedometer.ino` — the firmware.
- `config.h.example` — template for the git-ignored `config.h`.
- `speedometer_sim/speedometer_sim.pde` — Processing sketch used to prototype
  the gauge's visual design; it shells out to `snmpget` so the dial can be
  iterated on a desktop before flashing hardware.

Vendor-supplied datasheets and the manufacturer's example sketch are kept
locally and are not part of this repository.
