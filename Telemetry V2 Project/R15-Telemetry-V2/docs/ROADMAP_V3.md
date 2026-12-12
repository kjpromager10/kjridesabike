# Plan: next steps and V3

## Short term (on the current V2 board)
1. **CAN transmit:** replace the TJA1050 with an **SN65HVD230** (3.3 V supply, RX straight to IO38 with no
   divider, TX IO3, Rs to GND). Run `tools/tx_path_test` (bike unplugged, expect LOOPBACK OK), then
   `tools/obd_probe` on the bike. Goal: fast real throttle %, MAP, IAT, ignition timing, ECU volts, DTCs.
2. **Power:** stays USB-only for now (2 A+ supply). INA219 / battery code in OS v2.2 can be removed.
3. **OLED menu buttons:** confirm with the live button readout (idle > 2750 mV).
4. **Pitch at high steady speed:** keep checking after calibration.
5. **Rpm zones:** confirm the R15 redline from the tachometer and set `RPM_AMBER` / `RPM_RED`.
6. **Firmware upgrades worth adding:** OTA update page (`HTTPUpdateServer` at `/update`, needs the
   "8M with spiffs" partition), OBD values into the web dash, log and overlay once TX works.

## V3 (new hardware, all parts bought new; V2 board is submitted as a college project)
- **Two units:**
  - hidden **main module** (under the seat / tank panel): OBD + sensor acquisition, processing, SD logging
  - **cockpit display** on the triple clamp: a 3–5 inch screen with buttons, shows data, handles camera sync
- Units talk over a **private CAN bus**.
- **Power:** both from the bike's diagnostic-port 12 V, with protection and a fuse.
- **Build:** straight to a compact PCB that fits the tank section; module/breakout boards plug into soldered
  header pins; only through-hole parts soldered. As modular as possible.
- **Data goals:** lean angle, g-g circle, GPS (affordable module), front/rear suspension travel, throttle
  position, brake pressure, tyre pressure + tyre centre surface temperature, plus OBD data and queries.
- **Sensors:** one narrow IR sensor at tyre centre ("tyres ready"); Bluetooth TPMS later.
- Only **10–12 useful auxiliary sensor ports** (for data not on OBD), not 20.
- Read-only logging, no tuning. No EGT, no oil temp (R15 has none), no fuel level.
- Budget about ₹5,000 (soft target).
- Out of scope for now: live pit view / track map streaming.

## Later, separate projects
- Ride-by-wire for downshift blipping with a bidirectional quick shifter.
- Active rear-shock damping / rebound control.
