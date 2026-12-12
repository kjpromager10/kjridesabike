# R15 Telemetry V2

A DIY motorcycle telemetry box for the **Yamaha R15**, built on an **ESP32-S3**.
It reads the bike's own CAN bus (rpm, speed, coolant, throttle/load), measures lean angle and g-forces
with an IMU, logs everything to SD at 100 Hz, shows a live dash on an OLED and on your phone over WiFi,
and starts/stops logging automatically with a **DJI Osmo Action 4** over Bluetooth.
A Python script then burns a rev-counter + g-g circle dash into the camera footage.

Full build video on YouTube: *(add link)*

![Dash overlay preview](overlay/overlay_preview.png)

> Read-only: the box only **listens** on the CAN bus (TWAI listen-only). It never transmits, never ACKs,
> and does no tuning. Build and ride at your own risk.

---

## Features

- **Bike data from CAN** (500 kbit/s, 11-bit, diagnostic plug): rpm, speed, coolant, throttle/load
- **Gear**, calculated from rpm / speed
- **Lean and pitch** from an IMU with a Kalman filter, mount calibration at the push of a button
- **SD logging** at 100 Hz (`ride_NNN.csv`)
- **OLED dash** (dash, lean, g-meter, stats pages) with a 5-button menu
- **Phone web app** over the box's own WiFi: live dash, 60 s charts, log download, settings
- **DJI Osmo Action 4 auto-logging**: camera starts recording → new log; camera stops → log closes
- **Video overlay** (`overlay/gauge_overlay.py`): auto-synced dash burned into the footage

## Repository layout

| Path | What |
|---|---|
| `firmware/TelemetryV2_OS22/` | Main firmware, **OS v2.2** (one Arduino sketch) |
| `bringup/` | Step-by-step test sketches for building the board (OLED, IMU, buttons, SD, CAN) |
| `tools/` | CAN transmit / OBD diagnostic sketches (need a working CAN transmitter) |
| `overlay/` | Post-production: burns the dash into DJI footage |
| `schematics/` | System architecture, power, pin map, CAN interface, button ladder, firmware tasks |
| `docs/figures/` | CAN analysis plots from the reverse-engineering rides |
| `docs/ROADMAP_V3.md` | Next steps and the V3 plan |
| `sample_data/` | A real ride log (`ride_006.csv`) and a raw CAN capture (`can_010.csv`) |

![System architecture](schematics/01_system_architecture.png)

---

## Hardware

| Part | Details |
|---|---|
| MCU | **ESP32-S3 N8R2** dev board (8 MB flash, 2 MB quad PSRAM). IN-OUT pad bridged so USB 5 V feeds the 5 V pin. Avoid R8 (octal PSRAM) boards: they use GPIO 35–37. |
| Power | USB-C, 2 A or more |
| IMU | Sold as "MPU9250", really an **MPU6500** (WHO_AM_I 0x70, no magnetometer). 3V3, I2C0. The firmware calibrates the accel scale at boot. |
| Display | SSD1306 0.96" OLED, 3V3, I2C1, address 0x3C |
| SD | 5 V microSD module, SPI (FAT32, ≤ 32 GB recommended) |
| Buttons | 5-button resistor ladder on one ADC pin + 1 direct shortcut button |
| CAN | TJA1050 (receive only on this build). Recommended instead: **SN65HVD230** |

### Pin map

![Pin map](schematics/03_pin_map.png)

| Function | GPIO |
|---|---|
| I2C0: IMU | SDA 12, SCL 13 |
| IMU INT | 15 |
| I2C1: OLED | SDA 14, SCL 21 |
| Button ladder (ADC, 11 dB) | 10 |
| Shortcut button SC (to GND, INPUT_PULLUP) | 16 |
| SD | CS 39, MOSI 40, SCK 41, MISO 42 |
| CAN RX | 38 |
| CAN TX | 3 (not connected on this build) |
| Spare 3-pin ports J1–J10 | 1, 2, 4, 5, 6, 7, 8, 9, 11, 48 (J1–J8 analog) |
| 5-pin port INT lines J16–J20 | 37, 17, 18, 35, 36 |
| Spare | 47 (backup CAN TX) |
| Don't use | 43/44 (UART0 upload), 0, 45, 46 (strapping) |

### Wiring

- **OLED:** 3V3, GND, SDA 14, SCL 21
- **IMU:** 3V3, GND, SDA 12, SCL 13, INT 15
- **SD:** 5V, GND, CS 39, MOSI 40, SCK 41, MISO 42
- **SC button:** GPIO16 to GND
- **Button ladder:** `3V3 –10k–10k– A (GPIO10, UP) –10k– B (DOWN) –10k– C (LEFT) –10k– D (RIGHT) –10k– E (OK)`.
  Each button shorts its tap to GND. Thresholds (mV): <550 UP, <1375 DOWN, <1815 LEFT, <2090 RIGHT,
  <2750 OK, else none. Idle should read about 3100+ mV.

![Button wiring](schematics/button_wiring.png)

- **CAN (TJA1050, as wired):**

  | TJA1050 pin | Connection |
  |---|---|
  | 1 TXD | not connected |
  | 2 GND | GND (+ bike black wire) |
  | 3 VCC | 5 V |
  | 4 RXD | → 10k → GPIO38; GPIO38 → 10k → 10k → GND (5 V → 3.3 V divider) |
  | 5 Vref | not connected |
  | 6 CANL | bike green |
  | 7 CANH | bike blue |
  | 8 S | not connected (5 V on pin 8 shut the whole board down) |

  With an **SN65HVD230** instead: 3.3 V supply, RX straight to GPIO38 (no divider), TX to GPIO3, Rs (pin 8) to GND.

![CAN interface](schematics/04_can_interface.png)
![CAN divider wiring](schematics/can_divider_wiring.png)
![Power](schematics/02_power.png)

---

## R15 CAN bus

- 4-pin diagnostic plug, **CAN 500 kbit/s, 11-bit**, already terminated (61.9 Ω between CAN-H and CAN-L =
  two 120 Ω). **Don't add a terminator.** About 1000 frames/s.
- Harness: blue = CAN-H (≈2.6 V idle), green = CAN-L (≈2.3 V idle), black = GND, red = 12 V (unused).

### Decoded broadcast signals

| Signal | ID | Formula | Notes |
|---|---|---|---|
| RPM | 0x209 bytes 0–1, big-endian | ÷ 2.56 | warm idle ≈1300–1400, cold ≈1800 |
| Speed | 0x758 bytes 0–1, little-endian | ÷ 8 = km/h | checked against the speedo at 10/20/30/40 km/h; 2 km/h steps |
| Coolant | 0x23E byte 0 | − 100 = °C | 1 Hz; thermostat plateau ≈79–80 °C |
| Throttle / load (raw) | 0x23E byte 3 | raw | 1 Hz; 0 closed while rolling, ≈9 idle, ≈95 hard pull |

Not on the bus: brake, clutch, neutral, side-stand switches, separate wheel speeds.

![CAN channels](docs/figures/fig07_can_channels.png)
![Speed calibration](docs/figures/fig08_speed_calibration.png)

### Gear calculation (firmware and overlay use the same rules)

rpm ÷ km/h per gear: **222, 143, 103, 85, 70, 62.5** (1st–6th). Nearest match within ±7 % (log space).

- a new gear must be seen for 250 ms
- no upshift while slowing (speed change over 1 s < −3 km/h)
- rpm < 1500 while rolling = clutch in: hold the last gear
- no match: hold the last gear 1.5 s, then "–"
- stopped for 1 s: "–"

![Gear clusters](docs/figures/fig09_gear_clusters.png)

### OBD (active requests): needs a CAN transmitter

The R15 plug supports OBD2 over CAN (PIDs 0x11 throttle, 0x0B MAP, 0x0F IAT, 0x0E timing, 0x42 ECU V).
Fit an SN65HVD230, run `tools/tx_path_test` (bike unplugged, expect LOOPBACK OK), then `tools/obd_probe`.

---

## DJI Osmo Action 4 link (BLE, DJI R SDK protocol)

Based on the official [DJI Osmo GPS Controller Demo](https://github.com/dji-sdk/Osmo-GPS-Controller-Demo).

- BLE service FFF0, notify FFF4, write FFF5. Advert manufacturer data [0]=0xAA, [1]=0x08, [4]=0xFA.
- Frame: `AA | len (10 bits LE) | CmdType | ENC=0 | RES×3 | SEQ (LE) | CRC16 | CmdSet | CmdID | payload | CRC32 (LE)`, total = 18 + payload.
  - CRC16: reflected poly 0xA001, init 0x3AA3, no final XOR, over bytes 0–9.
  - CRC32: reflected 0xEDB88320, init 0x3AA3, no final XOR, over everything before it.
- Handshake 00/19, subscribe 1D/05 `{3, 20, 0,0,0,0}`, status push 1D/02 ([1] status, 0x03 = recording;
  [37] battery %). First time only: accept the pairing prompt on the camera.
- Camera starts recording → new log; camera stops → log closes. Logs started by hand (SC hold) are never
  stopped by the camera. Log column `cam` = 1 while recording.

---

## Firmware (OS v2.2)

### Build settings

- Arduino IDE 1.8, ESP32 Arduino core 3.x
- Board **ESP32S3 Dev Module** (not "ESP32-S3-USB-OTG": that one is capped at 1.25 MB → "sketch too big")
- Flash **8MB**, PSRAM **QSPI PSRAM**
- Partition **"8M with spiffs (3MB APP/1.5MB SPIFFS)"** (WiFi + BLE need ≈1.3 MB+)
- Libraries: Adafruit SSD1306, Adafruit GFX, Adafruit INA219, **WebSockets** by Markus Sattler

Bring the board up one step at a time with the sketches in `bringup/` (OLED → IMU → buttons → SD → CAN).
Each one shows PASS/FAIL on the OLED.

### Tasks

![Firmware tasks](schematics/05_firmware_tasks.png)

| Core | Task | Prio | Job |
|---|---|---|---|
| 1 | imuTask | 3 | IMU at 100 Hz on INT, lean/pitch filter, peaks, log samples |
| 1 | logTask | 2 | SD CSV logging |
| 0 | canTask | 2 | TWAI listen-only 500 k: rpm, speed, gear, coolant, load, trip |
| 0 | camTask | 1 | DJI BLE link |
| 0 | uiTask | 2 | OLED, buttons, menus |
| 0 | netTask | 1 | WiFi AP, HTTP :80, WebSocket :81 at 20 Hz |

### Lean / pitch

- MPU6500 accel DLPF register 0x1D (ACCEL_CONFIG2) = 0x05 (≈10 Hz). Without it engine vibration aliases in.
- Gyro DLPF 0x1A = 0x04, 100 Hz (0x19 = 9), ±500 dps, ±4 g.
- Mount calibration averages 1 s of gravity upright and rotates sensor axes into bike axes
  (web Settings → Calibrate, OLED menu Zero / level, or OK hold).
- Kalman per axis. Above 12 km/h (CAN speed) lean comes from `atan(−v·yawW/g)`; otherwise from the
  accelerometer, only when the bike is steady.
- Pitch: accelerometer with dv/dt (from CAN speed) removed.

### Phone web app

Connect to the box's WiFi (default **TelemetryV2** / **kjtelemetry**, change it in Settings) and open
`http://192.168.4.1`.

- **Live:** rpm bar, speed, gear, lean arc, 60 s charts
- **Logs:** download / delete
- **Settings:** calibrate, brightness, screen-off, log rate, camera link, WiFi name/password

### Log format (`ride_NNN.csv`, 100 Hz default)

```
t_ms,lean_deg,pitch_deg,a_lon_g,a_lat_g,a_up_g,roll_dps,pitch_dps,yaw_dps,pack_V,pack_mA,rpm,speed_kmh,gear,coolant_C,load_raw,cam,mark
```

Empty coolant/load = no data. `pack_V`/`pack_mA` read 0 on USB power. a_lon + = accelerating, a_lat + = turning right.

---

## Video overlay

```
conda install -c conda-forge ffmpeg pandas numpy pillow
python overlay/gauge_overlay.py <clip>.MP4 <ride>.csv
```

- Writes `<clip>_dash.mp4` with the dash burned in. Synced automatically from the log's `cam` column.
- Styles: `tach` (default: rev dial, speed, gear, throttle bar, lean arc, g-g circle), `bar`, `strip`.
- Options: `--preview T`, `--alpha` (transparent layer for an editor), `--x/--y`, `--scale`, `--start`,
  `--clip N`, `--blips` / `--save-lag` (one-time lag check). See the top of the script.

![Ride 006 timeline](docs/figures/fig10_ride006_timeline.png)

---

## Results

- **ride_006** (`sample_data/ride_006.csv`): lean −30/+24°, clean gears, 72 km/h, 5860 rpm, coolant 11→70 °C.
- CAN speed checked against the speedo at 10/20/30/40 km/h.

## Lessons learned

- Perfboard underside **mirrors** DIP pinouts (1↔8, 2↔7, 3↔6, 4↔5). This put the TJA1050 supply on pin 8.
- TJA1050 S (pin 8) high = receive works, transmit silently dead. Listen-only logging hides it.
- A short on the 5 V rail can quietly cook the regulator and the ESP32: check 5 V–GND resistance before powering after rework.
- Fake IMUs need scale calibration; accelerometer-only lean is useless on a running engine.
- Brownouts: WiFi start surge + weak supply. Use a 2 A+ USB source.

## Next: V3

Two units (hidden main module + cockpit display) on a private CAN bus, bike 12 V power, a compact PCB,
GPS, suspension travel, brake pressure, tyre temperature and more. See [docs/ROADMAP_V3.md](docs/ROADMAP_V3.md).
