/*
  ==========================================================================
  TELEMETRY V2 - OBD PROBE v2  (separate test sketch, not part of OS v2.2)
  Board: ESP32S3 Dev Module, Flash 8MB, Partition "8M with spiffs", PSRAM QSPI
  Libraries: Adafruit SSD1306 + GFX (already installed)
  ==========================================================================
  v2: tries every common way a scan tool talks to an ECU and shows exactly
  what happened, so we can see WHY there is no answer.

  Stage 1  Listen 2 s: remember every ID the bike already broadcasts.
  Stage 2  TX check: real "frame delivered" / "frame failed" counters from
           the CAN controller (v1 only counted frames queued).
  Stage 3  OBD tests: PID 00 request, functional (7DF) and physical (7E0),
           11-bit and 29-bit, padding 00 / 55 / AA.
  Stage 4  UDS / other tests: session control, tester present, read VIN,
           mode 09, mode 03 - any reply, even a "refused" 7F, proves an
           ECU is listening and tells us its address.
  Stage 5  If an OBD variant answered: reads supported PIDs, then live
           values (throttle every other request).
  Button   "Scan addresses" on the web page: sends a harmless "default
           session" request to every 11-bit ID 700-7FF the bike does NOT
           already use, and lists any ID that replies.

  Any frame from a NEW ID (not in the 2 s baseline) is shown as a reply.
  Phone: WiFi "TelemetryOBD" / "kjtelemetry", open 192.168.4.1.
  ==========================================================================
*/
#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "driver/twai.h"

// ----------------------------- types first (Arduino IDE prototypes) -------
struct PidInfo { uint8_t pid; const char *name; const char *unit; };
struct LiveVal { float val; uint32_t at; uint32_t count; bool valid; };
struct RawRec  { uint32_t t; uint32_t id; uint8_t ext; uint8_t dir; uint8_t d[8]; };   // dir 0 = rx, 1 = tx
struct TestDef { uint32_t id; bool ext; uint8_t len; uint8_t b[7]; const char *what; };

// ----------------------------- pins ----------------------------------------
#define CAN_TX   GPIO_NUM_3
#define CAN_RX   GPIO_NUM_38
#define I2C1_SDA 14
#define I2C1_SCL 21

// ----------------------------- PID table (SAE J1979 mode 01) ---------------
const PidInfo PIDS[] = {
  {0x01, "MIL / DTC count", ""},   {0x04, "Engine load", "%"},     {0x05, "Coolant", "C"},
  {0x06, "Short fuel trim", "%"},  {0x07, "Long fuel trim", "%"},  {0x0B, "Intake MAP", "kPa"},
  {0x0C, "RPM", "rpm"},            {0x0D, "Speed", "km/h"},        {0x0E, "Timing advance", "deg"},
  {0x0F, "Intake air temp", "C"},  {0x10, "MAF", "g/s"},           {0x11, "Throttle", "%"},
  {0x14, "O2 sensor 1", "V"},      {0x1F, "Run time", "s"},        {0x2F, "Fuel level", "%"},
  {0x33, "Baro pressure", "kPa"},  {0x42, "ECU voltage", "V"},     {0x43, "Absolute load", "%"},
  {0x44, "Commanded lambda", ""},  {0x45, "Relative throttle", "%"}, {0x46, "Ambient temp", "C"},
  {0x47, "Throttle B", "%"},       {0x5C, "Oil temp", "C"},
};
const int NPIDS = sizeof(PIDS) / sizeof(PIDS[0]);

// ----------------------------- test list ------------------------------------
const TestDef TESTS[] = {
  {0x7DF,      false, 2, {0x01, 0x00}, "OBD PID00, 11-bit functional 7DF"},
  {0x7E0,      false, 2, {0x01, 0x00}, "OBD PID00, 11-bit physical 7E0"},
  {0x18DB33F1, true,  2, {0x01, 0x00}, "OBD PID00, 29-bit functional"},
  {0x18DA10F1, true,  2, {0x01, 0x00}, "OBD PID00, 29-bit physical ECU 10"},
  {0x7DF,      false, 2, {0x10, 0x01}, "UDS default session, 7DF"},
  {0x7E0,      false, 2, {0x10, 0x01}, "UDS default session, 7E0"},
  {0x7DF,      false, 2, {0x3E, 0x00}, "UDS tester present, 7DF"},
  {0x7E0,      false, 3, {0x22, 0xF1, 0x90}, "UDS read VIN (F190), 7E0"},
  {0x7DF,      false, 2, {0x09, 0x02}, "OBD mode 09 VIN, 7DF"},
  {0x7DF,      false, 1, {0x03},       "OBD mode 03 stored codes, 7DF"},
  {0x18DA10F1, true,  2, {0x10, 0x01}, "UDS default session, 29-bit ECU 10"},
};
const int NTESTS = sizeof(TESTS) / sizeof(TESTS[0]);
const uint8_t PADS[3] = {0x00, 0x55, 0xAA};
char testResult[NTESTS][3][64];               // per test, per padding

// ----------------------------- state ---------------------------------------
enum Phase { PH_BASE, PH_TESTS, PH_SUPPORT, PH_LIVE, PH_DONE, PH_SCAN };
volatile Phase phase = PH_BASE;
uint8_t seen11[256];                          // bitmap of 11-bit IDs in the baseline
bool anyExtSeen = false;
volatile bool reqScan = false;
uint32_t obdId = 0; bool obdExt = false; uint8_t obdPad = 0x55; bool obdFound = false;
uint32_t replyId = 0;
bool supported[256];
LiveVal live[256];
uint8_t liveList[64]; int liveN = 0;
volatile uint32_t txDone = 0, txFailed = 0, busErrs = 0, rxMissed = 0;
uint32_t tec = 0, rec = 0;
char stateTxt[24] = "?";
char statusMsg[80] = "listening to the bus (2 s)...";
char scanHits[16][48]; int scanHitN = 0; int scanPos = 0;
const int RAW_MAX = 4000;
RawRec *rawLog = nullptr; int rawHead = 0, rawCount = 0;

Adafruit_SSD1306 oled(128, 64, &Wire1, -1);
bool oledOk = false;
WebServer server(80);

// ----------------------------- helpers -------------------------------------
const PidInfo *pidInfo(uint8_t p) {
  for (int i = 0; i < NPIDS; i++) if (PIDS[i].pid == p) return &PIDS[i];
  return nullptr;
}

float decodePid(uint8_t p, const uint8_t *x, uint8_t n) {
  float A = n > 0 ? x[0] : 0, B = n > 1 ? x[1] : 0;
  switch (p) {
    case 0x01: return (x[0] & 0x80 ? 100 : 0) + (x[0] & 0x7F);
    case 0x04: case 0x11: case 0x2F: case 0x45: case 0x47: return A * 100.0f / 255.0f;
    case 0x05: case 0x0F: case 0x46: case 0x5C: return A - 40;
    case 0x06: case 0x07: return (A - 128) * 100.0f / 128.0f;
    case 0x0B: case 0x0D: case 0x33: return A;
    case 0x0C: return (A * 256 + B) / 4.0f;
    case 0x0E: return A / 2.0f - 64;
    case 0x10: return (A * 256 + B) / 100.0f;
    case 0x14: return A / 200.0f;
    case 0x1F: return A * 256 + B;
    case 0x42: return (A * 256 + B) / 1000.0f;
    case 0x43: return (A * 256 + B) * 100.0f / 255.0f;
    case 0x44: return (A * 256 + B) / 32768.0f;
    default:   return n >= 2 ? A * 256 + B : A;
  }
}

void logRaw(uint32_t id, bool ext, bool tx, const uint8_t *d, uint8_t n) {
  if (!rawLog) return;
  RawRec &r = rawLog[rawHead];
  r.t = millis(); r.id = id; r.ext = ext; r.dir = tx;
  memset(r.d, 0, 8); memcpy(r.d, d, n > 8 ? 8 : n);
  rawHead = (rawHead + 1) % RAW_MAX;
  if (rawCount < RAW_MAX) rawCount++;
}

void pollAlerts() {
  uint32_t a;
  while (twai_read_alerts(&a, 0) == ESP_OK) {
    if (a & TWAI_ALERT_TX_SUCCESS) txDone++;
    if (a & TWAI_ALERT_TX_FAILED)  txFailed++;
    if (a & TWAI_ALERT_BUS_ERROR)  busErrs++;
    if (a & TWAI_ALERT_RX_QUEUE_FULL) rxMissed++;
    if (a & TWAI_ALERT_BUS_OFF) twai_initiate_recovery();
    if (a & TWAI_ALERT_BUS_RECOVERED) twai_start();
    if (!a) break;
  }
  twai_status_info_t s;
  if (twai_get_status_info(&s) == ESP_OK) {
    tec = s.tx_error_counter; rec = s.rx_error_counter;
    strcpy(stateTxt, s.state == TWAI_STATE_RUNNING ? "running" : s.state == TWAI_STATE_BUS_OFF ? "BUS-OFF" :
                     s.state == TWAI_STATE_RECOVERING ? "recovering" : "stopped");
  }
}

bool sendFrame(uint32_t id, bool ext, uint8_t len, const uint8_t *b, uint8_t pad) {
  twai_message_t m = {};
  m.extd = ext; m.ss = 1; m.identifier = id; m.data_length_code = 8;
  m.data[0] = len;                                  // ISO-TP single frame
  for (int i = 0; i < 7; i++) m.data[1 + i] = i < len ? b[i] : pad;
  logRaw(id, ext, true, m.data, 8);
  return twai_transmit(&m, pdMS_TO_TICKS(20)) == ESP_OK;
}

bool isNewId(const twai_message_t &m) {
  if (m.extd) return true;                          // the bike broadcasts 11-bit only
  if (m.identifier > 0x7FF) return true;
  return !(seen11[m.identifier >> 3] & (1 << (m.identifier & 7)));
}

// Waits for a reply: any frame from a NEW id, or an OBD reply id. Returns true and fills m.
bool waitAny(twai_message_t &m, uint32_t timeoutMs) {
  uint32_t t0 = millis();
  while (millis() - t0 < timeoutMs) {
    pollAlerts();
    if (twai_receive(&m, pdMS_TO_TICKS(5)) != ESP_OK) continue;
    bool obdReply = (!m.extd && m.identifier >= 0x7E8 && m.identifier <= 0x7EF) ||
                    (m.extd && (m.identifier & 0xFFFFFF00UL) == 0x18DAF100UL);
    if (obdReply || isNewId(m)) { logRaw(m.identifier, m.extd, false, m.data, m.data_length_code); return true; }
  }
  return false;
}

int obdRequest(uint8_t pid, uint8_t *out, uint32_t timeoutMs) {
  uint8_t b[2] = {0x01, pid};
  sendFrame(obdId, obdExt, 2, b, obdPad);
  twai_message_t m;
  uint32_t t0 = millis();
  while (millis() - t0 < timeoutMs) {
    if (!waitAny(m, timeoutMs - (millis() - t0))) return -1;
    uint8_t len = m.data[0];
    if (len >= 2 && len <= 7 && m.data[1] == 0x41 && m.data[2] == pid) { memcpy(out, m.data + 3, len - 2); return len - 2; }
  }
  return -1;
}

bool startCan() {
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX, CAN_RX, TWAI_MODE_NORMAL);
  g.rx_queue_len = 128;
  g.tx_queue_len = 4;
  g.alerts_enabled = TWAI_ALERT_TX_SUCCESS | TWAI_ALERT_TX_FAILED | TWAI_ALERT_BUS_ERROR |
                     TWAI_ALERT_RX_QUEUE_FULL | TWAI_ALERT_BUS_OFF | TWAI_ALERT_BUS_RECOVERED;
  twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if (twai_driver_install(&g, &t, &f) != ESP_OK) return false;
  return twai_start() == ESP_OK;
}

// ----------------------------- the probe ------------------------------------
void probeStep() {
  static uint32_t t0 = millis();
  static int ti = 0, pi = 0, supBase = 0, liveIdx = 0;
  twai_message_t m;
  uint8_t d[8];

  if (reqScan && phase != PH_SCAN && phase != PH_BASE) { reqScan = false; phase = PH_SCAN; scanPos = 0x700; scanHitN = 0; }

  switch (phase) {
    case PH_BASE:                                     // 2 s passive: learn the bike's own IDs
      pollAlerts();
      while (twai_receive(&m, 0) == ESP_OK) {
        if (m.extd) anyExtSeen = true;
        else if (m.identifier <= 0x7FF) seen11[m.identifier >> 3] |= 1 << (m.identifier & 7);
      }
      if (millis() - t0 > 2000) { phase = PH_TESTS; ti = 0; pi = 0; snprintf(statusMsg, sizeof(statusMsg), "running tests..."); }
      delay(2);
      break;

    case PH_TESTS: {
      const TestDef &T = TESTS[ti];
      uint32_t fail0 = txFailed, done0 = txDone;
      sendFrame(T.id, T.ext, T.len, T.b, PADS[pi]);
      bool got = waitAny(m, 300);
      pollAlerts();
      const char *txs = txDone > done0 ? "sent" : txFailed > fail0 ? "TX FAILED (no ACK)" : "TX ?";
      if (got) {
        snprintf(testResult[ti][pi], 64, "%s | reply %s%lX: %02X %02X %02X %02X %02X %02X %02X %02X", txs,
                 m.extd ? "x" : "", (unsigned long)m.identifier, m.data[0], m.data[1], m.data[2], m.data[3],
                 m.data[4], m.data[5], m.data[6], m.data[7]);
        if (!obdFound && T.b[0] == 0x01 && m.data[1] == 0x41 && m.data[2] == 0x00) {   // OBD works this way
          obdFound = true; obdId = T.id; obdExt = T.ext; obdPad = PADS[pi]; replyId = m.identifier;
          for (int b = 0; b < 32; b++) if (m.data[3 + b / 8] & (0x80 >> (b % 8))) supported[1 + b] = true;
        }
      } else snprintf(testResult[ti][pi], 64, "%s | no reply", txs);
      if (++pi >= 3) { pi = 0; ti++; }
      if (ti >= NTESTS) {
        if (obdFound) { phase = PH_SUPPORT; supBase = 0x20; snprintf(statusMsg, sizeof(statusMsg), "OBD answers (%s%lX) - reading", obdExt ? "x" : "", (unsigned long)replyId); }
        else { phase = PH_DONE; snprintf(statusMsg, sizeof(statusMsg), "tests done - see results"); }
      }
      delay(40);
      break;
    }

    case PH_SUPPORT:
      if (supBase <= 0xE0 && supported[supBase]) {
        int n = obdRequest(supBase, d, 300);
        if (n >= 4) for (int b = 0; b < 32; b++) if (d[b / 8] & (0x80 >> (b % 8))) supported[supBase + 1 + b] = true;
        supBase += 0x20;
        break;
      }
      liveN = 0;
      for (int i = 0; i < NPIDS; i++) if (supported[PIDS[i].pid] && PIDS[i].pid != 0x01) liveList[liveN++] = PIDS[i].pid;
      if (supported[0x01]) liveList[liveN++] = 0x01;
      for (int p = 1; p < 0x60 && liveN < 64; p++) if (supported[p] && p % 0x20 != 0 && !pidInfo(p)) liveList[liveN++] = p;
      phase = liveN ? PH_LIVE : PH_DONE;
      snprintf(statusMsg, sizeof(statusMsg), "live: %d PIDs", liveN);
      break;

    case PH_LIVE: {
      uint8_t p = (liveIdx % 2 == 0 && supported[0x11]) ? 0x11 : liveList[(liveIdx / 2) % liveN];
      liveIdx++;
      int n = obdRequest(p, d, 120);
      if (n > 0) { LiveVal &L = live[p]; L.val = decodePid(p, d, n); L.at = millis(); L.count++; L.valid = true; }
      break;
    }

    case PH_SCAN: {                                   // physical address sweep 700-7FF
      while (scanPos <= 0x7FF) {
        int id = scanPos++;
        if (seen11[id >> 3] & (1 << (id & 7))) continue;              // never transmit on the bike's own IDs
        if (id >= 0x7E8 && id <= 0x7EF) continue;                      // those are reply IDs
        uint8_t b[2] = {0x10, 0x01};
        sendFrame(id, false, 2, b, 0x55);
        if (waitAny(m, 60) && scanHitN < 16)
          snprintf(scanHits[scanHitN++], 48, "req %X -> reply %lX: %02X %02X %02X %02X", id, (unsigned long)m.identifier,
                   m.data[0], m.data[1], m.data[2], m.data[3]);
        snprintf(statusMsg, sizeof(statusMsg), "scanning %X... hits %d", id, scanHitN);
        return;                                                        // one ID per loop: web stays responsive
      }
      phase = obdFound ? PH_LIVE : PH_DONE;
      snprintf(statusMsg, sizeof(statusMsg), "scan done: %d replies", scanHitN);
      break;
    }

    case PH_DONE:
      pollAlerts();
      while (twai_receive(&m, 0) == ESP_OK) {}
      delay(5);
      break;
  }
}

// ----------------------------- web -----------------------------------------
const char PAGE[] PROGMEM = R"HTML(<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>OBD probe v2</title>
<style>body{margin:0;background:#0b0d11;color:#eef2f6;font:14px system-ui;padding:10px}
.c{background:#14181e;border:1px solid #2a3038;border-radius:12px;padding:10px;margin-bottom:10px}
.l{color:#8b949e;font-size:12px}table{width:100%;border-collapse:collapse}td{padding:5px;border-bottom:1px solid #2a3038;vertical-align:top}
td.v{text-align:right;font-weight:700}.big{font-size:40px;font-weight:800}.ok{color:#3fcd5a}.bad{color:#f85149}
.bar{height:14px;background:#2a3038;border-radius:7px;overflow:hidden}.bar div{height:100%;background:#3fcd5a;width:0}
button,a.b{background:#21262d;color:#eef2f6;border:1px solid #30363d;border-radius:8px;padding:10px;font-size:14px;text-decoration:none;display:inline-block}
code{font-size:12px}</style></head><body>
<div class="c"><b>OBD probe v2</b><br><span id="st" class="l"></span></div>
<div class="c" id="txc"></div>
<div class="c"><b>Tests</b><table id="tt"></table></div>
<div class="c"><b>Address scan</b> <button onclick="fetch('/scan',{method:'POST'})">Scan addresses 700-7FF</button><div id="sc" class="l"></div></div>
<div class="c" id="livec" style="display:none"><div class="l">Throttle (PID 11)</div><div class="big" id="thr">--</div><div class="bar"><div id="tb"></div></div><table id="tv"></table></div>
<div class="c"><a class="b" href="/csv">Download raw log (CSV)</a></div>
<script>
const $=i=>document.getElementById(i);
function up(){fetch('/data').then(r=>r.json()).then(d=>{
$('st').textContent=d.status;
$('txc').innerHTML='CAN controller: <b>'+d.state+'</b><br>Frames delivered (ACKed): <b class="'+(d.txd?'ok':'bad')+'">'+d.txd+'</b> &nbsp; Failed (no ACK): <b class="'+(d.txf?'bad':'ok')+'">'+d.txf+'</b><br><span class="l">TX error counter '+d.tec+', RX error counter '+d.rec+', bus errors '+d.berr+', rx overflow '+d.miss+'</span>';
$('tt').innerHTML=d.tests.map(t=>'<tr><td>'+t.n+'</td><td><code>00: '+t.r[0]+'<br>55: '+t.r[1]+'<br>AA: '+t.r[2]+'</code></td></tr>').join('');
$('sc').innerHTML=d.scan.length?d.scan.join('<br>'):'no replies yet';
if(d.live.length){$('livec').style.display='block';const t=d.live.find(x=>x.pid==='11');
if(t){$('thr').textContent=t.val.toFixed(1)+' %';$('tb').style.width=Math.min(100,t.val)+'%'}
$('tv').innerHTML=d.live.map(x=>'<tr><td>'+x.pid+'</td><td>'+x.name+'</td><td class="v">'+(x.ok?x.val.toFixed(2)+' '+x.unit:'-')+'</td><td class="l">'+x.n+'</td></tr>').join('')}
}).catch(()=>$('st').textContent='connection lost')}
setInterval(up,400);up();
</script></body></html>)HTML";

String jsonEsc(const char *s) { String o; for (; *s; s++) { if (*s == '"' || *s == '\\') o += '\\'; o += *s; } return o; }

void handleData() {
  String j = "{\"status\":\"" + jsonEsc(statusMsg) + "\",\"state\":\"" + stateTxt + "\"";
  char b[200];
  snprintf(b, sizeof(b), ",\"txd\":%lu,\"txf\":%lu,\"tec\":%lu,\"rec\":%lu,\"berr\":%lu,\"miss\":%lu",
           (unsigned long)txDone, (unsigned long)txFailed, (unsigned long)tec, (unsigned long)rec,
           (unsigned long)busErrs, (unsigned long)rxMissed);
  j += b;
  j += ",\"tests\":[";
  for (int i = 0; i < NTESTS; i++) {
    if (i) j += ",";
    j += "{\"n\":\"" + jsonEsc(TESTS[i].what) + "\",\"r\":[";
    for (int p = 0; p < 3; p++) { if (p) j += ","; j += "\"" + jsonEsc(testResult[i][p][0] ? testResult[i][p] : "pending") + "\""; }
    j += "]}";
  }
  j += "],\"scan\":[";
  for (int i = 0; i < scanHitN; i++) { if (i) j += ","; j += "\"" + jsonEsc(scanHits[i]) + "\""; }
  j += "],\"live\":[";
  for (int i = 0; i < liveN && phase == PH_LIVE; i++) {
    uint8_t p = liveList[i];
    const PidInfo *pi = pidInfo(p);
    snprintf(b, sizeof(b), "%s{\"pid\":\"%02X\",\"name\":\"%s\",\"unit\":\"%s\",\"val\":%.3f,\"ok\":%d,\"n\":%lu}",
             i ? "," : "", p, pi ? pi->name : "unknown (raw)", pi ? pi->unit : "", live[p].val, live[p].valid ? 1 : 0,
             (unsigned long)live[p].count);
    j += b;
  }
  j += "]}";
  server.send(200, "application/json", j);
}

void handleCsv() {
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.sendHeader("Content-Disposition", "attachment; filename=obd_probe.csv");
  server.send(200, "text/csv", "");
  server.sendContent("t_ms,dir,id,ext,data\n");
  int start = (rawHead - rawCount + RAW_MAX) % RAW_MAX;
  String chunk;
  for (int i = 0; i < rawCount; i++) {
    RawRec &r = rawLog[(start + i) % RAW_MAX];
    char line[64];
    snprintf(line, sizeof(line), "%lu,%s,%lX,%u,%02X%02X%02X%02X%02X%02X%02X%02X\n", (unsigned long)r.t, r.dir ? "tx" : "rx",
             (unsigned long)r.id, r.ext, r.d[0], r.d[1], r.d[2], r.d[3], r.d[4], r.d[5], r.d[6], r.d[7]);
    chunk += line;
    if (chunk.length() > 1400) { server.sendContent(chunk); chunk = ""; }
  }
  if (chunk.length()) server.sendContent(chunk);
  server.sendContent("");
}

// ----------------------------- OLED ----------------------------------------
void drawOled() {
  if (!oledOk) return;
  oled.clearDisplay();
  oled.setTextSize(1); oled.setTextColor(SSD1306_WHITE);
  oled.setCursor(0, 0);  oled.print("OBD PROBE v2  ");  oled.print(stateTxt);
  oled.setCursor(0, 11); oled.print(statusMsg);
  oled.setCursor(0, 24); oled.printf("TX ok %lu  fail %lu", (unsigned long)txDone, (unsigned long)txFailed);
  oled.setCursor(0, 34); oled.printf("TEC %lu  REC %lu", (unsigned long)tec, (unsigned long)rec);
  if (phase == PH_LIVE && live[0x11].valid) { oled.setCursor(0, 46); oled.printf("Throttle %5.1f %%", live[0x11].val); }
  else if (scanHitN) { oled.setCursor(0, 46); oled.printf("scan hits %d", scanHitN); }
  oled.display();
}

// ----------------------------- setup / loop ---------------------------------
void setup() {
  setCpuFrequencyMhz(80);
  Serial.begin(115200);
  Wire1.begin(I2C1_SDA, I2C1_SCL);
  oledOk = oled.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  if (oledOk) { oled.clearDisplay(); oled.setTextColor(SSD1306_WHITE); oled.setCursor(0, 0); oled.print("OBD probe v2"); oled.display(); }
  rawLog = (RawRec *)ps_malloc(sizeof(RawRec) * RAW_MAX);
  if (!rawLog) rawLog = (RawRec *)malloc(sizeof(RawRec) * RAW_MAX);
  memset(seen11, 0, sizeof(seen11));
  memset(testResult, 0, sizeof(testResult));

  delay(2500);
  WiFi.mode(WIFI_AP);
  WiFi.softAP("TelemetryOBD", "kjtelemetry");
  WiFi.setTxPower(WIFI_POWER_5dBm);
  server.on("/", []() { server.send_P(200, "text/html", PAGE); });
  server.on("/data", handleData);
  server.on("/csv", handleCsv);
  server.on("/scan", HTTP_POST, []() { reqScan = true; server.send(200, "text/plain", "ok"); });
  server.begin();

  if (!startCan()) snprintf(statusMsg, sizeof(statusMsg), "CAN driver failed to start");
}

void loop() {
  static uint32_t lastDraw = 0;
  server.handleClient();
  probeStep();
  if (millis() - lastDraw > 200) { lastDraw = millis(); drawOled(); }
}
