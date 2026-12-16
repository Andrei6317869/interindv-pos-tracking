/*
  WATCH, CONNECTIVITY version (participant id 9) - for the live demo with beacon_b0_conn.ino and two conn_board.ino boards
  Sketch folder must also contain demo_cast.h (the watch's skills and neighbour mask come from it).
  New compared with watch_demo.ino:
    - the profile carries the ids the watch hears in the background (neighbour mask) in 'members' + 'size'
    - requests flagged F_TEST (the counted trials of the crowd board, which scripts participant 9 itself) are IGNORED, so the same
      watch can sit on the table during the counted test and does not answer there
    - the report 'arg' bits are decoded: bits 0-1 members 8-9, bit 2 = group linked, bit 3 = leader chosen by links
    - the result shows 'most links' next to the leader and whether the group is linked
  --- earlier header of watch_demo.ino ---
  WATCH DEMO (participant id 9) - for the live demo with beacon_b0_demo.ino and two demo_board.ino boards
  Project I (247-519-VA) | Waveshare ESP32-S3-Touch-AMOLED-2.06
  Same radio protocol and the same consent gate as watch_participant.ino. What is new, for the stage:
    - it reads the 10-participant report of beacon_b0_poc / beacon_b0_demo (members in 'members' + 'arg', ids 1..10)
    - the task letters are shown as chips, filled when this watch holds the skill
    - the result shows the whole group as chips (leader ringed), in the GROUP COLOUR of the task
      (colour = palette[request mask % 6]; the demo task A,C,E gives teal), or a grey screen if the watch is not in the group
  Input: touch (left half = REJECT, right half = ACCEPT, lower part of the screen). If touch is not found: BOOT button,
         short press = ACCEPT, hold about 1 s = REJECT.
  The consent rule is unchanged: nothing is sent before ACCEPT. Counters and the log go to Serial (115200).
  Library: GFX Library for Arduino (Arduino_GFX) v1.6.0, IDE settings as for the other watch sketches.
*/

#include <Arduino_GFX_Library.h>
#include "demo_cast.h"
#include <Wire.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

#define LCD_CS 12
#define LCD_SCLK 11
#define LCD_SDIO0 4
#define LCD_SDIO1 5
#define LCD_SDIO2 6
#define LCD_SDIO3 7
#define LCD_RESET 8
#define LCD_W 410
#define LCD_H 502
#define TOUCH_SDA 15
#define TOUCH_SCL 14
#define TOUCH_RST 9
#define TOUCH_ADDR 0x38
#define BOOT_BTN 0
#define BTN_ZONE_Y 280

Arduino_DataBus *bus = new Arduino_ESP32QSPI(LCD_CS, LCD_SCLK, LCD_SDIO0, LCD_SDIO1, LCD_SDIO2, LCD_SDIO3);
Arduino_CO5300 *gfx = new Arduino_CO5300(bus, LCD_RESET, 0, LCD_W, LCD_H, 22, 0, 0, 0);

#define MAGIC 0xC7
#define T_GO   1
#define T_REQ  2
#define T_PROF 3
#define T_REP  4
#define ID_W 9
#define NONE 255
#define CONSENT_MS 7000UL
#define REPORT_WAIT_MS 14000UL
#define RUN_SPAN_MS 30000UL
#define RESULT_AUTO_MS 30000UL

#define MY_SKILLS DEMO_WATCH_SKILLS      // watch profile {A,C} (demo_cast.h)
#define MY_NBR DEMO_WATCH_NBR            // ids the watch hears in the background (demo_cast.h)
#define F_CONN 0x01
#define F_TEST 0x02

const uint16_t BLK = 0x0000, WHT = 0xFFFF;

struct __attribute__((packed)) Msg {
  uint8_t magic;
  uint8_t type;
  uint8_t run;
  uint8_t id;
  uint8_t arg;       // REQ: request mask. PROF: skills mask
  uint8_t size;      // REP
  uint8_t leader;    // REP: leader id 1..10, or 255 = none
  uint8_t members;   // REP: bits 0..7 = ids 1..8 (bits 8, 9 = ids 9, 10 are in arg)
};
struct RxItem { Msg m; uint8_t src[6]; };
#define QN 8
RxItem rxq[QN];
volatile uint8_t qHead = 0, qTail = 0;
RxItem cur;
static const uint8_t BCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
volatile uint32_t sendFail = 0, rxDrop = 0;

void maskStr(uint8_t m, char *out) {   // out >= 24 chars
  int n = 0;
  out[n++] = '{';
  bool first = true;
  for (int i = 0; i < 8; i++) {
    if (m & (1 << i)) {
      if (!first) out[n++] = ',';
      out[n++] = 'A' + i;
      first = false;
    }
  }
  out[n++] = '}';
  out[n] = 0;
}

// Plain ints, not enums (Arduino auto-prototypes)
#define O_FILTERED 0
#define O_ACCEPTED 1
#define O_REJECTED 2
#define O_TIMEOUT  3

#define ST_IDLE 0
#define ST_ASK 1
#define ST_WAITREP 2
#define ST_RESULT 3

// ======================= radio =======================
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 3, 0)
void onSent(const wifi_tx_info_t *info, esp_now_send_status_t status) {
#else
void onSent(const uint8_t *mac, esp_now_send_status_t status) {
#endif
  if (status != ESP_NOW_SEND_SUCCESS) sendFail++;
}

#if ESP_ARDUINO_VERSION_MAJOR >= 3
void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  const uint8_t *src = info->src_addr;
#else
void onRecv(const uint8_t *mac, const uint8_t *data, int len) {
  const uint8_t *src = mac;
#endif
  if (len != (int)sizeof(Msg)) return;
  uint8_t next = (uint8_t)((qHead + 1) % QN);
  if (next == qTail) { rxDrop++; return; }
  memcpy(&rxq[qHead].m, data, sizeof(Msg));
  memcpy(rxq[qHead].src, src, 6);
  qHead = next;
}

bool popRx() {
  if (qTail == qHead) return false;
  cur = rxq[qTail];
  qTail = (uint8_t)((qTail + 1) % QN);
  return cur.m.magic == MAGIC;
}

void ensurePeer(const uint8_t *mac) {
  if (esp_now_is_peer_exist(mac)) return;
  esp_now_peer_info_t p = {};
  memcpy(p.peer_addr, mac, 6);
  p.channel = 0;
  p.encrypt = false;
  p.ifidx = WIFI_IF_STA;
  esp_now_add_peer(&p);
}

void sendMsg(const uint8_t *to, uint8_t type, uint8_t run, uint8_t id, uint8_t arg, uint16_t nbr = 0) {
  Msg m;
  m.magic = MAGIC; m.type = type; m.run = run; m.id = id; m.arg = arg;
  m.size = (uint8_t)((nbr >> 8) & 0x03); m.leader = 0; m.members = (uint8_t)(nbr & 0xFF);     // profile: neighbour mask in size + members
  if (esp_now_send(to, (uint8_t *)&m, sizeof(m)) != ESP_OK) sendFail++;
}

// ======================= state =======================
int st = ST_IDLE;
uint8_t curRun = 0, lastRun = 0;
uint32_t lastReqAt = 0;
uint8_t reqMask = 0;
uint8_t reqSrc[6];
bool repGot = false;
uint8_t repSize = 0, repLeader = NONE;
uint16_t repMembers = 0;
uint8_t repLinked = 0, repByLinks = 0;
uint32_t askStart = 0, decideAt = 0, waitStart = 0, resultAt = 0;
int askLastSec = -1;
bool consented = false, sentProfile = false;
int outcome = O_TIMEOUT;
uint32_t nReq = 0, nFilt = 0, nAcc = 0, nRej = 0, nTmo = 0, txProfile = 0, blocked = 0, violations = 0;
char lastNote[48] = "";
bool touchOk = false, espOk = false;
uint32_t btnDownAt = 0;
uint32_t lastLog = 0;

// ======================= consent gate =======================
bool shareProfileGate(uint8_t run) {
  if (!consented) {
    blocked++;
    Serial.println("  gate: BLOCKED (no consent)");
    return false;
  }
  if (millis() < decideAt) {
    violations++;
    Serial.println("  !! VIOLATION: sent before decision");
  }
  ensurePeer(reqSrc);
  sendMsg(reqSrc, T_PROF, run, ID_W, MY_SKILLS, (uint16_t)MY_NBR);
  txProfile++;
  char m[24];
  maskStr(MY_SKILLS, m);
  Serial.printf("  TX PROFILE (unicast to the beacon) id=%d skills=%s hears 0x%03X\n", ID_W, m, (unsigned)MY_NBR);
  return true;
}

// ======================= input =======================
#define IN_NONE 0
#define IN_ACCEPT 1
#define IN_REJECT 2

bool readTouch(int &x, int &y) {
  Wire.beginTransmission(TOUCH_ADDR);
  Wire.write(0x02);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(TOUCH_ADDR, 5) != 5) return false;
  uint8_t n = Wire.read() & 0x0F;
  uint8_t xh = Wire.read(), xl = Wire.read(), yh = Wire.read(), yl = Wire.read();
  if (n == 0) return false;
  x = ((xh & 0x0F) << 8) | xl;
  y = ((yh & 0x0F) << 8) | yl;
  return true;
}

int pollInput() {
  if (touchOk) {
    int x, y;
    if (readTouch(x, y) && y >= BTN_ZONE_Y) return (x >= LCD_W / 2) ? IN_ACCEPT : IN_REJECT;
    return IN_NONE;
  }
  bool down = (digitalRead(BOOT_BTN) == LOW);
  if (down && btnDownAt == 0) btnDownAt = millis();
  if (!down && btnDownAt != 0) {
    uint32_t d = millis() - btnDownAt;
    btnDownAt = 0;
    if (d >= 40) return (d >= 1000) ? IN_REJECT : IN_ACCEPT;
  }
  return IN_NONE;
}

bool anyTap() {
  int x, y;
  if (touchOk) return readTouch(x, y);
  bool down = (digitalRead(BOOT_BTN) == LOW);
  if (down && btnDownAt == 0) btnDownAt = millis();
  if (!down && btnDownAt != 0) {
    uint32_t d = millis() - btnDownAt;
    btnDownAt = 0;
    return d >= 40;
  }
  return false;
}

void waitRelease() {
  uint32_t quiet = millis(), giveUp = millis() + 2000;
  while (millis() < giveUp) {
    int x, y;
    bool t = touchOk ? readTouch(x, y) : (digitalRead(BOOT_BTN) == LOW);
    if (t) quiet = millis();
    if (millis() - quiet >= 200) break;
    delay(10);
  }
  btnDownAt = 0;
}

// ======================= screens (text kept clear of the rounded corners) =======================
void txtc(int x, int y, uint8_t size, const char *s, bool inverse) {
  gfx->setTextSize(size);
  gfx->setTextColor(inverse ? BLK : WHT, inverse ? WHT : BLK);
  gfx->setCursor(x, y);
  gfx->print(s);
}
void txt(int x, int y, uint8_t size, const char *s) { txtc(x, y, size, s, false); }

const char *leaderName(uint8_t id) {
  static char nm[4];
  if (id == ID_W) return "W";
  if (id >= 1 && id <= 10) { snprintf(nm, sizeof nm, "%u", (unsigned)id); return nm; }
  return "-";
}

uint16_t rgb(uint8_t r, uint8_t g, uint8_t b) { return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3)); }
uint16_t groupColour(uint8_t req) {
  switch (req % 6) {
    case 0: return rgb(255, 176, 0);     // amber
    case 1: return rgb(255, 90, 170);    // pink
    case 2: return rgb(70, 200, 100);    // green
    case 3: return rgb(40, 200, 215);    // teal   (the demo task A,C,E = 0x15 = 21, 21 % 6 = 3)
    case 4: return rgb(160, 120, 255);   // violet
    default: return rgb(255, 120, 50);   // orange
  }
}
const uint16_t GREY = 0x7BEF, DARK = 0x2104;

void txtfg(int x, int y, uint8_t size, const char *s, uint16_t fg, uint16_t bg) {
  gfx->setTextSize(size);
  gfx->setTextColor(fg, bg);
  gfx->setCursor(x, y);
  gfx->print(s);
}

// a round chip with a short label inside; ring = extra outline (the leader)
void chip(int cx, int cy, int r, const char *label, uint16_t fill, uint16_t fg, bool ring, uint16_t ringCol) {
  if (ring) gfx->fillCircle(cx, cy, r + 6, ringCol);
  gfx->fillCircle(cx, cy, r, fill);
  int n = (int)strlen(label);
  uint8_t sz = (n > 1) ? 2 : 3;
  int w = n * 6 * sz, h = 8 * sz;
  txtfg(cx - w / 2, cy - h / 2, sz, label, fg, fill);
}

void screenIdle() {
  gfx->fillScreen(BLK);
  char b[48], m[24];
  txt(60, 60, 4, "WATCH W");
  maskStr(MY_SKILLS, m);
  snprintf(b, sizeof b, "my skills %s", m);
  txt(50, 125, 2, b);
  txt(50, 200, 3, "Waiting for");
  txt(50, 240, 3, "a task...");
  if (lastNote[0]) txt(50, 340, 2, lastNote);
}

void screenRequest(uint8_t req) {
  gfx->fillScreen(BLK);
  uint16_t col = groupColour(req);
  gfx->fillRoundRect(60, 28, 290, 8, 4, col);
  txt(50, 55, 3, "TASK REQUEST");
  txt(50, 100, 2, "the task needs:");
  int n = 0;
  for (int i = 0; i < 8; i++) if (req & (1 << i)) n++;
  int k = 0;
  int rr = (n > 5) ? 21 : 28, gap = (n > 5) ? 52 : 70;   // smaller chips when many skills are requested
  for (int i = 0; i < 8; i++) {
    if (!(req & (1 << i))) continue;
    int cx = 205 + (int)((k - (n - 1) / 2.0f) * gap);
    char l[2] = {(char)('A' + i), 0};
    bool mineSk = (MY_SKILLS & (1 << i)) != 0;
    if (mineSk) chip(cx, 165, rr, l, col, BLK, false, 0);
    else { gfx->fillCircle(cx, 165, rr, GREY); gfx->fillCircle(cx, 165, rr - 3, BLK); txtfg(cx - 9, 165 - 12, 3, l, GREY, BLK); }
    k++;
  }
  txt(50, 215, 2, "filled = you have it");
  if (touchOk) {
    gfx->drawRect(30, 300, 170, 140, WHT);
    gfx->drawRect(31, 301, 168, 138, WHT);
    txt(45, 355, 3, "REJECT");
    gfx->fillRect(210, 300, 170, 140, col);
    txtfg(220, 355, 3, "ACCEPT", BLK, col);
  } else {
    txt(30, 330, 2, "BOOT button:");
    txt(30, 360, 2, "short press = ACCEPT");
    txt(30, 390, 2, "hold about 1 s = REJECT");
  }
}

void drawCountdown(int secs) {
  gfx->fillRect(30, 245, 340, 40, BLK);
  char b[24];
  snprintf(b, sizeof b, "Share your profile? %d s", secs);
  txt(40, 255, 2, b);
}

void screenWaiting() {
  gfx->fillScreen(BLK);
  txt(50, 110, 3, outcome == O_ACCEPTED ? "You accepted." : (outcome == O_REJECTED ? "You rejected." : "No answer."));
  txt(50, 160, 2, sentProfile ? "profile SENT" : "profile NOT sent");
  txt(50, 240, 3, "waiting for the");
  txt(50, 280, 3, "beacon report...");
}

void screenResult() {
  gfx->fillScreen(BLK);
  if (!repGot) {
    txt(50, 130, 3, "no report");
    txt(50, 170, 3, "received");
    txt(50, 420, 2, "tap to continue");
    return;
  }
  bool inGroup = (repMembers & (1u << (ID_W - 1))) != 0;
  uint16_t col = inGroup ? groupColour(reqMask) : GREY;
  gfx->fillRoundRect(40, 30, 330, 64, 18, col);
  txtfg(70, 52, 3, inGroup ? "GROUP FORMED" : "NOT IN THE GROUP", BLK, col);
  int k = 0;
  for (int id = 1; id <= 10; id++) {
    if (!(repMembers & (1u << (id - 1)))) continue;
    int cx = 70 + 68 * (k % 5), cy = 160 + 82 * (k / 5);
    char l[4];
    snprintf(l, sizeof l, "%s", id == ID_W ? "W" : leaderName((uint8_t)id));
    bool lead = (id == repLeader);
    chip(cx, cy, 26, l, lead ? col : DARK, lead ? BLK : WHT, lead, WHT);
    k++;
  }
  if (k == 0) txt(50, 150, 3, "nobody joined");
  char b[40];
  snprintf(b, sizeof b, "Group of %u", (unsigned)repSize);
  txt(50, 300, 3, b);
  snprintf(b, sizeof b, "Leader: %s", repLeader == NONE ? "none" : leaderName(repLeader));
  txt(50, 330, 3, b);
  if (repByLinks && repLeader != NONE) txt(50, 362, 2, "chosen by most links");
  snprintf(b, sizeof b, "Linked: %s", repSize ? (repLinked ? "yes" : "NO, not all hear each other") : "-");
  txt(50, 386, 2, b);
  if (repLeader == ID_W) txtfg(50, 410, 2, "YOU ARE THE LEADER", col, BLK);
  else if (inGroup) txtfg(50, 410, 2, "You are in the group", col, BLK);
  txt(50, 440, 2, "tap to continue");
}

// ======================= logic =======================
void enterIdle() {
  st = ST_IDLE;
  screenIdle();
}

void decide(int o) {
  outcome = o;
  decideAt = millis();
  if (o == O_ACCEPTED) { consented = true; nAcc++; }
  else if (o == O_REJECTED) nRej++;
  else nTmo++;
  sentProfile = shareProfileGate(curRun);
  Serial.printf("  decision: %s, profile sent=%d\n", o == O_ACCEPTED ? "ACCEPT" : (o == O_REJECTED ? "REJECT" : "TIMEOUT"), sentProfile);
  waitStart = millis();
  if (repGot) {
    st = ST_RESULT;
    resultAt = millis();
    screenResult();
  } else {
    st = ST_WAITREP;
    screenWaiting();
  }
}

void onRequest() {
  if (cur.m.size & F_TEST) return;           // scripted trial of the crowd board: not for the watch
  uint8_t run = cur.m.run;
  if (run == lastRun && lastReqAt != 0 && (millis() - lastReqAt) < RUN_SPAN_MS) return;   // copy of a request already handled
  lastRun = run;
  lastReqAt = millis();
  curRun = run;
  reqMask = cur.m.arg;
  memcpy(reqSrc, cur.src, 6);
  repGot = false; repSize = 0; repLeader = NONE; repMembers = 0;
  nReq++;
  char m[24];
  maskStr(reqMask, m);
  if ((MY_SKILLS & reqMask) == 0) {
    nFilt++;
    snprintf(lastNote, sizeof lastNote, "last: %s, not for you", m);
    Serial.printf("REQ run %u needs %s: not relevant, no alert, nothing sent\n", (unsigned)run, m);
    enterIdle();
    return;
  }
  Serial.printf("REQ run %u needs %s: NOTIFY (accept/reject on the watch)\n", (unsigned)run, m);
  consented = false;
  sentProfile = false;
  st = ST_ASK;
  askStart = millis();
  askLastSec = -1;
  waitRelease();
  screenRequest(reqMask);
}

void onReport() {
  if (cur.m.arg & 0x20) return;               // report of a scripted test trial
  if (cur.m.run != curRun || repGot || curRun == 0) return;
  repGot = true;
  repSize = cur.m.size;
  repLeader = cur.m.leader;
  repMembers = (uint16_t)(cur.m.members | ((uint16_t)(cur.m.arg & 0x03) << 8));
  repLinked = (cur.m.arg >> 2) & 1; repByLinks = (cur.m.arg >> 3) & 1;
  Serial.printf("REPORT run %u: size %u, leader %s%s, members 0x%03X, linked %s\n", (unsigned)curRun, (unsigned)repSize,
                leaderName(repLeader), repByLinks ? " (most links)" : "", (unsigned)repMembers, repLinked ? "yes" : "no");
  if (st == ST_WAITREP) {
    st = ST_RESULT;
    resultAt = millis();
    screenResult();
  }
}

void setup() {
  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);
  pinMode(BOOT_BTN, INPUT_PULLUP);
  pinMode(TOUCH_RST, OUTPUT);
  digitalWrite(TOUCH_RST, LOW);
  delay(20);
  digitalWrite(TOUCH_RST, HIGH);
  delay(100);
  Wire.begin(TOUCH_SDA, TOUCH_SCL);
  Wire.setClock(400000);
  bool gfxOk = gfx->begin();
  gfx->setBrightness(255);
  Wire.beginTransmission(TOUCH_ADDR);
  touchOk = (Wire.endTransmission() == 0);

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  espOk = (esp_now_init() == ESP_OK) &&
          (esp_now_register_send_cb(onSent) == ESP_OK) &&
          (esp_now_register_recv_cb(onRecv) == ESP_OK);
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, BCAST, 6);
  peer.channel = 0;
  peer.encrypt = false;
  peer.ifidx = WIFI_IF_STA;
  espOk = espOk && (esp_now_add_peer(&peer) == ESP_OK);
  Serial.printf("\n===== WATCH PARTICIPANT: display %s, touch %s, ESP-NOW %s =====\n",
                gfxOk ? "OK" : "FAILED", touchOk ? "OK" : "none (BOOT button)", espOk ? "OK" : "FAILED");

  if (!espOk) {
    gfx->fillScreen(BLK);
    txt(40, 120, 3, "ESP-NOW FAILED");
    txt(40, 180, 2, "restart the watch");
    return;
  }
  enterIdle();
}

void loop() {
  if (!espOk) { delay(1000); return; }

  while (popRx()) {
    if (cur.m.type == T_REQ) onRequest();
    else if (cur.m.type == T_REP) onReport();
  }

  if (st == ST_ASK) {
    uint32_t el = millis() - askStart;
    int sec = (el >= CONSENT_MS) ? 0 : (int)((CONSENT_MS - el + 999) / 1000);
    if (sec != askLastSec) { askLastSec = sec; drawCountdown(sec); }
    int in = pollInput();
    if (in == IN_ACCEPT) decide(O_ACCEPTED);
    else if (in == IN_REJECT) decide(O_REJECTED);
    else if (el >= CONSENT_MS) decide(O_TIMEOUT);
  } else if (st == ST_WAITREP) {
    if (millis() - waitStart >= REPORT_WAIT_MS) {
      Serial.println("  !! no report arrived");
      st = ST_RESULT;
      resultAt = millis();
      screenResult();
    }
  } else if (st == ST_RESULT) {
    if ((anyTap() && millis() - resultAt > 500) || millis() - resultAt > RESULT_AUTO_MS) {
      waitRelease();
      enterIdle();
    }
  }

  if (millis() - lastLog >= 10000) {
    lastLog = millis();
    Serial.printf("watch alive | req %lu filt %lu acc %lu rej %lu tmo %lu sent %lu blocked %lu viol %lu | send fails %lu rx dropped %lu\n",
                  (unsigned long)nReq, (unsigned long)nFilt, (unsigned long)nAcc, (unsigned long)nRej, (unsigned long)nTmo,
                  (unsigned long)txProfile, (unsigned long)blocked, (unsigned long)violations,
                  (unsigned long)sendFail, (unsigned long)rxDrop);
  }
  delay(5);
}
