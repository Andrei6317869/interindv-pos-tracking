/*
  BEACON B0, CONNECTIVITY version (Gate 2 extension of beacon_b0_poc.ino) - ONE sketch for the counted test AND the live demo
  What is new compared with beacon_b0_poc.ino (everything else is the same code):
    - a profile carries the sender's NEIGHBOUR MASK (the ids it hears in the background): 'members' = bits 0..7, 'size' = bits 8..9
    - the request/GO flag byte (in 'size'): F_CONN = decide the leader by most links and check the links, F_TEST = scripted crowd-board trial
    - with F_CONN the beacon builds the link graph from the profiles, picks the leader with the MOST LINKS (tie = lowest id),
      checks that the group is CONNECTED and does one untrained message-passing step (REACH); see conn_logic.h
    - without F_CONN it behaves exactly like beacon_b0_poc.ino (skills leader), so the REQSU-08 trials can still be repeated
    - the dial sends with F_CONN, so the live demo always uses the connectivity rule
    - the report carries 'arg' bits: 0-1 = members bits 8-9, 2 = connected, 3 = connectivity rule used, 4 = leader reaches every skill in one step, 5 = this was a scripted test trial
  Sketch folder must also contain: group_logic.h and conn_logic.h.

  BEACON B0, PoC version (10 participants) with coordinator interface (OLED + rotary encoder)
  Project I (247-519-VA)  |  Board: ELEGOO ESP32 (classic ESP-WROOM-32), Arduino IDE, esp32 core 3.3.x
  Radio protocol: the same as test4_5_11_board.ino, so the watch and the stand-in boards need no change in how they talk.

  WIRING (3.3 V only), as in beacon_bringup_display_encoder.ino
    OLED   SDA -> GPIO 21   SCL -> GPIO 22
    KY-040 CLK -> GPIO 25   DT  -> GPIO 26   SW -> GPIO 27

  HOW THE COORDINATOR USES IT
    SELECT screen: letters A..G are the skills of the task.
        turn the dial      move the cursor (the bar under a letter)
        short click        select / unselect the letter under the cursor (selected = bold outline; it is remembered)
        hold the button    send the request for the selected skills (at least one must be selected)
    SENDING screen: an animated tower shows the beacon is transmitting; it lists the participants that have accepted
        so far and counts down the collection time.
    RESULT screen: group size, leader, members, and whether the group covers every skill of the task.
        short click = back to SELECT (the selection is kept)       hold = send the same request again

  WHAT THE BEACON DOES (unchanged from test4_5_11_board.ino)
    Broadcasts the request 3 times, collects the profiles that come back for 9.5 s (a participant sends its profile only
    after it accepts), then forms the group from those who answered and broadcasts the report 3 times.
    GROUP  = the participants whose profile arrived.
    LEADER = the member covering the most requested skills; a tie goes to the lowest id.
    COVERS = the skills of all members together include every requested skill (REQSU-08); otherwise the missing ones are shown.
  The beacon still accepts a GO from the watch's test sketch (test4_5_11_watch.ino), so L-12 can be repeated on this hardware.

  POC VERSION (Gate 2): up to 10 participants, ids 1..10 (played by the crowd board, crowd_board.ino). The group rule is in
  group_logic.h and is the same code the simulator is checked against (conformance test). A report carries the members as a
  10-bit mask: low 8 bits in 'members', bits 8-9 in 'arg'. The watch (id 9) can still answer as participant 9.

  BOARD SETTINGS (Tools menu): Board "ESP32 Dev Module", Flash Size 4MB, PSRAM Disabled,
    Partition Scheme "Huge APP (3MB No OTA/1MB SPIFFS)". Library: U8g2 by oliver. Serial Monitor 115200 (log only).
  If the picture is shifted or garbled, the display chip is an SH1106: use the SH1106 constructor below.
*/

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <Wire.h>
#include <U8g2lib.h>
#include "group_logic.h"   // the shared group rule (keep this file in the sketch folder)
#include "conn_logic.h"    // connectivity layer on top of it: links, leader by links, connected, reach

#define PIN_SDA 21
#define PIN_SCL 22
#define ENC_CLK 25
#define ENC_DT  26
#define ENC_SW  27
#define STEPS_PER_CLICK 4
#define LONG_PRESS_MS 800UL

#ifndef LED_PIN
#define LED_PIN 2
#endif

#define NSKILL 7                    // skills A..G = bits 0..6

#define MAGIC 0xC7
#define T_GO   1                    // watch test sketch -> beacon (optional)
#define T_REQ  2                    // beacon -> all (broadcast)
#define T_PROF 3                    // participant -> beacon (unicast), only after ACCEPT
#define T_REP  4                    // beacon -> all (broadcast): the group report
#define ID_W 9
#define NP 10                       // participant slots
#define NONE 255
#define COLLECT_MS 9500UL
#define COPY_GAP_MS 150UL
#define RUN_SPAN_MS 30000UL
#define FIRST_RUN 11                // runs 1..10 are used by the scripted L-12 test

struct __attribute__((packed)) Msg {
  uint8_t magic;
  uint8_t type;
  uint8_t run;
  uint8_t id;
  uint8_t arg;       // GO/REQ: request mask. PROF: skills mask
  uint8_t size;      // REP: group size
  uint8_t leader;    // REP: leader id (9, 1, 2) or 255 = none
  uint8_t members;   // REP: bit0 = R1, bit1 = R2, bit2 = watch
};

struct RxItem { Msg m; uint8_t src[6]; };
#define QN 8
RxItem rxq[QN];
volatile uint8_t qHead = 0, qTail = 0;
RxItem cur;

static const uint8_t BCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
volatile uint32_t sendFail = 0, rxDrop = 0;
int failures = 0;
uint32_t lastLog = 0;
uint8_t myMac[6];

// 0.96 in module, SSD1306:
U8G2_SSD1306_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);
// 1.3 in SH1106 module: use this line instead
// U8G2_SH1106_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);

// ---------------- encoder ----------------
volatile int32_t rawSteps = 0;
volatile uint8_t encState = 0;
static const int8_t ENC_TABLE[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};

void IRAM_ATTR onEncoder() {
  uint8_t a = digitalRead(ENC_CLK);
  uint8_t b = digitalRead(ENC_DT);
  encState = ((encState << 2) | (a << 1) | b) & 0x0F;
  rawSteps += ENC_TABLE[encState];
}

// ---------------- beacon state ----------------
bool active = false;
uint8_t sessRun = 0, sessReq = 0;
uint32_t sessStart = 0;
int reqLeft = 0;
uint32_t reqNextAt = 0;
uint16_t gotMask = 0;
uint8_t gotSkills[NP];
uint16_t gotNbr[NP];                 // neighbour mask of each profile (bit id-1)
uint8_t sessFlags = 0;               // F_CONN / F_TEST of this session
uint8_t repConn = 0, repReach = 0, repLeaderLinks = 0, repReachMask = 0;
bool reported = false;
int repLeft = 0;
uint32_t repNextAt = 0;
uint8_t repSize = 0, repLeader = NONE;
uint16_t repMembers = 0;
uint8_t repUnion = 0;
uint8_t nextRun = FIRST_RUN;

// ---------------- interface state ----------------
enum UiState { UI_SELECT, UI_BUSY, UI_RESULT };
UiState ui = UI_SELECT;
int cursorPos = 0;
uint8_t selMask = 0;
int32_t lastClicks = 0;
bool btnRaw = false, btnStable = false, longFired = false;
uint32_t btnChangedAt = 0, pressStart = 0, lastDraw = 0;

int popc8(uint8_t v) { return gl_popc(v); }
int slotOf(int id) { return (id >= 1 && id <= NP) ? id - 1 : -1; }
int idOfSlot(int s) { return s + 1; }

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

void sendMsg(const uint8_t *to, uint8_t type, uint8_t run, uint8_t id, uint8_t arg, uint8_t size, uint8_t leader, uint8_t members) {
  Msg m;
  m.magic = MAGIC; m.type = type; m.run = run; m.id = id; m.arg = arg;
  m.size = size; m.leader = leader; m.members = members;
  if (esp_now_send(to, (uint8_t *)&m, sizeof(m)) != ESP_OK) sendFail++;
}

void step(const char *name, bool ok) {
  Serial.printf("[%s] %s\n", ok ? "PASS" : "FAIL", name);
  if (!ok) failures++;
}

// writes e.g. "A C" (letters separated by spaces); out needs >= 2*NSKILL+1 chars
void lettersStr(uint8_t m, char *out) {
  int n = 0;
  for (int i = 0; i < NSKILL; i++) {
    if (m & (1 << i)) {
      if (n) out[n++] = ' ';
      out[n++] = (char)('A' + i);
    }
  }
  if (n == 0) { out[n++] = '-'; }
  out[n] = 0;
}

// ======================= beacon =======================
void startSession(uint8_t run, uint8_t req, uint8_t flags) {
  active = true;
  sessFlags = flags;
  reported = false;
  sessRun = run;
  sessReq = req;
  sessStart = millis();
  gotMask = 0;
  for (int i = 0; i < NP; i++) { gotSkills[i] = 0; gotNbr[i] = 0; }
  reqLeft = 3;
  reqNextAt = millis();
  repLeft = 0;
  ui = UI_BUSY;
  char b[20];
  lettersStr(req, b);
  Serial.printf("GO run %u  request needs: %s  flags 0x%02X (%s%s)\n", (unsigned)run, b, (unsigned)flags,
                (flags & F_CONN) ? "connectivity rule" : "skills rule", (flags & F_TEST) ? ", scripted test" : "");
}

void finishSession() {
  bool covers;
  if (sessFlags & F_CONN) {
    ConnOut c = cn_form(sessReq, gotSkills, gotMask, gotNbr);       // skills group + links, leader by links, connected, reach
    repSize = c.g.size; repLeader = c.leader; repMembers = c.g.members; repUnion = c.g.unionMask;
    repConn = c.connected; repReach = c.reachAll; repLeaderLinks = c.leaderLinks; repReachMask = c.reachMask;
    covers = c.g.covers;
  } else {
    GroupOut g = gl_form(sessReq, gotSkills, gotMask);              // the shared rule (as in beacon_b0_poc.ino)
    repSize = g.size; repLeader = g.leader; repMembers = g.members; repUnion = g.unionMask;
    repConn = 0; repReach = 0; repLeaderLinks = 0; repReachMask = 0;
    covers = g.covers;
  }
  reported = true;
  repLeft = 3;
  repNextAt = millis();
  Serial.printf("REPORT run %u: size %u, leader %d (%u links), members mask %u, covers all: %s, linked: %s, leader reaches all in 1 step: %s\n",
                (unsigned)sessRun, (unsigned)repSize, (int)repLeader, (unsigned)repLeaderLinks, (unsigned)repMembers,
                covers ? "yes" : "no", repConn ? "yes" : "no", repReach ? "yes" : "no");
  // one line per run for the data table: run, request mask, size, leader id, members mask, covered (1/0), linked, reach-all, leader links, flags
  Serial.printf("RESULT,%u,%u,%u,%d,%u,%d,%u,%u,%u,%u\n", (unsigned)sessRun, (unsigned)sessReq, (unsigned)repSize,
                (int)repLeader, (unsigned)repMembers, covers ? 1 : 0, (unsigned)repConn, (unsigned)repReach, (unsigned)repLeaderLinks, (unsigned)sessFlags);
}

void beaconRx() {
  if (cur.m.type == T_GO) {
    bool same = active && cur.m.run == sessRun && (millis() - sessStart) < RUN_SPAN_MS;
    if (!same) startSession(cur.m.run, cur.m.arg, cur.m.size);   // copies of the same GO are ignored; 'size' carries the flags (0 from the old watch test sketch)
  } else if (cur.m.type == T_PROF) {
    if (active && !reported && cur.m.run == sessRun) {
      int s = slotOf(cur.m.id);
      if (s >= 0 && !(gotMask & (1u << s))) {
        gotMask |= (uint16_t)(1u << s);
        gotSkills[s] = cur.m.arg;
        gotNbr[s] = (uint16_t)(cur.m.members | ((uint16_t)(cur.m.size & 0x03) << 8));   // neighbour mask (0 from a sender without links)
        char b[20];
        lettersStr(cur.m.arg, b);
        Serial.printf("  profile from id %u, skills: %s, hears 0x%03X (%lu ms after GO)\n", (unsigned)cur.m.id, b, (unsigned)gotNbr[s],
                      (unsigned long)(millis() - sessStart));
      }
    }
  }
}

void beaconTick() {
  if (!active) return;
  if (reqLeft > 0 && (int32_t)(millis() - reqNextAt) >= 0) {
    sendMsg(BCAST, T_REQ, sessRun, 0, sessReq, sessFlags, 0, 0);       // 'size' = flags, so the boards know the mode
    reqLeft--;
    reqNextAt = millis() + COPY_GAP_MS;
    digitalWrite(LED_PIN, HIGH);
  }
  if (!reported && (millis() - sessStart) >= COLLECT_MS) finishSession();
  if (reported && repLeft > 0 && (int32_t)(millis() - repNextAt) >= 0) {
    uint8_t a = (uint8_t)(((repMembers >> 8) & 0x03) | (repConn << 2) | ((sessFlags & F_CONN) ? 0x08 : 0) | (repReach << 4) | ((sessFlags & F_TEST) ? 0x20 : 0));
    sendMsg(BCAST, T_REP, sessRun, 0, a, repSize, repLeader, (uint8_t)(repMembers & 0xFF));
    repLeft--;
    repNextAt = millis() + COPY_GAP_MS;
    if (repLeft == 0) {
      active = false;
      ui = UI_RESULT;
      digitalWrite(LED_PIN, LOW);
    }
  }
}

// ======================= interface =======================
void sendFromUi() {
  if (selMask == 0) return;
  uint8_t run = nextRun;
  nextRun = (nextRun == 255) ? FIRST_RUN : (uint8_t)(nextRun + 1);
  startSession(run, selMask, F_CONN);                 // the dial always uses the connectivity rule
}

void onShortPress() {
  if (ui == UI_SELECT) selMask ^= (uint8_t)(1 << cursorPos);
  else if (ui == UI_RESULT) ui = UI_SELECT;
}

void onLongPress() {
  if (ui == UI_SELECT || ui == UI_RESULT) sendFromUi();
}

void readInputs() {
  // dial: move the cursor (only on the select screen)
  int32_t clicks = rawSteps / STEPS_PER_CLICK;
  if (clicks != lastClicks) {
    int32_t d = clicks - lastClicks;
    lastClicks = clicks;
    if (ui == UI_SELECT) {
      cursorPos = (int)(((cursorPos + d) % NSKILL + NSKILL) % NSKILL);
    }
  }
  // button: active low, 25 ms debounce; short click < LONG_PRESS_MS, hold = send
  bool down = (digitalRead(ENC_SW) == LOW);
  if (down != btnRaw) { btnRaw = down; btnChangedAt = millis(); }
  if (millis() - btnChangedAt > 25 && down != btnStable) {
    btnStable = down;
    if (down) { pressStart = millis(); longFired = false; }
    else if (!longFired) onShortPress();
  }
  if (btnStable && !longFired && (millis() - pressStart) > LONG_PRESS_MS) {
    longFired = true;
    onLongPress();
  }
}

void drawTower(int cx, int top, int base, int frame) {
  u8g2.drawDisc(cx, top, 2);
  u8g2.drawLine(cx, top + 2, cx - 8, base);
  u8g2.drawLine(cx, top + 2, cx + 8, base);
  u8g2.drawLine(cx - 4, top + 14, cx + 4, top + 14);
  u8g2.drawLine(cx - 6, top + 22, cx + 6, top + 22);
  u8g2.drawHLine(cx - 10, base, 21);
  // waves: 0..3 arcs on each side, growing with the frame, so the icon appears to radiate
  for (int k = 1; k <= 3; k++) {
    if (frame >= k) {
      int r = 4 + 4 * k;
      u8g2.drawCircle(cx, top, r, U8G2_DRAW_UPPER_LEFT | U8G2_DRAW_LOWER_LEFT);
      u8g2.drawCircle(cx, top, r, U8G2_DRAW_UPPER_RIGHT | U8G2_DRAW_LOWER_RIGHT);
    }
  }
}

void drawSelect() {
  u8g2.setFont(u8g2_font_6x12_tf);
  u8g2.drawStr(0, 10, "BEACON B0  task skills");
  u8g2.setFont(u8g2_font_9x15B_tf);
  for (int i = 0; i < NSKILL; i++) {
    int x = 1 + i * 18, y = 15;
    char ch[2] = {(char)('A' + i), 0};
    u8g2.drawStr(x + 4, y + 16, ch);
    if (selMask & (1 << i)) {                      // selected: bold (double) outline
      u8g2.drawFrame(x, y, 17, 21);
      u8g2.drawFrame(x + 1, y + 1, 15, 19);
    }
    if (i == cursorPos) u8g2.drawBox(x + 2, y + 24, 13, 3);   // cursor bar
  }
  u8g2.setFont(u8g2_font_6x12_tf);
  char b[24], line[40];
  lettersStr(selMask, b);
  snprintf(line, sizeof(line), "Need: %s", selMask ? b : "none");
  u8g2.drawStr(0, 54, line);
  u8g2.drawStr(0, 64, "click=pick  hold=send");
}

void drawBusy() {
  uint32_t t = millis() - sessStart;
  int frame = (int)((millis() / (t < 600 ? 120 : 250)) % 4);
  drawTower(22, 14, 52, frame);
  u8g2.setFont(u8g2_font_6x12_tf);
  char b[24], line[40];
  snprintf(line, sizeof(line), "Run %u", (unsigned)sessRun);
  u8g2.drawStr(50, 10, line);
  lettersStr(sessReq, b);
  snprintf(line, sizeof(line), "Need: %s", b);
  u8g2.drawStr(50, 23, line);
  if (!reported) {
    if (t < 600) {
      u8g2.drawStr(50, 36, "Sending...");
    } else {
      long left = (long)(COLLECT_MS - t) / 1000 + 1;
      if (left < 0) left = 0;
      snprintf(line, sizeof(line), "Waiting %lds", left);
      u8g2.drawStr(50, 36, line);
    }
  } else {
    u8g2.drawStr(50, 36, "Reporting...");
  }
  // who has accepted so far
  char acc[28] = "";
  int n = 0;
  for (int s = 0; s < NP; s++) {
    if (gotMask & (1u << s)) n += snprintf(acc + n, sizeof(acc) - n, "%d ", idOfSlot(s));
  }
  snprintf(line, sizeof(line), "In: %s", n ? acc : "-");
  u8g2.drawStr(50, 49, line);
  // progress bar for the collection time
  int w = reported ? 78 : (int)((uint32_t)78 * (t > COLLECT_MS ? COLLECT_MS : t) / COLLECT_MS);
  u8g2.drawFrame(48, 56, 80, 7);
  u8g2.drawBox(49, 57, w, 5);
}

void drawResult() {
  u8g2.setFont(u8g2_font_6x12_tf);
  char b[24], line[40];
  lettersStr(sessReq, b);
  snprintf(line, sizeof(line), "Run %u  need: %s", (unsigned)sessRun, b);
  u8g2.drawStr(0, 10, line);
  if (repLeader == NONE) snprintf(line, sizeof(line), "Size %u Lead: none", (unsigned)repSize);
  else if (sessFlags & F_CONN) snprintf(line, sizeof(line), "Size %u Lead: %d (%uL)", (unsigned)repSize, (int)repLeader, (unsigned)repLeaderLinks);
  else snprintf(line, sizeof(line), "Size %u Lead: %d", (unsigned)repSize, (int)repLeader);
  u8g2.drawStr(0, 23, line);
  char mem[28] = "";
  int n = 0;
  for (int s = 0; s < NP; s++) {
    if (repMembers & (1u << s)) n += snprintf(mem + n, sizeof(mem) - n, "%d ", idOfSlot(s));
  }
  snprintf(line, sizeof(line), "Members: %s", n ? mem : "none");
  u8g2.drawStr(0, 36, line);
  if (sessFlags & F_CONN) {
    snprintf(line, sizeof(line), "Linked:%s Reach %d/%d", repSize ? (repConn ? "yes" : "NO") : "-", popc8(repReachMask), popc8(sessReq));
    u8g2.drawStr(0, 49, line);
  }
  uint8_t missing = sessReq & (uint8_t)~repUnion;
  if (missing == 0 && repSize > 0) {
    u8g2.drawStr(0, 62, "Covers all: yes");
  } else {
    lettersStr(missing, b);
    snprintf(line, sizeof(line), "Missing: %s", b);
    u8g2.drawStr(0, 62, line);
  }
}

void draw() {
  u8g2.clearBuffer();
  if (ui == UI_SELECT) drawSelect();
  else if (ui == UI_BUSY) drawBusy();
  else drawResult();
  u8g2.sendBuffer();
}

void setup() {
  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 1500) delay(10);
  pinMode(LED_PIN, OUTPUT);
  delay(200);

  Serial.println("\n===== BEACON B0 (connectivity version) with coordinator interface =====");
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);
  u8g2.begin();

  pinMode(ENC_CLK, INPUT_PULLUP);
  pinMode(ENC_DT, INPUT_PULLUP);
  pinMode(ENC_SW, INPUT_PULLUP);
  encState = ((digitalRead(ENC_CLK) << 1) | digitalRead(ENC_DT)) & 0x03;
  attachInterrupt(digitalPinToInterrupt(ENC_CLK), onEncoder, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_DT), onEncoder, CHANGE);

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_err_t er = esp_wifi_get_mac(WIFI_IF_STA, myMac);
  Serial.printf("MAC=%02X:%02X:%02X:%02X:%02X:%02X\n", myMac[0], myMac[1], myMac[2], myMac[3], myMac[4], myMac[5]);
  step("1 Wi-Fi STA mode + MAC read", er == ESP_OK);
  step("2 esp_now_init", esp_now_init() == ESP_OK);
  step("3 register send/recv callbacks",
       esp_now_register_send_cb(onSent) == ESP_OK && esp_now_register_recv_cb(onRecv) == ESP_OK);
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, BCAST, 6);
  peer.channel = 0;
  peer.encrypt = false;
  peer.ifidx = WIFI_IF_STA;
  step("4 add broadcast peer", esp_now_add_peer(&peer) == ESP_OK);
  Serial.printf("Heap free after start: %u B\n", ESP.getFreeHeap());
  Serial.printf("Step failures: %d  -> %s\n", failures, failures == 0 ? "BEACON OK" : "BEACON PROBLEM");
  Serial.println("Ready: choose skills with the dial, hold the button to send.");
  Serial.println("Data lines: RESULT,run,request mask,size,leader id,members mask,covered,linked,reach-all,leader links,flags");
  draw();
}

void loop() {
  readInputs();
  while (popRx()) beaconRx();
  beaconTick();
  if (millis() - lastDraw > 50) {
    draw();
    lastDraw = millis();
  }
  if (millis() - lastLog >= 10000) {
    lastLog = millis();
    Serial.printf("beacon alive | send fails %lu | rx dropped %lu\n", (unsigned long)sendFail, (unsigned long)rxDrop);
  }
  delay(1);
}
