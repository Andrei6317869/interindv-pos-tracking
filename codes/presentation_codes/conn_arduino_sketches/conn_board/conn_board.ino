/*
  CONNECTIVITY BOARD (R1 or R2)  -  ONE sketch for the counted connectivity test AND the live demo
  Project I (247-519-VA)  |  Board: ELEGOO ESP32 (classic), Arduino IDE, esp32 core 3.3.x. Serial Monitor 115200, "Newline" line ending.
  Works with beacon_b0_conn.ino and watch_conn.ino. Sketch folder must also contain:
    group_logic.h  crowd_logic.h  conn_logic.h  conn_crowd.h  demo_cast.h

  BEFORE UPLOADING set ROLE:   1 = board R1 (demo: plays ids 1, 2 | test: driver, plays ids 1..5, types the commands)
                               2 = board R2 (demo: plays ids 3, 4 | test: plays ids 6..10, nothing to type)
                               0 = ONE board only (test: plays all 10 and drives | demo: plays all four demo people)
  You never reflash between the test and the demo: the beacon tells the boards which one it is in every request (flag F_TEST).

  LIVE DEMO (nothing to type)
    The beacon (dial, F_CONN) sends a request. Each scripted person (demo_cast.h) answers only if the request needs one of its
    skills AND it accepts; its profile carries the ids it hears in the background (its neighbour mask). The beacon builds the
    links, picks the leader with the MOST LINKS and checks that the group is connected. The onboard LED (GPIO 2) shows the result:
       N = how many of MY people are in the group (repeats for 12 s)
       my board holds the LEADER : LED SOLID, short pause, then N blinks, then solid again
       my board holds only members: LED mostly off, N blinks, pause, again
       none of my people in group : LED off          A short flash = request heard, a double flash = profile sent.

  COUNTED TEST (Serial Monitor on the DRIVER, ROLE 1 or 0)
    c1..c5  connectivity test run n (40 trials, about 9 min)      cd  dry run, 10 trials, not counted
    1..5    the REQSU-08 skills test as before (same trials, skills leader)     d  its dry run
    x stop     s print the summaries     BOOT button = next run of the last kind typed (connectivity test by default)
    The 10 participants, tasks and acceptances are the SAME as in the REQSU-08 trials (crowd_logic.h); what is new is that every trial
    places the 10 people on a 100 x 100 square and two people hear each other within 45 units (conn_crowd.h). Each profile carries
    its true neighbour mask. The score compares the beacon's report with the truth computed from the TRUE links:
       formed   = a valid group existed AND the reported group covers every skill AND leader (most links), linked and reach all agree
       wrong    = a member without a profile, or a leader / linked / reach result that disagrees with the true links
    Lost radio messages count AGAINST the beacon (the truth does not know about them).
  OUTPUT (CSV, copy from the Serial Monitor):
    CSKILLS,run,s1..s10
    CTRIAL,run,trial,req,accepted,sent,valid,gotReport,repSize,repLeader,repMembers,repLinked,repReach,truthLeader,truthLinked,truthReach,formed,wrong
    CRUNSUM,run,trials,valid,formed,rate_pct,wrong,noReport,leaderBad,linkedBad,reachBad
    CFINAL,runs,mean_pct,s_pct,worst_pct,margin_mean,margin_worst,wrong_total,PASS|FAIL
    (the REQSU-08 test prints SKILLS / TRIAL / RUNSUM / FINAL exactly as crowd_board.ino did)
*/

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <math.h>
#include "group_logic.h"
#include "crowd_logic.h"
#include "conn_logic.h"
#include "conn_crowd.h"
#include "demo_cast.h"

#define ROLE 2                      // <<< CHANGE PER BOARD: 1, 2 (or 0 for a single board)

#if ROLE == 0
  #define ID_LO 1
  #define ID_HI 10
#elif ROLE == 1
  #define ID_LO 1
  #define ID_HI 5
#else
  #define ID_LO 6
  #define ID_HI 10
#endif
#define IS_DRIVER (ROLE != 2)

#ifndef LED_PIN
#define LED_PIN 2
#endif

#define MAGIC 0xC7
#define T_GO   1
#define T_REQ  2
#define T_PROF 3
#define T_REP  4
#define BOOT_PIN 0
#define TRIAL_TIMEOUT_MS 13000UL    // collection 9.5 s + report copies
#define TRIAL_GAP_MS 1500UL
#define SHOW_MS 12000UL             // demo LED pattern
#define SOLID_MS 1500UL
#define GAP_MS 300UL
#define BLINK_ON_MS 200UL
#define BLINK_PERIOD_MS 450UL
#define REST_MS 1500UL

struct __attribute__((packed)) Msg {
  uint8_t magic, type, run, id, arg, size, leader, members;
};

static const uint8_t BCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
struct RxItem { Msg m; uint8_t src[6]; };
#define QN 8
RxItem rxq[QN];
volatile uint8_t qHead = 0, qTail = 0;
RxItem cur;

// ---- radio helpers ----
#if ESP_ARDUINO_VERSION_MAJOR >= 3
void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  const uint8_t *src = info->src_addr;
#else
void onRecv(const uint8_t *mac, const uint8_t *data, int len) {
  const uint8_t *src = mac;
#endif
  if (len != (int)sizeof(Msg)) return;
  uint8_t next = (uint8_t)((qHead + 1) % QN);
  if (next == qTail) return;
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
  p.channel = 0; p.encrypt = false; p.ifidx = WIFI_IF_STA;
  esp_now_add_peer(&p);
}
void sendFull(const uint8_t *to, uint8_t type, uint8_t run, uint8_t id, uint8_t arg, uint8_t size, uint8_t leader, uint8_t members) {
  Msg m = {MAGIC, type, run, id, arg, size, leader, members};
  esp_now_send(to, (uint8_t *)&m, sizeof(m));
}
// a profile: skills in 'arg', the neighbour mask (ids heard in the background) in 'members' (bits 0..7) and 'size' (bits 8..9)
void sendProf(const uint8_t *to, uint8_t run, uint8_t id, uint8_t skills, uint16_t nbr) {
  sendFull(to, T_PROF, run, id, skills, (uint8_t)((nbr >> 8) & 0x03), 0, (uint8_t)(nbr & 0xFF));
}

// =====================================================================================
//   COUNTED TEST  (the boards play the 10 scripted participants)
// =====================================================================================
enum Phase { P_IDLE, P_WAIT_REQ, P_COLLECT, P_GAP };
Phase phase = P_IDLE;
int curRun = 0, curTrial = 0;            // curRun 0 = dry run
bool dry = false;
bool connTest = false;                   // true = connectivity test (F_CONN), false = the REQSU-08 skills test
uint8_t sk[GL_MAXP];
uint16_t lk[GL_MAXP];                    // true neighbour masks of this trial
CrowdTrial tr;
uint8_t runByte = 0;
uint32_t phaseAt = 0, reqHeardAt = 0;
bool reqHeard = false;
uint8_t beaconMac[6];
uint16_t sentDone = 0;
bool repGot = false;
uint16_t repMembers = 0;
uint8_t repLeader = 255, repSize = 0, repLinked = 0, repReach = 0;
uint8_t goCopies = 0;
uint32_t goNextAt = 0;

struct RunStats { int valid, formed, wrong, noRep, done, leaderBad, linkedBad, reachBad; bool finished; };
RunStats rs[2][CL_RUNS + 1];             // [0] = skills test, [1] = connectivity test
int nextRunToStart[2] = {1, 1};
int lastKind = 1;

void tableIds(int &tableRun, int &tableTrial) {
  tableRun = dry ? 1 : curRun;
  tableTrial = dry ? (100 + curTrial) : curTrial;     // dry run draws other tasks than the real trials
}

void printSkills(int run) {
  Serial.printf("%s,%d", connTest ? "CSKILLS" : "SKILLS", run);
  for (int i = 0; i < GL_MAXP; i++) Serial.printf(",%u", (unsigned)sk[i]);
  Serial.println("");
}

void printFinal(int kind) {
  double r[CL_RUNS]; int n = 0, wrongTot = 0;
  for (int i = 1; i <= CL_RUNS; i++) if (rs[kind][i].finished) {
    r[n++] = rs[kind][i].valid ? 100.0 * rs[kind][i].formed / rs[kind][i].valid : 0.0; wrongTot += rs[kind][i].wrong;
  }
  if (n == 0) return;
  double sum = 0, worst = 101;
  for (int i = 0; i < n; i++) { sum += r[i]; if (r[i] < worst) worst = r[i]; }
  double mean = sum / n, ss = 0;
  for (int i = 0; i < n; i++) ss += (r[i] - mean) * (r[i] - mean);
  double sd = n > 1 ? sqrt(ss / (n - 1)) : 0.0;
  Serial.printf("%s,%d,%.1f,%.1f,%.1f,%.1f,%.1f,%d,%s\n", kind ? "CFINAL" : "FINAL", n, mean, sd, worst, mean - CL_PASS_PCT, worst - CL_PASS_PCT, wrongTot,
                (mean >= CL_PASS_PCT && wrongTot == 0) ? "PASS" : "FAIL");
}

void startRun(int run, int kind) {
  connTest = (kind == 1); lastKind = kind;
  curRun = run; dry = (run == 0); curTrial = 0;
  int tableRun = dry ? 1 : run;                       // dry run uses the participants of run 1
  cl_skills(tableRun, sk);
  if (!dry) { memset(&rs[kind][run], 0, sizeof(RunStats)); }
  printSkills(dry ? 0 : run);
  Serial.printf("# %s%s started (%d trials)\n", connTest ? "CONNECTIVITY " : "SKILLS ", dry ? "DRY RUN" : "RUN", dry ? 10 : CL_TRIALS_PER_RUN);
  phase = P_GAP; phaseAt = millis();
}

void startTrial() {
  curTrial++;
  int tableRun, tableTrial; tableIds(tableRun, tableTrial);
  tr = cl_trial(tableRun, tableTrial, sk);
  if (connTest) cc_links(tableRun, tableTrial, lk); else memset(lk, 0, sizeof(lk));
  runByte = dry ? (uint8_t)(200 + curTrial) : (uint8_t)((curRun - 1) * CL_TRIALS_PER_RUN + curTrial);
  sentDone = 0; repGot = false; repMembers = 0; repLeader = 255; repSize = 0; repLinked = 0; repReach = 0; reqHeard = false;
  goCopies = 3; goNextAt = millis();
  phase = P_WAIT_REQ; phaseAt = millis();
}

void finishTrial() {
  int kind = connTest ? 1 : 0;
  uint8_t gotRep, formed, wrong;
  ConnScore cs; CrowdScore ps;
  if (connTest) {
    cs = cc_score(tr, sk, lk, repGot, repMembers, repLeader, repLinked, repReach);
    gotRep = cs.gotReport; formed = cs.formed; wrong = cs.wrong;
  } else {
    ps = cl_score(tr, sk, repGot, repMembers, repLeader);
    gotRep = ps.gotReport; formed = ps.formed; wrong = ps.wrong;
  }
  if (!dry) {
    RunStats &q = rs[kind][curRun];
    q.done++; q.valid += tr.valid; q.formed += formed; q.wrong += wrong;
    if (!gotRep) q.noRep++;
    if (connTest) { q.leaderBad += cs.leaderBad; q.linkedBad += cs.connBad; q.reachBad += cs.reachBad; }
  }
  if (connTest) {
    Serial.printf("CTRIAL,%d,%d,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u\n", dry ? 0 : curRun, curTrial, (unsigned)tr.req, (unsigned)tr.accepted,
                  (unsigned)tr.sent, (unsigned)tr.valid, (unsigned)gotRep, (unsigned)repSize, (unsigned)repLeader, (unsigned)repMembers,
                  (unsigned)repLinked, (unsigned)repReach, (unsigned)cs.tLeader, (unsigned)cs.tConn, (unsigned)cs.tReach, (unsigned)formed, (unsigned)wrong);
  } else {
    Serial.printf("TRIAL,%d,%d,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u\n", dry ? 0 : curRun, curTrial, (unsigned)tr.req, (unsigned)tr.accepted,
                  (unsigned)tr.sent, (unsigned)tr.valid, (unsigned)gotRep, (unsigned)repSize, (unsigned)repLeader,
                  (unsigned)repMembers, (unsigned)formed, (unsigned)wrong);
  }
  int total = dry ? 10 : CL_TRIALS_PER_RUN;
  if (curTrial >= total) {
    if (!dry) {
      RunStats &q = rs[kind][curRun];
      q.finished = true;
      double rate = q.valid ? 100.0 * q.formed / q.valid : 0.0;
      if (connTest) Serial.printf("CRUNSUM,%d,%d,%d,%d,%.1f,%d,%d,%d,%d,%d\n", curRun, q.done, q.valid, q.formed, rate, q.wrong, q.noRep, q.leaderBad, q.linkedBad, q.reachBad);
      else Serial.printf("RUNSUM,%d,%d,%d,%d,%.1f,%d,%d\n", curRun, q.done, q.valid, q.formed, rate, q.wrong, q.noRep);
    } else Serial.println("# dry run finished (not counted)");
    phase = P_IDLE;
    printFinal(kind);
  } else { phase = P_GAP; phaseAt = millis(); }
}

// the participants this board plays answer a scripted request: schedule their profiles
void participantsTick() {
  if (!reqHeard) return;
  uint32_t el = millis() - reqHeardAt;
  int tableRun = dry ? 1 : curRun, tableTrial = dry ? (100 + curTrial) : curTrial;
  for (int i = ID_LO - 1; i < ID_HI; i++) {
    if (!(tr.sent & (1u << i)) || (sentDone & (1u << i))) continue;
    if (el >= cl_delay_ms(tableRun, tableTrial, i)) {
      sentDone |= (uint16_t)(1u << i);
      ensurePeer(beaconMac);
      sendProf(beaconMac, runByte, (uint8_t)(i + 1), sk[i], connTest ? lk[i] : (uint16_t)0);   // only participants that accepted ever send
    }
  }
}

void testReq() {
  uint8_t flags = cur.m.size;
  bool wantConn = (flags & F_CONN) != 0;
  if (IS_DRIVER) {
    if ((phase == P_WAIT_REQ || phase == P_COLLECT) && cur.m.run == runByte && !reqHeard) {
      memcpy(beaconMac, cur.src, 6);
      reqHeard = true; reqHeardAt = millis(); phase = P_COLLECT;
    }
  } else if (cur.m.run != runByte || !reqHeard || millis() - reqHeardAt > 20000UL) {
    // new request: rebuild the tables for that run byte (the second board has nothing but the run byte and the flags)
    uint8_t rb = cur.m.run; int run, trial; bool d = rb > 200;
    if (d) { run = 1; trial = 100 + (rb - 200); } else { run = (rb - 1) / CL_TRIALS_PER_RUN + 1; trial = (rb - 1) % CL_TRIALS_PER_RUN + 1; }
    cl_skills(run, sk); tr = cl_trial(run, trial, sk);
    connTest = wantConn;
    if (connTest) cc_links(run, trial, lk); else memset(lk, 0, sizeof(lk));
    runByte = rb; curRun = run; curTrial = d ? (rb - 200) : trial; dry = d; sentDone = 0;
    memcpy(beaconMac, cur.src, 6); reqHeard = true; reqHeardAt = millis();
  }
}

// =====================================================================================
//   LIVE DEMO  (the boards play the scripted people of demo_cast.h)
// =====================================================================================
uint8_t dBeaconMac[6];
uint8_t dRun = 0;
bool dHave = false;
uint32_t dReqAt = 0;
uint8_t dReqMask = 0;
bool dPending[DEMO_N];
bool dSent[DEMO_N];
uint8_t dShown = 0;
int ledMode = 0;                    // 0 off, 3 = leader here: solid, pause, N blinks, repeat; 4 = members only: N blinks, pause, repeat
int ledCount = 0;
uint32_t ledStart = 0, ledUntil = 0;
int flashLeft = 0;
uint32_t flashNextAt = 0;

bool mine(int i) { return ROLE == 0 || DEMO_BOARD[i] == ROLE; }
void startFlash(int n) { flashLeft = n * 2; flashNextAt = millis(); }

void ledTick() {
  uint32_t now = millis();
  if (flashLeft > 0) {                                       // flashes win over the pattern
    if ((int32_t)(now - flashNextAt) >= 0) {
      digitalWrite(LED_PIN, (flashLeft % 2 == 0) ? HIGH : LOW);
      flashLeft--;
      flashNextAt = now + 90;
    }
    return;
  }
  if (ledMode != 0 && (int32_t)(now - ledUntil) >= 0) ledMode = 0;
  if (ledMode == 3) {
    uint32_t cycle = SOLID_MS + GAP_MS + (uint32_t)ledCount * BLINK_PERIOD_MS;
    uint32_t t = (now - ledStart) % cycle;
    bool on;
    if (t < SOLID_MS) on = true;
    else if (t < SOLID_MS + GAP_MS) on = false;
    else on = ((t - SOLID_MS - GAP_MS) % BLINK_PERIOD_MS) < BLINK_ON_MS;
    digitalWrite(LED_PIN, on ? HIGH : LOW);
  } else if (ledMode == 4) {
    uint32_t blinks = (uint32_t)ledCount * BLINK_PERIOD_MS;
    uint32_t t = (now - ledStart) % (blinks + REST_MS);
    bool on = (t < blinks) && ((t % BLINK_PERIOD_MS) < BLINK_ON_MS);
    digitalWrite(LED_PIN, on ? HIGH : LOW);
  } else digitalWrite(LED_PIN, LOW);
}

void demoReq() {
  uint8_t run = cur.m.run;
  if (dHave && run == dRun && (millis() - dReqAt) < 30000UL) return;     // another copy of the same request
  dRun = run; dHave = true; dReqAt = millis(); dReqMask = cur.m.arg;
  memcpy(dBeaconMac, cur.src, 6);
  ledMode = 0;
  startFlash(1);
  Serial.printf("DEMO REQ run %u needs mask 0x%02X\n", (unsigned)run, (unsigned)dReqMask);
  for (int i = 0; i < DEMO_N; i++) {
    dPending[i] = false; dSent[i] = false;
    if (!mine(i)) continue;
    bool relevant = (DEMO_SKILLS[i] & dReqMask) != 0;
    if (!relevant) { Serial.printf("  id %u: not relevant, stays silent\n", (unsigned)DEMO_ID[i]); continue; }
    if (!DEMO_ACCEPT[i]) { Serial.printf("  id %u: relevant but REJECTS, sends nothing\n", (unsigned)DEMO_ID[i]); continue; }
    dPending[i] = true;
    Serial.printf("  id %u: will accept in %u ms\n", (unsigned)DEMO_ID[i], (unsigned)DEMO_DELAY_MS[i]);
  }
}

void demoReport() {
  if (!dHave || cur.m.run != dRun || dShown == dRun) return;
  dShown = dRun;
  uint16_t members = (uint16_t)(cur.m.members | ((uint16_t)(cur.m.arg & 0x03) << 8));
  uint8_t leader = cur.m.leader;
  bool linked = (cur.m.arg & 0x04) != 0;
  int mineIn = 0;
  bool isLeader = false;
  for (int i = 0; i < DEMO_N; i++) {
    if (!mine(i)) continue;
    if (DEMO_ID[i] == leader) isLeader = true;
    if (members & (1u << (DEMO_ID[i] - 1))) mineIn++;
  }
  ledCount = mineIn;
  ledMode = (mineIn == 0) ? 0 : (isLeader ? 3 : 4);
  ledStart = millis();
  ledUntil = millis() + SHOW_MS;
  Serial.printf("DEMO REPORT run %u: size %u, leader %u, members 0x%03X, linked %s -> my people in the group: %d%s, LED %s\n", (unsigned)dRun, (unsigned)cur.m.size,
                (unsigned)leader, (unsigned)members, linked ? "yes" : "no", mineIn, isLeader ? " (leader is mine)" : "",
                mineIn ? (isLeader ? "solid, then blinks that many times" : "blinks that many times, pause") : "off");
}

void demoTick() {
  if (!dHave) return;
  for (int i = 0; i < DEMO_N; i++) {
    if (!mine(i) || !dPending[i] || dSent[i]) continue;
    if (millis() - dReqAt >= DEMO_DELAY_MS[i]) {
      ensurePeer(dBeaconMac);
      sendProf(dBeaconMac, dRun, DEMO_ID[i], DEMO_SKILLS[i], DEMO_NBR[i]);   // only persons that accepted ever send
      dSent[i] = true;
      startFlash(2);
      Serial.printf("  TX PROFILE id %u skills 0x%02X hears 0x%03X\n", (unsigned)DEMO_ID[i], (unsigned)DEMO_SKILLS[i], (unsigned)DEMO_NBR[i]);
    }
  }
}

// =====================================================================================
void handleCommand(String c) {
  c.trim();
  if (c.length() == 0) return;
  if (!IS_DRIVER) return;
  if (c == "x") { phase = P_IDLE; Serial.println("# stopped"); return; }
  if (c == "s") { printFinal(0); printFinal(1); return; }
  if (phase != P_IDLE) { Serial.println("# busy, type x to stop"); return; }
  if (c == "d") startRun(0, 0);
  else if (c == "cd") startRun(0, 1);
  else if (c.length() == 1 && c[0] >= '1' && c[0] <= '5') startRun(c[0] - '0', 0);
  else if (c.length() == 2 && c[0] == 'c' && c[1] >= '1' && c[1] <= '5') startRun(c[1] - '0', 1);
}

void setup() {
  Serial.begin(115200);
  pinMode(BOOT_PIN, INPUT_PULLUP);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
  WiFi.mode(WIFI_STA); WiFi.disconnect();
  bool ok = esp_now_init() == ESP_OK && esp_now_register_recv_cb(onRecv) == ESP_OK;
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, BCAST, 6); peer.channel = 0; peer.encrypt = false; peer.ifidx = WIFI_IF_STA;
  ok = ok && esp_now_add_peer(&peer) == ESP_OK;
  Serial.printf("# connectivity board ROLE %d, test ids %d..%d, radio %s\n", ROLE, ID_LO, ID_HI, ok ? "OK" : "FAILED");
  for (int i = 0; i < DEMO_N; i++) if (mine(i)) Serial.printf("# demo: plays id %u, skills 0x%02X, hears 0x%03X, %s\n", (unsigned)DEMO_ID[i], (unsigned)DEMO_SKILLS[i], (unsigned)DEMO_NBR[i], DEMO_ACCEPT[i] ? "accepts" : "refuses");
  if (IS_DRIVER) Serial.println("# test: type c1..c5 (connectivity run), cd (dry run), 1..5 / d (skills test), x stop, s summary, or BOOT for the next run");
  else Serial.println("# second board: nothing to type; it answers test trials and demo requests by itself");
  if (!ok) { while (true) { digitalWrite(LED_PIN, !digitalRead(LED_PIN)); delay(100); } }   // fast blink = radio failed
  startFlash(3);
}

void loop() {
  while (popRx()) {
    if (cur.m.type == T_REQ) {
      if (cur.m.size & F_TEST) testReq(); else demoReq();
    } else if (cur.m.type == T_REP) {
      if (cur.m.arg & 0x20) {                                  // report of a scripted test trial
        if (IS_DRIVER && phase == P_COLLECT && cur.m.run == runByte && !repGot) {
          repGot = true; repSize = cur.m.size; repLeader = cur.m.leader;
          repMembers = (uint16_t)cur.m.members | ((uint16_t)(cur.m.arg & 0x03) << 8);
          repLinked = (cur.m.arg >> 2) & 1; repReach = (cur.m.arg >> 4) & 1;
        }
      } else demoReport();
    }
  }
  participantsTick();
  demoTick();

  if (IS_DRIVER) {
    while (Serial.available()) { static String line; char ch = (char)Serial.read(); if (ch == '\n') { handleCommand(line); line = ""; } else if (ch != '\r') line += ch; }
    static bool bootPrev = true; bool b = digitalRead(BOOT_PIN);
    if (!b && bootPrev && phase == P_IDLE) {
      int k = lastKind;
      int r = nextRunToStart[k] <= CL_RUNS ? nextRunToStart[k] : 5;
      startRun(r, k);
      if (nextRunToStart[k] <= CL_RUNS) nextRunToStart[k]++;
    }
    bootPrev = b;

    if (phase == P_GAP && millis() - phaseAt >= TRIAL_GAP_MS) startTrial();
    if (phase == P_WAIT_REQ || phase == P_COLLECT) {
      if (goCopies > 0 && (int32_t)(millis() - goNextAt) >= 0 && !reqHeard) {
        sendFull(BCAST, T_GO, runByte, 0, tr.req, (uint8_t)(F_TEST | (connTest ? F_CONN : 0)), 0, 0); goCopies--; goNextAt = millis() + 150;
      }
      bool timeout = millis() - phaseAt > TRIAL_TIMEOUT_MS;
      if (repGot || timeout) { if (repGot) delay(400); finishTrial(); }       // wait for the last report copies
    }
  }
  ledTick();
  delay(2);
}
