/*
  CROWD BOARD  (Gate 2 PoC, REQSU-08)  -  plays the 10 participants for beacon_b0_poc.ino
  Board: ELEGOO ESP32 (classic), Arduino IDE, esp32 core 3.3.x. No display, no wiring. Serial Monitor 115200, "Newline" line ending.
  Sketch folder must also contain: crowd_logic.h and group_logic.h.

  WHAT IT DOES
    For experiment run 1..5 it fixes 10 participants (2 random skills of A..G each), then runs 40 trials. In each trial it
      1. sends a GO to the beacon with a random task (2 or 3 skills); the beacon then broadcasts the request itself,
      2. draws who accepts (80 %); a participant answers only if it accepted AND holds a requested skill (the consent gate:
         nothing is sent by a participant that declined),
      3. sends the profiles of the accepters to the beacon at staggered times (0.5 .. 6 s), like people answering,
      4. listens for the beacon's report and scores it against the ground truth "a valid group exists among those who accepted".
    Everything is a function of (run, trial) in crowd_logic.h, so a trial can be replayed exactly. Lost radio messages count AGAINST
    the beacon (the ground truth does not know about them).

  ROLE (set below)
    0  ONE BOARD plays all 10 participants and drives the trials.
    1  DRIVER   plays participants 1..5, drives the trials and scores them.
    2  SECOND   plays participants 6..10 only (a second radio); it waits for the requests and needs no commands.
       With roles 1+2 the beacon hears two different radios. Start the SECOND first, then the DRIVER.

  COMMANDS (Serial Monitor, type and press Enter; the BOOT button = start the next run)
    1..5   start experiment run n (40 trials, about 9 minutes)       d  dry run: 10 trials, not counted (run bytes 201..210)
    x      stop                                                       s  print the summary of the finished runs
  OUTPUT  (CSV lines, copy them from the Serial Monitor into the logbook / a file)
    SKILLS,run,s1..s10                      skill masks of the 10 participants (bit0 = A ... bit6 = G)
    TRIAL,run,trial,req,accepted,sent,valid,gotReport,repSize,repLeader,repMembers,formed,wrong
    RUNSUM,run,trials,valid,formed,rate_pct,wrong,noReport
    FINAL,runs,mean_pct,s_pct,worst_pct,margin_mean,margin_worst,wrong_total,PASS|FAIL
*/

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <math.h>
#include "group_logic.h"
#include "crowd_logic.h"

#define ROLE 2                      // 0 = one board plays all 10, 1 = driver (ids 1..5), 2 = second board (ids 6..10)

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

#define MAGIC 0xC7
#define T_GO   1
#define T_REQ  2
#define T_PROF 3
#define T_REP  4
#define BOOT_PIN 0
#define TRIAL_TIMEOUT_MS 13000UL    // collection 9.5 s + report copies
#define TRIAL_GAP_MS 1500UL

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
void sendMsg(const uint8_t *to, uint8_t type, uint8_t run, uint8_t id, uint8_t arg) {
  Msg m = {MAGIC, type, run, id, arg, 0, 0, 0};
  esp_now_send(to, (uint8_t *)&m, sizeof(m));
}

// ---- trial state ----
enum Phase { P_IDLE, P_WAIT_REQ, P_COLLECT, P_GAP };
Phase phase = P_IDLE;
int curRun = 0, curTrial = 0;            // curRun 0 = dry run
bool dry = false;
uint8_t sk[GL_MAXP];
CrowdTrial tr;
uint8_t runByte = 0;
uint32_t phaseAt = 0, reqHeardAt = 0;
bool reqHeard = false;
uint8_t beaconMac[6];
bool haveBeacon = false;
uint16_t sentDone = 0;                   // profiles already sent in this trial
bool repGot = false;
uint16_t repMembers = 0;
uint8_t repLeader = 255, repSize = 0;
uint8_t goCopies = 0;
uint32_t goNextAt = 0;

// ---- results of the five runs ----
int nValid[CL_RUNS + 1], nFormed[CL_RUNS + 1], nWrong[CL_RUNS + 1], nNoRep[CL_RUNS + 1], nDone[CL_RUNS + 1];
bool runDone[CL_RUNS + 1];

void printFinal();
void printSkills(int run) {
  Serial.printf("SKILLS,%d", run);
  for (int i = 0; i < GL_MAXP; i++) Serial.printf(",%u", (unsigned)sk[i]);
  Serial.println();
}

void startRun(int run) {
  curRun = run; dry = (run == 0); curTrial = 0;
  int tableRun = dry ? 1 : run;                       // dry run uses the participants of run 1
  cl_skills(tableRun, sk);
  if (!dry) { nValid[run] = nFormed[run] = nWrong[run] = nNoRep[run] = nDone[run] = 0; runDone[run] = false; }
  printSkills(dry ? 0 : run);
  Serial.printf("# %s started (%d trials)\n", dry ? "DRY RUN" : "RUN", dry ? 10 : CL_TRIALS_PER_RUN);
  phase = P_GAP; phaseAt = millis();
}

void startTrial() {
  curTrial++;
  int tableRun = dry ? 1 : curRun;
  int tableTrial = dry ? (100 + curTrial) : curTrial;   // dry run draws other tasks than the real trials
  tr = cl_trial(tableRun, tableTrial, sk);
  runByte = dry ? (uint8_t)(200 + curTrial) : (uint8_t)((curRun - 1) * CL_TRIALS_PER_RUN + curTrial);
  sentDone = 0; repGot = false; repMembers = 0; repLeader = 255; repSize = 0; reqHeard = false;
  goCopies = 3; goNextAt = millis();
  phase = P_WAIT_REQ; phaseAt = millis();
}

void finishTrial() {
  CrowdScore s = cl_score(tr, sk, repGot, repMembers, repLeader);
  if (!dry) {
    nDone[curRun]++; nValid[curRun] += tr.valid; nFormed[curRun] += s.formed; nWrong[curRun] += s.wrong;
    if (!s.gotReport) nNoRep[curRun]++;
  }
  Serial.printf("TRIAL,%d,%d,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u\n", dry ? 0 : curRun, curTrial, (unsigned)tr.req, (unsigned)tr.accepted,
                (unsigned)tr.sent, (unsigned)tr.valid, (unsigned)s.gotReport, (unsigned)repSize, (unsigned)repLeader,
                (unsigned)repMembers, (unsigned)s.formed, (unsigned)s.wrong);
  int total = dry ? 10 : CL_TRIALS_PER_RUN;
  if (curTrial >= total) {
    if (!dry) {
      runDone[curRun] = true;
      double rate = nValid[curRun] ? 100.0 * nFormed[curRun] / nValid[curRun] : 0.0;
      Serial.printf("RUNSUM,%d,%d,%d,%d,%.1f,%d,%d\n", curRun, nDone[curRun], nValid[curRun], nFormed[curRun], rate, nWrong[curRun], nNoRep[curRun]);
    } else Serial.println("# dry run finished (not counted)");
    phase = P_IDLE;
    printFinal();
  } else { phase = P_GAP; phaseAt = millis(); }
}

void printFinal() {
  double r[CL_RUNS]; int n = 0, wrongTot = 0;
  for (int i = 1; i <= CL_RUNS; i++) if (runDone[i]) {
    r[n++] = nValid[i] ? 100.0 * nFormed[i] / nValid[i] : 0.0; wrongTot += nWrong[i];
  }
  if (n == 0) return;
  double sum = 0, worst = 101;
  for (int i = 0; i < n; i++) { sum += r[i]; if (r[i] < worst) worst = r[i]; }
  double mean = sum / n, ss = 0;
  for (int i = 0; i < n; i++) ss += (r[i] - mean) * (r[i] - mean);
  double sd = n > 1 ? sqrt(ss / (n - 1)) : 0.0;
  Serial.printf("FINAL,%d,%.1f,%.1f,%.1f,%.1f,%.1f,%d,%s\n", n, mean, sd, worst, mean - CL_PASS_PCT, worst - CL_PASS_PCT, wrongTot,
                (mean >= CL_PASS_PCT && wrongTot == 0) ? "PASS" : "FAIL");
}

// the participants this board plays answer the request: schedule their profiles
void participantsTick() {
  if (!reqHeard) return;
  uint32_t el = millis() - reqHeardAt;
  int tableRun = dry ? 1 : curRun, tableTrial = dry ? (100 + curTrial) : curTrial;
  for (int i = ID_LO - 1; i < ID_HI; i++) {
    if (!(tr.sent & (1u << i)) || (sentDone & (1u << i))) continue;
    if (el >= cl_delay_ms(tableRun, tableTrial, i)) {
      sentDone |= (uint16_t)(1u << i);
      ensurePeer(beaconMac);
      sendMsg(beaconMac, T_PROF, runByte, (uint8_t)(i + 1), sk[i]);       // only participants that accepted ever send
    }
  }
}

void handleCommand(String c) {
  c.trim();
  if (c.length() == 0) return;
  if (!IS_DRIVER) return;
  if (c == "x") { phase = P_IDLE; Serial.println("# stopped"); return; }
  if (c == "s") { printFinal(); return; }
  if (phase != P_IDLE) { Serial.println("# busy, type x to stop"); return; }
  if (c == "d") startRun(0);
  else if (c.length() == 1 && c[0] >= '1' && c[0] <= '5') startRun(c[0] - '0');
}

void setup() {
  Serial.begin(115200);
  pinMode(BOOT_PIN, INPUT_PULLUP);
  WiFi.mode(WIFI_STA); WiFi.disconnect();
  bool ok = esp_now_init() == ESP_OK && esp_now_register_recv_cb(onRecv) == ESP_OK;
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, BCAST, 6); peer.channel = 0; peer.encrypt = false; peer.ifidx = WIFI_IF_STA;
  ok = ok && esp_now_add_peer(&peer) == ESP_OK;
  Serial.printf("# crowd board ROLE %d, participants %d..%d, radio %s\n", ROLE, ID_LO, ID_HI, ok ? "OK" : "FAILED");
  if (IS_DRIVER) Serial.println("# type 1..5 (run), d (dry run), x (stop), s (summary), or press BOOT for the next run");
  else Serial.println("# second board: waits for requests, nothing to type");
}

int nextRunToStart = 1;
void loop() {
  // second board: plays its participants whenever a request arrives; the tables are a function of the run byte
  while (popRx()) {
    if (cur.m.type == T_REQ) {
      if (IS_DRIVER) {
        if ((phase == P_WAIT_REQ || phase == P_COLLECT) && cur.m.run == runByte && !reqHeard) {
          memcpy(beaconMac, cur.src, 6); haveBeacon = true;
          reqHeard = true; reqHeardAt = millis(); phase = P_COLLECT;
        }
      } else if (cur.m.run != runByte || !reqHeard || millis() - reqHeardAt > 20000UL) {
        // new request: rebuild the tables for that run byte
        uint8_t rb = cur.m.run; int run, trial; bool d = rb > 200;
        if (d) { run = 1; trial = 100 + (rb - 200); } else { run = (rb - 1) / CL_TRIALS_PER_RUN + 1; trial = (rb - 1) % CL_TRIALS_PER_RUN + 1; }
        cl_skills(run, sk); tr = cl_trial(run, trial, sk);
        runByte = rb; curRun = run; curTrial = d ? (rb - 200) : trial; dry = d; sentDone = 0;
        memcpy(beaconMac, cur.src, 6); haveBeacon = true; reqHeard = true; reqHeardAt = millis();
      }
    } else if (cur.m.type == T_REP && IS_DRIVER && phase == P_COLLECT && cur.m.run == runByte && !repGot) {
      repGot = true; repSize = cur.m.size; repLeader = cur.m.leader;
      repMembers = (uint16_t)cur.m.members | ((uint16_t)(cur.m.arg & 0x03) << 8);
    }
  }
  participantsTick();

  if (IS_DRIVER) {
    while (Serial.available()) { static String line; char ch = (char)Serial.read(); if (ch == '\n') { handleCommand(line); line = ""; } else if (ch != '\r') line += ch; }
    static bool bootPrev = true; bool b = digitalRead(BOOT_PIN);
    if (!b && bootPrev && phase == P_IDLE) { startRun(nextRunToStart <= CL_RUNS ? nextRunToStart : 5); if (nextRunToStart <= CL_RUNS) nextRunToStart++; }
    bootPrev = b;

    if (phase == P_GAP && millis() - phaseAt >= TRIAL_GAP_MS) startTrial();
    if (phase == P_WAIT_REQ || phase == P_COLLECT) {
      if (goCopies > 0 && (int32_t)(millis() - goNextAt) >= 0 && !reqHeard) {
        sendMsg(BCAST, T_GO, runByte, 0, tr.req); goCopies--; goNextAt = millis() + 150;
      }
      bool timeout = millis() - phaseAt > TRIAL_TIMEOUT_MS;
      if (repGot || timeout) { if (repGot) delay(400); finishTrial(); }       // wait for the last report copies
    }
  }
}
