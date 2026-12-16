// conn_check.cpp - PC check of the connectivity layer (no Arduino needed).   g++ -std=c++17 -O2 -o conn_check conn_check.cpp && ./conn_check
//  1. cn_form is compared with an independent reference (different algorithms) on 300,000 random cases
//  2. the five-node example of the lecture (degrees 3,2,3,3,1, leader = person 2)
//  3. how often the 200 trials of the connectivity test are NOT trivial (leader differs from the skills leader, group not linked, ...)
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "conn_crowd.h"

static uint32_t rs = 987654321u;
static uint32_t rnd() { rs ^= rs << 13; rs ^= rs >> 17; rs ^= rs << 5; return rs; }

// reference: Floyd-Warshall closure for connectivity, leader by a descending scan with >=, reach by brute force
static void ref(uint8_t req, const uint8_t sk[10], uint16_t acc, const uint16_t nb[10], int &size, int &leader, int &links, int &conn, int &reachAll, uint8_t &reachMask) {
  int mem[10], m = 0;
  for (int i = 0; i < 10; i++) if (((acc >> i) & 1) && (sk[i] & req)) mem[m++] = i;
  size = m; leader = 255; links = 0; conn = 0; reachAll = 0; reachMask = 0;
  if (!m) return;
  int best = -1;
  for (int k = m - 1; k >= 0; k--) {                       // descending, so ">=" keeps the lowest id on a tie
    int i = mem[k], d = 0;
    for (int j = 0; j < 10; j++) if (j != i && ((nb[i] >> j) & 1)) d++;
    if (d >= best) { best = d; leader = i + 1; }
  }
  links = best;
  bool A[10][10] = {};
  for (int a = 0; a < m; a++) for (int b = 0; b < m; b++) { int i = mem[a], j = mem[b]; A[a][b] = (a == b) || ((nb[i] >> j) & 1) || ((nb[j] >> i) & 1); }
  for (int k = 0; k < m; k++) for (int a = 0; a < m; a++) for (int b = 0; b < m; b++) if (A[a][k] && A[k][b]) A[a][b] = true;
  conn = 1; for (int b = 0; b < m; b++) if (!A[0][b]) conn = 0;
  int L = leader - 1; uint8_t seen = sk[L];
  for (int b = 0; b < m; b++) { int j = mem[b]; if (j != L && (((nb[L] >> j) & 1) || ((nb[j] >> L) & 1))) seen |= sk[j]; }
  reachMask = seen & req; reachAll = (reachMask == req);
}

int main() {
  long bad = 0, n = 300000;
  for (long t = 0; t < n; t++) {
    uint8_t sk[10]; uint16_t nb[10] = {}; uint8_t req = 0;
    for (int i = 0; i < 10; i++) { uint8_t m = 0; while (gl_popc(m) < 1 + (int)(rnd() % 3)) m |= 1u << (rnd() % 7); sk[i] = m; }
    int want = 1 + rnd() % 4; while (gl_popc(req) < want) req |= 1u << (rnd() % 7);
    uint16_t acc = rnd() & 0x3FF;
    int p = 10 + rnd() % 70;                                // link density 10 .. 80 %
    for (int i = 0; i < 10; i++) for (int j = i + 1; j < 10; j++) if ((int)(rnd() % 100) < p) { nb[i] |= 1u << j; nb[j] |= 1u << i; }
    ConnOut o = cn_form(req, sk, acc, nb);
    int size, leader, links, conn, reachAll; uint8_t rm;
    ref(req, sk, acc, nb, size, leader, links, conn, reachAll, rm);
    GroupOut g = gl_form(req, sk, acc);
    bool ok = (o.g.size == size) && (o.g.size == g.size) && (o.g.members == g.members) && (o.leader == leader) &&
              (size == 0 || (o.leaderLinks == links && o.connected == conn && o.reachAll == reachAll && o.reachMask == rm)) && (size > 0 || o.connected == 0);
    if (!ok) { if (bad < 5) printf("MISMATCH case %ld\n", t); bad++; }
  }
  printf("1. cn_form vs reference: %ld random cases, %ld mismatches\n", n, bad);

  // 2. five-node example: B = id 1 (the beacon side, not a member), persons 1..4 = ids 2..5
  uint16_t nb[10] = {}; uint8_t sk[10] = {};
  #define LINK(a, b) do { nb[(a)-1] |= 1u << ((b)-1); nb[(b)-1] |= 1u << ((a)-1); } while (0)
  LINK(1,2); LINK(1,3); LINK(1,4);       // B-p1, B-p2, B-p3
  LINK(2,3);                             // p1-p2     -> p1: B, p2 = 2 links ; p2: B, p1 = 2
  LINK(3,4);                             // p2-p3     -> p2: B, p1, p3 = 3 ; p3: B, p2 = 2
  LINK(4,5);                             // p3-p4     -> p3: B, p2, p4 = 3 ; p4: p3 = 1
  for (int i = 1; i < 5; i++) sk[i] = 0x01;                                   // everyone holds skill A
  int deg[5]; for (int i = 0; i < 5; i++) deg[i] = cn_links(nb[i], i);
  ConnOut o = cn_form(0x01, sk, 0x1E, nb);                                    // members = ids 2..5 (persons 1..4)
  printf("2. five-node example: degrees B,1,2,3,4 = %d,%d,%d,%d,%d (lecture: 3,2,3,3,1); leader = person %d (lecture: 2), connected %d\n",
         deg[0], deg[1], deg[2], deg[3], deg[4], o.leader - 1, o.connected);

  // 3. the 200 trials of the connectivity test: how many are NOT trivial?
  long valid = 0, diffLeader = 0, notLinked = 0, reachNo = 0, multi = 0;
  for (int run = 1; run <= CL_RUNS; run++) {
    uint8_t s2[10]; cl_skills(run, s2);
    for (int tr = 1; tr <= CL_TRIALS_PER_RUN; tr++) {
      CrowdTrial t = cl_trial(run, tr, s2); uint16_t l[10]; cc_links(run, tr, l);
      if (!t.valid) continue;
      valid++;
      ConnOut c = cn_form(t.req, s2, t.sent, l); GroupOut g = gl_form(t.req, s2, t.sent);
      if (c.g.size > 1) multi++;
      if (c.leader != g.leader) diffLeader++;
      if (!c.connected) notLinked++;
      if (!c.reachAll) reachNo++;
    }
  }
  printf("3. the %ld valid trials of the connectivity test: group of 2+ in %ld, leader by links differs from the skills leader in %ld, group NOT linked in %ld, leader does not reach every skill in one step in %ld\n",
         valid, multi, diffLeader, notLinked, reachNo);
  return bad ? 1 : 0;
}
