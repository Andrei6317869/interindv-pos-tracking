// conn_crowd.h  -  the links of the scripted crowd and the scoring of the connectivity test (Gate 2 extension).
// No Arduino code. Builds on crowd_logic.h (unchanged): the SAME 10 participants, tasks and acceptances as the REQSU-08 trials;
// what is new is where the 10 people stand and who hears whom.
//
//   Each trial places the 10 participants at random points of a 100 x 100 square (fixed by run and trial), and two
//   participants hear each other if they are at most 45 units apart (about 41 % of all pairs). This is the same idea as the
//   simulator's range rule. It is a scripted stand-in for the background neighbour counts a real device would collect.
#pragma once
#include "crowd_logic.h"
#include "conn_logic.h"

#define CC_SIDE 100
#define CC_RANGE2 2025          // 45 * 45

inline void cc_links(int run, int trial, uint16_t nbr[GL_MAXP]) {
  CrowdRng r; r.seed(CL_SEED_BASE * 11UL + (uint32_t)run * 1000UL + (uint32_t)trial);
  int x[GL_MAXP], y[GL_MAXP];
  for (int i = 0; i < GL_MAXP; i++) { x[i] = (int)r.below(CC_SIDE); y[i] = (int)r.below(CC_SIDE); nbr[i] = 0; }
  for (int i = 0; i < GL_MAXP; i++) for (int j = i + 1; j < GL_MAXP; j++) {
    int dx = x[i] - x[j], dy = y[i] - y[j];
    if (dx * dx + dy * dy <= CC_RANGE2) { nbr[i] |= (uint16_t)(1u << j); nbr[j] |= (uint16_t)(1u << i); }
  }
}

struct ConnScore {
  uint8_t gotReport, formed, wrong;
  uint8_t leaderBad, connBad, reachBad;         // which connectivity result of the beacon disagreed with the truth
  uint8_t tLeader, tConn, tReach;               // the truth for the reported members
};

// repMembers/repLeader/repConn/repReach = what the beacon reported; the truth is computed from the TRUE links
inline ConnScore cc_score(const CrowdTrial &t, const uint8_t sk[GL_MAXP], const uint16_t nbr[GL_MAXP],
                          bool gotRep, uint16_t repMembers, uint8_t repLeader, uint8_t repConn, uint8_t repReach) {
  ConnScore s; s.gotReport = gotRep ? 1 : 0; s.formed = 0; s.wrong = 0; s.leaderBad = s.connBad = s.reachBad = 0;
  s.tLeader = GL_NONE; s.tConn = 0; s.tReach = 0;
  if (!gotRep) return s;
  if (repMembers == 0) return s;                                   // "no group": nothing claimed
  if (repMembers & ~t.sent) s.wrong = 1;                           // a member that never sent a profile
  ConnOut e = cn_form(t.req, sk, repMembers, nbr);
  s.tLeader = e.leader; s.tConn = e.connected; s.tReach = e.reachAll;
  if (e.leader != repLeader) { s.leaderBad = 1; s.wrong = 1; }
  if (e.connected != repConn) { s.connBad = 1; s.wrong = 1; }
  if (e.reachAll != repReach) { s.reachBad = 1; s.wrong = 1; }
  if (t.valid && e.g.covers && !s.wrong) s.formed = 1;
  return s;
}
