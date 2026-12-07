// crowd_logic.h  -  the repeatable part of the crowd board: who the 10 participants are, what the task is, who accepts,
// and how a trial is scored. No Arduino code, so it is also compiled on a PC (crowd_logic_test.cpp) to check the maths.
//
//   Everything is a function of (experiment run 1..5, trial 1..40), so every trial can be replayed exactly.
//   Run byte sent over the radio:  runByte = (run-1)*40 + trial        (1..200)     dry run: 201..210
#pragma once
#include <stdint.h>
#include "group_logic.h"

#define CL_NSKILL 7
#define CL_SKILLS_PER_PERSON 2        // each participant holds 2 of the 7 skills (a design choice, not a requirement)
#define CL_ACCEPT_PCT 80              // chance that a participant accepts a request
#define CL_TRIALS_PER_RUN 40
#define CL_RUNS 5
#define CL_SEED_BASE 20261201UL
#define CL_PASS_PCT 90.0              // pass line, fixed in logbook L-23 before any trial

struct CrowdRng {
  uint32_t s;
  void seed(uint32_t v) { s = v * 2654435761UL + 0x9E3779B9UL; if (!s) s = 1; for (int i = 0; i < 4; i++) next(); }
  uint32_t next() { s ^= s << 13; s ^= s >> 17; s ^= s << 5; return s; }
  uint32_t below(uint32_t n) { return next() % n; }
};

// the 10 participants of one experiment run (fixed for the 40 trials of that run)
inline void cl_skills(int run, uint8_t sk[GL_MAXP]) {
  CrowdRng r; r.seed(CL_SEED_BASE + (uint32_t)run);
  for (int i = 0; i < GL_MAXP; i++) {
    uint8_t m = 0;
    while (gl_popc(m) < CL_SKILLS_PER_PERSON) m |= (uint8_t)(1u << r.below(CL_NSKILL));
    sk[i] = m;
  }
}

// the task of one trial: 2 or 3 different skills; the acceptance draws of all 10 participants
struct CrowdTrial {
  uint8_t req;
  uint16_t accepted;       // participants that would accept (before the filter)
  uint16_t sent;           // accepted AND hold at least one requested skill = the profiles that are sent
  uint8_t valid;           // ground truth: those who accepted together hold every requested skill
};

inline CrowdTrial cl_trial(int run, int trial, const uint8_t sk[GL_MAXP]) {
  CrowdRng r; r.seed(CL_SEED_BASE * 7UL + (uint32_t)run * 1000UL + (uint32_t)trial);
  CrowdTrial t; t.req = 0; t.accepted = 0; t.sent = 0;
  int want = 2 + (int)r.below(2);
  while (gl_popc(t.req) < want) t.req |= (uint8_t)(1u << r.below(CL_NSKILL));
  for (int i = 0; i < GL_MAXP; i++) {
    if ((int)r.below(100) < CL_ACCEPT_PCT) t.accepted |= (uint16_t)(1u << i);
  }
  for (int i = 0; i < GL_MAXP; i++) if ((t.accepted & (1u << i)) && (sk[i] & t.req)) t.sent |= (uint16_t)(1u << i);
  t.valid = (uint8_t)gl_valid_exists(t.req, sk, t.accepted);
  return t;
}

// delay (ms after the request was heard) at which participant i sends its profile: staggered like people answering
inline uint32_t cl_delay_ms(int run, int trial, int i) {
  CrowdRng r; r.seed(CL_SEED_BASE * 13UL + (uint32_t)run * 1000UL + (uint32_t)trial * 16UL + (uint32_t)i);
  return 500 + r.below(5500);        // 0.5 .. 6.0 s, inside the 9.5 s collection window
}

// score of one trial from the beacon's report (members as a 10-bit mask)
struct CrowdScore {
  uint8_t gotReport;
  uint8_t formed;          // valid group existed AND the reported group covers every requested skill
  uint8_t wrong;           // reported group has a member who did not send a profile, or a wrong leader
};

inline CrowdScore cl_score(const CrowdTrial &t, const uint8_t sk[GL_MAXP], bool gotRep, uint16_t repMembers, uint8_t repLeader) {
  CrowdScore s; s.gotReport = gotRep ? 1 : 0; s.formed = 0; s.wrong = 0;
  if (!gotRep) return s;
  if (repMembers == 0) return s;                                   // "no group": nothing claimed
  if (repMembers & ~t.sent) s.wrong = 1;                           // a member that never sent a profile
  GroupOut g = gl_form(t.req, sk, repMembers);
  if (g.leader != repLeader) s.wrong = 1;
  if (t.valid && g.covers && !s.wrong) s.formed = 1;
  return s;
}
