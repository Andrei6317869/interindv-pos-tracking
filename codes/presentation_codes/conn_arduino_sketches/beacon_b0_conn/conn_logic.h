// conn_logic.h  -  the connectivity layer of the beacon (Gate 2 extension), no Arduino dependencies.
// It sits ON TOP of group_logic.h, which is NOT changed: the group is still the skills-based group of gl_form
// (filter, accepted, covers). What this file adds is what the beacon can do with the links the participants report:
//
//   LINKS    each profile carries the ids its sender hears in the background (a 10-bit mask, bit id-1).
//            A link between two members exists if either of them reported the other.
//   LEADER   the member with the most links (links counted over all 10 ids); a tie goes to the lowest id.
//            (Same idea as the simulator's connectivity leader, claim C8 of the Gate 1 report.)
//   CONNECTED the members form ONE connected graph through links between members (a lone member counts as connected).
//   REACH    one untrained message-passing step: the leader "sees" its own skills plus the skills of its linked
//            members. reachAll = that view already holds every requested skill. This is a hand-written graph step,
//            NOT a trained GNN.
#pragma once
#include "group_logic.h"

#define CN_ALL 0x3FF            // ids 1..10
#define F_CONN 0x01             // flag in GO / REQ 'size': decide the leader by connectivity and check the links
#define F_TEST 0x02             // flag in GO / REQ 'size': scripted trial of the crowd board (boards play the 10 participants)

struct ConnOut {
  GroupOut g;                   // the skills-based group (gl_form)
  uint8_t leader;               // by most links, or GL_NONE
  uint8_t leaderLinks;
  uint8_t connected;            // 1 = members form one connected graph
  uint8_t reachMask;            // requested skills the leader sees after one message-passing step
  uint8_t reachAll;             // 1 = reachMask holds every requested skill
};

inline int cn_popc16(uint16_t v) { int n = 0; while (v) { n += v & 1; v >>= 1; } return n; }
inline int cn_links(uint16_t nbr, int idx) { return cn_popc16((uint16_t)(nbr & CN_ALL & ~(1u << idx))); }
inline bool cn_adj(const uint16_t nbr[GL_MAXP], int i, int j) {
  return i != j && (((nbr[i] >> j) & 1u) || ((nbr[j] >> i) & 1u));
}

inline uint8_t cn_connected(uint16_t members, const uint16_t nbr[GL_MAXP]) {
  if (members == 0) return 0;
  uint16_t seen = (uint16_t)(members & (uint16_t)(-(int)members));       // lowest member
  bool grow = true;
  while (grow) {
    grow = false;
    for (int i = 0; i < GL_MAXP; i++) {
      if (!((seen >> i) & 1u)) continue;
      for (int j = 0; j < GL_MAXP; j++) {
        if (((members >> j) & 1u) && !((seen >> j) & 1u) && cn_adj(nbr, i, j)) { seen |= (uint16_t)(1u << j); grow = true; }
      }
    }
  }
  return seen == members ? 1 : 0;
}

// skills[i], nbr[i] = skill mask and neighbour mask of id i+1; acceptedMask = profiles that arrived
inline ConnOut cn_form(uint8_t req, const uint8_t skills[GL_MAXP], uint16_t acceptedMask, const uint16_t nbr[GL_MAXP]) {
  ConnOut o;
  o.g = gl_form(req, skills, acceptedMask);
  o.leader = GL_NONE; o.leaderLinks = 0; o.connected = 0; o.reachMask = 0; o.reachAll = 0;
  if (o.g.members == 0) return o;
  int best = -1;
  for (int i = 0; i < GL_MAXP; i++) {                       // ascending id, so a tie keeps the lowest id
    if (!((o.g.members >> i) & 1u)) continue;
    int l = cn_links(nbr[i], i);
    if (l > best) { best = l; o.leader = (uint8_t)(i + 1); }
  }
  o.leaderLinks = (uint8_t)best;
  o.connected = cn_connected(o.g.members, nbr);
  int L = o.leader - 1;
  uint8_t seen = skills[L];
  for (int j = 0; j < GL_MAXP; j++) if (((o.g.members >> j) & 1u) && cn_adj(nbr, L, j)) seen |= skills[j];
  o.reachMask = (uint8_t)(seen & req);
  o.reachAll = (o.reachMask == req) ? 1 : 0;
  return o;
}
