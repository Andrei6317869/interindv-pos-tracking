// group_logic.h  -  the ONE group rule of the beacon (REQSU-08), no Arduino dependencies.
// Used by beacon_b0_poc.ino on the board, and compiled on a PC by conformance_cpp.cpp
// to check that the simulator (beacon_app_v6.html, function groupRule) gives the same answer.
//
//   participants have ids 1..10, skills are 8-bit masks (A..G = bits 0..6)
//   FILTER  a participant is only asked, and only answers, if it holds at least one requested skill
//   GROUP   = the participants that accepted AND passed the filter (their profile reached the beacon)
//   LEADER  = the member covering the most requested skills; a tie goes to the lowest id
//   COVERS  = the members' skills together include every requested skill, and the group has at least GL_MIN_GROUP people
#pragma once
#include <stdint.h>

#define GL_MAXP 10
#define GL_MIN_GROUP 1          // a single person who holds every requested skill is a valid group (same as the tested firmware)
#define GL_NONE 255

struct GroupOut {
  uint8_t size;
  uint8_t leader;               // id 1..10, or GL_NONE
  uint16_t members;             // bit (id-1) set for each member
  uint8_t unionMask;            // skills of all members together
  uint8_t covers;               // 1 = every requested skill is held by the group
};

inline int gl_popc(uint8_t v) { int n = 0; while (v) { n += v & 1; v >>= 1; } return n; }

// skills[i] = skill mask of participant id i+1; acceptedMask bit i = participant id i+1 accepted and its profile arrived
inline GroupOut gl_form(uint8_t req, const uint8_t skills[GL_MAXP], uint16_t acceptedMask) {
  GroupOut g;
  g.size = 0; g.leader = GL_NONE; g.members = 0; g.unionMask = 0; g.covers = 0;
  int best = 0;
  for (int i = 0; i < GL_MAXP; i++) {                       // ascending id, so a tie keeps the lowest id
    if (!(acceptedMask & (1u << i))) continue;
    if ((skills[i] & req) == 0) continue;                   // filter
    g.size++;
    g.members |= (uint16_t)(1u << i);
    g.unionMask |= skills[i];
    int cover = gl_popc(skills[i] & req);
    if (cover > best) { best = cover; g.leader = (uint8_t)(i + 1); }
  }
  g.covers = (g.size >= GL_MIN_GROUP && (g.unionMask & req) == req) ? 1 : 0;
  return g;
}

// ground truth used by the crowd board / simulator: does a valid group exist among those who accepted?
inline int gl_valid_exists(uint8_t req, const uint8_t skills[GL_MAXP], uint16_t acceptedMask) {
  return gl_form(req, skills, acceptedMask).covers;
}
