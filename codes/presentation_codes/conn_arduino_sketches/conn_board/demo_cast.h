// demo_cast.h - the scripted people of the live demo (connectivity version), shared by conn_board.ino and the PC check.
// No Arduino code. Task of the demo: A, C, E (mask 0x15). The watch is id 9 with {A,C} (0x05).
//
//   id  skills   played by  policy                      what it shows
//   1   {B,D}    R1         would accept                not relevant to A,C,E -> filter: stays silent
//   2   {E,F}    R1         accepts                     relevant, covers 1 of 3 -> member
//   3   {A,G}    R2         REJECTS                     relevant but refuses -> sends nothing (consent)
//   4   {C,G}    R2         accepts                     relevant, covers 1 of 3 -> member
//   9   {A,C}    watch      the human taps ACCEPT       covers 2 of 3 -> leader (clear imbalance)
//
// LINKS (who hears whom in the background; scripted so that the demo is repeatable):
//     1-2   2-4   2-9   4-9   3-4          ids 5..8 and 10 are not in the demo
//   links per person:  1 -> 1,   2 -> 3,   3 -> 1,   4 -> 3,   9 (watch) -> 2
//   The beacon builds the graph from the neighbour masks inside the profiles and picks the leader by MOST LINKS
//   (tie = lowest id), so the leader is person 2, not the watch, although the watch covers the most skills.
//
// Expected report after the human taps ACCEPT (task A,C,E): group {2, 4, 9}, leader 2 (3 links, ties with 4), linked: yes, covers A,C,E.
// If the human rejects or does not answer: group {2, 4}, leader 2, linked: yes, missing A.
// A task with B and G (for example B,G): group {1, 4}, 1 and 4 do not hear each other -> linked: no (the beacon flags it).
#pragma once
#include <stdint.h>

#define DEMO_N 4                       // scripted people on the two boards
static const uint8_t DEMO_ID[DEMO_N]     = {1, 2, 3, 4};
static const uint8_t DEMO_SKILLS[DEMO_N] = {0x0A, 0x30, 0x41, 0x44};   // {B,D} {E,F} {A,G} {C,G}
static const uint8_t DEMO_ACCEPT[DEMO_N] = {1, 1, 0, 1};               // 0 = this person refuses
static const uint8_t DEMO_BOARD[DEMO_N]  = {1, 1, 2, 2};               // which board (R1 or R2) plays this person
static const uint16_t DEMO_DELAY_MS[DEMO_N] = {1200, 1800, 1500, 2200}; // answer delay after hearing the request
#define NB(id) ((uint16_t)(1u << ((id) - 1)))
static const uint16_t DEMO_NBR[DEMO_N] = { NB(2), (uint16_t)(NB(1) | NB(4) | NB(9)), NB(4), (uint16_t)(NB(2) | NB(3) | NB(9)) };   // neighbour masks (bit id-1)
static const uint16_t DEMO_WATCH_NBR = (uint16_t)(NB(2) | NB(4));                       // the watch hears 2 and 4
static const uint8_t DEMO_WATCH_SKILLS = 0x05;                         // {A,C}
static const uint8_t DEMO_TASK = 0x15;                                 // {A,C,E}
