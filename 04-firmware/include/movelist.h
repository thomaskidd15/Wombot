// The moves he knows. Poses: seconds, turn, tilt, hip, knee, ankle, arm (degrees). The get-ups were found in simulation (sim/moves.cpp).
#pragma once
#include "moves.hpp"
#include "getups.h"
#define SAME(id, title) static const Move id = {title, id##_P, id##_P, sizeof(id##_P) / sizeof(Pose)}
#define TWO(id, title) static const Move id = {title, id##_L, id##_R, sizeof(id##_L) / sizeof(Pose)}
static const Pose SIT_P[] = {{0.9f, 0, 2, 62, 104, 42, 40}, {0.4f, 0, 2, 62, 104, 42, 10}}; SAME(SIT, "sit");
static const Pose WAVE_R1[] = {{0.5f, 0, 1, 25, 50, 25, 140}, {0.3f, 0, 1, 25, 50, 25, 95}, {0.3f, 0, 1, 25, 50, 25, 140}, {0.3f, 0, 1, 25, 50, 25, 95}, {0.3f, 0, 1, 25, 50, 25, 140}, {0.6f, 0, 1, 25, 50, 25, 20}};
static const Pose WAVE_L1[] = {{0.5f, 0, 1, 25, 50, 25, 20}, {0.3f, 0, 1, 25, 50, 25, 20}, {0.3f, 0, 1, 25, 50, 25, 20}, {0.3f, 0, 1, 25, 50, 25, 20}, {0.3f, 0, 1, 25, 50, 25, 20}, {0.6f, 0, 1, 25, 50, 25, 20}};
static const Move WAVE = {"wave", WAVE_L1, WAVE_R1, 6};
static const Pose DANCE_L[] = {{0.35f, 8, 7, 22, 44, 22, 110}, {0.35f, -8, -6, 34, 68, 34, 0}, {0.35f, 8, 7, 22, 44, 22, 110}, {0.35f, -8, -6, 34, 68, 34, 0}, {0.35f, 0, 1, 40, 80, 40, 130}, {0.35f, 0, 1, 20, 40, 20, 0}, {0.35f, 0, 1, 40, 80, 40, 130}, {0.4f, 0, 1, 28, 56, 28, 20}};
static const Pose DANCE_R[] = {{0.35f, -8, -6, 34, 68, 34, 0}, {0.35f, 8, 7, 22, 44, 22, 110}, {0.35f, -8, -6, 34, 68, 34, 0}, {0.35f, 8, 7, 22, 44, 22, 110}, {0.35f, 0, 1, 40, 80, 40, 130}, {0.35f, 0, 1, 20, 40, 20, 0}, {0.35f, 0, 1, 40, 80, 40, 130}, {0.4f, 0, 1, 28, 56, 28, 20}};
TWO(DANCE, "dance");
SAME(GETUP_BACK, "getup_back"); SAME(GETUP_FRONT, "getup_front"); SAME(ROLL, "roll");
