// Found by the walking search in sim/tune.cpp. In simulation: 0 falls in 280 walks on randomly varied robots and floors.
#pragma once
#include "gait.hpp"
static const GaitParams WALK = {3.026216f /* freq */, 0.041561f /* height */, 0.008834f /* lift */, 0.492794f /* swing */, 0.044727f /* sway */, 0.045456f /* swayPhase */, 0.584664f /* swaySquare */, 0.060460f /* spread */, 0.002673f /* footX */, 0.017042f /* lean */, 0.049502f /* kPitch */, 0.019931f /* kPitchD */, -0.017889f /* kStep */, 0.000036f /* kStepD */, 0.464130f /* kRoll */, 0.005706f /* kRollD */, 0.219535f /* armSwing */, 1.191520f /* strideGain */, 1.123792f /* turnGain */, 2.394675f /* sideGain */};
static const float MAX_FWD = 0.10f, MAX_BACK = 0.05f, MAX_SIDE = 0.0f, MAX_TURN = 0.8f;   // m/s and rad/s
