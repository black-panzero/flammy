// GENERATED from robots/flamy/skills/turn_right/policy.json by skill_runtime.policy_header(). Do not edit.
#pragma once
#include <math.h>
#include "skill_policy.h"

static const float turn_right_W0[] = {1.0f, 0.0f, 0.0f, -1.0f, 0.0f, 0.0f, 0.01f, 0.0f, 0.0f, 0.01f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, -1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, -1.0f};
static const float turn_right_b0[] = {0.0f, 0.0f, 1.0f, -1.0f, 0.0f, 0.0f, 0.0f, 0.0f};
static const float turn_right_W1[] = {-0.0806377996f, 0.000450490501f, 4.05441451f, 4.05441451f, 2.58112044f, -2.58112044f, 0.0543629082f, -0.0543629082f, -6.24827872f, 0.034906585f, 314.159265f, 314.159265f, 200.0f, -200.0f, 4.21234959f, -4.21234959f, 6.24827872f, -0.034906585f, -314.159265f, -314.159265f, -200.0f, 200.0f, -4.21234959f, 4.21234959f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, -50.0f, 50.0f, -0.0f, -0.0f, -0.0f, -0.0f, -0.0f, -0.0f, 50.0f, -50.0f};
static const float turn_right_b1[] = {-0.0f, -3.01014534f, -3.01014534f, -4.77060793f, -4.77060793f};
static const float turn_right_W2[] = {-2.78799711f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, -0.5f, -0.5f, -0.5f, -0.5f};
static const float turn_right_b2[] = {0.0f, -1.25f};
static const float turn_right_mean[] = {0.0f, 0.0f, 0.0f};
static const float turn_right_std[] = {1.0f, 1.0f, 1.0f};
static const float turn_right_scale[] = {1.0f, 1.0f};
static const float turn_right_offset[] = {0.0f, 0.0f};
static const skills::Layer turn_right_layers[] = {
  {turn_right_W0, turn_right_b0, 3, 8, skills::ACT_RELU},
  {turn_right_W1, turn_right_b1, 8, 5, skills::ACT_TANH},
  {turn_right_W2, turn_right_b2, 5, 2, skills::ACT_LINEAR},
};
static const uint8_t turn_right_obs[] = {10, 11, 2};
static const uint8_t turn_right_act[] = {3, 6};
static const float turn_right_gains[] = {NAN, NAN, NAN, NAN, NAN};
static const skills::Policy turn_right_policy = {
  5, "turn_right", skills::POLICY_MLP, 8.0f,
  3, turn_right_obs, 2, turn_right_act,
  turn_right_layers, 3, turn_right_mean, turn_right_std, turn_right_scale, turn_right_offset,
  nullptr, nullptr, 0, 0,
  turn_right_gains,
  nullptr, nullptr, 0,
};
