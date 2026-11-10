// GENERATED from robots/flamy/skills/turn_left/policy.json by skill_runtime.policy_header(). Do not edit.
#pragma once
#include <math.h>
#include "skill_policy.h"

static const float turn_left_W0[] = {1.0f, 0.0f, 0.0f, -1.0f, 0.0f, 0.0f, 0.01f, 0.0f, 0.0f, 0.01f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, -1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, -1.0f};
static const float turn_left_b0[] = {0.0f, 0.0f, 1.0f, -1.0f, 0.0f, 0.0f, 0.0f, 0.0f};
static const float turn_left_W1[] = {-0.0837135504f, 0.000467673466f, 4.2090612f, 4.2090612f, -2.67957158f, 2.67957158f, -0.0127562812f, 0.0127562812f, -6.24827872f, 0.034906585f, 314.159265f, 314.159265f, -200.0f, 200.0f, -0.95211349f, 0.95211349f, 6.24827872f, -0.034906585f, -314.159265f, -314.159265f, 200.0f, -200.0f, 0.95211349f, -0.95211349f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 50.0f, -50.0f, -0.0f, -0.0f, -0.0f, -0.0f, -0.0f, -0.0f, -50.0f, 50.0f};
static const float turn_left_b1[] = {-0.0f, -8.22550936f, -8.22550936f, -3.10687632f, -3.10687632f};
static const float turn_left_W2[] = {2.91227411f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, -0.5f, -0.5f, -0.5f, -0.5f};
static const float turn_left_b2[] = {0.0f, -1.25f};
static const float turn_left_mean[] = {0.0f, 0.0f, 0.0f};
static const float turn_left_std[] = {1.0f, 1.0f, 1.0f};
static const float turn_left_scale[] = {1.0f, 1.0f};
static const float turn_left_offset[] = {0.0f, 0.0f};
static const skills::Layer turn_left_layers[] = {
  {turn_left_W0, turn_left_b0, 3, 8, skills::ACT_RELU},
  {turn_left_W1, turn_left_b1, 8, 5, skills::ACT_TANH},
  {turn_left_W2, turn_left_b2, 5, 2, skills::ACT_LINEAR},
};
static const uint8_t turn_left_obs[] = {10, 11, 2};
static const uint8_t turn_left_act[] = {3, 6};
static const float turn_left_gains[] = {NAN, NAN, NAN, NAN, NAN};
static const skills::Policy turn_left_policy = {
  4, "turn_left", skills::POLICY_MLP, 8.0f,
  3, turn_left_obs, 2, turn_left_act,
  turn_left_layers, 3, turn_left_mean, turn_left_std, turn_left_scale, turn_left_offset,
  nullptr, nullptr, 0, 0,
  turn_left_gains,
  nullptr, nullptr, 0,
};
