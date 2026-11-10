// GENERATED from robots/flamy/skills/rest_down/policy.json by skill_runtime.policy_header(). Do not edit.
#pragma once
#include <math.h>
#include "skill_policy.h"

static const uint8_t rest_down_obs[] = {0};
static const uint8_t rest_down_act[] = {0};
static const float rest_down_gains[] = {NAN, NAN, NAN, NAN, NAN};
static const char* const rest_down_tune_names[] = {"REST_LEAN_DEG", "REST_LEAN_S", "REST_TOUCH_DEG"};
static const float rest_down_tune_values[] = {7.75623405f, 0.200498102f, 4.14110745f};
static const skills::Policy rest_down_policy = {
  3, "rest_down", skills::POLICY_GAINS, 9.0f,
  0, rest_down_obs, 0, rest_down_act,
  nullptr, 0, nullptr, nullptr, nullptr, nullptr,
  nullptr, nullptr, 0, 0,
  rest_down_gains,
  rest_down_tune_names, rest_down_tune_values, 3,
};
