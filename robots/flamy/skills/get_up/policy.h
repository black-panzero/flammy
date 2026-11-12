// GENERATED from robots/flamy/skills/get_up/policy.json by skill_runtime.policy_header(). Do not edit.
#pragma once
#include <math.h>
#include "skill_policy.h"

static const uint8_t get_up_obs[] = {0};
static const uint8_t get_up_act[] = {0};
static const float get_up_gains[] = {NAN, NAN, NAN, NAN, NAN};
static const char* const get_up_tune_names[] = {"GETUP_HANDOVER_DEG", "GETUP_SETTLE_S", "SWING_ACCEL", "SWING_CATCH_DEG"};
static const float get_up_tune_values[] = {5.64959801f, 0.334539676f, 18.8714833f, 24.1342535f};
static const skills::Policy get_up_policy = {
  2, "get_up", skills::POLICY_GAINS, 9.0f,
  0, get_up_obs, 0, get_up_act,
  nullptr, 0, nullptr, nullptr, nullptr, nullptr,
  nullptr, nullptr, 0, 0,
  get_up_gains,
  get_up_tune_names, get_up_tune_values, 4,
};
