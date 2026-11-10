// GENERATED from robots/flamy/skills/balance/policy.json by skill_runtime.policy_header(). Do not edit.
#pragma once
#include <math.h>
#include "skill_policy.h"

static const uint8_t balance_obs[] = {0};
static const uint8_t balance_act[] = {0};
static const float balance_gains[] = {0.964258034f, 0.0f, 0.121418848f, 0.0359970283f, 0.000589983731f};
static const skills::Policy balance_policy = {
  1, "balance", skills::POLICY_GAINS, 9.0f,
  0, balance_obs, 0, balance_act,
  nullptr, 0, nullptr, nullptr, nullptr, nullptr,
  nullptr, nullptr, 0, 0,
  balance_gains,
  nullptr, nullptr, 0,
};
