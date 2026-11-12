// GENERATED from robots/flamy/skills/balance/policy.json by skill_runtime.policy_header(). Do not edit.
#pragma once
#include <math.h>
#include "skill_policy.h"

static const uint8_t balance_obs[] = {0};
static const uint8_t balance_act[] = {0};
static const float balance_gains[] = {2.56572002f, 0.0f, 0.192295167f, 0.00705373598f, 0.000859466214f};
static const skills::Policy balance_policy = {
  1, "balance", skills::POLICY_GAINS, 9.0f,
  0, balance_obs, 0, balance_act,
  nullptr, 0, nullptr, nullptr, nullptr, nullptr,
  nullptr, nullptr, 0, 0,
  balance_gains,
  nullptr, nullptr, 0,
};
