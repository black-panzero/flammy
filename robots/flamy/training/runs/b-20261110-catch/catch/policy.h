// GENERATED from robots/flamy/skills/catch/policy.json by skill_runtime.policy_header(). Do not edit.
#pragma once
#include <math.h>
#include "skill_policy.h"

static const uint8_t catch_obs[] = {0};
static const uint8_t catch_act[] = {0};
static const float catch_gains[] = {NAN, NAN, NAN, NAN, NAN};
static const skills::Policy catch_policy = {
  8, "catch", skills::POLICY_GAINS, 9.0f,
  0, catch_obs, 0, catch_act,
  nullptr, 0, nullptr, nullptr, nullptr, nullptr,
  nullptr, nullptr, 0, 0,
  catch_gains,
};
