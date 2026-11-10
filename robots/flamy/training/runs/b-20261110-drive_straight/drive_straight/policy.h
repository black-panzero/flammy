// GENERATED from robots/flamy/skills/drive_straight/policy.json by skill_runtime.policy_header(). Do not edit.
#pragma once
#include <math.h>
#include "skill_policy.h"

static const uint8_t drive_straight_obs[] = {0};
static const uint8_t drive_straight_act[] = {0};
static const float drive_straight_gains[] = {NAN, NAN, NAN, NAN, NAN};
static const skills::Policy drive_straight_policy = {
  7, "drive_straight", skills::POLICY_GAINS, 12.0f,
  0, drive_straight_obs, 0, drive_straight_act,
  nullptr, 0, nullptr, nullptr, nullptr, nullptr,
  nullptr, nullptr, 0, 0,
  drive_straight_gains,
};
