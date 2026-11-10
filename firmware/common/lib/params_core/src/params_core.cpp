#include "params_core.h"

#include <math.h>
#include <string.h>

namespace params_core {

float clamp(const Def& d, float v) {
  if (v < d.min) return d.min;
  if (v > d.max) return d.max;
  return v;
}

Store::Store(const Def* table, uint8_t count) : table_(table), count_(count) {
  memset(index_, 0, sizeof index_);
  if (count_ > MAX_PARAMS) {
    count_ = MAX_PARAMS;
    valid_ = false;
  }
  for (uint8_t i = 0; i < count_; ++i) {
    const Def& d = table_[i];
    if (d.id == 0 || d.id > MAX_ID || index_[d.id] != 0 || !(d.min <= d.def && d.def <= d.max)) {
      valid_ = false;
      continue;
    }
    index_[d.id] = (uint8_t)(i + 1);
  }
  reset_defaults();
}

void Store::reset_defaults() {
  for (uint8_t i = 0; i < count_; ++i) v_[i] = table_[i].def;
}

const Def* Store::find(uint8_t id) const {
  if (id == 0 || id > MAX_ID || index_[id] == 0) return nullptr;
  return &table_[index_[id] - 1];
}

bool Store::set(uint8_t id, float v, float* applied) {
  const Def* d = find(id);
  if (!d) return false;
  const uint8_t i = (uint8_t)(index_[id] - 1);
  if (isfinite(v)) v_[i] = clamp(*d, v);
  if (applied) *applied = v_[i];
  return true;
}

float Store::get(uint8_t id) const {
  if (id == 0 || id > MAX_ID || index_[id] == 0) return 0.0f;
  return v_[index_[id] - 1];
}

}  // namespace params_core
