// Generic parameter table + live store. Each robot supplies its own table
// (Flamy ids 1-31, other robots 32-127, see protocol/PROTOCOL.md "Parameters"
// and robots/<id>/robot.yaml `params:`). Pure C++, no heap.
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace params_core {

constexpr uint8_t ALL = 0xFF;       // PARAM_GET id: dump every param
constexpr uint8_t MAX_ID = 127;     // ids 1..127 (0 and 128..255 are never valid)
constexpr uint8_t MAX_PARAMS = 64;  // entries per robot table

struct Def {
  uint8_t id;
  const char* name;
  float def;
  float min;
  float max;
};

float clamp(const Def& d, float v);

// Live parameter values for one table. Reads of individual 32-bit floats are
// atomic on ESP32 (Xtensa / RISC-V), so the control task may read while the
// comms task writes; a parameter set is applied whole on the next control tick.
class Store {
 public:
  // table must outlive the store (static const array). Entries beyond
  // MAX_PARAMS and ids outside 1..MAX_ID are ignored (and reported by valid()).
  Store(const Def* table, uint8_t count);
  void reset_defaults();
  // Clamp to [min,max] and apply. NaN/inf are rejected (value unchanged).
  // Returns false for unknown ids. *applied receives the stored value.
  bool set(uint8_t id, float v, float* applied = nullptr);
  // Value for id, 0 for unknown ids.
  float get(uint8_t id) const;
  bool flag(uint8_t id) const { return get(id) >= 0.5f; }
  const Def* find(uint8_t id) const;
  bool known(uint8_t id) const { return find(id) != nullptr; }
  uint8_t count() const { return count_; }
  const Def& def(uint8_t index) const { return table_[index]; }
  // Table is well formed (ids unique, 1..MAX_ID, min <= def <= max).
  bool valid() const { return valid_; }

 private:
  const Def* table_;
  uint8_t count_;
  bool valid_ = true;
  uint8_t index_[MAX_ID + 1];  // id -> table index + 1 (0 = unknown)
  volatile float v_[MAX_PARAMS];
};

}  // namespace params_core
