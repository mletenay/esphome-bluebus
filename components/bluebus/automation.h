#pragma once

#if defined(USE_ESP32) || defined(USE_ESP8266)

#include "esphome/core/automation.h"
#include "bluebus.h"

namespace esphome {
namespace bluebus {

/// bluebus.rescan: re-run the full recognition of all addresses.
template<typename... Ts> class RescanAction : public Action<Ts...>, public Parented<BlueBusComponent> {
 public:
  void play(const Ts &...x) override { this->parent_->start_discovery(); }
};

/// bluebus.power_cycle: switch the bus off for 1 s, on again, then re-run recognition.
template<typename... Ts> class PowerCycleAction : public Action<Ts...>, public Parented<BlueBusComponent> {
 public:
  void play(const Ts &...x) override { this->parent_->power_cycle(); }
};

/// bluebus.is_clear: all configured photocells online with the beam clear.
template<typename... Ts> class IsClearCondition : public Condition<Ts...>, public Parented<BlueBusComponent> {
 public:
  bool check(const Ts &...x) override { return !this->parent_->any_obstacle(); }
};

}  // namespace bluebus
}  // namespace esphome

#endif  // USE_ESP32 || USE_ESP8266
