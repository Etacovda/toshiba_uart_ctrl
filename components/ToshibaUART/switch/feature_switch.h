// feature_switch.h  version 1.0.0  2026-12-28: silent mode, frost protection, night setback, boost, antibacteria
#pragma once

#include "esphome/components/switch/switch.h"
#include "../toshiba_uart.h"

namespace esphome {
namespace toshiba_uart {

class FeatureSwitch : public switch_::Switch, public Parented<ToshibaUART> {
 public:
  void set_feature(uint8_t feature) { this->feature_ = feature; }

 protected:
  void write_state(bool state) override { this->parent_->set_feature(this->feature_, state); }
  uint8_t feature_{0};
};

}  // namespace toshiba_uart
}  // namespace esphome
