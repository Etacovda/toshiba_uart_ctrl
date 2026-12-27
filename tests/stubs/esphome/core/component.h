// Test stand-ins for the few ESPHome parts the component uses. version 1.1.0  2026-12-28
#pragma once
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <string>
#include <utility>
#include <vector>
#define USE_SWITCH
#define USE_TEXT_SENSOR
#define USE_NUMBER
#define USE_SENSOR
#define USE_BINARY_SENSOR
namespace esphome {
extern uint32_t fake_ms;
inline uint32_t millis() { return fake_ms; }
inline uint16_t encode_uint16(uint8_t a, uint8_t b) { return (uint16_t(a) << 8) | b; }
struct PollingComponent {
  virtual void setup() {}
  virtual void loop() {}
  virtual void update() {}
  virtual void dump_config() {}
};
struct Entity {
  float state{-999};
  std::vector<float> history;  // only changes, as Home Assistant records them
  void publish_state(float v) {
    if (history.empty() || v != state) history.push_back(v);
    state = v;
  }
};
struct TextEntity {
  std::string state;
  std::vector<std::string> history;
  void publish_state(const std::string &v) { state = v; history.push_back(v); }
};
namespace text_sensor { using TextSensor = TextEntity; }
namespace switch_ { using Switch = Entity; }
namespace number { using Number = Entity; }
namespace sensor { using Sensor = Entity; }
namespace binary_sensor { using BinarySensor = Entity; }
}  // namespace esphome
#define SUB_(kind, type, name) \
  type *name##_##kind##_{nullptr};
#define SUB_SWITCH(n) SUB_(switch, switch_::Switch, n)
#define SUB_NUMBER(n) SUB_(number, number::Number, n)
#define SUB_TEXT_SENSOR(n) SUB_(text_sensor, text_sensor::TextSensor, n)
#define SUB_SENSOR(n) SUB_(sensor, sensor::Sensor, n)
#define SUB_BINARY_SENSOR(n) SUB_(binary_sensor, binary_sensor::BinarySensor, n)
