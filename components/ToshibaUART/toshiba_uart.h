// toshiba_uart.h  version 1.4.0  2026-12-28
#pragma once

#include "esphome/core/component.h"
#include "esphome/components/uart/uart.h"
#include "esphome/core/defines.h"
#include "frame_reader.h"
#ifdef USE_BINARY_SENSOR
#include "esphome/components/binary_sensor/binary_sensor.h"
#endif
#ifdef USE_SENSOR
#include "esphome/components/sensor/sensor.h"
#endif
#ifdef USE_TEXT_SENSOR
#include "esphome/components/text_sensor/text_sensor.h"
#endif
#ifdef USE_SWITCH
#include "esphome/components/switch/switch.h"
#endif
#ifdef USE_NUMBER
#include "esphome/components/number/number.h"
#endif


namespace esphome {
namespace toshiba_uart {

const uint8_t  MSG_STRUCT_START[2] = {0xF0, 0xF0};
const uint8_t  MSG_STRUCT_END      = 0xA0;

const uint8_t  MSG_ID_HEADER_REMOTE = 0x60;
const uint8_t  MSG_ID_SECONDARY_REMOTE = 0x61;
const uint8_t  MSG_ID_PUMP = 0x70;
const uint8_t  MSG_ID_BROADCAST = 0xFF;

// Never send E0:61:.. messages. They are the main wall controller's own, and a second sender of them
// makes it report E09 (two main controllers), which stops the system. Seen 2026-12-28 with 1.2.0 and 1.3.0.
// What a real second wall controller sends when it starts (logs_from_uart, 21:48:07), then the last one every 30 s.
const uint8_t REGISTER_STEPS = 4;
const uint8_t INST_REGISTER[REGISTER_STEPS][15] = {
  {0xF0, 0xF0, 0x0A, 0x61, 0x70, 0xE0, 0x41, 0x0D, 0x09, 0xA0},
  {0xF0, 0xF0, 0x0A, 0x61, 0x70, 0xE0, 0x41, 0x0A, 0x06, 0xA0},
  {0xF0, 0xF0, 0x0A, 0x61, 0x70, 0xE0, 0x41, 0x0F, 0x0B, 0xA0},
  {0xF0, 0xF0, 0x0F, 0x61, 0x70, 0xE0, 0x41, 0x0C, 0x81, 0x00, 0x00, 0x48, 0x00, 0xD6, 0xA0},
};

// send_message() puts in the address this controller is using.
const uint8_t  INST_ZONE1_ON[11]      = {0xF0, 0xF0, 0x0B, 0x60, 0x70, 0xE0, 0x01, 0x21, 0x03, 0xE0, 0xA0};
// 0x02 is what the wall controller sends. 0x0A, used before 1.3.0, turned hot water off as well.
const uint8_t  INST_ZONE1_OFF[11]     = {0xF0, 0xF0, 0x0B, 0x60, 0x70, 0xE0, 0x01, 0x21, 0x02, 0xDF, 0xA0};
const uint8_t  INST_HOTWATER_ON[11]   = {0xF0, 0xF0, 0x0B, 0x60, 0x70, 0xE0, 0x01, 0x21, 0x0C, 0xE9, 0xA0};
const uint8_t  INST_HOTWATER_OFF[11]  = {0xF0, 0xF0, 0x0B, 0x60, 0x70, 0xE0, 0x01, 0x21, 0x08, 0xE5, 0xA0}; 
const uint8_t  INST_AUTO_ON[12]       = {0xF0, 0xF0, 0x0C, 0x60, 0x70, 0xE0, 0x01, 0x24, 0x01, 0x01, 0xE3, 0xA0};
const uint8_t  INST_AUTO_OFF[12]      = {0xF0, 0xF0, 0x0C, 0x60, 0x70, 0xE0, 0x01, 0x24, 0x01, 0x00, 0xE2, 0xA0};
// Cooling/Heating mode commands - captured from actual Toshiba wall controller
// Uses 0x01:0x22 register with 0x05:0x05 for cooling, 0x06:0x06 for heating
const uint8_t  INST_COOLING_MODE_ON[12]   = {0xF0, 0xF0, 0x0C, 0x60, 0x70, 0xE0, 0x01, 0x22, 0x05, 0x05, 0xE9, 0xA0};
const uint8_t  INST_HEATING_MODE_ON[12]   = {0xF0, 0xF0, 0x0C, 0x60, 0x70, 0xE0, 0x01, 0x22, 0x06, 0x06, 0xEB, 0xA0};

// Feature commands and status bits as documented for this generation (R410A) by
// https://github.com/makusets/esphome-toshiba-ab, docs/estia_first_gen_protocol.md
const uint8_t  INST_FROST_ON[12] = {0xF0, 0xF0, 0x0C, 0x60, 0x70, 0xE0, 0x01, 0x24, 0x02, 0x02, 0xE5, 0xA0};
const uint8_t  INST_FROST_OFF[12] = {0xF0, 0xF0, 0x0C, 0x60, 0x70, 0xE0, 0x01, 0x24, 0x02, 0x00, 0xE3, 0xA0};
const uint8_t  INST_SILENT_ON[12] = {0xF0, 0xF0, 0x0C, 0x60, 0x70, 0xE0, 0x01, 0x24, 0x04, 0x04, 0xE9, 0xA0};
const uint8_t  INST_SILENT_OFF[12] = {0xF0, 0xF0, 0x0C, 0x60, 0x70, 0xE0, 0x01, 0x24, 0x04, 0x00, 0xE5, 0xA0};
const uint8_t  INST_NIGHT_ON[12] = {0xF0, 0xF0, 0x0C, 0x60, 0x70, 0xE0, 0x01, 0x24, 0x88, 0x08, 0x71, 0xA0};
const uint8_t  INST_NIGHT_OFF[12] = {0xF0, 0xF0, 0x0C, 0x60, 0x70, 0xE0, 0x01, 0x24, 0x88, 0x00, 0x69, 0xA0};
const uint8_t  INST_BOOST_ON[12] = {0xF0, 0xF0, 0x0C, 0x60, 0x70, 0xE0, 0x01, 0x24, 0x10, 0x10, 0x01, 0xA0};
const uint8_t  INST_BOOST_OFF[12] = {0xF0, 0xF0, 0x0C, 0x60, 0x70, 0xE0, 0x01, 0x24, 0x10, 0x00, 0xF1, 0xA0};
const uint8_t  INST_ANTIBACTERIA_ON[12] = {0xF0, 0xF0, 0x0C, 0x60, 0x70, 0xE0, 0x01, 0x24, 0x60, 0x20, 0x61, 0xA0};
const uint8_t  INST_ANTIBACTERIA_OFF[12] = {0xF0, 0xF0, 0x0C, 0x60, 0x70, 0xE0, 0x01, 0x24, 0x60, 0x00, 0x41, 0xA0};


#define MSG_ID_ME = MSG_ID_HEADER_REMOTE

struct SwitchRequest;

class ToshibaUART : public uart::UARTDevice, public PollingComponent {
  public:

  #ifdef USE_BINARY_SENSOR
    SUB_BINARY_SENSOR(pump_onoff)
    SUB_BINARY_SENSOR(heat_pump_heating)
    SUB_BINARY_SENSOR(heat_resistor_heating)
    SUB_BINARY_SENSOR(heat_pump_onoff)
    SUB_BINARY_SENSOR(hotwater_pump_heating)
    SUB_BINARY_SENSOR(hotwater_resistor_heating)
    SUB_BINARY_SENSOR(hotwater_pump_onoff)
    SUB_BINARY_SENSOR(water_pump)
    SUB_BINARY_SENSOR(external_booster)
  #endif

  #ifdef USE_SENSOR
    SUB_SENSOR(zone1_water_temp)
    SUB_SENSOR(header_ambient_temp)
    SUB_SENSOR(condensed_temp)
    SUB_SENSOR(inlet_temp)
    SUB_SENSOR(outlet_temp)
    SUB_SENSOR(heater_outlet_temp)
    SUB_SENSOR(hw_cylinder_temp)
    SUB_SENSOR(mixing_valve)
    SUB_SENSOR(low_pressure)
    SUB_SENSOR(heat_exchange_temp)
    SUB_SENSOR(outside_air_temp)
    SUB_SENSOR(discharge_temp)
    SUB_SENSOR(suction_temp)
    SUB_SENSOR(heat_sink_temp)
    SUB_SENSOR(oudoor_unit_current)
    SUB_SENSOR(heat_exchanger_oil_temp)
    SUB_SENSOR(compressor_freq)
    SUB_SENSOR(fan_rpm)
    SUB_SENSOR(outdoor_pmv)
    SUB_SENSOR(discharge_pressure)
    SUB_SENSOR(micro_computer_energized_uptime)
    SUB_SENSOR(hw_compressor_uptime)
    SUB_SENSOR(cooling_compressor_uptime)
    SUB_SENSOR(heating_compressor_uptime)
    SUB_SENSOR(ac_pump_uptime)
    SUB_SENSOR(hw_cylinder_heater_operation_uptime)
    SUB_SENSOR(backup_heater_operation_uptime)
    SUB_SENSOR(booster_heater_operation_uptime)
    SUB_SENSOR(damaged_messages)
  #endif
  
  #ifdef USE_TEXT_SENSOR
    SUB_TEXT_SENSOR(status)
    SUB_TEXT_SENSOR(fault)
  #endif

  #ifdef USE_SWITCH
    SUB_SWITCH(zone1_switch)
    SUB_SWITCH(hotwater_switch)
    SUB_SWITCH(auto_mode_switch)
    SUB_SWITCH(cooling_mode_switch)
    SUB_SWITCH(frost_protection)
    SUB_SWITCH(silent_mode)
    SUB_SWITCH(night_setback)
    SUB_SWITCH(hotwater_boost)
    SUB_SWITCH(antibacteria)
  #endif
  
  #ifdef USE_NUMBER
    SUB_NUMBER(zone1_target_temp)
    SUB_NUMBER(hotwater_target_temp)
  #endif

    void setup() override;
    void loop() override;
    void update() override;
    void dump_config() override;

    void publish_states() ;
    void set_zone1_target_temp(float value);
    void set_hotwater_target_temp(float value);
    uint8_t return_checksum(uint8_t msg[], int len);
    void set_cooling_mode(bool state); //WIP
    void set_auto_mode(bool state);
    void set_zone1_state(bool state);
    void set_hotwater_state(bool state);
    void request_data(uint8_t request_code);
    void set_feature(uint8_t feature, bool state);
    sensor::Sensor *polled_sensor(uint8_t index);
    void handle_fault(uint8_t code);
    void send_zone1_target();
    void check_targets();
    void queue_command(const uint8_t* cmd, int len);
    void process_command_queue();
    void read_messages();
    void set_second_controller(bool second) { this->second_controller_ = second; }
    void send_message(const uint8_t *data, int len);
    bool ready_to_send();
    void check_registration();
    void request_reading();
    bool second_controller_{true};
    void handle_message(const uint8_t *msg, int msg_len);
    void request_switch(SwitchRequest &request, bool state, bool actual);
    bool check_switch(SwitchRequest &request, bool actual);
    void check_switches();
    bool status_confirmed(const uint8_t *state);
    bool change_expected(const uint8_t *state);
    const char *status_text();
    void publish_status_text();
    
    uint8_t  INST_SET_ZONE1_TEMP[15]    = {0xF0, 0xF0, 0x0F, 0x60, 0x70, 0xE0, 0x01, 0x23, 0x02, 0x6E, 0x66, 0xA2, 0x6E, 0xC9, 0xA0};
    uint8_t  INST_SET_HOTWATER_TEMP[15] = {0xF0, 0xF0, 0x0F, 0x60, 0x70, 0xE0, 0x01, 0x23, 0x08, 0x00, 0x00, 0xA0, 0x00, 0x8B, 0xA0};
    uint8_t  INST_REQUEST_DATA[12]       = {0xF0, 0xF0, 0x0C, 0x60, 0x70, 0xE0, 0x41, 0x5C, 0x70, 0x00, 0x8B, 0xA0};
};


}  // namespace toshiba_uart
}  // namespace esphome
