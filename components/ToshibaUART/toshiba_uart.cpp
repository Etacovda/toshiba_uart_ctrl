// toshiba_uart.cpp  version 1.4.0  2026-12-28
#include "esphome/core/log.h"
#include "toshiba_uart.h"
#include <cstring>
#include <string>

namespace esphome {
namespace toshiba_uart {

// Command queue with acknowledgment-based flow control
// Commands are sent, then we wait for ack (80:A1) before sending next
const uint32_t COMMAND_TIMEOUT_MS = 3000;     // Timeout waiting for ack
const uint32_t MIN_COMMAND_GAP_MS = 300;      // Minimum gap between commands
const int MAX_QUEUED_COMMANDS = 10;
const int MAX_COMMAND_LENGTH = 16;

struct QueuedCommand {
  uint8_t data[MAX_COMMAND_LENGTH];
  int length;
  bool valid;
};

QueuedCommand command_queue[MAX_QUEUED_COMMANDS];
int queue_head = 0;
int queue_tail = 0;
uint32_t last_command_time = 0;
bool command_pending = false;       // True when waiting for acknowledgment
uint32_t command_sent_time = 0;     // When the pending command was sent

// Values the pump gives when asked. The counters are in units of 100 h.
struct PolledSensor {
  uint8_t code;
  float scale;
};
const uint8_t POLLED_COUNT = 27;
const uint8_t FIRST_COUNTER = 19;
const PolledSensor POLLED[POLLED_COUNT] = {
  {0x03, 1.0f},  // header_ambient_temp
  {0x04, 1.0f},  // condensed_temp
  {0x06, 1.0f},  // inlet_temp
  {0x07, 1.0f},  // outlet_temp
  {0x08, 1.0f},  // heater_outlet_temp
  {0x0A, 1.0f},  // hw_cylinder_temp
  {0x0B, 1.0f},  // mixing_valve
  {0x0E, 0.1f},  // low_pressure
  {0x60, 1.0f},  // heat_exchange_temp
  {0x61, 1.0f},  // outside_air_temp
  {0x62, 1.0f},  // discharge_temp
  {0x63, 1.0f},  // suction_temp
  {0x65, 1.0f},  // heat_sink_temp
  {0x6A, 0.1f},  // oudoor_unit_current
  {0x6D, 1.0f},  // heat_exchanger_oil_temp
  {0x70, 1.0f},  // compressor_freq
  {0x72, 1.0f},  // fan_rpm
  {0x74, 10.0f},  // outdoor_pmv
  {0x7A, 0.1f},  // discharge_pressure
  {0xF0, 100.0f},  // micro_computer_energized_uptime
  {0xF1, 100.0f},  // hw_compressor_uptime
  {0xF2, 100.0f},  // cooling_compressor_uptime
  {0xF3, 100.0f},  // heating_compressor_uptime
  {0xF4, 100.0f},  // ac_pump_uptime
  {0xF5, 100.0f},  // hw_cylinder_heater_operation_uptime
  {0xF6, 100.0f},  // backup_heater_operation_uptime
  {0xF7, 100.0f},  // booster_heater_operation_uptime
};
const uint8_t MAX_UNAVAILABLE = 3;      // stop asking after this many "not available" answers in a row
uint8_t unavailable[POLLED_COUNT];
uint8_t next_reading = 0;
uint8_t next_counter = FIRST_COUNTER;
uint8_t updates_since_counter = 0;
int asked_index = -1;                   // the value we are waiting for, or -1

static const char *TAG = "toshiba";

FrameReader reader;
uint32_t rejected_logged = 0;

// Shortest messages that hold every byte handle_message() reads from them.
const uint8_t MIN_STATUS_LENGTH = 15;
const uint8_t MIN_SENSOR_LENGTH = 12;

// The two status bytes that hold the switches. An unexpected change in them is held until the next
// status message agrees: up to 30 s, when the wall controller next asks. The pump is not asked from here.
const uint8_t STATE_BYTES = 2;
uint8_t shown_state[STATE_BYTES];
bool shown_state_known = false;
uint8_t held_state[STATE_BYTES];
bool state_held = false;

// As a second controller (address 0x61) this registers with the pump and checks in every 30 s, as a real one
// does; without the check-ins the pump reports E03. If the pump does not accept it within REGISTER_LIMIT_MS,
// messages go out from the main controller's address as before 1.4.0, with no check-ins.
uint8_t my_address = MSG_ID_SECONDARY_REMOTE;
bool registered = false;
uint8_t register_step = 0;
uint32_t register_started = 0;
uint32_t register_sent = 0;
uint8_t missed_check_ins = 0;
const uint32_t REGISTER_LIMIT_MS = 90000;
const uint32_t REGISTER_RETRY_MS = 1000;
const uint32_t CHECK_IN_MS = 30000;
const uint8_t MAX_MISSED_CHECK_INS = 3;
bool reading_due = false;

uint32_t last_pump_time = 0;
const uint32_t PUMP_TIMEOUT_MS = 100000;  // it normally sends something every 5 s

float zone1_target_temp_prev = 0;
float zone1_target_temp = 0;
float zone1_water_temp_prev = 0;
float zone1_water_temp = 0;
float hotwater_temp_prev = 0;
float hotwater_temp = 0;

// A target set while Zone 1 or hot water is off is kept here and sent once it is on.
float wanted_zone1_target_temp = 0;
bool wanted_zone1_cooling = false;      // the mode it was meant for
float wanted_hotwater_water_temp = 0;

// The last Zone 1 target sent, until the pump confirms it.
bool zone1_target_pending = false;
float zone1_target_sent = 0;
uint32_t zone1_target_time = 0;
uint8_t zone1_target_retries = 0;

bool auto_mode_active;

bool zone1_pumpin;
bool heat_resistor_heating;
bool zone1_active;

bool hotwater_pumpin;
bool hotwater_resistor_heating;
bool hotwater_active;

bool cooling_mode;
bool heating_mode;

bool water_pump;
bool external_booster;
bool frost_protection;
bool silent_mode;
bool night_setback;
bool hotwater_boost;
bool antibacteria;

char fault_text[8] = "";                // empty until the pump has said
bool fault_active = false;

// A switch keeps showing what was asked for until the pump confirms it. Messages that still give the
// old state do not turn it back; the command is sent again, and only after the last try does the
// switch return to the pump's real state.
struct SwitchRequest {
  const char *name;
  const uint8_t *on_command;
  const uint8_t *off_command;
  uint8_t command_length;
  uint32_t min_interval_ms;  // shortest time between two commands
  bool pending;
  bool target;
  bool sent;                 // the command for this target has been sent
  uint32_t sent_time;
  uint8_t retries;
};
const uint32_t SWITCH_RETRY_MS = 5000;
const uint8_t SWITCH_MAX_RETRIES = 5;
SwitchRequest zone1_request = {"Zone 1", INST_ZONE1_ON, INST_ZONE1_OFF, sizeof(INST_ZONE1_ON), 0};
SwitchRequest hotwater_request = {"Hot water", INST_HOTWATER_ON, INST_HOTWATER_OFF, sizeof(INST_HOTWATER_ON), 0};
SwitchRequest auto_request = {"Auto mode", INST_AUTO_ON, INST_AUTO_OFF, sizeof(INST_AUTO_ON), 0};
SwitchRequest cooling_request = {"Cooling mode", INST_COOLING_MODE_ON, INST_HEATING_MODE_ON, sizeof(INST_COOLING_MODE_ON), 5000};

SwitchRequest feature_requests[] = {
  {"Frost protection", INST_FROST_ON, INST_FROST_OFF, sizeof(INST_FROST_ON), 0},
  {"Silent mode", INST_SILENT_ON, INST_SILENT_OFF, sizeof(INST_SILENT_ON), 0},
  {"Night setback", INST_NIGHT_ON, INST_NIGHT_OFF, sizeof(INST_NIGHT_ON), 0},
  {"Hot water boost", INST_BOOST_ON, INST_BOOST_OFF, sizeof(INST_BOOST_ON), 0},
  {"Antibacteria", INST_ANTIBACTERIA_ON, INST_ANTIBACTERIA_OFF, sizeof(INST_ANTIBACTERIA_ON), 0},
};
bool *const FEATURE_STATES[] = {&frost_protection, &silent_mode, &night_setback, &hotwater_boost, &antibacteria};
const uint8_t FEATURE_COUNT = 5;

void ToshibaUART::setup() {
  if (!this->second_controller_) {
    my_address = MSG_ID_HEADER_REMOTE;
    registered = true;
  }
}

void ToshibaUART::send_message(const uint8_t *data, int len) {
  uint8_t out[MAX_COMMAND_LENGTH];
  memcpy(out, data, len);
  out[3] = my_address;
  out[len - 2] = return_checksum(out, len);
  this->write_array(out, len);
  this->flush();
}

// Waits for a gap, so as not to talk over the wall controller or the pump.
bool ToshibaUART::ready_to_send() { return available() == 0 && reader.quiet(millis()); }

void ToshibaUART::check_registration() {
  if (my_address != MSG_ID_SECONDARY_REMOTE || last_pump_time == 0 || command_pending)
    return;
  const uint32_t now = millis();
  if (register_started == 0)
    register_started = now;
  if (!registered && now - register_started > REGISTER_LIMIT_MS) {
    ESP_LOGW(TAG, "The pump did not accept a second controller, using the main controller's address");
    my_address = MSG_ID_HEADER_REMOTE;
    registered = true;
    return;
  }
  if (now - register_sent < (registered ? CHECK_IN_MS : REGISTER_RETRY_MS) || !ready_to_send())
    return;
  if (registered && ++missed_check_ins > MAX_MISSED_CHECK_INS) {
    ESP_LOGW(TAG, "No answer to the last check-ins, registering again");
    registered = false;
    register_step = 0;
    register_started = now;
  }
  const uint8_t *message = INST_REGISTER[registered ? REGISTER_STEPS - 1 : register_step];
  send_message(message, message[2]);
  register_sent = now;
  last_command_time = now;
}

sensor::Sensor *ToshibaUART::polled_sensor(uint8_t index) {
  switch (index) {
    case 0: return this->header_ambient_temp_sensor_;
    case 1: return this->condensed_temp_sensor_;
    case 2: return this->inlet_temp_sensor_;
    case 3: return this->outlet_temp_sensor_;
    case 4: return this->heater_outlet_temp_sensor_;
    case 5: return this->hw_cylinder_temp_sensor_;
    case 6: return this->mixing_valve_sensor_;
    case 7: return this->low_pressure_sensor_;
    case 8: return this->heat_exchange_temp_sensor_;
    case 9: return this->outside_air_temp_sensor_;
    case 10: return this->discharge_temp_sensor_;
    case 11: return this->suction_temp_sensor_;
    case 12: return this->heat_sink_temp_sensor_;
    case 13: return this->oudoor_unit_current_sensor_;
    case 14: return this->heat_exchanger_oil_temp_sensor_;
    case 15: return this->compressor_freq_sensor_;
    case 16: return this->fan_rpm_sensor_;
    case 17: return this->outdoor_pmv_sensor_;
    case 18: return this->discharge_pressure_sensor_;
    case 19: return this->micro_computer_energized_uptime_sensor_;
    case 20: return this->hw_compressor_uptime_sensor_;
    case 21: return this->cooling_compressor_uptime_sensor_;
    case 22: return this->heating_compressor_uptime_sensor_;
    case 23: return this->ac_pump_uptime_sensor_;
    case 24: return this->hw_cylinder_heater_operation_uptime_sensor_;
    case 25: return this->backup_heater_operation_uptime_sensor_;
    case 26: return this->booster_heater_operation_uptime_sensor_;
    default: return nullptr;
  }
}

void ToshibaUART::request_switch(SwitchRequest &request, bool state, bool actual) {
  if (!shown_state_known) {
    ESP_LOGW(TAG, "%s: ignored, the pump has not reported its state yet", request.name);
    return;
  }
  const bool already = request.pending ? request.target == state : actual == state;
  if (!already) {
    request.pending = true;
    request.target = state;
    request.sent = false;
    request.retries = 0;
    check_switch(request, actual);  // sends it now, unless this switch was changed too recently
  }
  publish_states();
}

// Sends, confirms, repeats or gives up on one switch. Returns true when it gave up.
bool ToshibaUART::check_switch(SwitchRequest &request, bool actual) {
  if (!request.pending)
    return false;
  // Starting Zone 1 before the mode change has taken would run the pump in the old mode.
  if (&request == &zone1_request && request.target && !request.sent && cooling_request.pending)
    return false;
  const uint32_t since = millis() - request.sent_time;
  if (!request.sent) {
    if (!registered)
      return false;
    if (request.sent_time != 0 && since < request.min_interval_ms)
      return false;
  } else {
    if (actual == request.target) {
      ESP_LOGI(TAG, "%s: %s confirmed", request.name, request.target ? "on" : "off");
      request.pending = false;
      return false;
    }
    if (since < SWITCH_RETRY_MS)
      return false;
    if (request.retries >= SWITCH_MAX_RETRIES) {
      ESP_LOGE(TAG, "%s: pump did not switch after %d tries, giving up", request.name, request.retries + 1);
      request.pending = false;
      return true;
    }
    request.retries++;
    ESP_LOGW(TAG, "%s: not confirmed, sending again (%d/%d)", request.name, request.retries, SWITCH_MAX_RETRIES);
  }
  ESP_LOGI(TAG, "%s: sending %s", request.name, request.target ? "on" : "off");
  queue_command(request.target ? request.on_command : request.off_command, request.command_length);
  request.sent = true;
  request.sent_time = millis();
  return false;
}

void ToshibaUART::check_switches() {
  bool gave_up = check_switch(cooling_request, cooling_mode);
  if (gave_up && zone1_request.pending && zone1_request.target && !zone1_request.sent) {
    ESP_LOGE(TAG, "Zone 1: not switched on, because the mode change failed");
    zone1_request.pending = false;
  }
  gave_up |= check_switch(zone1_request, zone1_active);
  gave_up |= check_switch(hotwater_request, hotwater_active);
  gave_up |= check_switch(auto_request, auto_mode_active);
  for (uint8_t n = 0; n < FEATURE_COUNT; n++)
    gave_up |= check_switch(feature_requests[n], *FEATURE_STATES[n]);
  if (gave_up)
    publish_states();
}

void ToshibaUART::set_zone1_state(bool state) { request_switch(zone1_request, state, zone1_active); }
void ToshibaUART::set_hotwater_state(bool state) { request_switch(hotwater_request, state, hotwater_active); }
void ToshibaUART::set_auto_mode(bool state) { request_switch(auto_request, state, auto_mode_active); }
void ToshibaUART::set_cooling_mode(bool state) { request_switch(cooling_request, state, cooling_mode); }
void ToshibaUART::set_feature(uint8_t feature, bool state) {
  if (feature < FEATURE_COUNT)
    request_switch(feature_requests[feature], state, *FEATURE_STATES[feature]);
}

// Asks for one value each time: the next reading, or every tenth time the next counter.
void ToshibaUART::update() {
#ifdef USE_SENSOR
  static uint32_t damaged_shown = UINT32_MAX;
  if (this->damaged_messages_sensor_ && damaged_shown != reader.rejected_count()) {
    damaged_shown = reader.rejected_count();
    this->damaged_messages_sensor_->publish_state(damaged_shown);
  }
#endif
  reading_due = true;
}

void ToshibaUART::request_reading() {
  if (!reading_due || !registered || command_pending || queue_head != queue_tail || !ready_to_send())
    return;  // switching comes first
  reading_due = false;
  bool counter = ++updates_since_counter >= 10;
  if (counter)
    updates_since_counter = 0;
  uint8_t first = counter ? FIRST_COUNTER : 0;
  uint8_t count = counter ? POLLED_COUNT - FIRST_COUNTER : FIRST_COUNTER;
  uint8_t &next = counter ? next_counter : next_reading;
  for (uint8_t tried = 0; tried < count; tried++) {
    uint8_t index = next;
    next = first + (next - first + 1) % count;
    if (polled_sensor(index) == nullptr || unavailable[index] >= MAX_UNAVAILABLE)
      continue;
    asked_index = index;
    request_data(POLLED[index].code);
    return;
  }
}

void ToshibaUART::set_zone1_target_temp(float value) {
  const bool cooling = cooling_request.pending ? cooling_request.target : cooling_mode;
  // Shown straight away, like the switches; the pump's own value returns if it does not accept it.
  if (this->zone1_target_temp_number_)
    this->zone1_target_temp_number_->publish_state(value);
  zone1_target_pending = false;
  if (!zone1_active || zone1_request.pending || cooling_request.pending) {
    ESP_LOGI(TAG, "Zone 1 target %.1f kept until Zone 1 is on", value);
    wanted_zone1_target_temp = value;
    wanted_zone1_cooling = cooling;
    return;
  }
  wanted_zone1_target_temp = 0;
  zone1_target_sent = value;
  zone1_target_retries = 0;
  zone1_target_pending = true;
  send_zone1_target();
}

// Same bytes as the wall controller: in cooling the third value is the target too.
void ToshibaUART::send_zone1_target() {
  uint8_t encoded = (zone1_target_sent + 16) * 2;
  INST_SET_ZONE1_TEMP[8] = cooling_mode ? 0x01 : 0x02;
  INST_SET_ZONE1_TEMP[9] = encoded;
  INST_SET_ZONE1_TEMP[10] = cooling_mode ? encoded : 0x66;
  INST_SET_ZONE1_TEMP[11] = (hotwater_temp + 16) * 2;
  INST_SET_ZONE1_TEMP[12] = encoded;
  INST_SET_ZONE1_TEMP[13] = return_checksum(INST_SET_ZONE1_TEMP, sizeof(INST_SET_ZONE1_TEMP));
  ESP_LOGI(TAG, "Zone 1: sending target %.1f (%s)", zone1_target_sent, cooling_mode ? "cooling" : "heating");
  queue_command(INST_SET_ZONE1_TEMP, sizeof(INST_SET_ZONE1_TEMP));
  zone1_target_time = millis();
}

void ToshibaUART::check_targets() {
  if (wanted_zone1_target_temp != 0 && zone1_active && !zone1_request.pending && !cooling_request.pending) {
    float value = wanted_zone1_target_temp;
    wanted_zone1_target_temp = 0;
    if (cooling_mode == wanted_zone1_cooling) {
      if (value != zone1_target_temp)
        set_zone1_target_temp(value);
    } else {
      ESP_LOGW(TAG, "Zone 1 target %.1f dropped: it was set for the other mode", value);
      if (this->zone1_target_temp_number_)
        this->zone1_target_temp_number_->publish_state(zone1_target_temp);
    }
  }
  if (wanted_hotwater_water_temp != 0 && hotwater_active && !hotwater_request.pending) {
    float value = wanted_hotwater_water_temp;
    wanted_hotwater_water_temp = 0;
    if (value != hotwater_temp)
      set_hotwater_target_temp(value);
  }
  if (!zone1_target_pending)
    return;
  if (zone1_target_temp == zone1_target_sent) {
    zone1_target_pending = false;
  } else if (!zone1_active || zone1_target_retries >= SWITCH_MAX_RETRIES) {
    if (millis() - zone1_target_time < SWITCH_RETRY_MS)
      return;
    ESP_LOGW(TAG, "Zone 1 target %.1f not accepted, still %.1f", zone1_target_sent, zone1_target_temp);
    zone1_target_pending = false;
    if (this->zone1_target_temp_number_)
      this->zone1_target_temp_number_->publish_state(zone1_target_temp);
  } else if (millis() - zone1_target_time >= SWITCH_RETRY_MS) {
    zone1_target_retries++;
    send_zone1_target();
  }
}

void ToshibaUART::set_hotwater_target_temp(float value) {
  if (hotwater_active) {
    INST_SET_HOTWATER_TEMP[11] = (value + 16) * 2;
    INST_SET_HOTWATER_TEMP[13] = return_checksum(INST_SET_HOTWATER_TEMP,sizeof(INST_SET_HOTWATER_TEMP)); // second last, checksum

    ESP_LOGI(TAG,"Queueing Hotwater temp to %.1f°C", value);
    queue_command(INST_SET_HOTWATER_TEMP, sizeof(INST_SET_HOTWATER_TEMP));
    wanted_hotwater_water_temp = 0;
  }
  else{ // Handle if hotwater was not active, the pump would go berserk if values were written without it running
    wanted_hotwater_water_temp = value;
    if (this->hotwater_target_temp_number_)
      this->hotwater_target_temp_number_->publish_state(value);
  }
}

uint8_t ToshibaUART::return_checksum(uint8_t msg[], int len) {
  uint8_t Checksum = 0;
  for (int i = 2; i < (len-2); i++ ){
    Checksum = Checksum + (msg[i] % 265);
  }
  return Checksum;
}

// Queue a command for ack-based sending
void ToshibaUART::queue_command(const uint8_t* cmd, int len) {
  uint32_t now = millis();
  bool queue_empty = (queue_head == queue_tail);

  // Allow immediate send if: queue empty AND not waiting for ack AND enough gap
  bool first_command = (last_command_time == 0);
  bool gap_ok = (now - last_command_time >= MIN_COMMAND_GAP_MS);

  if (queue_empty && !command_pending && registered && ready_to_send() && (first_command || gap_ok)) {
    // Send immediately
    ESP_LOGI(TAG, "Sending command immediately");
    send_message(cmd, len);
    last_command_time = now;
    command_pending = true;
    command_sent_time = now;
    return;
  }

  // Add to queue
  int next_tail = (queue_tail + 1) % MAX_QUEUED_COMMANDS;
  if (next_tail == queue_head) {
    ESP_LOGW(TAG, "Command queue full, dropping command");
    return;
  }

  if (len > MAX_COMMAND_LENGTH) {
    ESP_LOGW(TAG, "Command too long (%d bytes), dropping", len);
    return;
  }

  memcpy(command_queue[queue_tail].data, cmd, len);
  command_queue[queue_tail].length = len;
  command_queue[queue_tail].valid = true;
  queue_tail = next_tail;
  ESP_LOGD(TAG, "Command queued (queue size: %d)", (queue_tail - queue_head + MAX_QUEUED_COMMANDS) % MAX_QUEUED_COMMANDS);
}

// Process queued commands with ack-based flow control
void ToshibaUART::process_command_queue() {
  uint32_t now = millis();

  // Check for timeout on pending command
  if (command_pending && (now - command_sent_time >= COMMAND_TIMEOUT_MS)) {
    ESP_LOGW(TAG, "Command timeout after %dms, no ack received - proceeding", COMMAND_TIMEOUT_MS);
    command_pending = false;
  }

  // Don't send if still waiting for ack, before registering, or while someone else is sending
  if (command_pending || !registered || !ready_to_send()) {
    return;
  }

  // Check if queue is empty
  if (queue_head == queue_tail) {
    return;
  }

  // Ensure minimum gap between commands
  if (now - last_command_time < MIN_COMMAND_GAP_MS) {
    return;
  }

  // Send next command
  if (command_queue[queue_head].valid) {
    ESP_LOGI(TAG, "Sending queued command");
    send_message(command_queue[queue_head].data, command_queue[queue_head].length);
    last_command_time = now;
    command_pending = true;
    command_sent_time = now;
    command_queue[queue_head].valid = false;
  }

  queue_head = (queue_head + 1) % MAX_QUEUED_COMMANDS;
}

void ToshibaUART::request_data(uint8_t request_code) {
  INST_REQUEST_DATA[9] = request_code;
  INST_REQUEST_DATA[10] = return_checksum(INST_REQUEST_DATA,sizeof(INST_REQUEST_DATA));
  send_message(INST_REQUEST_DATA, sizeof(INST_REQUEST_DATA));
}


// 0 = no fault. The family letters are A 01-0D, E 41-52, F 63-7F, H 81-84, L C2-DD and P E3-FF.
void ToshibaUART::handle_fault(uint8_t code) {
  char text[8] = "None";
  if (code != 0) {
    static const char FAMILY[] = "A?EFH?LP";
    char letter = FAMILY[code >> 5];
    uint8_t base = (code >> 5) == 3 ? 0x60 : code & 0xE0;
    if (letter == '?')
      snprintf(text, sizeof(text), "0x%02X", code);
    else
      snprintf(text, sizeof(text), "%c%02d", letter, code - base);
  }
  fault_active = code != 0;
  if (strcmp(text, fault_text) == 0)
    return;
  strcpy(fault_text, text);
#ifdef USE_TEXT_SENSOR
  if (this->fault_text_sensor_)
    this->fault_text_sensor_->publish_state(fault_text);
#endif
}

void ToshibaUART::publish_states() {
#ifdef USE_SWITCH
  if (this->zone1_switch_switch_) {
    this->zone1_switch_switch_->publish_state(zone1_request.pending ? zone1_request.target : zone1_active);
  }
  if (this->hotwater_switch_switch_) {
    this->hotwater_switch_switch_->publish_state(hotwater_request.pending ? hotwater_request.target : hotwater_active);
  }
  if (this->auto_mode_switch_switch_) {
    this->auto_mode_switch_switch_->publish_state(auto_request.pending ? auto_request.target : auto_mode_active);
  }
  if (this->cooling_mode_switch_switch_) {
    this->cooling_mode_switch_switch_->publish_state(cooling_request.pending ? cooling_request.target : cooling_mode);
  }
  switch_::Switch *const features[] = {this->frost_protection_switch_, this->silent_mode_switch_, this->night_setback_switch_,
                                       this->hotwater_boost_switch_, this->antibacteria_switch_};
  for (uint8_t n = 0; n < FEATURE_COUNT; n++) {
    if (features[n])
      features[n]->publish_state(feature_requests[n].pending ? feature_requests[n].target : *FEATURE_STATES[n]);
  }
#endif

#ifdef USE_BINARY_SENSOR
  if (this->pump_onoff_binary_sensor_) {
    this->pump_onoff_binary_sensor_->publish_state(hotwater_active | zone1_active);
  }
  if (this->heat_pump_heating_binary_sensor_) {
    this->heat_pump_heating_binary_sensor_->publish_state(zone1_pumpin);
  }
  if (this->heat_resistor_heating_binary_sensor_) {
    this->heat_resistor_heating_binary_sensor_->publish_state(heat_resistor_heating);
  }
  if (this->heat_pump_onoff_binary_sensor_) {
    this->heat_pump_onoff_binary_sensor_->publish_state(zone1_active);
  }
  if (this->hotwater_pump_heating_binary_sensor_) {
    this->hotwater_pump_heating_binary_sensor_->publish_state(hotwater_pumpin);
  }
  if (this->hotwater_resistor_heating_binary_sensor_) {
    this->hotwater_resistor_heating_binary_sensor_->publish_state(hotwater_resistor_heating);
  }
  if (this->water_pump_binary_sensor_) {
    this->water_pump_binary_sensor_->publish_state(water_pump);
  }
  if (this->external_booster_binary_sensor_) {
    this->external_booster_binary_sensor_->publish_state(external_booster);
  }
  if (this->hotwater_pump_onoff_binary_sensor_) {
    this->hotwater_pump_onoff_binary_sensor_->publish_state(hotwater_active);
  }
#endif

#ifdef USE_SENSOR
  if (this->zone1_water_temp_sensor_ && (zone1_water_temp != zone1_water_temp_prev)) {
    this->zone1_water_temp_sensor_->publish_state(zone1_water_temp);
  }
#endif

#ifdef USE_NUMBER
  if ((this->zone1_target_temp_number_ && zone1_target_temp != zone1_target_temp_prev)) {
    this->zone1_target_temp_number_->publish_state(zone1_target_temp);
  }
  if ((this->hotwater_target_temp_number_ && hotwater_temp != hotwater_temp_prev)) {
    this->hotwater_target_temp_number_->publish_state(hotwater_temp);
  }
#endif
}

// True when every switch that differs from what is shown was asked for from here.
bool ToshibaUART::change_expected(const uint8_t *state) {
  uint8_t differs[STATE_BYTES] = {uint8_t(state[0] ^ shown_state[0]), uint8_t(state[1] ^ shown_state[1])};
  auto allow = [&](const SwitchRequest &request, uint8_t byte, uint8_t bit, uint8_t also = 0) {
    if (request.pending && request.sent && request.target == ((state[byte] & bit) != 0))
      differs[byte] &= ~(bit | also);
  };
  allow(zone1_request, 0, 0x01);
  allow(hotwater_request, 0, 0x02);
  allow(cooling_request, 0, 0x20, 0x40);
  allow(auto_request, 1, 0x04);
  for (uint8_t n = 0; n < FEATURE_COUNT; n++)
    allow(feature_requests[n], 1, 0x08 << n);
  return differs[0] == 0 && differs[1] == 0;
}

// True when this state may be shown: nothing switched, a change asked for here, or the second message to say so.
bool ToshibaUART::status_confirmed(const uint8_t *state) {
  const bool agrees = state_held && memcmp(state, held_state, STATE_BYTES) == 0;
  if (shown_state_known && !agrees && !change_expected(state)) {
    ESP_LOGD(TAG, "Unexpected state %02X %02X, waiting for the next message to agree", state[0], state[1]);
    memcpy(held_state, state, STATE_BYTES);
    state_held = true;
    return false;
  }
  if (state_held && !agrees)
    ESP_LOGW(TAG, "Ignored a state the next message did not agree with: %02X %02X", held_state[0], held_state[1]);
  state_held = false;
  shown_state_known = true;
  memcpy(shown_state, state, STATE_BYTES);
  return true;
}

const char *ToshibaUART::status_text() {
  static char fault[16];
  if (millis() - last_pump_time > PUMP_TIMEOUT_MS)
    return "Not responding";
  if (!shown_state_known)
    return "Starting";
  if (fault_active) {
    snprintf(fault, sizeof(fault), "Fault %s", fault_text);
    return fault;
  }
  const bool room = zone1_pumpin || heat_resistor_heating;
  const bool water = hotwater_pumpin || hotwater_resistor_heating;
  if (room && water)
    return cooling_mode ? "Cooling and heating hot water" : "Heating and heating hot water";
  if (room) {
    if (heat_resistor_heating)
      return "Heating (backup element)";
    return cooling_mode ? "Cooling" : "Heating";
  }
  if (water)
    return hotwater_resistor_heating ? "Heating hot water (element)" : "Heating hot water";
  if (zone1_active)
    return cooling_mode ? "Idle (cooling on)" : "Idle (heating on)";
  return hotwater_active ? "Idle (hot water on)" : "Off";
}

void ToshibaUART::publish_status_text() {
#ifdef USE_TEXT_SENSOR
  static std::string shown;
  // Faults are announced, not asked for, so show none until one is.
  if (shown_state_known && fault_text[0] == 0)
    handle_fault(0);
  if (this->status_text_sensor_ == nullptr)
    return;
  const char *text = status_text();
  if (shown != text) {
    shown = text;
    this->status_text_sensor_->publish_state(text);
  }
#endif
}

// msg starts at the sender byte; msg_len is the whole message including F0 F0 and the length byte.
// The reader has already checked the length, checksum and end byte.
void ToshibaUART::handle_message(const uint8_t *msg, int msg_len) {
  if (msg[0] == MSG_ID_PUMP)
    last_pump_time = millis();
  if ((msg[0] == MSG_ID_PUMP) && (msg[4] == 0x31) && (msg_len >= MIN_STATUS_LENGTH)) { // This is status message from pump
    if (!status_confirmed(msg + 5))
      return;

    zone1_active              = msg[5] & (1);
    hotwater_active           = msg[5] & (1 << 1);
    auto_mode_active          = msg[6] & (1 << 2);
    frost_protection          = msg[6] & (1 << 3);
    silent_mode               = msg[6] & (1 << 4);
    night_setback             = msg[6] & (1 << 5);
    hotwater_boost            = msg[6] & (1 << 6);
    antibacteria              = msg[6] & (1 << 7);
    heat_resistor_heating     = msg[7] & (1 << 0);
    zone1_pumpin              = msg[7] & (1 << 1);
    hotwater_resistor_heating = msg[7] & (1 << 2);
    hotwater_pumpin           = msg[7] & (1 << 3);
    water_pump                = msg[7] & (1 << 4);
    external_booster          = msg[7] & (1 << 7);
    cooling_mode              = msg[5] & (1 << 5);
    heating_mode              = msg[5] & (1 << 6);

    hotwater_temp_prev = hotwater_temp;
    hotwater_temp = msg[8] / 2.0f - 16;

    zone1_target_temp_prev = zone1_target_temp;
    zone1_target_temp = msg[9] / 2.0f - 16;

    // Only the longer message has the water temperature: byte 13, or byte 12 on units that leave 13 empty.
    if (msg_len > 18 && (msg[13] != 0 || msg[12] != 0)) {
      zone1_water_temp_prev = zone1_water_temp;
      zone1_water_temp = (msg[13] != 0 ? msg[13] : msg[12]) / 2.0f - 16;
    }

    check_switches();
    publish_states();
  } else if ((msg[0] == MSG_ID_PUMP) && (msg[1] == my_address) && (msg[3] == 0x80) && (msg[4] == 0xA1)) {
    // Command acknowledgment received (80:A1)
    if (command_pending) {
      uint32_t response_time = millis() - command_sent_time;
      ESP_LOGI(TAG, "Command acknowledged in %dms", response_time);
      command_pending = false;
    }
  } else if ((msg[0] == MSG_ID_PUMP) && (msg[1] == my_address) && (msg[3] == 0x80) && (msg[4] == 0x5C) && (msg_len >= MIN_SENSOR_LENGTH)) {
    if (asked_index >= 0) {
      float value = (int16_t) encode_uint16(msg[5], msg[6]) * POLLED[asked_index].scale;
      ESP_LOGD(TAG, "Value 0x%02X = %.1f", POLLED[asked_index].code, value);
      unavailable[asked_index] = 0;
      sensor::Sensor *polled = polled_sensor(asked_index);
      if (polled)
        polled->publish_state(value);
      asked_index = -1;
    }
  } else if ((msg[0] == MSG_ID_PUMP) && (msg[1] == my_address) && (msg[3] == 0x80) && (msg[4] == 0xA2)) {
    if (asked_index >= 0) {
      unavailable[asked_index]++;
      ESP_LOGD(TAG, "Value 0x%02X is not available", POLLED[asked_index].code);
      asked_index = -1;
    }
  } else if ((msg[0] == MSG_ID_PUMP) && (msg[1] == my_address) && (msg[3] == 0x80) && my_address == MSG_ID_SECONDARY_REMOTE &&
             (msg[4] == INST_REGISTER[registered ? REGISTER_STEPS - 1 : register_step][7])) {
    missed_check_ins = 0;
    if (!registered && ++register_step == REGISTER_STEPS) {
      registered = true;
      ESP_LOGI(TAG, "Registered with the pump as the second controller");
    }
  } else if ((msg[0] == MSG_ID_PUMP) && (msg[1] == MSG_ID_BROADCAST) && (msg[4] == 0x62) && my_address == MSG_ID_SECONDARY_REMOTE) {
    ESP_LOGI(TAG, "The pump is starting, registering again");
    registered = false;
    register_step = 0;
    register_started = millis();
  } else if ((msg[0] == MSG_ID_PUMP) && (msg[1] == MSG_ID_BROADCAST) && (msg[4] == 0x29) && (msg_len == 12)) {
    handle_fault(msg[6]);
  }
}

void ToshibaUART::read_messages() {
  uint8_t byte;
  while (available() && read_byte(&byte)) {
    reader.push(byte, millis());
    while (reader.next())
      handle_message(reader.frame() + 3, reader.length());
  }
  reader.expire(millis());
  while (reader.next())
    handle_message(reader.frame() + 3, reader.length());

  if (reader.rejected_count() != rejected_logged) {
    rejected_logged = reader.rejected_count();
    char hex[FrameReader::MAX_LENGTH * 3 + 1] = "";
    for (int n = 0; n < reader.rejected_length(); n++)
      snprintf(hex + n * 3, 4, "%02X ", reader.rejected()[n]);
    ESP_LOGW(TAG, "Ignored damaged message (%u since start): %s", (unsigned) rejected_logged, hex);
  }
}

void ToshibaUART::loop() {
  // Process any queued commands (ack-based with 3s timeout fallback)
  read_messages();

  process_command_queue();
  check_registration();
  request_reading();
  check_switches();
  check_targets();
  publish_status_text();
}

void ToshibaUART::dump_config(){
    ESP_LOGCONFIG(TAG, "Toshiba UART component");
    this->check_uart_settings(2400,1,esphome::uart::UART_CONFIG_PARITY_NONE,8);
}

}  // namespace toshiba_uart
}  // namespace esphome