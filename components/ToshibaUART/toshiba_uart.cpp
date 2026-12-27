// toshiba_uart.cpp  version 1.2.0  2026-12-28: a changed state is shown only once a second message agrees; status text
#include "esphome/core/log.h"
#include "toshiba_uart.h"
#include <cstring>
#include <vector>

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

std::vector< int > sensor_arr;
int current_sensor = 0;
int sensor_count = 0;

int current_slow_sensor = 0;
int slow_sensor_count = 0;

int update_slow_sensors_counter = 0;

static const char *TAG = "toshiba";

FrameReader reader;
uint32_t rejected_logged = 0;

// Shortest messages that hold every byte handle_message() reads from them.
const uint8_t MIN_STATUS_LENGTH = 15;
const uint8_t MIN_SENSOR_LENGTH = 12;

// The five status bytes for the switches, what is running and both targets.
// A message that differs from what is shown is held until the next one agrees with it.
const uint8_t STATE_BYTES = 5;
uint8_t shown_state[STATE_BYTES];
bool shown_state_known = false;
uint8_t held_state[STATE_BYTES];
bool state_held = false;
uint32_t held_time = 0;           // when it was held, then when the pump was last asked
uint8_t confirm_requests = 0;
const uint32_t CONFIRM_FIRST_MS = 150;    // let the pump finish what it is sending
const uint32_t CONFIRM_RETRY_MS = 1000;
const uint8_t CONFIRM_MAX_REQUESTS = 3;   // after that the wall controller's own 30 s request decides

uint32_t last_status_time = 0;
const uint32_t STATUS_TIMEOUT_MS = 100000;  // three of the wall controller's requests unanswered

int zone1_target_temp_prev = 0;
int zone1_target_temp = 0;

int zone1_water_temp_prev = 0;
int zone1_water_temp = 0;

int hotwater_temp_prev = 0;
int hotwater_temp = 0;

int wanted_zone1_target_temp = 0;
int wanted_hotwater_water_temp = 0;

int some_temp_1_prev = 0;
int some_temp_1 = 0;
int some_temp_2_prev = 0;
int some_temp_2 = 0;
int some_temp_3_prev = 0;
int some_temp_3 = 0;

bool auto_mode_active;

bool zone1_pumpin;
bool heat_resistor_heating;
bool zone1_active;
bool zone1_active_prev;

bool hotwater_pumpin;
bool hotwater_resistor_heating;
bool hotwater_active;
bool hotwater_active_prev;

bool cooling_mode;
bool heating_mode;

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

bool query_data = false;

void ToshibaUART::setup() {
  if (this->header_ambient_temp_sensor_){
    sensor_arr.push_back(0);
    sensor_count++;
  }
  if (this->condensed_temp_sensor_){
    sensor_arr.push_back(1);
    sensor_count++;
  }
  if (this->inlet_temp_sensor_){
    sensor_arr.push_back(2);
    sensor_count++;
  }
  if (this->outlet_temp_sensor_){
    sensor_arr.push_back(3);
    sensor_count++;
  }
  if (this->heater_outlet_temp_sensor_){
    sensor_arr.push_back(4);
    sensor_count++;
  }
  if (this->hw_cylinder_temp_sensor_){
    sensor_arr.push_back(5);
    sensor_count++;
  }
  if (this->mixing_valve_sensor_){
    sensor_arr.push_back(6);
    sensor_count++;
  }
  if (this->low_pressure_sensor_){
    sensor_arr.push_back(7);
    sensor_count++;
  }
  if (this->heat_exchange_temp_sensor_){
    sensor_arr.push_back(8);
    sensor_count++;
  }
  if (this->outside_air_temp_sensor_){
    sensor_arr.push_back(9);
    sensor_count++;
  }
  if (this->discharge_temp_sensor_){
    sensor_arr.push_back(10);
    sensor_count++;
  }
  if (this->suction_temp_sensor_){
    sensor_arr.push_back(11);
    sensor_count++;
  }
  if (this->heat_sink_temp_sensor_){
    sensor_arr.push_back(12);
    sensor_count++;
  }
  if (this->oudoor_unit_current_sensor_){
    sensor_arr.push_back(13);
    sensor_count++;
  }
  if (this->heat_exchanger_oil_temp_sensor_){
    sensor_arr.push_back(14);
    sensor_count++;
  }
  if (this->compressor_freq_sensor_){
    sensor_arr.push_back(15);
    sensor_count++;
  }
  if (this->fan_rpm_sensor_){
    sensor_arr.push_back(16);
    sensor_count++;
  }
  if (this->outdoor_pmv_sensor_){
    sensor_arr.push_back(17);
    sensor_count++;
  }
  if (this->discharge_pressure_sensor_){
    sensor_arr.push_back(18);
    sensor_count++;
  }
  if (this->micro_computer_energized_uptime_sensor_){
    sensor_arr.push_back(19);
    slow_sensor_count++;
  }
  if (this->hw_compressor_uptime_sensor_){
    sensor_arr.push_back(20);
    slow_sensor_count++;
  }
  if (this->cooling_compressor_uptime_sensor_){
    sensor_arr.push_back(21);
    slow_sensor_count++;
  }
  if (this->heating_compressor_uptime_sensor_){
    sensor_arr.push_back(22);
    slow_sensor_count++;
  }
  if (this->ac_pump_uptime_sensor_){
    sensor_arr.push_back(23);
    slow_sensor_count++;
  }
  if (this->hw_cylinder_heater_operation_uptime_sensor_){
    sensor_arr.push_back(24);
    slow_sensor_count++;
  }
  if (this->backup_heater_operation_uptime_sensor_){
    sensor_arr.push_back(25);
    slow_sensor_count++;
  }
  if (this->booster_heater_operation_uptime_sensor_){
    sensor_arr.push_back(26);
    slow_sensor_count++;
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
    if (request.sent_time != 0 && since < request.min_interval_ms)
      return false;
  } else {
    if (actual == request.target) {
      ESP_LOGI(TAG, "%s: %s confirmed", request.name, request.target ? "on" : "off");
      request.pending = false;
      return false;
    }
    if (since < SWITCH_RETRY_MS || state_held)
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
  if (gave_up)
    publish_states();
}

void ToshibaUART::set_zone1_state(bool state) { request_switch(zone1_request, state, zone1_active); }
void ToshibaUART::set_hotwater_state(bool state) { request_switch(hotwater_request, state, hotwater_active); }
void ToshibaUART::set_auto_mode(bool state) { request_switch(auto_request, state, auto_mode_active); }
void ToshibaUART::set_cooling_mode(bool state) { request_switch(cooling_request, state, cooling_mode); }

void ToshibaUART::update() {
  current_sensor ++;
  if ( update_slow_sensors_counter == 10 ){    
    if (current_sensor == slow_sensor_count + sensor_count){
      current_sensor = 0;
      update_slow_sensors_counter = 0;
    }
  } 
  else {
    update_slow_sensors_counter++;
    if (current_sensor == sensor_count){
      current_sensor = 0;
    }
  }
  request_data(CODE_REQUEST_DATA[sensor_arr[current_sensor]]);
  query_data = true;
  ESP_LOGD(TAG,"Requesting data");

}

void ToshibaUART::set_zone1_target_temp(float value) {
  if (zone1_active) {
    // Temperature encoding works for both heating and cooling: (temp + 16) * 2
    uint8_t temp_target_value = (value + 16) * 2;

    // Set the mode byte: 0x01 for cooling, 0x02 for heating
    INST_SET_ZONE1_TEMP[8] = cooling_mode ? 0x01 : 0x02;
    INST_SET_ZONE1_TEMP[9] = temp_target_value;
    INST_SET_ZONE1_TEMP[11] = (hotwater_temp + 16) * 2;
    INST_SET_ZONE1_TEMP[12] = temp_target_value;
    INST_SET_ZONE1_TEMP[13] = return_checksum(INST_SET_ZONE1_TEMP,sizeof(INST_SET_ZONE1_TEMP)); // second last, checksum

    ESP_LOGI(TAG,"Queueing Zone1 temp to %.1f°C (mode byte: 0x%02X, temp byte: 0x%02X)",
             value, INST_SET_ZONE1_TEMP[8], temp_target_value);

    queue_command(INST_SET_ZONE1_TEMP, sizeof(INST_SET_ZONE1_TEMP));

    // Store for retry mechanism
    last_zone1_temp_command_time = millis();
    last_zone1_temp_command_value = value;
    zone1_temp_command_pending = true;

    wanted_zone1_target_temp = 0;
  }
  else{
    wanted_zone1_target_temp = value;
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

  if (queue_empty && !command_pending && (first_command || gap_ok)) {
    // Send immediately
    ESP_LOGI(TAG, "Sending command immediately");
    this->write_array(cmd, len);
    this->flush();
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

  // Don't send if still waiting for ack
  if (command_pending) {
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
    this->write_array(command_queue[queue_head].data, command_queue[queue_head].length);
    this->flush();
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
  this->write_array(INST_REQUEST_DATA,sizeof(INST_REQUEST_DATA));
  this->flush();
  //ESP_LOGD(TAG,"Request = 0x%02x, current sensor = %d, chcksum = 0x%02x", INST_REQUEST_DATA[7],sensor_arr[current_sensor],temp);
}


void ToshibaUART::publish_sensor(int sensor_index, int16_t value) {
  float temp;
  switch (sensor_index)  {
    case 9:
      if (this->outside_air_temp_sensor_){
        this->outside_air_temp_sensor_->publish_state(value);
      }
      break;

    case 13:
      if (this->oudoor_unit_current_sensor_){
        temp = value / 10;
        this->oudoor_unit_current_sensor_->publish_state(temp);
      }
      break;
    case 22:
      if (this->heating_compressor_uptime_sensor_){
        this->heating_compressor_uptime_sensor_->publish_state(value * 100);
      }
      break;
    default:
      ESP_LOGD(TAG,"current sensor = %d not found",current_sensor);
        
}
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
  if (this->hotwater_pump_onoff_binary_sensor_) {
    this->hotwater_pump_onoff_binary_sensor_->publish_state(hotwater_active);
  }
#endif

#ifdef USE_SENSOR
  if (this->zone1_water_temp_sensor_ && (zone1_water_temp != zone1_water_temp_prev)) {
    this->zone1_water_temp_sensor_->publish_state(zone1_water_temp);
  }
  // if (this->hotwater_target_temp_sensor_ && (hotwater_temp != hotwater_temp_prev)) {
  //   this->hotwater_target_temp_sensor_->publish_state(hotwater_temp);
  // }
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

// True when this state may be shown: it is what is shown already, or the second message in a row to say so.
bool ToshibaUART::status_confirmed(const uint8_t *state) {
  const bool same = shown_state_known && memcmp(state, shown_state, STATE_BYTES) == 0;
  const bool agrees = state_held && memcmp(state, held_state, STATE_BYTES) == 0;
  if (shown_state_known && !same && !agrees) {
    ESP_LOGD(TAG, "New state %02X %02X %02X %02X %02X, asking the pump to confirm", state[0], state[1], state[2], state[3], state[4]);
    memcpy(held_state, state, STATE_BYTES);
    state_held = true;
    held_time = millis();
    confirm_requests = 0;
    return false;
  }
  if (same && state_held)
    ESP_LOGW(TAG, "Ignored a state the pump did not confirm: %02X %02X %02X %02X %02X", held_state[0], held_state[1], held_state[2], held_state[3], held_state[4]);
  state_held = false;
  shown_state_known = true;
  memcpy(shown_state, state, STATE_BYTES);
  return true;
}

void ToshibaUART::request_confirmation() {
  if (!state_held || command_pending || confirm_requests >= CONFIRM_MAX_REQUESTS)
    return;
  const uint32_t now = millis();
  if (now - held_time < (confirm_requests == 0 ? CONFIRM_FIRST_MS : CONFIRM_RETRY_MS))
    return;
  this->write_array(INST_REQUEST_STATUS, sizeof(INST_REQUEST_STATUS));
  this->flush();
  last_command_time = now;  // keeps the usual gap before the next command
  held_time = now;
  confirm_requests++;
}

const char *ToshibaUART::status_text() {
  if (millis() - last_status_time > STATUS_TIMEOUT_MS)
    return "Not responding";
  if (!shown_state_known)
    return "Starting";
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
  static const char *shown = nullptr;
  if (this->status_text_sensor_ == nullptr)
    return;
  const char *text = status_text();
  if (shown == nullptr || strcmp(text, shown) != 0) {
    shown = text;
    this->status_text_sensor_->publish_state(text);
  }
#endif
}

// msg starts at the sender byte; msg_len is the whole message including F0 F0 and the length byte.
// The reader has already checked the length, checksum and end byte.
void ToshibaUART::handle_message(const uint8_t *msg, int msg_len) {
  if ((msg[0] == MSG_ID_PUMP) && (msg[4] == 0x31) && (msg_len >= MIN_STATUS_LENGTH)) { // This is status message from pump
    last_status_time = millis();
    if (!status_confirmed(msg + 5))
      return;

    zone1_active              = msg[5] & (1);
    hotwater_active_prev      = hotwater_active;
    hotwater_active           = msg[5] & (1 << 1);
    auto_mode_active          = msg[6] & (1 << 2);
    heat_resistor_heating     = msg[7] & (1 << 0);
    zone1_pumpin              = msg[7] & (1 << 1);
    hotwater_resistor_heating = msg[7] & (1 << 2);
    hotwater_pumpin           = msg[7] & (1 << 3);
    zone1_active_prev         = zone1_active;
    zone1_active              = msg[5] & (1);

    cooling_mode              = msg[5] & (1 << 5);
    heating_mode              = msg[5] & (1 << 6);

    hotwater_temp_prev = hotwater_temp;
    hotwater_temp = ((msg[8])/2-16);

    zone1_target_temp_prev = zone1_target_temp;
    zone1_target_temp = ((msg[9])/2-16);

    if (msg_len > 18){ // only in longer messages
      zone1_water_temp_prev = zone1_water_temp;
      zone1_water_temp = ((msg[13])/2-16);
    }


    check_switches();
    publish_states();
  } else if ((msg[3] == 0x80) && (msg[4] == 0xA1)) {
    // Command acknowledgment received (80:A1)
    if (command_pending) {
      uint32_t response_time = millis() - command_sent_time;
      ESP_LOGI(TAG, "Command acknowledged in %dms", response_time);
      command_pending = false;
    }
  } else if ((msg[3] == 0x80) && (msg[4] == 0x5C) && (msg_len >= MIN_SENSOR_LENGTH)) {
    publish_sensor(sensor_arr[current_sensor],encode_uint16(msg[5],msg[6]));
    ESP_LOGD(TAG,"current sensor = %d value = %d",current_sensor,encode_uint16(msg[5],msg[6]));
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
  process_command_queue();

  read_messages();
  request_confirmation();
  check_switches();
  publish_status_text();

  if (!zone1_active_prev && zone1_active && wanted_zone1_target_temp){
    zone1_active_prev = true;
    set_zone1_target_temp(wanted_zone1_target_temp);
  }
  if (!hotwater_active_prev && hotwater_active && wanted_hotwater_water_temp){
    hotwater_active_prev = true;
    set_hotwater_target_temp(wanted_hotwater_water_temp);
  }
  
  // Retry temperature command if pump hasn't acknowledged within 3 seconds
  if (zone1_temp_command_pending && (millis() - last_zone1_temp_command_time > 3000)) {
    if (zone1_target_temp != last_zone1_temp_command_value) {
      ESP_LOGW(TAG,"Zone1 temp command not confirmed by pump after 3s, retrying (wanted: %.1f°C, current: %.1f°C)",
               last_zone1_temp_command_value, zone1_target_temp);
      // Resend the command
      uint8_t temp_target_value = (last_zone1_temp_command_value + 16) * 2;
      INST_SET_ZONE1_TEMP[8] = cooling_mode ? 0x01 : 0x02;
      INST_SET_ZONE1_TEMP[9] = temp_target_value;
      INST_SET_ZONE1_TEMP[11] = (hotwater_temp + 16) * 2;
      INST_SET_ZONE1_TEMP[12] = temp_target_value;
      INST_SET_ZONE1_TEMP[13] = return_checksum(INST_SET_ZONE1_TEMP,sizeof(INST_SET_ZONE1_TEMP));
      this->write_array(INST_SET_ZONE1_TEMP,sizeof(INST_SET_ZONE1_TEMP));
      this->flush();
      last_zone1_temp_command_time = millis();
    } else {
      // Temperature confirmed, clear pending flag
      zone1_temp_command_pending = false;
    }
  }
}

void ToshibaUART::dump_config(){
    ESP_LOGCONFIG(TAG, "Toshiba UART component");
    this->check_uart_settings(2400,1,esphome::uart::UART_CONFIG_PARITY_NONE,8);
}

}  // namespace toshiba_uart
}  // namespace esphome