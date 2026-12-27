// test_messages.cpp  version 1.4.0  2026-12-28
// Runs the real toshiba_uart.cpp against captured and damaged traffic.
// usage: test_messages <logs_from_uart> <scenario>     (one scenario per run: the component keeps globals)
#include "toshiba_uart.h"
#include <cstdlib>
#include <fstream>
#include <random>
#include <regex>
#include <sstream>
using namespace esphome;
using Bytes = std::vector<uint8_t>;
namespace esphome { uint32_t fake_ms = 1000; }
int warnings = 0;

struct Rig : toshiba_uart::ToshibaUART {
  Entity z1, hw, autom, cool, target, hwtarget, water, outside, amps, pump, heating;
  TextEntity text, fault;
  Entity feat[5], readings[27], damaged, water_pump, booster;
  uint32_t line_free{0};
  Bytes truth;          // what the pump answers when asked for its status; empty = it does not answer
  size_t answered{0};
  int asked{0}, check_ins{0}, steps[4]{};
  bool accepts{true};
  Rig() {
    zone1_switch_switch_ = &z1; hotwater_switch_switch_ = &hw; auto_mode_switch_switch_ = &autom;
    cooling_mode_switch_switch_ = &cool; zone1_target_temp_number_ = &target; hotwater_target_temp_number_ = &hwtarget;
    zone1_water_temp_sensor_ = &water; outside_air_temp_sensor_ = &outside; oudoor_unit_current_sensor_ = &amps;
    pump_onoff_binary_sensor_ = &pump; heat_pump_heating_binary_sensor_ = &heating;
    status_text_sensor_ = &text; fault_text_sensor_ = &fault; damaged_messages_sensor_ = &damaged;
    water_pump_binary_sensor_ = &water_pump; external_booster_binary_sensor_ = &booster;
    frost_protection_switch_ = &feat[0]; silent_mode_switch_ = &feat[1]; night_setback_switch_ = &feat[2];
    hotwater_boost_switch_ = &feat[3]; antibacteria_switch_ = &feat[4];
    setup();
  }
  void send(const Bytes &b, uint32_t gap = 20) {  // 2400 baud: 10 bits a byte = 4.17 ms
    double t = std::max(line_free, fake_ms) + gap;
    for (auto c : b) { t += 4.17; rx.emplace_back(uint32_t(t), c); }
    line_free = uint32_t(t) + 1;
  }
  void step_() {
    loop();
    if (tx.size() < answered) answered = 0;
    for (; answered < tx.size(); answered++) {
      Bytes &m = tx[answered];
      if (m[6] == 0x61) { asked++; printf("  FAIL sent a message only the main wall controller may send\n"); }
      const uint8_t order[] = {0x0D, 0x0A, 0x0F, 0x0C};
      for (int n = 0; n < 4; n++) {
        if (m[6] != 0x41 || m[7] != order[n]) continue;
        steps[n]++; check_ins += n == 3;
        if (m[3] != 0x61) { asked++; printf("  FAIL registration from the wrong address\n"); }
        if (accepts) send(sealed_({0xF0,0xF0,0,0x70,0x61,0xE0,0x80,order[n],0,0,0,0}), 60);
        tx.erase(tx.begin() + answered--);
        break;
      }
    }
  }
  static Bytes sealed_(Bytes b) { b[2] = b.size(); uint8_t s = 0; for (size_t i = 2; i + 2 < b.size(); i++) s += b[i]; b[b.size() - 2] = s; b.back() = 0xA0; return b; }
  void start() { send({0xF0,0xF0,0x0A,0x70,0xFF,0xFF,0x00,0x3A,0xB2,0xA0}); run(9000); }
  void change(const Bytes &s) { truth = s; send(s); send({0xF0,0xF0,0x0B,0x60,0x70,0xE0,0x61,0x31,0x00,0x4D,0xA0}); send(s); }  // announced, then the wall controller asks
  void run(uint32_t ms, uint32_t step = 7) { for (uint32_t end = fake_ms + ms; fake_ms < end; fake_ms += step) step_(); }
  void drain(uint32_t step = 7) { while (!rx.empty() && fake_ms < line_free + 1000) { step_(); fake_ms += step; } run(500, step); }
};
static Bytes hex(std::string s) { Bytes o; for (size_t i = 0; i + 1 < s.size(); i += 3) o.push_back(strtoul(s.substr(i, 2).c_str(), nullptr, 16)); return o; }
static Bytes sealed(Bytes b) { b[2] = b.size(); uint8_t s = 0; for (size_t i = 2; i + 2 < b.size(); i++) s += b[i]; b[b.size() - 2] = s; b.back() = 0xA0; return b; }
static Bytes status(uint8_t flags, uint8_t target, uint8_t extra = 0x02) { return sealed({0xF0,0xF0,0,0x70,0xFF,0xE0,0xA0,0x31,flags,0x00,extra,0x8E,target,target,0x3A,0x4E,0x4E,0,0,0,0}); }
static const Bytes POLL = {0xF0,0xF0,0x0B,0x60,0x70,0xE0,0x61,0x31,0x00,0x4D,0xA0};
static const Bytes KEEP = {0xF0,0xF0,0x0F,0x60,0x70,0xE0,0x41,0x0C,0x81,0x00,0x00,0x48,0x00,0xD5,0xA0};
static const Bytes KEEP_REPLY = {0xF0,0xF0,0x10,0x70,0x60,0xE0,0x80,0x0C,0x00,0x08,0x00,0x00,0x48,0x00,0x9C,0xA0};
static const Bytes SENSOR = sealed({0xF0,0xF0,0,0x70,0x61,0xE0,0x80,0x5C,0x00,0x15,0,0});
static const Bytes ACK = sealed({0xF0,0xF0,0,0x70,0x61,0xE0,0x80,0xA1,0,0});
static int fails = 0;
static void check(bool ok, const char *what) { printf("  %s %s\n", ok ? "pass" : "FAIL", what); fails += !ok; }
static void check_quiet(bool ok) { if (!ok) { printf("  FAIL malformed message sent\n"); fails++; } }
static std::vector<Bytes> captured(const char *path) {
  std::ifstream f(path); std::stringstream ss; ss << f.rdbuf(); std::string t = ss.str(); std::vector<Bytes> out;
  std::regex re("F0:F0(:[0-9A-F]{2})+");
  for (std::sregex_iterator i(t.begin(), t.end(), re), e; i != e; ++i) out.push_back(hex(i->str()));
  return out;
}
static bool whole(const Bytes &b) { if (b.size() < 10 || b[2] != b.size() || b.back() != 0xA0) return false; uint8_t s = 0; for (size_t i = 2; i + 2 < b.size(); i++) s += b[i]; return s == b[b.size() - 2]; }

int main(int argc, char **argv) {
  std::string name = argv[2]; Rig r; printf("%s\n", name.c_str()); r.accepts = name != "refused";
  if (name != "text" && name != "second" && name != "refused") r.start();
  if (name == "misread") {  // the fault in the house: 0x60 arrives as 0x70 in the 30 s status request
    r.change(status(0x21, 0x40)); r.drain();
    check(r.z1.state == 1 && r.cool.state == 1 && r.target.state == 16, "cooling at 16 shown to begin with");
    r.send(KEEP); r.send(KEEP_REPLY); r.send(SENSOR);
    Bytes bad = POLL; bad[3] = 0x70; r.send(bad); r.send(status(0x21, 0x40)); r.drain();
    printf("    zone 1 changes %zu, auto changes %zu, target seen:", r.z1.history.size(), r.autom.history.size()); for (float v : r.target.history) printf(" %g", v);
    printf(", hot water seen:"); for (float v : r.hwtarget.history) printf(" %g", v); printf("\n");
    check(r.z1.history.size() == 1 && r.cool.history.size() == 1 && r.autom.history.size() == 1, "no switch flicked");
    check(r.target.history.size() == 1 && r.hwtarget.history.size() == 1, "no false temperature");
  } else if (name == "captured") {  // every good captured message still gets through
    int expected = 0; std::vector<float> want; auto msgs = captured(argv[1]);
    for (auto &m : msgs) { if (whole(m) && m[3] == 0x70 && m[7] == 0x31) { expected++; float v = m[12] / 2 - 16; if (want.empty() || want.back() != v) want.push_back(v); r.send(m); } r.send(m); r.drain(); }
    printf("    %zu messages, %d status\n", msgs.size(), expected);
    check(expected > 30 && r.target.history == want, "target temperatures match the capture, in order");
  } else if (name == "slow_loop") {  // controller busy (Wi-Fi) for up to 400 ms between loops
    std::mt19937 g(3);
    for (int n = 0; n < 200; n++) { r.send(POLL); r.change(status(n & 1 ? 0x21 : 0x20, 0x40)); while (!r.rx.empty()) { r.step_(); fake_ms += 1 + g() % 400; } r.run(600); }
    check(r.z1.history.size() == 200, "all 200 status messages used"); check(warnings == 0, "none reported damaged");
  } else if (name == "damaged") {  // flipped, lost, extra and cut-off bytes; truth never changes
    std::mt19937 g(1); r.change(status(0x21, 0x40)); r.drain();
    for (int n = 0; n < 60000; n++) {
      const Bytes *src[] = {&POLL, &KEEP, &KEEP_REPLY, &SENSOR, &ACK}; Bytes m = n % 2 ? status(0x21, 0x40) : *src[g() % 5];
      switch (g() % 5) {
        case 0: m[g() % m.size()] ^= 1 << (g() % 8); break;
        case 1: m.erase(m.begin() + g() % m.size()); break;
        case 2: m.insert(m.begin() + g() % m.size(), g()); break;
        case 3: m.resize(1 + g() % (m.size() - 1)); break;
        default: break;
      }
      r.send(m, 5); if (n % 8 == 7) r.drain(11);
    }
    printf("    false changes: zone 1 %zu, hot water %zu, auto %zu, cooling %zu, target %zu\n", r.z1.history.size() - 1, r.hw.history.size() - 1, r.autom.history.size() - 1, r.cool.history.size() - 1, r.target.history.size() - 1);
    check(r.z1.history.size() + r.hw.history.size() + r.autom.history.size() + r.cool.history.size() + r.target.history.size() == 5, "60,000 messages, most damaged: nothing false shown");
    r.change(status(0x40, 0x66)); r.drain(); r.run(3000); check(r.z1.state == 0 && r.target.state == 35, "a real change straight after is shown");
  } else if (name == "commands") {  // switching still works: send, acknowledge, confirm
    r.change(status(0x40, 0x40)); r.drain(); r.tx.clear(); r.answered = 0;
    r.set_cooling_mode(true); r.run(50); check(r.tx.size() == 1 && r.tx[0][7] == 0x22 && r.tx[0][8] == 0x05, "cooling command sent");
    r.set_hotwater_state(true); r.run(400); check(r.tx.size() == 1, "second command waits for the reply");
    r.send(ACK); r.drain(); check(r.tx.size() == 2 && r.tx[1][7] == 0x21 && r.tx[1][8] == 0x0C, "hot water command sent after the reply");
    r.send(ACK); r.change(status(0x22, 0x40)); r.drain(); size_t n = r.tx.size(); r.run(8000);
    check(r.cool.state == 1 && r.hw.state == 1 && r.tx.size() == n, "both confirmed, no needless repeats");
  } else if (name == "switching") {  // old-state messages arrive after a switch is pressed
    auto sent = [&](uint8_t type, uint8_t v) { int n = 0; for (auto &m : r.tx) n += m[6] == 0x01 && m[7] == type && m[8] == v; return n; };
    Bytes off = status(0x40, 0x40, 0), on = status(0x21, 0x40);
    r.change(off); r.drain(); r.run(6000);
    r.set_cooling_mode(true); r.set_zone1_state(true); r.set_hotwater_state(true); r.set_auto_mode(true);
    check(r.z1.state == 1 && r.cool.state == 1 && r.hw.state == 1 && r.autom.state == 1, "all four show on straight away");
    for (int n = 0; n < 4; n++) { r.send(ACK); r.send(off); r.run(900); }
    check(sent(0x22, 5) == 1 && sent(0x21, 3) == 0 && sent(0x21, 0x0C) == 1 && sent(0x24, 1) == 1, "commands sent, none dropped; zone 1 waits for cooling mode");
    check(r.z1.state == 1 && r.cool.state == 1 && r.hw.state == 1 && r.autom.state == 1, "old-state messages do not switch them back");
    Bytes most = status(0x22, 0x40, 0); most[9] = 0x04; r.change(sealed(most)); r.run(1500); check(sent(0x21, 3) == 1, "cooling confirmed: zone 1 now sent");
    check(r.z1.state == 1 && r.cool.state == 1 && r.hw.state == 1 && r.autom.state == 1, "all still show on"); r.send(ACK);
    Bytes all = status(0x23, 0x40); all[9] = 0x04; all = sealed(all); r.change(all); r.drain(); r.run(1000); size_t n = r.tx.size(); r.run(20000);
    check(r.tx.size() == n && r.z1.history.back() == 1, "confirmed, nothing repeated");
    check(r.z1.history.size() == 2 && r.cool.history.size() == 2 && r.hw.history.size() == 2 && r.autom.history.size() == 2, "each changed exactly once");
    r.set_zone1_state(false); r.run(12000); check(sent(0x21, 0x02) == 3 && r.z1.state == 0, "lost command: sent again, still shows off");
    r.run(30000); check(r.z1.state == 1 && sent(0x21, 0x02) == 6, "pump refuses: gives up after 6 sends and shows the truth");
    r.set_cooling_mode(false); r.run(1000); r.set_cooling_mode(true); r.run(1000);
    check(r.cool.state == 1 && sent(0x22, 5) == 1, "cooling off then on again quickly: shows on, waits 5 s to send");
    r.run(5000); check(sent(0x22, 5) == 2, "then sends it instead of dropping it");
    r.change(status(0x40, 0x40, 0)); r.drain(); r.run(5000); check(r.z1.state == 0, "a change made at the wall controller is shown");
  } else if (name == "mode_fails") {  // cooling never takes: zone 1 must not start
    r.change(status(0x40, 0x40, 0)); r.drain(); r.set_cooling_mode(true); r.run(5000); r.set_zone1_state(true); r.run(60000);
    int on = 0; for (auto &m : r.tx) on += m[6] == 0x01 && m[7] == 0x21 && m[8] == 0x03;
    check(on == 0, "zone 1 never started in the wrong mode"); check(r.z1.state == 0 && r.cool.state == 0, "both switches return to off");
  } else if (name == "second") {  // registers and checks in like a real second wall controller
    r.run(5000); check(r.steps[0] == 0, "says nothing until the pump is heard");
    r.start(); check(r.steps[0] == 1 && r.steps[1] == 1 && r.steps[2] == 1 && r.steps[3] == 1, "asks the captured questions, once each, in order");
    r.change(status(0x40, 0x40, 0)); r.drain(); r.set_hotwater_state(true); r.run(100); check(r.tx.back()[3] == 0x61 && whole(r.tx.back()), "commands go out from the second address"); r.send(ACK); r.change(status(0x42, 0x40, 0)); r.drain();
    r.update(); r.run(100); check(r.tx.back()[7] == 0x5C && r.tx.back()[3] == 0x61 && whole(r.tx.back()), "so do requests for readings");
    int c0 = r.check_ins; r.run(300000); check(r.check_ins - c0 >= 9 && r.check_ins - c0 <= 11, "checks in every 30 s");
    int s0 = r.steps[0]; r.send(sealed({0xF0,0xF0,0,0x70,0xFF,0xE0,0x00,0x62,0,0})); r.run(9000); check(r.steps[0] == s0 + 1, "registers again when the pump restarts");
    r.accepts = false; r.run(125000); r.accepts = true; r.run(9000); check(r.steps[0] > s0 + 1, "registers again after unanswered check-ins");
    r.tx.clear(); r.answered = 0; r.send(status(0x42, 0x40, 0)); r.run(40); r.update(); size_t n = r.tx.size(); r.run(30); check(r.tx.size() == n && n == 0, "waits while the pump is talking"); r.run(500); check(r.tx.size() == 1, "then asks");
  } else if (name == "refused") {  // the pump never answers a second controller
    r.start(); r.change(status(0x40, 0x40, 0)); r.run(500); r.set_hotwater_state(true); check(r.tx.empty() && r.hw.state == 1, "a switch pressed early is kept");
    r.run(95000); int n = r.steps[0]; bool sent = false; for (auto &m : r.tx) sent |= m[3] == 0x60 && m[7] == 0x21 && m[8] == 0x0C && whole(m);
    check(sent, "after 90 s it is sent from the main address, as before"); r.run(100000); check(r.steps[0] == n && r.check_ins == 0, "and it never checks in from there");
  } else if (name == "disagree") {  // a perfectly formed message that is wrong, contradicted by the next
    r.change(status(0x21, 0x40)); r.drain(); size_t quiet = r.tx.size();
    for (int n = 0; n < 50; n++) { r.send(status(0x02, 0x48, 0)); r.drain(); r.send(status(0x21, 0x40)); r.drain(); }
    check(r.z1.history.size() == 1 && r.hw.history.size() == 1 && r.target.history.size() == 1 && r.text.history.back() == "Cooling", "50 wrong messages: nothing switched off");
    r.send(status(0x20, 0x40, 0)); r.run(20000); check(r.z1.state == 1, "a real change elsewhere waits for the next message");
    r.send(POLL); r.send(status(0x20, 0x40, 0)); r.drain(); check(r.z1.state == 0, "and is shown when it agrees");
    r.send(status(0x20, 0x40, 0x10)); r.drain(); check(r.water_pump.state == 1, "what is running is shown straight away");
    check(r.tx.size() == quiet, "nothing sent to the pump throughout");
    r.set_zone1_state(true); r.run(50); r.send(ACK); r.send(status(0x21, 0x40)); r.drain(); r.run(8000); int on = 0; for (auto &m : r.tx) on += m[7] == 0x21 && m[8] == 3;
    check(r.z1.state == 1 && on == 1, "a change asked for here needs one message only");
  } else if (name == "text") {
    struct { uint8_t flags, run; const char *want; } c[] = {{0x02,0,"Idle (hot water on)"},{0x21,2,"Cooling"},{0x21,0,"Idle (cooling on)"},{0x41,2,"Heating"},{0x41,1,"Heating (backup element)"},{0x41,0,"Idle (heating on)"},{0x42,8,"Heating hot water"},{0x42,4,"Heating hot water (element)"},{0x40,0,"Off"}};
    r.run(50); check(r.text.state == "Starting", "Starting");
    for (auto &x : c) { r.change(status(x.flags, 0x40, x.run)); r.drain(); check(r.text.state == x.want, x.want); }
    size_t n = r.text.history.size(); r.run(60000); check(r.text.history.size() == n, "sent only when it changes");
    r.accepts = false; r.run(60000); r.run(60000); check(r.text.state == "Not responding", "Not responding after 100 s of silence");
    r.send(status(0x40, 0x40, 0)); r.drain(); check(r.text.state == "Off", "recovers");
  } else if (name == "sensors") {  // the pump answers some codes, refuses others; every value lands in the right place
    sensor::Sensor **slots[] = {&r.header_ambient_temp_sensor_, &r.condensed_temp_sensor_, &r.inlet_temp_sensor_, &r.outlet_temp_sensor_, &r.heater_outlet_temp_sensor_, &r.hw_cylinder_temp_sensor_, &r.mixing_valve_sensor_, &r.low_pressure_sensor_, &r.heat_exchange_temp_sensor_, &r.outside_air_temp_sensor_, &r.discharge_temp_sensor_, &r.suction_temp_sensor_, &r.heat_sink_temp_sensor_, &r.oudoor_unit_current_sensor_, &r.heat_exchanger_oil_temp_sensor_, &r.compressor_freq_sensor_, &r.fan_rpm_sensor_, &r.outdoor_pmv_sensor_, &r.discharge_pressure_sensor_, &r.micro_computer_energized_uptime_sensor_, &r.hw_compressor_uptime_sensor_, &r.cooling_compressor_uptime_sensor_, &r.heating_compressor_uptime_sensor_, &r.ac_pump_uptime_sensor_, &r.hw_cylinder_heater_operation_uptime_sensor_, &r.backup_heater_operation_uptime_sensor_, &r.booster_heater_operation_uptime_sensor_};
    for (int n = 0; n < 27; n++) *slots[n] = &r.readings[n];
    r.change(status(0x40, 0x40, 0)); r.drain(); int asked[256] = {}; size_t seen = r.tx.size(); int faults = 0;
    for (int n = 0; n < 400; n++) {
      r.update(); r.run(100);
      for (; seen < r.tx.size(); seen++) {
        auto &m = r.tx[seen]; check_quiet(whole(m));
        if (m[7] == 0x29) { faults++; r.send(sealed({0xF0,0xF0,0,0x70,0xFF,0xE0,0xA0,0x29,0x70,0,0,0})); continue; }
        uint8_t code = m[9]; asked[code]++;
        if (code == 0x03 || code == 0x7A) r.send(sealed({0xF0,0xF0,0,0x70,0x61,0xE0,0x80,0xA2,0,0}));
        else if (code == 0x61) r.send(sealed({0xF0,0xF0,0,0x70,0x61,0xE0,0x80,0x5C,0xFF,0xF4,0,0}));
        else r.send(sealed({0xF0,0xF0,0,0x70,0x61,0xE0,0x80,0x5C,0x00,code,0,0}));
      }
      r.drain();
    }
    auto near = [&](int n, float v) { return r.readings[n].state > v - 0.01f && r.readings[n].state < v + 0.01f; };
    check(near(2, 6) && near(3, 7) && near(5, 0x0A) && near(10, 0x62) && near(11, 0x63) && near(15, 0x70) && near(16, 0x72), "temperatures, compressor and fan in the right places");
    check(near(9, -12), "below zero reads correctly"); check(near(7, 1.4f) && near(13, 10.6f) && near(17, 1160), "pressure, current and valve scaled");
    check(near(19, 24000) && near(21, 24200) && near(22, 24300) && near(23, 24400) && near(26, 24700), "counters are the right ones, in hours");
    check(asked[0x03] == 3 && asked[0x7A] == 3 && r.readings[0].history.empty(), "stops asking for values the pump does not have");
    check(faults == 0 && r.fault.state == "None", "fault: None, without asking");
    r.send(sealed({0xF0,0xF0,0,0x70,0xFF,0xE0,0xC0,0x29,0x70,0x43,0,0})); r.drain(); check(r.fault.state == "E03" && r.text.state == "Fault E03", "captured fault 0x43 = E03, shown in the status");
    struct { uint8_t code; const char *want; } f[] = {{0x01,"A01"},{0x49,"E09"},{0x77,"F23"},{0x84,"H04"},{0xC4,"L04"},{0xE3,"P03"},{0x25,"0x25"},{0x00,"None"}};
    for (auto &x : f) { r.send(sealed({0xF0,0xF0,0,0x70,0xFF,0xE0,0xC0,0x29,0x70,x.code,0,0})); r.drain(); check(r.fault.state == x.want, x.want); }
    check(r.text.state == "Off", "status returns to normal");
  } else if (name == "features") {  // every command well formed; each switch follows its own status bit
    const uint8_t *all[] = {toshiba_uart::INST_ZONE1_ON, toshiba_uart::INST_ZONE1_OFF, toshiba_uart::INST_HOTWATER_ON, toshiba_uart::INST_HOTWATER_OFF, toshiba_uart::INST_AUTO_ON, toshiba_uart::INST_AUTO_OFF, toshiba_uart::INST_COOLING_MODE_ON, toshiba_uart::INST_HEATING_MODE_ON};
    for (auto *m : all) check_quiet(whole(Bytes(m, m + m[2])));
    check(toshiba_uart::INST_ZONE1_OFF[8] == 0x02, "zone 1 off leaves hot water alone (0x02, as the wall controller sends)");
    const uint8_t want[5][4] = {{0x02,0x02,0x00,0x08},{0x04,0x04,0x00,0x10},{0x88,0x08,0x00,0x20},{0x10,0x10,0x00,0x40},{0x60,0x20,0x00,0x80}};
    const char *names[] = {"frost protection", "silent mode", "night setback", "hot water boost", "antibacteria"};
    r.change(status(0x42, 0x40, 0)); r.drain(); r.run(500); size_t before = r.tx.size(); r.run(30000); check(r.tx.size() == before, "nothing is sent until a switch is pressed");
    for (int n = 0; n < 5; n++) {
      bool ok = true;
      for (int on = 1; on >= 0; on--) {
        r.set_feature(n, on); r.run(3500); auto &m = r.tx.back();
        ok &= whole(m) && m[7] == 0x24 && m[8] == want[n][0] && m[9] == want[n][on ? 1 : 2];
        Bytes s = status(0x42, 0x40, 0); s[9] = on ? want[n][3] : 0; r.send(ACK); r.change(sealed(s)); r.drain(); r.run(1000);
        for (int k = 0; k < 5; k++) ok &= r.feat[k].state == (k == n && on);
      }
      check(ok, names[n]);
    }
    r.change(status(0x42, 0x40, 0x90)); r.drain(); check(r.water_pump.state == 1 && r.booster.state == 1, "water pump and external booster");
    check(r.damaged.state == -999 || r.damaged.state == 0, "no damaged messages counted");
  } else if (name == "targets") {
    auto targets = [&] { std::vector<Bytes> v; for (auto &m : r.tx) if (m[7] == 0x23) v.push_back(m); return v; };
    r.change(status(0x20, 0x66, 0)); r.drain(); check(r.target.state == 35 && r.water.state == 23, "water temperature from byte 12: 23, not -16");
    r.set_zone1_target_temp(14); r.run(3000); check(targets().empty() && r.target.state == 14, "set while Zone 1 is off: shown and kept, not sent");
    r.set_zone1_state(true); r.run(100); r.send(ACK); r.change(status(0x21, 0x66)); r.drain(); r.run(500);
    check(targets().size() == 1 && whole(targets()[0]), "sent once Zone 1 is on");
    Bytes m = targets()[0]; check(m[8] == 1 && m[9] == 60 && m[10] == 60 && m[12] == 60, "cooling bytes match the wall controller's");
    r.send(ACK); r.change(status(0x21, 60)); r.drain(); r.run(12000); check(targets().size() == 1 && r.target.state == 14, "confirmed, not repeated");
    r.set_zone1_target_temp(5); r.run(45000); check(targets().size() == 7 && r.target.state == 14, "refused: gives up after 6 sends and shows the real target");
    r.change(status(0x20, 60, 0)); r.drain(); r.run(500); r.set_zone1_target_temp(16); r.change(status(0x41, 0x66)); r.drain(); r.run(9000);
    check(targets().size() == 7 && r.target.state == 35, "a cooling target is never sent to heating");
    r.set_zone1_target_temp(36.5); r.run(200); m = targets().back(); check(m[8] == 2 && m[9] == 105 && m[10] == 0x66 && m[12] == 105, "heating bytes, half degree kept");
    r.change(status(0x40, 0x66, 0)); r.drain(); r.run(9000); r.set_hotwater_target_temp(50); r.run(500); size_t k = targets().size();
    r.set_hotwater_state(true); r.run(100); r.send(ACK); r.change(status(0x42, 0x66, 0)); r.drain(); r.run(500);
    check(targets().size() == k + 1 && targets().back()[8] == 8 && targets().back()[11] == 132, "hot water target kept until hot water is on");
  } else return 2;
  return fails != 0 || r.asked != 0;
}
