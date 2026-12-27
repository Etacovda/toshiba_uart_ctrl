// test_messages.cpp  version 1.0.0  2026-12-28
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
  uint32_t line_free{0};
  Rig() {
    zone1_switch_switch_ = &z1; hotwater_switch_switch_ = &hw; auto_mode_switch_switch_ = &autom;
    cooling_mode_switch_switch_ = &cool; zone1_target_temp_number_ = &target; hotwater_target_temp_number_ = &hwtarget;
    zone1_water_temp_sensor_ = &water; outside_air_temp_sensor_ = &outside; oudoor_unit_current_sensor_ = &amps;
    pump_onoff_binary_sensor_ = &pump; heat_pump_heating_binary_sensor_ = &heating;
    setup();
  }
  void send(const Bytes &b, uint32_t gap = 20) {  // 2400 baud: 10 bits a byte = 4.17 ms
    double t = std::max(line_free, fake_ms) + gap;
    for (auto c : b) { t += 4.17; rx.emplace_back(uint32_t(t), c); }
    line_free = uint32_t(t) + 1;
  }
  void run(uint32_t ms, uint32_t step = 7) { for (uint32_t end = fake_ms + ms; fake_ms < end; fake_ms += step) loop(); }
  void drain(uint32_t step = 7) { while (!rx.empty() && fake_ms < line_free + 1000) { loop(); fake_ms += step; } run(300, step); }
};
static Bytes hex(std::string s) { Bytes o; for (size_t i = 0; i + 1 < s.size(); i += 3) o.push_back(strtoul(s.substr(i, 2).c_str(), nullptr, 16)); return o; }
static Bytes sealed(Bytes b) { b[2] = b.size(); uint8_t s = 0; for (size_t i = 2; i + 2 < b.size(); i++) s += b[i]; b[b.size() - 2] = s; b.back() = 0xA0; return b; }
static Bytes status(uint8_t flags, uint8_t target, uint8_t extra = 0x02) { return sealed({0xF0,0xF0,0,0x70,0xFF,0xE0,0xA0,0x31,flags,0x00,extra,0x8E,target,target,0x3A,0x4E,0x4E,0,0,0,0}); }
static const Bytes POLL = {0xF0,0xF0,0x0B,0x60,0x70,0xE0,0x61,0x31,0x00,0x4D,0xA0};
static const Bytes KEEP = {0xF0,0xF0,0x0F,0x60,0x70,0xE0,0x41,0x0C,0x81,0x00,0x00,0x48,0x00,0xD5,0xA0};
static const Bytes KEEP_REPLY = {0xF0,0xF0,0x10,0x70,0x60,0xE0,0x80,0x0C,0x00,0x08,0x00,0x00,0x48,0x00,0x9C,0xA0};
static const Bytes SENSOR = sealed({0xF0,0xF0,0,0x70,0x60,0xE0,0x80,0x5C,0x00,0x15,0,0});
static const Bytes ACK = sealed({0xF0,0xF0,0,0x70,0x60,0xE0,0x80,0xA1,0,0});
static int fails = 0;
static void check(bool ok, const char *what) { printf("  %s %s\n", ok ? "pass" : "FAIL", what); fails += !ok; }
static std::vector<Bytes> captured(const char *path) {
  std::ifstream f(path); std::stringstream ss; ss << f.rdbuf(); std::string t = ss.str(); std::vector<Bytes> out;
  std::regex re("F0:F0(:[0-9A-F]{2})+");
  for (std::sregex_iterator i(t.begin(), t.end(), re), e; i != e; ++i) out.push_back(hex(i->str()));
  return out;
}
static bool whole(const Bytes &b) { if (b.size() < 10 || b[2] != b.size() || b.back() != 0xA0) return false; uint8_t s = 0; for (size_t i = 2; i + 2 < b.size(); i++) s += b[i]; return s == b[b.size() - 2]; }

int main(int argc, char **argv) {
  std::string name = argv[2]; Rig r; printf("%s\n", name.c_str());
  if (name == "misread") {  // the fault in the house: 0x60 arrives as 0x70 in the 30 s status request
    r.send(status(0x21, 0x40)); r.drain();
    check(r.z1.state == 1 && r.cool.state == 1 && r.target.state == 16, "cooling at 16 shown to begin with");
    r.send(KEEP); r.send(KEEP_REPLY); r.send(SENSOR);
    Bytes bad = POLL; bad[3] = 0x70; r.send(bad); r.send(status(0x21, 0x40)); r.drain();
    printf("    zone 1 changes %zu, auto changes %zu, target seen:", r.z1.history.size(), r.autom.history.size()); for (float v : r.target.history) printf(" %g", v);
    printf(", hot water seen:"); for (float v : r.hwtarget.history) printf(" %g", v); printf("\n");
    check(r.z1.history.size() == 1 && r.cool.history.size() == 1 && r.autom.history.size() == 1, "no switch flicked");
    check(r.target.history.size() == 1 && r.hwtarget.history.size() == 1, "no false temperature");
  } else if (name == "captured") {  // every good captured message still gets through
    int expected = 0; std::vector<float> want; auto msgs = captured(argv[1]);
    for (auto &m : msgs) { if (whole(m) && m[3] == 0x70 && m[7] == 0x31) { expected++; float v = m[12] / 2 - 16; if (want.empty() || want.back() != v) want.push_back(v); } r.send(m); r.drain(); }
    printf("    %zu messages, %d status\n", msgs.size(), expected);
    check(expected > 30 && r.target.history == want, "target temperatures match the capture, in order");
  } else if (name == "slow_loop") {  // controller busy (Wi-Fi) for up to 400 ms between loops
    std::mt19937 g(3);
    for (int n = 0; n < 200; n++) { r.send(POLL); r.send(status(n & 1 ? 0x21 : 0x20, 0x40)); while (!r.rx.empty()) { r.loop(); fake_ms += 1 + g() % 400; } r.run(150); }
    check(r.z1.history.size() == 200, "all 200 status messages used"); check(warnings == 0, "none reported damaged");
  } else if (name == "damaged") {  // flipped, lost, extra and cut-off bytes; truth never changes
    std::mt19937 g(1); int good = 0, seen = 0; r.send(status(0x21, 0x40)); r.drain();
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
    r.send(status(0x40, 0x66)); r.drain(); check(r.z1.state == 0 && r.target.state == 35, "a real change straight after is shown");
  } else if (name == "commands") {  // switching still works: send, acknowledge, confirm
    r.send(status(0x40, 0x40)); r.drain(); r.tx.clear();
    r.set_cooling_mode(true); r.run(50); check(r.tx.size() == 1 && r.tx[0][7] == 0x22 && r.tx[0][8] == 0x05, "cooling command sent");
    r.set_zone1_state(true); r.run(400); check(r.tx.size() == 1, "second command waits for the reply");
    r.send(ACK); r.drain(); check(r.tx.size() == 2 && r.tx[1][7] == 0x21 && r.tx[1][8] == 0x03, "zone 1 command sent after the reply");
    r.send(ACK); r.send(status(0x21, 0x40)); r.drain(); size_t n = r.tx.size(); r.run(8000);
    check(r.cool.state == 1 && r.z1.state == 1 && r.tx.size() == n, "both confirmed, no needless repeats");
  } else if (name == "sensors") {
    r.outside.state = -999; r.update(); r.send(SENSOR); r.drain(); r.update(); r.send(SENSOR); r.drain();
    check(r.outside.state == 21, "outdoor temperature reply read as 21");
  } else return 2;
  return fails != 0;
}
