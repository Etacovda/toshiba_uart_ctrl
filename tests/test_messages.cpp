// test_messages.cpp  version 1.1.0  2026-12-28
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
  TextEntity text;
  uint32_t line_free{0};
  Bytes truth;          // what the pump answers when asked for its status; empty = it does not answer
  size_t answered{0};
  int asked{0};
  Rig() {
    zone1_switch_switch_ = &z1; hotwater_switch_switch_ = &hw; auto_mode_switch_switch_ = &autom;
    cooling_mode_switch_switch_ = &cool; zone1_target_temp_number_ = &target; hotwater_target_temp_number_ = &hwtarget;
    zone1_water_temp_sensor_ = &water; outside_air_temp_sensor_ = &outside; oudoor_unit_current_sensor_ = &amps;
    pump_onoff_binary_sensor_ = &pump; heat_pump_heating_binary_sensor_ = &heating;
    status_text_sensor_ = &text;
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
    for (; answered < tx.size(); answered++)
      if (tx[answered][6] == 0x61 && tx[answered][7] == 0x31) { asked++; if (!truth.empty()) send(truth, 60); }
  }
  void change(const Bytes &s) { truth = s; send(s); }
  void run(uint32_t ms, uint32_t step = 7) { for (uint32_t end = fake_ms + ms; fake_ms < end; fake_ms += step) step_(); }
  void drain(uint32_t step = 7) { while (!rx.empty() && fake_ms < line_free + 1000) { step_(); fake_ms += step; } run(500, step); }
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
    for (auto &m : msgs) { if (whole(m) && m[3] == 0x70 && m[7] == 0x31) { expected++; float v = m[12] / 2 - 16; if (want.empty() || want.back() != v) want.push_back(v); r.truth = m; } r.send(m); r.drain(); }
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
    r.set_zone1_state(false); r.run(12000); check(sent(0x21, 0x0A) == 3 && r.z1.state == 0, "lost command: sent again, still shows off");
    r.run(30000); check(r.z1.state == 1 && sent(0x21, 0x0A) == 6, "pump refuses: gives up after 6 sends and shows the truth");
    r.set_cooling_mode(false); r.run(1000); r.set_cooling_mode(true); r.run(1000);
    check(r.cool.state == 1 && sent(0x22, 5) == 1, "cooling off then on again quickly: shows on, waits 5 s to send");
    r.run(5000); check(sent(0x22, 5) == 2, "then sends it instead of dropping it");
    r.change(status(0x40, 0x40, 0)); r.drain(); r.run(5000); check(r.z1.state == 0, "a change made at the wall controller is shown");
  } else if (name == "mode_fails") {  // cooling never takes: zone 1 must not start
    r.change(status(0x40, 0x40, 0)); r.drain(); r.set_cooling_mode(true); r.run(5000); r.set_zone1_state(true); r.run(60000);
    int on = 0; for (auto &m : r.tx) on += m[6] == 0x01 && m[7] == 0x21 && m[8] == 0x03;
    check(on == 0, "zone 1 never started in the wrong mode"); check(r.z1.state == 0 && r.cool.state == 0, "both switches return to off");
  } else if (name == "disagree") {  // a perfectly formed message that is wrong, contradicted by the next
    r.change(status(0x21, 0x40)); r.drain(); int asked = r.asked;
    for (int n = 0; n < 50; n++) { r.send(status(0x02, 0x48, 0)); r.drain(); }
    check(r.asked == asked + 50, "pump asked once each time");
    check(r.z1.history.size() == 1 && r.hw.history.size() == 1 && r.target.history.size() == 1 && r.text.history.back() == "Cooling", "50 wrong messages: nothing switched off");
    uint32_t t = fake_ms; r.change(status(0x20, 0x40, 0)); while (r.z1.state != 0 && fake_ms - t < 5000) r.run(7);
    printf("    real change shown after %u ms\n", fake_ms - t); check(fake_ms - t < 700, "a real change is shown within 0.7 s");
    r.truth.clear(); int z = r.z1.history.size(); r.send(status(0x21, 0x40)); r.run(20000);
    check((int) r.z1.history.size() == z && r.asked <= asked + 54, "no answer: still held, and it stops asking after 3 tries");
    r.send(POLL); r.send(status(0x21, 0x40)); r.drain(); check(r.z1.state == 1, "the wall controller's next request settles it");
  } else if (name == "text") {
    struct { uint8_t flags, run; const char *want; } c[] = {{0x02,0,"Idle (hot water on)"},{0x21,2,"Cooling"},{0x21,0,"Idle (cooling on)"},{0x41,2,"Heating"},{0x41,1,"Heating (backup element)"},{0x41,0,"Idle (heating on)"},{0x42,8,"Heating hot water"},{0x42,4,"Heating hot water (element)"},{0x40,0,"Off"}};
    r.run(50); check(r.text.state == "Starting", "Starting");
    for (auto &x : c) { r.change(status(x.flags, 0x40, x.run)); r.drain(); check(r.text.state == x.want, x.want); }
    size_t n = r.text.history.size(); r.run(60000); check(r.text.history.size() == n, "sent only when it changes");
    r.run(60000); check(r.text.state == "Not responding", "Not responding after 100 s of silence");
    r.send(status(0x40, 0x40)); r.drain(); check(r.text.state == "Off", "recovers");
  } else if (name == "sensors") {
    r.outside.state = -999; r.update(); r.send(SENSOR); r.drain(); r.update(); r.send(SENSOR); r.drain();
    check(r.outside.state == 21, "outdoor temperature reply read as 21");
  } else return 2;
  return fails != 0;
}
