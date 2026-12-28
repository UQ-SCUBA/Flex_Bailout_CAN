// PC test: runs the handset logic against a simulated DiveCAN Jr.
#include <iostream>
#include <vector>
#include "../divecan_handset/handset.h"
#define CHECK(x)                                                    \
  do {                                                              \
    if (!(x)) {                                                     \
      std::cerr << "FAILED line " << __LINE__ << ": " #x "\n";      \
      return 1;                                                     \
    }                                                               \
  } while (0)

struct Jr {  // mirrors DiveCANHead divecan_rx.c and divecan_tx.c
  std::vector<Frame> out;
  uint8_t sp = 70;
  uint16_t atm = 0;
  int pings = 0, cals = 0;
  uint32_t calAt = 0, last = 0;
  bool off = false;
  void tx(uint32_t id, std::vector<uint8_t> d) {
    Frame f{id, (uint8_t)d.size(), {0}};
    memcpy(f.d, d.data(), d.size());
    out.push_back(f);
  }
  void rx(const Frame &f, uint32_t now) {
    switch (f.id & 0x1FFFF000) {
      case 0x0D000000:
      case 0x0D370000:
        if ((f.id & 0xF) == 1) {
          pings++;
          tx(0xD000004, {2, 0, 9});
          tx(0xDCB0004, {77, 0, 0, 0, 0, sp, 0xFF, 0x0A});
          tx(0xD010004, {'D', 'C', '_', 'J', 'r', 0, 0, 0});
          tx(0xD070004, {1, 0x23, 0, 0, 0x1E});
        }
        break;
      case 0x0DC90000: sp = f.d[0]; break;
      case 0x0D080000: atm = (uint16_t)((f.d[2] << 8) | f.d[3]); break;
      case 0x0D130000:
        tx(0xD120004, {5, 0, 0, 0, 255, 255, 255, 0});
        if (!calAt) {
          cals++;
          calAt = now + 1500;
        }
        break;
      case 0x0D030000: off = true; break;
    }
  }
  void tick(uint32_t now) {
    if (calAt && now >= calAt) {
      calAt = 0;
      tx(0xD120004, {1, 0x34, 0x32, 0x34, 0x64, 3, 0xF6, 7});
    }
    if (now - last >= 500) {
      last = now;
      tx(0xD040004, {0, 0x3A, 0x42, 0x43});
      tx(0xD110004, {4, 0x70, 4, 0x38, 4, 0x6F, 0});
      tx(0xDCA0004, {6, 0x26});
    }
  }
};

int main(int argc, char **) {
  Handset h;
  Jr jr;
  std::vector<Frame> sent;
  std::vector<std::string> notes;
  h.send = [&](const Frame &f) { sent.push_back(f); };
  h.note = [&](const std::string &s) { notes.push_back(s); };
  uint32_t now = 0xFFFFF000u;  // crosses the 49-day millis() rollover
  bool powered = true;
  auto run = [&](uint32_t ms) {
    for (uint32_t i = 0; i < ms; i++, now++) {
      h.tick(now);
      auto q = sent;
      sent.clear();
      if (powered && h.enable && !jr.off) {
        for (auto &f : q) jr.rx(f, now);
        jr.tick(now);
      }
      auto o = jr.out;
      jr.out.clear();
      for (auto &f : o) h.receive(f, now);
    }
  };

  // Stays silent and leaves the head off until told
  run(3000);
  CHECK(!h.enable && h.power == Handset::OFF && jr.pings == 0);
  CHECK(!h.startCal(100, now));

  // Head missing
  powered = false;
  h.powerOn(now);
  run(25000);
  CHECK(h.enable && h.power == Handset::WAITING && notes.back().find("No reply") == 0);

  // Head appears: values decoded, settings delivered
  powered = true;
  run(3000);
  CHECK(h.power == Handset::LINKED && h.headName == "DC_Jr" && h.headFw == 9 && h.headId == 4);
  CHECK(h.ppo2[0] == 58 && h.ppo2[2] == 67);
  CHECK(h.mv[0] == 1136 && h.mv[1] == 1080 && h.mv[2] == 1135);
  CHECK(h.mask == 6 && h.consensus == 38 && h.battery == 77);
  CHECK(std::string(dc::batteryText(h.err)) == "Normal");
  CHECK(std::string(dc::solenoidText(h.err)) == "Normal");
  CHECK(jr.sp == 70 && jr.atm == 1013);

  // Setpoint limits and delivery, keep-alive pings
  CHECK(!h.setSetpoint(39) && !h.setSetpoint(161) && h.setSetpoint(130));
  run(2500);
  CHECK(jr.sp == 130 && h.headSetpoint == 130);
  int p = jr.pings;
  run(10000);
  CHECK(jr.pings - p >= 4);

  // Calibration runs once
  CHECK(h.setAtmos(1014) && h.startCal(100, now) && !h.startCal(100, now));
  run(500);
  CHECK(h.cal == Handset::CAL_RUNNING);
  run(2000);
  CHECK(h.cal == Handset::CAL_FINISHED && h.calCode == 1 && jr.cals == 1);
  if (argc > 1) std::cout << h.json(now) << "\n";

  // Link lost: old readings disappear, then it reconnects
  powered = false;
  run(6000);
  CHECK(h.power == Handset::WAITING && h.json(now).find("\"ppo2\":null") != std::string::npos);
  powered = true;
  run(2000);
  CHECK(h.power == Handset::LINKED);

  // Shutdown frame goes first, then Bus Enable is released
  h.powerOff(now);
  run(50);
  CHECK(h.enable && jr.off);
  run(100);
  CHECK(!h.enable);
  run(5000);
  CHECK(h.power == Handset::OFF && notes.back() == "Head is off");

  // Byte for byte against the examples published in the DiveCAN docs
  Handset e;
  std::vector<Frame> s;
  e.send = [&](const Frame &f) { s.push_back(f); };
  e.powerOn(1);
  e.tick(1);
  CHECK(s[0].id == 0xD370401 && s[0].len == 3 && s[0].d[0] == 0xA8 && s[0].d[1] == 0xF3);
  Frame ack{0xD000004, 3, {2, 0, 9}};
  e.receive(ack, 2);
  e.setAtmos(1014);
  s.clear();
  e.startCal(100, 3);
  CHECK(s[0].id == 0xD130201 && s[0].len == 3);
  CHECK(s[0].d[0] == 0x64 && s[0].d[1] == 0x03 && s[0].d[2] == 0xF6);
  Frame tooShort{0xD110004, 1, {4}};
  CHECK(dc::describe(tooShort) == "Unrecognised");

  if (argc == 1) std::cout << "All handset tests passed\n";
}
