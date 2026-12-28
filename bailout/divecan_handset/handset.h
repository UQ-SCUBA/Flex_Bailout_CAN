// DiveCAN handset emulation: protocol logic only (no Arduino code), so it can
// also be compiled and tested on a PC.
//
// Message formats: https://github.com/QuickRecon/DiveCAN (Messaging/*.md)
// Head behaviour:  https://github.com/QuickRecon/DiveCANHead (Firmware/src/divecan)
//
// BENCH TEST TOOL ONLY. Never use for diving.
#pragma once
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <functional>
#include <initializer_list>
#include <string>

struct Frame {
  uint32_t id;
  uint8_t len;
  uint8_t d[8];
};

namespace dc {
// Message type = ID with the destination and source bytes removed.
constexpr uint32_t ID = 0x0D000000, NAME = 0x0D010000, OFF = 0x0D030000,
                   PPO2 = 0x0D040000, HUD = 0x0D070000, ATMOS = 0x0D080000,
                   MENU = 0x0D0A0000, TANK = 0x0D0B0000, MILLIS = 0x0D110000,
                   CAL = 0x0D120000, CAL_REQ = 0x0D130000, INIT = 0x0D370000,
                   SETPOINT = 0x0DC90000, CELLS = 0x0DCA0000,
                   STATUS = 0x0DCB0000, SERIAL_NO = 0x0DD20000;
constexpr uint8_t HANDSET = 1;                // our device ID (Shearwater controller)
constexpr uint8_t SP_MIN = 40, SP_MAX = 160;  // the head clamps to this range

inline const char *deviceName(uint8_t id) {
  switch (id) {
    case 1: return "Handset";
    case 2: return "OBOE";
    case 3: return "HUD";
    case 4: return "SOLO";
    case 5: return "rEvo";
    default: return "?";
  }
}
inline const char *calText(uint8_t c) {
  switch (c) {
    case 0x01: return "Success";
    case 0x05: return "Acknowledged";
    case 0x08: return "Rejected";
    case 0x09: return "Failed";
    case 0x10: return "Low external battery";
    case 0x18: return "Solenoid error";
    case 0x20: return "FO2 range error";
    case 0x28: return "Pressure error";
    default: return "Unknown result";
  }
}
inline const char *batteryText(uint8_t err) {
  switch (err & 0x03) {
    case 1: return "Low";
    case 2: return "Normal";
    case 3: return "High";
    default: return "Not reported";
  }
}
inline const char *solenoidText(uint8_t err) {
  switch (err & 0x0C) {
    case 0x04: return "Undercurrent";
    case 0x08: return "Normal";
    case 0x0C: return "Overcurrent";
    default: return "Not reported";
  }
}
inline uint16_t be16(const uint8_t *p) { return (uint16_t)((p[0] << 8) | p[1]); }
inline std::string ascii(const uint8_t *p, int n) {
  std::string s;
  for (int i = 0; i < n && p[i]; i++) s += (p[i] >= 32 && p[i] < 127) ? (char)p[i] : '?';
  while (!s.empty() && s.back() == ' ') s.pop_back();
  return s;
}

// One-line plain-language description of a frame.
inline std::string describe(const Frame &f) {
  char b[120];
  const uint8_t *d = f.d;
  auto need = [&](int n) { return f.len >= n; };
  auto pp = [](uint8_t v) {
    char o[8];
    snprintf(o, sizeof o, "%u.%02u", v / 100, v % 100);
    return v == 0xFF ? std::string("FAIL") : std::string(o);
  };
  switch (f.id & 0x1FFF0000) {
    case ID:
      if (!need(3)) break;
      snprintf(b, sizeof b, "ID: %s, firmware %u", deviceName(f.id & 0xF), d[2]);
      return b;
    case NAME: return "Name: " + ascii(d, f.len);
    case OFF: return "Shutdown";
    case PPO2:
      if (!need(4)) break;
      return "PPO2: " + pp(d[1]) + " / " + pp(d[2]) + " / " + pp(d[3]);
    case HUD:
      if (!need(1)) break;
      return d[0] ? "HUD status: battery OK" : "HUD status: battery LOW";
    case ATMOS:
      if (!need(4)) break;
      snprintf(b, sizeof b, "Pressure: surface %u, now %u mbar", be16(d), be16(d + 2));
      return b;
    case MENU: return "Menu / diagnostics data";
    case TANK:
      if (!need(3)) break;
      snprintf(b, sizeof b, "Tank %s: %u.%u bar", d[0] == 0 ? "O2" : "diluent",
               be16(d + 1) / 10, be16(d + 1) % 10);
      return b;
    case MILLIS:
      if (!need(6)) break;
      snprintf(b, sizeof b, "Cells: %.2f / %.2f / %.2f mV", be16(d) / 100.0,
               be16(d + 2) / 100.0, be16(d + 4) / 100.0);
      return b;
    case CAL:
      if (!need(1)) break;
      return std::string("Calibration: ") + calText(d[0]);
    case CAL_REQ:
      if (!need(3)) break;
      snprintf(b, sizeof b, "Calibrate: FO2 %u%%, %u mbar", d[0], be16(d + 1));
      return b;
    case INIT: return "Bus init";
    case SETPOINT:
      if (!need(1)) break;
      return "Setpoint: " + pp(d[0]);
    case CELLS:
      if (!need(2)) break;
      return "Consensus: " + pp(d[1]) + ", voting cells " + (d[0] & 1 ? "1" : "-") +
             (d[0] & 2 ? "2" : "-") + (d[0] & 4 ? "3" : "-");
    case STATUS:
      if (!need(8)) break;
      snprintf(b, sizeof b, "Status: %u.%u V (%s), setpoint %s, solenoid %s", d[0] / 10,
               d[0] % 10, batteryText(d[7]), pp(d[5]).c_str(), solenoidText(d[7]));
      return b;
    case SERIAL_NO: return "Serial: " + ascii(d, f.len);
  }
  return "Unrecognised";
}
}  // namespace dc

class Handset {
 public:
  enum Power { OFF, WAITING, LINKED, SHUTTING_DOWN };
  enum Cal { CAL_IDLE, CAL_REQUESTED, CAL_RUNNING, CAL_FINISHED, CAL_TIMEOUT };

  std::function<void(const Frame &)> send;        // queue a frame for the bus
  std::function<void(const std::string &)> note;  // something worth telling the user

  // ---- What we are telling the head ----
  Power power = OFF;
  bool enable = false;  // true = pull Bus Enable to ground
  uint8_t setpoint = 70;
  uint16_t atmos = 1013;

  // ---- What the head is telling us (times are 0 until first received) ----
  uint8_t headId = 0, headFw = 0;
  std::string headName, headSerial;
  uint8_t ppo2[3] = {0}, mask = 0, consensus = 0;
  uint16_t mv[3] = {0};
  uint8_t battery = 0, headSetpoint = 0, err = 0;
  uint16_t tankO2 = 0, tankDil = 0;
  uint32_t tPpo2 = 0, tMv = 0, tCells = 0, tStatus = 0, tO2 = 0, tDil = 0, tAny = 0;

  Cal cal = CAL_IDLE;
  uint8_t calCode = 0, calFo2 = 0;

  void powerOn(uint32_t now) {
    if (power == WAITING || power == LINKED) return;
    forget();
    enable = true;
    power = WAITING;
    tState = now;
    tInit = now - 1000;  // send Bus Init on the next tick
    warned = false;
    say("Bus Enable pulled low, waiting for the head");
  }

  void powerOff(uint32_t now) {
    if (power != WAITING && power != LINKED) return;
    tx(dc::OFF | dc::HANDSET, {0x00});  // 0 = user initiated
    power = SHUTTING_DOWN;
    tState = now;
    if (calBusy()) cal = CAL_TIMEOUT;
    say("Shutdown sent");
  }

  bool setSetpoint(int sp) {
    if (sp < dc::SP_MIN || sp > dc::SP_MAX) return false;
    setpoint = (uint8_t)sp;
    if (power == LINKED) sendSetpoint();
    return true;
  }

  bool setAtmos(int mbar) {
    if (mbar < 500 || mbar > 1100) return false;
    atmos = (uint16_t)mbar;
    if (power == LINKED) sendAtmos();
    return true;
  }

  bool calBusy() const { return cal == CAL_REQUESTED || cal == CAL_RUNNING; }

  // Overwrites the calibration stored in the head.
  bool startCal(int fo2, uint32_t now) {
    if (power != LINKED || calBusy() || fo2 < 1 || fo2 > 100) return false;
    calFo2 = (uint8_t)fo2;
    cal = CAL_REQUESTED;
    tCal = now;
    sendCal(now);
    return true;
  }

  void tick(uint32_t now) {
    if (power == WAITING) {
      if (now - tInit >= 1000) {
        tInit = now;
        tx(dc::INIT | 0x0401, {0xA8, 0xF3, 0x00});
      }
      if (!warned && now - tState > 20000) {
        warned = true;
        say("No reply after 20 s: check battery, Bus Enable, CAN H/L and ground");
      }
    } else if (power == LINKED) {
      if (now - tAny > 5000) {
        power = WAITING;
        tState = now;
        warned = false;
        if (calBusy()) cal = CAL_TIMEOUT;
        say("Connection to the head lost");
        return;
      }
      // A real handset pings about every 5 s. We use 2 s because the Jr only
      // sends battery and solenoid status in reply to a ping. The Jr falls
      // back to a 0.70 setpoint after 10 s without one.
      if (now - tPing >= 2000) {
        tPing = now;
        sendId();
      }
      if (now - tSp >= 10000) {
        tSp = now;
        sendSetpoint();
      }
      if (now - tAtm >= 10000) {
        tAtm = now;
        sendAtmos();
      }
      if (cal == CAL_REQUESTED) {
        if (now - tCal > 5000) {
          cal = CAL_TIMEOUT;
          say("Calibration request got no answer");
        } else if (now - tCalTx >= 1000) {
          sendCal(now);
        }
      } else if (cal == CAL_RUNNING && now - tCal > 120000) {
        cal = CAL_TIMEOUT;
        say("Calibration never finished");
      }
    } else if (power == SHUTTING_DOWN) {
      // Let the shutdown frame go out first, then release Bus Enable. The Jr
      // checks that the line was released for 2 s before it powers down.
      if (enable && now - tState >= 100) enable = false;
      if (now - tState >= 5000) {
        power = OFF;
        if (tAny && now - tAny < 1500)
          say("BUS TURNOFF FAIL: the head is still talking (is Bus Enable held low elsewhere?)");
        else
          say("Head is off");
      }
    }
  }

  void receive(const Frame &f, uint32_t now) {
    if ((f.id >> 24) != 0x0D) return;
    const uint8_t src = f.id & 0xFF, *d = f.d;
    const uint32_t type = f.id & 0x1FFF0000;
    // Bus Init is the one message where the low byte is not the sender.
    if (type != dc::INIT && src != 2 && src != 4) return;  // only follow the head
    if (now == 0) now = 1;
    tAny = now;
    if (type != dc::INIT) headId = src;

    switch (type) {
      case dc::ID:
        if (f.len >= 3) headFw = d[2];
        break;
      case dc::NAME: headName = dc::ascii(d, f.len); break;
      case dc::SERIAL_NO: headSerial = dc::ascii(d, f.len); break;
      case dc::PPO2:
        if (f.len >= 4) {
          memcpy(ppo2, d + 1, 3);
          tPpo2 = now;
        }
        break;
      case dc::MILLIS:
        if (f.len >= 6) {
          for (int i = 0; i < 3; i++) mv[i] = dc::be16(d + 2 * i);
          tMv = now;
        }
        break;
      case dc::CELLS:
        if (f.len >= 2) {
          mask = d[0] & 7;
          consensus = d[1];
          tCells = now;
        }
        break;
      case dc::STATUS:
        if (f.len >= 8) {
          battery = d[0];
          headSetpoint = d[5];
          err = d[7];
          tStatus = now;
        }
        break;
      case dc::TANK:
        if (f.len >= 3 && d[0] == 0x00) {
          tankO2 = dc::be16(d + 1);
          tO2 = now;
        } else if (f.len >= 3 && d[0] == 0x10) {
          tankDil = dc::be16(d + 1);
          tDil = now;
        }
        break;
      case dc::CAL:
        if (f.len >= 1 && calBusy()) {
          if (d[0] == 0x05) {
            if (cal == CAL_REQUESTED) {
              cal = CAL_RUNNING;
              say("Calibration running");
            }
          } else {
            cal = CAL_FINISHED;
            calCode = d[0];
            say(std::string("Calibration result: ") + dc::calText(calCode));
          }
        }
        break;
    }

    if (power == WAITING) {
      power = LINKED;
      say("Connected to the head");
      sendId();
      sendName();
      sendSetpoint();
      sendAtmos();
      tPing = tSp = tAtm = now;
    }
  }

  const char *powerText() const {
    static const char *t[] = {"Off", "Waiting for head", "Connected", "Shutting down"};
    return t[power];
  }
  std::string calStatus() const {
    switch (cal) {
      case CAL_REQUESTED: return "Requested";
      case CAL_RUNNING: return "Running";
      case CAL_FINISHED: return dc::calText(calCode);
      case CAL_TIMEOUT: return "No result";
      default: return "Not run";
    }
  }
  static bool fresh(uint32_t t, uint32_t now, uint32_t maxAge) { return t && now - t <= maxAge; }

  // State as JSON. Anything missing or out of date is null, never an old value.
  std::string json(uint32_t now) const {
    char b[220];
    std::string s = "{";
    auto yes = [](bool v) { return v ? "true" : "false"; };
    auto add = [&](const char *fmt, auto... a) {
      snprintf(b, sizeof b, fmt, a...);
      s += b;
    };
    add("\"power\":\"%s\",\"linked\":%s,\"on\":%s,\"enable\":%s,", powerText(),
        yes(power == LINKED), yes(power == WAITING || power == LINKED), yes(enable));
    add("\"setpoint\":%u,\"atmos\":%u,", setpoint, atmos);
    s += "\"name\":\"" + escape(headName) + "\",\"serial\":\"" + escape(headSerial) + "\",";
    add("\"type\":\"%s\",\"fw\":%u,", headId ? dc::deviceName(headId) : "", headFw);
    if (fresh(tPpo2, now, 3000)) add("\"ppo2\":[%u,%u,%u],", ppo2[0], ppo2[1], ppo2[2]);
    else s += "\"ppo2\":null,";
    if (fresh(tMv, now, 3000)) add("\"mv\":[%u,%u,%u],", mv[0], mv[1], mv[2]);
    else s += "\"mv\":null,";
    if (fresh(tCells, now, 3000)) add("\"mask\":%u,\"consensus\":%u,", mask, consensus);
    else s += "\"mask\":null,\"consensus\":null,";
    if (fresh(tStatus, now, 7000))
      add("\"battery\":%u,\"batteryText\":\"%s\",\"headSetpoint\":%u,\"solenoid\":\"%s\",", battery,
          dc::batteryText(err), headSetpoint, dc::solenoidText(err));
    else s += "\"battery\":null,\"batteryText\":null,\"headSetpoint\":null,\"solenoid\":null,";
    if (fresh(tO2, now, 10000)) add("\"tankO2\":%u,", tankO2);
    else s += "\"tankO2\":null,";
    if (fresh(tDil, now, 10000)) add("\"tankDil\":%u,", tankDil);
    else s += "\"tankDil\":null,";
    add("\"calBusy\":%s,\"cal\":\"%s\"}", yes(calBusy()), calStatus().c_str());
    return s;
  }
  static std::string escape(const std::string &in) {
    std::string o;
    for (char c : in) {
      if (c == '"' || c == '\\') o += '\\';
      o += c;
    }
    return o;
  }

 private:
  uint32_t tState = 0, tInit = 0, tPing = 0, tSp = 0, tAtm = 0, tCal = 0, tCalTx = 0;
  bool warned = false;

  void say(const std::string &m) {
    if (note) note(m);
  }
  void tx(uint32_t id, std::initializer_list<uint8_t> data) {
    Frame f{id, 0, {0}};
    for (uint8_t v : data) f.d[f.len++] = v;
    if (send) send(f);
  }
  void sendId() { tx(dc::ID | dc::HANDSET, {0x01, 0x00, 0x97}); }
  void sendName() { tx(dc::NAME | dc::HANDSET, {'E', 'S', 'P', '3', '2', ' ', 'H', 'S'}); }
  void sendSetpoint() { tx(dc::SETPOINT | dc::HANDSET, {setpoint}); }
  void sendAtmos() {
    uint8_t h = atmos >> 8, l = atmos & 0xFF;
    tx(dc::ATMOS | dc::HANDSET, {h, l, h, l, 0x01});
  }
  void sendCal(uint32_t now) {
    uint8_t h = atmos >> 8, l = atmos & 0xFF;
    tCalTx = now;
    tx(dc::CAL_REQ | 0x0201, {calFo2, h, l});
  }
  void forget() {
    headId = headFw = 0;
    headName.clear();
    headSerial.clear();
    tPpo2 = tMv = tCells = tStatus = tO2 = tDil = tAny = 0;
    cal = CAL_IDLE;
  }
};
