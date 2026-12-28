// DiveCAN handset emulator for ESPDUINO-32 + MCP2515 module.
//
// BENCH TEST TOOL ONLY. Never use for diving. Disconnect the solenoid or the
// oxygen supply first: the head fires the solenoid on its own whenever PPO2 is
// below setpoint, and the lowest setpoint it accepts is 0.40.
//
// Display: join Wi-Fi "DiveCAN-Handset" and open http://192.168.4.1
//          or use the Serial Monitor at 115200 and type "help".
#include <WebServer.h>
#include <WiFi.h>
#include <deque>
#include "handset.h"
#include "mcp2515.h"
#include "page.h"

// ---- Pins (UNO-style header position in brackets) ----
constexpr int PIN_SCK = 18;   // [D13]
constexpr int PIN_MISO = 19;  // [D12] through a divider: the module runs at 5 V
constexpr int PIN_MOSI = 23;  // [D11]
constexpr int PIN_CS = 5;     // [D10]
constexpr int PIN_EN = 26;    // [D2] through 1k to Bus Enable. Only ever pulls low.

const char *WIFI_NAME = "DiveCAN-Handset";
const char *WIFI_PASS = "divecan-bench";  // must be 8 characters or more

struct LogEntry {
  uint32_t seq, ms;
  uint8_t kind;  // 0 = received, 1 = sent, 2 = note
  Frame f;
  std::string text;
};

MCP2515 can(PIN_CS);
Handset handset;
WebServer web(80);
SemaphoreHandle_t stateLock;  // guards everything below, and handset
std::deque<Frame> txQueue;
std::deque<LogEntry> logBuf;
uint32_t logSeq = 0, rxCount = 0, txCount = 0, noAck = 0, overflows = 0, dropouts = 0, garbled = 0;
uint8_t tec = 0, rec = 0;
bool canOk = false, enHigh = false;
int crystal = 0;
bool serialLog = false;  // used by loop() only

struct Guard {
  Guard() { xSemaphoreTake(stateLock, portMAX_DELAY); }
  ~Guard() { xSemaphoreGive(stateLock); }
};

void addLog(uint8_t kind, const Frame &f, const std::string &text) {
  logBuf.push_back({++logSeq, millis(), kind, f, text});
  if (logBuf.size() > 100) logBuf.pop_front();
}
void addNote(const std::string &t) { addLog(2, Frame{}, t); }

// Call with the lock held. Open drain: LOW pulls to ground, HIGH lets go.
void runHandset() {
  handset.tick(millis());
  digitalWrite(PIN_EN, handset.enable ? LOW : HIGH);
  enHigh = digitalRead(PIN_EN);  // the real level on the wire
}

// Sole user of the SPI bus. The MCP2515 holds only two frames, so poll it fast.
void canTask(void *) {
  can.beginBus(PIN_SCK, PIN_MISO, PIN_MOSI);
  Frame inFlight{};
  bool sending = false, reported = false;
  uint32_t sentAt = 0, lastCheck = 0;
  for (;;) {
    if (!canOk) {
      bool ok = can.begin();
      {
        Guard g;
        canOk = ok;
        crystal = can.crystalMHz;
        sending = false;
        txQueue.clear();
        if (ok) addNote("MCP2515 OK, " + std::to_string(crystal) + " MHz crystal");
        else if (!reported) addNote("MCP2515 not answering: check its power and SPI wires");
        reported = !ok;
        runHandset();
      }
      if (!ok) {
        vTaskDelay(pdMS_TO_TICKS(100));
        continue;
      }
    }

    Frame f;
    while (can.receive(f)) {
      Guard g;
      rxCount++;
      addLog(0, f, "");
      handset.receive(f, millis());
    }

    bool busy = can.txBusy();
    {
      Guard g;
      if (sending && !busy) {
        sending = false;
        if (can.txConfirmed()) {
          txCount++;
          addLog(1, inFlight, "");
        } else {
          noAck++;
        }
      } else if (sending && millis() - sentAt > 300) {
        // Nobody acknowledged it. Drop it and anything queued behind it.
        can.abortTx();
        sending = false;
        noAck++;
        txQueue.clear();
      }
      runHandset();
      if (!sending && !txQueue.empty() && !can.txBusy()) {
        inFlight = txQueue.front();
        txQueue.pop_front();
        can.transmit(inFlight);
        sending = true;
        sentAt = millis();
      }
    }

    if (millis() - lastCheck > 500) {
      lastCheck = millis();
      uint8_t t = can.txErrors(), r = can.rxErrors();
      bool o = can.overflowed(), bad = can.garbled(), ok = can.alive();
      Guard g;
      tec = t;
      rec = r;
      if (o) overflows++;
      if (bad) garbled++;
      if (!ok) {
        canOk = false;
        dropouts++;
        addNote("Lost contact with the MCP2515");
      }
    }
    vTaskDelay(1);
  }
}

// ---- Commands, shared by the web page and serial ----
std::string runCommand(const String &c, int v, bool hasValue) {
  Guard g;
  uint32_t now = millis();
  if (c == "on") {
    handset.powerOn(now);
    return "OK";
  }
  if (c == "off") {
    handset.powerOff(now);
    return "OK";
  }
  if (c == "sp")
    return hasValue && handset.setSetpoint(v) ? "OK" : "Setpoint must be 40 to 160 (0.40 to 1.60 bar)";
  if (c == "atm") return hasValue && handset.setAtmos(v) ? "OK" : "Pressure must be 500 to 1100 mbar";
  if (c == "cal")
    return hasValue && handset.startCal(v, now)
               ? "OK"
               : "Needs a connected head, no calibration already running, and O2 of 1 to 100%";
  return "Unknown command";
}

void handleState() {
  uint32_t since = strtoul(web.arg("since").c_str(), nullptr, 10);
  std::string out;
  out.reserve(8000);
  char b[280];
  {
    Guard g;
    if (since > logSeq) since = 0;  // we restarted
    out = "{\"state\":" + handset.json(millis());
    snprintf(b, sizeof b,
             ",\"can\":{\"ok\":%s,\"crystal\":%d,\"rx\":%lu,\"tx\":%lu,\"noAck\":%lu,\"overflows\":%lu,"
             "\"dropouts\":%lu,\"garbled\":%lu,\"enHigh\":%s,\"tec\":%u,\"rec\":%u},\"seq\":%lu,\"log\":[",
             canOk ? "true" : "false", crystal, (unsigned long)rxCount, (unsigned long)txCount,
             (unsigned long)noAck, (unsigned long)overflows, (unsigned long)dropouts,
             (unsigned long)garbled, enHigh ? "true" : "false", tec, rec, (unsigned long)logSeq);
    out += b;
    bool first = true;
    for (auto &e : logBuf) {
      if (e.seq <= since) continue;
      std::string data;
      for (int i = 0; i < e.f.len; i++) {
        snprintf(b, sizeof b, i ? " %02X" : "%02X", e.f.d[i]);
        data += b;
      }
      snprintf(b, sizeof b, "%s{\"t\":%lu,\"k\":%u,\"id\":\"%08lX\",\"d\":\"%s\",\"m\":\"",
               first ? "" : ",", (unsigned long)e.ms, e.kind, (unsigned long)e.f.id, data.c_str());
      out += b;
      out += Handset::escape(e.kind == 2 ? e.text : dc::describe(e.f)) + "\"}";
      first = false;
    }
  }
  out += "]}";
  web.sendHeader("Cache-Control", "no-store");
  web.send(200, "application/json", out.c_str());
}

// ---- Serial text display ----
void printStatus() {
  Guard g;
  uint32_t now = millis();
  Serial.printf("[%.1f s] %s | CAN %s, in %lu, out %lu, unacknowledged %lu\n", now / 1000.0,
                handset.powerText(), canOk ? "ok" : "FAULT", (unsigned long)rxCount,
                (unsigned long)txCount, (unsigned long)noAck);
  Serial.printf("  MCP2515 dropouts %lu, garbled %lu, errors in/out %u/%u, EN %s and reads %s\n",
                (unsigned long)dropouts, (unsigned long)garbled, rec, tec,
                handset.enable ? "pulled low" : "released", enHigh ? "high" : "low");
  if (handset.power != Handset::LINKED) return;
  bool cells = Handset::fresh(handset.tCells, now, 3000);
  for (int i = 0; i < 3; i++) {
    Serial.printf("  Cell %d: ", i + 1);
    if (!Handset::fresh(handset.tPpo2, now, 3000)) Serial.print("no data");
    else if (handset.ppo2[i] == 0xFF) Serial.print("FAIL");
    else Serial.printf("%.2f bar", handset.ppo2[i] / 100.0);
    if (Handset::fresh(handset.tMv, now, 3000)) Serial.printf("  %.2f mV", handset.mv[i] / 100.0);
    if (cells && !(handset.mask & (1 << i))) Serial.print("  VOTED OUT");
    Serial.println();
  }
  if (cells && handset.consensus == 0xFF) Serial.println("  Consensus: FAIL");
  else if (cells) Serial.printf("  Consensus: %.2f bar\n", handset.consensus / 100.0);
  if (Handset::fresh(handset.tStatus, now, 7000))
    Serial.printf("  Battery: %.1f V (%s)  Setpoint: %.2f  Solenoid: %s\n", handset.battery / 10.0,
                  dc::batteryText(handset.err), handset.headSetpoint / 100.0,
                  dc::solenoidText(handset.err));
  if (handset.cal != Handset::CAL_IDLE)
    Serial.printf("  Calibration: %s\n", handset.calStatus().c_str());
}

void printHelp() {
  Serial.println(
      "Commands:\n"
      "  on          pull Bus Enable low and connect to the head\n"
      "  off         shut the head down\n"
      "  sp 70       setpoint 0.70 bar (40 to 160)\n"
      "  atm 1013    ambient pressure in mbar, also used for calibration\n"
      "  cal 100     calibrate in 100% O2. OVERWRITES the head's calibration\n"
      "  log         show or hide every CAN frame\n"
      "  status      print status now");
}

void pollSerial() {
  static String line;
  while (Serial.available()) {
    char c = Serial.read();
    if (c != '\n' && c != '\r') {
      if (line.length() < 40) line += c;
      continue;
    }
    line.trim();
    if (line.length()) {
      int sp = line.indexOf(' ');
      String cmd = sp < 0 ? line : line.substring(0, sp);
      String arg = sp < 0 ? String() : line.substring(sp + 1);
      cmd.toLowerCase();
      if (cmd == "help") printHelp();
      else if (cmd == "status") printStatus();
      else if (cmd == "log") {
        serialLog = !serialLog;
        Serial.println(serialLog ? "Frame log on" : "Frame log off");
      } else Serial.println(runCommand(cmd, arg.toInt(), arg.length() > 0).c_str());
    }
    line = "";
  }
}

void printLog() {
  static uint32_t shown = 0;
  std::string out;
  {
    Guard g;
    char b[40];
    for (auto &e : logBuf) {
      if (e.seq <= shown) continue;
      shown = e.seq;
      if (e.kind == 2) {
        out += "* " + e.text + "\n";
        continue;
      }
      if (!serialLog) continue;
      snprintf(b, sizeof b, "%s %08lX ", e.kind ? "OUT" : "IN ", (unsigned long)e.f.id);
      out += b;
      for (int i = 0; i < 8; i++) {
        snprintf(b, sizeof b, " %02X", e.f.d[i]);
        out += i < e.f.len ? b : "   ";
      }
      out += "  " + dc::describe(e.f) + "\n";
    }
  }
  if (!out.empty()) Serial.print(out.c_str());
}

void setup() {
  digitalWrite(PIN_EN, HIGH);  // released: the head stays off until told
  pinMode(PIN_EN, OUTPUT_OPEN_DRAIN);
  digitalWrite(PIN_EN, HIGH);
  Serial.begin(115200);
  stateLock = xSemaphoreCreateMutex();
  handset.send = [](const Frame &f) {
    if (txQueue.size() < 16) txQueue.push_back(f);
  };
  handset.note = [](const std::string &m) { addNote(m); };
  Serial.println("\nDiveCAN handset emulator. BENCH TEST ONLY, NOT FOR DIVING.");

  WiFi.mode(WIFI_AP);
  WiFi.softAP(WIFI_NAME, WIFI_PASS);
  Serial.printf("Wi-Fi \"%s\", password \"%s\", then open http://%s\n", WIFI_NAME, WIFI_PASS,
                WiFi.softAPIP().toString().c_str());
  web.on("/", HTTP_GET, [] { web.send_P(200, "text/html; charset=utf-8", PAGE); });
  web.on("/api/state", HTTP_GET, handleState);
  web.on("/api/cmd", HTTP_POST, [] {
    std::string r = runCommand(web.arg("c"), web.arg("v").toInt(), web.arg("v").length() > 0);
    web.send(r == "OK" ? 200 : 400, "text/plain", r.c_str());
  });
  web.begin();
  printHelp();
  xTaskCreatePinnedToCore(canTask, "can", 8192, nullptr, 3, nullptr, 1);
}

void loop() {
  static uint32_t last = 0;
  web.handleClient();
  pollSerial();
  printLog();
  if (!serialLog && handset.power != Handset::OFF && millis() - last > 2000) {
    last = millis();
    printStatus();
  }
  delay(2);
}
