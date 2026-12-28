// Minimal MCP2515 driver: 125 kbit/s, extended frames, polled (no INT wire).
#pragma once
#include <Arduino.h>
#include <SPI.h>
#include "handset.h"

class MCP2515 {
 public:
  explicit MCP2515(uint8_t cs) : cs_(cs) {}

  int crystalMHz = 0;  // measured in begin(): 8, 16 or 20

  void beginBus(int sck, int miso, int mosi) {
    pinMode(cs_, OUTPUT);
    digitalWrite(cs_, HIGH);
    SPI.begin(sck, miso, mosi);
  }

  // Resets the chip, proves it works with an internal loopback frame, measures
  // which crystal is fitted, then goes onto the bus. False = check SPI wiring.
  bool begin() {
    crystalMHz = 0;
    command(0xC0);  // reset
    delay(10);
    if ((read(CANSTAT) & 0xE0) != 0x80) return false;
    write(CNF2, 0xAC);
    if (read(CNF2) != 0xAC) return false;

    uint32_t best = UINT32_MAX;
    for (int i = 0; i < 3; i++) {
      uint32_t us = loopbackTime();
      if (us && us < best) best = us;
    }
    // About 128 bits x 16 quanta x 32 clocks = 65536 clocks:
    // 8.2 ms at 8 MHz, 4.1 ms at 16 MHz, 3.3 ms at 20 MHz.
    if (best > 6000 && best < 11000) crystalMHz = 8;
    else if (best > 3700 && best <= 6000) crystalMHz = 16;
    else if (best > 2500 && best <= 3700) crystalMHz = 20;
    else return false;

    configure(crystalMHz == 8 ? 1 : crystalMHz == 16 ? 3 : 4);  // 0.5 us quantum
    write(RXB0CTRL, 0x64);  // accept everything, overflow into buffer 1
    write(RXB1CTRL, 0x60);
    write(CANINTF, 0);
    write(EFLG, 0);
    return mode(0x00);
  }

  bool alive() { return (read(CANSTAT) & 0xE0) == 0x00 && read(CNF2) == 0xAC; }

  bool receive(Frame &f) {
    for (int tries = 0; tries < 8; tries++) {
      uint8_t st = status();
      if (!(st & 0x03)) return false;
      uint8_t b[13];
      select();
      SPI.transfer((st & 0x01) ? 0x90 : 0x94);  // also clears the buffer flag
      for (auto &v : b) v = SPI.transfer(0);
      deselect();
      if (!(b[1] & 0x08) || (b[4] & 0x40)) continue;  // standard or remote frame
      f.id = ((uint32_t)b[0] << 21) | ((uint32_t)(b[1] & 0xE0) << 13) |
             ((uint32_t)(b[1] & 0x03) << 16) | ((uint32_t)b[2] << 8) | b[3];
      f.len = min<uint8_t>(b[4] & 0x0F, 8);
      memcpy(f.d, b + 5, 8);
      return true;
    }
    return false;
  }

  // Only TX buffer 0 is used, so frames always leave in order.
  bool txBusy() { return status() & 0x04; }
  // True only if the frame really went out and another device acknowledged it.
  // (A chip that has reset also looks "not busy", so that alone proves nothing.)
  bool txConfirmed() { return read(CANINTF) & 0x04; }
  void transmit(const Frame &f) {
    modify(CANINTF, 0x04, 0);
    select();
    SPI.transfer(0x40);
    SPI.transfer((uint8_t)(f.id >> 21));
    SPI.transfer((uint8_t)(((f.id >> 13) & 0xE0) | 0x08 | ((f.id >> 16) & 0x03)));
    SPI.transfer((uint8_t)(f.id >> 8));
    SPI.transfer((uint8_t)f.id);
    SPI.transfer(f.len);
    for (int i = 0; i < 8; i++) SPI.transfer(i < f.len ? f.d[i] : 0);
    deselect();
    command(0x81);  // request to send buffer 0
  }
  void abortTx() { modify(TXB0CTRL, 0x08, 0x00); }

  // Garbled traffic seen since the last call: wrong speed, noise or bad wiring.
  bool garbled() {
    if (!(read(CANINTF) & 0x80)) return false;
    modify(CANINTF, 0x80, 0);
    return true;
  }
  uint8_t txErrors() { return read(TEC); }
  uint8_t rxErrors() { return read(REC); }
  bool overflowed() {
    if (!(read(EFLG) & 0xC0)) return false;
    modify(EFLG, 0xC0, 0);
    return true;
  }

 private:
  enum : uint8_t {
    CANSTAT = 0x0E, CANCTRL = 0x0F, TEC = 0x1C, REC = 0x1D, CNF3 = 0x28, CNF2 = 0x29,
    CNF1 = 0x2A, CANINTF = 0x2C, EFLG = 0x2D, TXB0CTRL = 0x30, RXB0CTRL = 0x60, RXB1CTRL = 0x70
  };
  uint8_t cs_;

  void select() {
    SPI.beginTransaction(SPISettings(4000000, MSBFIRST, SPI_MODE0));
    digitalWrite(cs_, LOW);
  }
  void deselect() {
    digitalWrite(cs_, HIGH);
    SPI.endTransaction();
  }
  void command(uint8_t c) {
    select();
    SPI.transfer(c);
    deselect();
  }
  uint8_t status() {
    select();
    SPI.transfer(0xA0);
    uint8_t v = SPI.transfer(0);
    deselect();
    return v;
  }
  uint8_t read(uint8_t reg) {
    select();
    SPI.transfer(0x03);
    SPI.transfer(reg);
    uint8_t v = SPI.transfer(0);
    deselect();
    return v;
  }
  void write(uint8_t reg, uint8_t v) {
    select();
    SPI.transfer(0x02);
    SPI.transfer(reg);
    SPI.transfer(v);
    deselect();
  }
  void modify(uint8_t reg, uint8_t mask, uint8_t v) {
    select();
    SPI.transfer(0x05);
    SPI.transfer(reg);
    SPI.transfer(mask);
    SPI.transfer(v);
    deselect();
  }
  bool mode(uint8_t m) {
    modify(CANCTRL, 0xE0, m);
    for (int i = 0; i < 50; i++) {
      if ((read(CANSTAT) & 0xE0) == m) return true;
      delay(1);
    }
    return false;
  }
  // 16 quanta per bit: sync 1, prop 5, phase1 6, phase2 4. Sample at 75%.
  void configure(uint8_t brp) {
    mode(0x80);
    write(CNF1, 0x40 | brp);
    write(CNF2, 0xAC);
    write(CNF3, 0x03);
  }
  // Time one slow frame inside the chip. Nothing reaches the CAN pins.
  uint32_t loopbackTime() {
    configure(15);
    write(RXB0CTRL, 0x64);
    write(CANINTF, 0);
    if (!mode(0x40)) return 0;
    Frame f{0x15555555, 8, {0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55}};
    transmit(f);
    uint32_t start = micros();
    while (txBusy())
      if (micros() - start > 30000) return 0;
    uint32_t took = micros() - start;
    Frame r;
    if (!receive(r) || r.id != f.id || r.len != 8 || memcmp(r.d, f.d, 8)) return 0;
    return took;
  }
};
