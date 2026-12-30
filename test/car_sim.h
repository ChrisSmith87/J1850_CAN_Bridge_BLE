// A C5's J1850 bus for the PC tests: PCM, ABS and cluster answering at real bus speed.
// A frame we send while a reply is due (queued, not started) wipes that reply out, as
// seen on the car.
#pragma once
#include <stdint.h>
#include <deque>
#include <map>
#include <set>
#include <vector>

struct Car {
  typedef std::vector<uint8_t> F;
  struct Msg { uint64_t start, end; bool own; F f; };
  uint64_t t = 1000, busFree = 0, nextBc = 0;      // microseconds
  std::deque<Msg> bus;
  bool awake = true, refuseAll2C = false, silent2C = false, absFirstOnly = false;
  std::set<uint16_t> reject2C, reject22;
  struct Slot { uint8_t pos, len; uint16_t pid; };
  std::map<uint8_t, std::vector<Slot>> defs;
  uint32_t collisions = 0, defines = 0, singles = 0, rpm = 10000;

  static uint8_t crc(const F& f) {
    uint8_t c = 0xFF;
    for (uint8_t b : f) { c ^= b; for (int k = 0; k < 8; k++) c = c & 0x80 ? (uint8_t)(c << 1) ^ 0x1D : c << 1; }
    return ~c;
  }
  void put(F f, bool own, uint64_t earliest) {
    f.push_back(crc(f));
    const uint64_t s = earliest > busFree ? earliest : busFree;
    busFree = s + f.size() * 800 + 500;
    bus.push_back({s, busFree - 300, own, f});
  }
  // Every PID has its own value, so a mixed-up channel shows
  uint32_t value(uint16_t pid) const {
    if (pid == 0x000C) return rpm;
    if (pid == 0x1141) return 125;
    if (pid == 0x0010) return 1234;
    return ((pid * 0x9E37u) >> 3 & 0xFF7F) | 1;
  }
  static void add(F& f, uint32_t v, int len) { while (len--) f.push_back((uint8_t)(v >> (8 * len))); }
  static int natural(uint16_t pid) { return pid == 0x0C || pid == 0x10 || pid == 0x14 || pid == 0x18 || (pid & 0xF000) == 0x2000 ? 2 : 1; }

  // returns when the frame is finished on the bus
  uint64_t send(const F& f) {
    while (!bus.empty() && !bus.back().own && bus.back().start > t) { bus.pop_back(); collisions++; }
    busFree = bus.empty() ? t : bus.back().end + 300;
    put(f, true, t);
    const uint64_t end = bus.back().end;
    if (awake) hear(f, end + 2000);
    return end;
  }
  void hear(const F& f, uint64_t when) {
    if (f[0] == 0x68 && f[3] == 0x01) {
      singles++; F r = {0x48, 0x6B, 0x10, 0x41, f[4]}; add(r, value(f[4]), natural(f[4])); put(r, false, when); return;
    }
    if ((f[1] == 0x28 || f[1] == 0x60) && f[3] == 0x2A) {
      for (size_t k = 5; k < f.size() && (k == 5 || !absFirstOnly); k++) {
        F r = {0x6C, 0xF1, f[1], 0x6A, f[k], 0, 0, 0, 0, 0, 0};
        if (f[k] == 0x20) { r[5] = 10; r[6] = 20; r[7] = 30; r[8] = 40; }
        else if (f[k] == 0x40) { r[9] = 0xFF; r[10] = 0x38; }      // -200 = -50 deg
        else if (f[k] == 0x41) r[10] = 0x40;
        else if (f[k] == 0x12) r[6] = 130;
        put(r, false, when);
      }
      return;
    }
    if (f[1] != 0x10) return;
    if (f[3] == 0x22) {
      const uint16_t pid = f[4] << 8 | f[5]; singles++;
      if (reject22.count(pid)) { put({0x6C, 0xF1, 0x10, 0x7F, 0x22, f[4], f[5], 0x12}, false, when); return; }
      F r = {0x6C, 0xF1, 0x10, 0x62, f[4], f[5]}; add(r, value(pid), natural(pid)); put(r, false, when); return;
    }
    if (f[3] == 0x2C) {
      if (silent2C) return;
      const uint16_t pid = f[6] << 8 | f[7];
      if (f.size() != 10) { put({0x6C, 0xF1, 0x10, 0x7F, 0x2C, f[4], 0x12}, false, when); return; }
      if (refuseAll2C) { put({0x6C, 0xF1, 0x10, 0x7F, 0x2C, f[4], f[5], f[6], f[7], 0x11}, false, when); return; }
      if (reject2C.count(pid)) { put({0x6C, 0xF1, 0x10, 0x7F, 0x2C, f[4], f[5], f[6], f[7], 0x31}, false, when); return; }
      const uint8_t pos = (f[5] >> 3) & 7; auto& v = defs[f[4]];
      for (auto i = v.begin(); i != v.end();) i = i->pos == pos ? v.erase(i) : i + 1;
      v.push_back({pos, (uint8_t)(f[5] & 7), pid}); defines++;
      put({0x6C, 0xF1, 0x10, 0x6C, f[4]}, false, when);
    } else if (f[3] == 0x2A && f[4] == 0x01) {
      for (size_t i = 5; i < f.size(); i++) {
        if (!defs.count(f[i])) { put({0x6C, 0xF1, 0x10, 0x7F, 0x2A, f[i], 0x31}, false, when); continue; }
        F r = {0x6C, 0xF1, 0x10, 0x6A, f[i], 0, 0, 0, 0, 0, 0};
        for (auto& s : defs[f[i]]) { uint32_t v = value(s.pid); for (int k = s.len - 1; k >= 0; k--) { r[4 + s.pos + k] = (uint8_t)v; v >>= 8; } }
        put(r, false, when);
      }
    } else if (f[3] == 0x2A && f[4]) put({0x6C, 0xF1, 0x10, 0x7F, 0x2A, f[4], 0x12}, false, when);
  }
  void tick() {
    if (awake && t >= nextBc) {
      nextBc = t + 500000;
      put({0xA8, 0x73, 0x60, 0x08, 0x05, 0x64}, false, t);            // battery 13.8 V
      put({0xA8, 0x83, 0x10, 0x13, 0x12, 0x34}, false, t);            // fuel
    }
  }
  void keyOff() { awake = false; defs.clear(); }
};
