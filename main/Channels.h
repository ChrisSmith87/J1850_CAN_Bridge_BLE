// Channel list: everything the gateway can read, its fixed place in the CAN frames, and
// the user's choice for each one (off / slow / fast). Portable C++, tested on a PC.
#pragma once
#include <stddef.h>
#include <stdint.h>
#include "DpidManager.h"

namespace ch {

enum Source : uint8_t { PCM, ABS, CLUSTER };

enum Mode : uint8_t {
  OFF,    // not requested; its CAN bytes are 0
  SLOW,   // asked for on its own about once a second; takes no DPID space
  FAST,   // PCM: packed into a DPID, updated every cycle. ABS: asked for every cycle.
};

// The order fixes the bit numbers in CAN frame 0x608 and the DPID packing order.
enum Id : uint8_t {
  RPM, SPEED, TPS, ECT, MAP, MAF, IAT, TRANS, OILP, BATT, FUEL,           // 0x600-0x603
  LOAD, SPARK, STFT1, LTFT1, STFT2, LTFT2, KNOCK,                         // 0x604
  O2B1S1, O2B2S1, O2B1S2, O2B2S2, PEDAL,                                  // 0x605
  C1, C2, C3, C4, C5, C6,                                                 // 0x606, 0x607
  WHEELS, STEER, BRAKE, OILT,                                             // 0x601, 0x602
  COUNT
};
inline bool isCustom(uint8_t id) { return id >= C1 && id <= C6; }

struct Info {
  const char* key;      // name used in commands and saved settings: never change it
  const char* name;
  const char* unit;
  Source   src;
  uint16_t pid;         // PCM: PID (Mode 01 below 0x100, else Mode 22). Others: the module's DPID
  uint8_t  len;         // bytes
  Mode     def;
  bool     tested;      // read on the car before
  float    scale, offset;
  uint8_t  shift;       // value = (raw >> shift) * scale + offset
  uint8_t  decimals;
  uint16_t freshMs;     // valid this long after an update
};
extern const Info INFO[COUNT];

struct Setting { uint8_t mode; uint8_t len; uint16_t pid; };   // pid/len: the user's for C1-C6
struct Profile { Setting s[COUNT]; };

void setDefaults(Profile& p);
bool same(const Profile& a, const Profile& b);
int  find(const char* key);                                    // -1 = no such channel
// Returns nullptr if fine, else what is wrong. pid/len are only looked at for C1-C6.
const char* change(Profile& p, uint8_t id, Mode m, uint16_t pid, uint8_t len);

// Saved form: "rpm=2,speed=2,...,c1=1:12B0:1". Unknown or damaged entries are skipped
// and channels not mentioned keep their default.
size_t toText(const Profile& p, char* out, size_t n);
void   fromText(const char* text, Profile& p);

// FAST PCM channels packed into DPIDs FE, FD, FC ... (6 bytes each)
struct Packing {
  dpid::DpidDef defs[dpid::Manager::kMaxDefs];
  uint8_t ndefs;
  int8_t  def[COUNT];    // index into defs, -1 = not in a DPID
  uint8_t slot[COUNT];
  uint8_t chan[dpid::Manager::kMaxDefs][6];
  uint8_t overflow;      // FAST channels that did not fit: polled one at a time instead
};
void pack(const Profile& p, Packing& out);

}  // namespace ch
