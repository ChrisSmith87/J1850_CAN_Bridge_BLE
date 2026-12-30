// ChannelGateway: collects the channels chosen in a Profile and builds the CAN frames.
// Like C5Gateway in J1850_CAN_Bridge_ESP32 (same turn-taking, fallbacks and 0x600-0x603
// layout), but driven by the channel table instead of fixed PIDs.
//
// FAST PCM channels come from the DPIDs. If the PCM refuses one, if it does not fit, or if
// DPIDs do not run at all, it is polled on its own (Mode 01 / 22). ABS channels are asked
// for together in one request. In poll mode PCM and other requests take strict turns.
#pragma once
#include "Channels.h"

namespace ch {

// Time of an event, for variables where 0 means "never". Must not be later than now:
// "now - t" would wrap round and make a new value look old.
inline uint32_t stamp(uint32_t now) { return now ? now : 1; }

struct Frames { static const uint8_t N = 9; uint32_t id[N]; uint8_t data[N][8]; };   // 0x600-0x608

class Gateway {
 public:
  typedef bool (*SendFn)(void* ctx, const uint8_t* b, uint8_t n);

  Gateway(dpid::Manager& mgr, const Profile& p, const Packing& k, SendFn send, void* ctx, uint32_t now);
  void inherit(const Gateway& old);      // after a settings change: broadcasts and frame counter

  void onDpid(uint8_t index, const uint8_t* data, uint32_t now);   // DpidManager packet callback
  void onFrame(const uint8_t* f, uint8_t n, uint32_t now);         // every frame heard (CRC included)
  void pollTask(uint32_t now);                                     // call every loop pass
  void drain(uint32_t now) { timeouts(now); mgr_.holdTx(true); }   // instead of pollTask: send nothing new
  void build(uint32_t now, Frames& out, uint8_t statusFlags, float cyclesPerSec);

  bool valid(uint8_t id, uint32_t now) const;
  // Value as text, "-" = no data, "!" = the PCM answers "not supported"
  void text(uint8_t id, uint32_t now, char* out, size_t n) const;
  float value(uint8_t id, uint32_t now) const;       // in the channel's unit; only if valid(). Not for WHEELS
  uint32_t raw(uint8_t id) const { return raw_[id]; }
  const Profile& profile() const { return p_; }
  bool awaiting() const { return awaiting_; }
  bool fallback() const { return fallback_; }        // DPIDs not running: polling one at a time
  bool busActive(uint32_t now) const { return lastFrameMs_ && now - lastFrameMs_ < 3000; }

  // Battery voltage broadcast by the cluster (kept across resets by main.cpp)
  float bcBattV = 0; uint32_t bcBattMs = 0;
  uint32_t pollsSent = 0, pollsOk = 0, pollTimeouts = 0;

 private:
  bool on(uint8_t id) const { return p_.s[id].mode != OFF; }
  bool inDpid(uint8_t id) const;
  bool due(uint8_t id, uint32_t now) const;
  int  nextSingle(uint32_t now) const;
  uint8_t absDue(uint32_t now) const;
  void store(uint8_t id, uint32_t raw, uint32_t now);
  void singleDone(uint8_t id, uint32_t now);
  void absReply(uint8_t bit, uint32_t now);
  bool sendAbs(uint8_t mask, uint32_t now);
  bool sendSingle(uint8_t id, uint32_t now);
  void timeouts(uint32_t now);
  bool battery(uint32_t now, float& v) const;
  bool fuel(uint32_t now, float& pct) const;
  float brakePct() const;

  dpid::Manager& mgr_;
  const Profile& p_;
  const Packing& k_;
  SendFn send_; void* ctx_;

  uint32_t raw_[COUNT] = {0}, ms_[COUNT] = {0};
  uint32_t reqMs_[COUNT] = {0}, holdoff_[COUNT] = {0};
  uint8_t  fails_[COUNT] = {0};
  bool     refused_[COUNT] = {false};
  uint16_t bcFuel_ = 0; uint32_t bcFuelMs_ = 0;
  uint32_t lastFrameMs_ = 0;
  uint16_t counter_ = 0;

  bool awaiting_ = false;
  uint8_t awaitCh_ = 0, awaitAbs_ = 0, absGot_ = 0;      // awaitAbs_ != 0: an ABS request is out
  uint32_t sentMs_ = 0, doneMs_ = 0;
  bool absCombined_ = true; uint8_t absPartial_ = 0, absRobin_ = 0;
  bool absTurn_ = true, singleTurn_ = true, lastAbs_ = false;
  uint8_t robin_ = 0;
  uint32_t seenPolls_ = 0;
  bool fallback_ = false; uint32_t lastRunMs_, lastPackets_ = 0;
};

}  // namespace ch
