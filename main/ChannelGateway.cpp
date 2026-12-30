#include "ChannelGateway.h"
#include <stdio.h>
#include <string.h>
#include "config.h"

namespace ch {

static const uint8_t  NODE = 0xF1;
static const uint32_t SLOW_MS = 1000;          // SLOW channels: ask this often
static const uint32_t SINGLE_TIMEOUT_MS = 80, ABS_TIMEOUT_MS = 120, GAP_MS = 10;
static const uint32_t HOLDOFF_MS = 10000;      // after 3 missed answers, or a refusal
static const uint8_t  ABS_IDS[3] = {WHEELS, STEER, BRAKE};

static uint8_t clampByte(float v, int hi) { return v < 0 ? 0 : v > hi ? hi : (uint8_t)v; }
static uint8_t bits(uint8_t m) { return (m & 1) + ((m >> 1) & 1) + ((m >> 2) & 1); }

Gateway::Gateway(dpid::Manager& mgr, const Profile& p, const Packing& k, SendFn send, void* ctx, uint32_t now)
    : mgr_(mgr), p_(p), k_(k), send_(send), ctx_(ctx), doneMs_(now), lastRunMs_(now) {}

void Gateway::inherit(const Gateway& o) {
  bcBattV = o.bcBattV; bcBattMs = o.bcBattMs;
  bcFuel_ = o.bcFuel_; bcFuelMs_ = o.bcFuelMs_;
  lastFrameMs_ = o.lastFrameMs_;
  counter_ = o.counter_;
}

// ---------------------------------------------------------------- values in
void Gateway::store(uint8_t id, uint32_t raw, uint32_t now) {
  if (!on(id)) return;
  if (id == BATT && (raw < 60 || raw > 180)) return;       // not a battery voltage
  raw_[id] = raw; ms_[id] = stamp(now); refused_[id] = false;
}

void Gateway::onDpid(uint8_t d, const uint8_t* data, uint32_t now) {
  if (d >= k_.ndefs) return;
  for (uint8_t s = 0; s < k_.defs[d].nslots; s++)
    if (mgr_.slotOk(d, s)) store(k_.chan[d][s], dpid::Manager::slotRaw(k_.defs[d], s, data), now);
}

void Gateway::onFrame(const uint8_t* f, uint8_t n, uint32_t now) {
  lastFrameMs_ = stamp(now);
  if (n < 5) return;
  const uint8_t m = n - 1;                                 // without the CRC byte

  if (f[1] == NODE && f[3] == 0x6A) {                      // module $2A replies: 6C F1 <module> 6A <DPID> <data>
    const uint8_t mod = f[2], dp = f[4], dn = m - 5;
    const uint8_t* d = f + 5;
    if (mod == 0x28 && dp == 0x20 && dn >= 4) {
      store(WHEELS, ((uint32_t)d[0] << 24) | ((uint32_t)d[1] << 16) | ((uint32_t)d[2] << 8) | d[3], now); absReply(1, now);
    } else if (mod == 0x28 && dp == 0x40 && dn >= 6) { store(STEER, ((uint32_t)d[4] << 8) | d[5], now); absReply(2, now); }
    else if (mod == 0x28 && dp == 0x41 && dn >= 6) { store(BRAKE, d[5], now); absReply(4, now); }
    else if (mod == 0x60 && dp == 0x12 && dn >= 2) { store(OILT, d[1], now); singleDone(OILT, now); }
    return;
  }

  // Answer to a PCM channel polled on its own
  const bool waiting = awaiting_ && !awaitAbs_ && INFO[awaitCh_].src == PCM;
  const uint16_t pid = p_.s[awaitCh_].pid;
  if (f[1] == NODE && f[2] == 0x10 && f[3] == 0x62) {      // Mode 22: 6C F1 10 62 <hi> <lo> <value>
    if (waiting && m >= 7 && (((uint16_t)f[4] << 8) | f[5]) == pid) {
      uint32_t v = 0;
      for (uint8_t i = 0; i < p_.s[awaitCh_].len && 6 + i < m; i++) v = (v << 8) | f[6 + i];
      store(awaitCh_, v, now); singleDone(awaitCh_, now);
    }
    return;
  }
  if (f[1] == NODE && f[2] == 0x10 && f[3] == 0x7F && f[4] == 0x22) {      // refused
    if (waiting && pid >= 0x100) {
      refused_[awaitCh_] = true;
      singleDone(awaitCh_, now);
      holdoff_[awaitCh_] = (now + HOLDOFF_MS) | 1;
    }
    return;
  }
  if (f[0] == 0x48 && f[1] == 0x6B && f[2] == 0x10 && f[3] == 0x41) {      // Mode 01: 48 6B 10 41 <PID> <data>
    if (waiting && m >= 6 && f[4] == pid) {
      uint32_t v = 0;
      for (uint8_t i = 0; i < p_.s[awaitCh_].len && 5 + i < m; i++) v = (v << 8) | f[5 + i];
      store(awaitCh_, v, now); singleDone(awaitCh_, now);
    }
    return;
  }

  // Broadcasts
  if (m >= 6 && f[0] == 0x88 && f[1] == 0x1B && f[2] == 0x10 && f[3] == 0x10) store(RPM, ((uint32_t)f[4] << 8) | f[5], now);
  else if (m >= 5 && f[0] == 0x68 && f[1] == 0x49 && f[2] == 0x10 && f[3] == 0x10) store(ECT, f[4], now);
  else if (m >= 6 && f[0] == 0xA8 && f[1] == 0x73 && f[2] == 0x60 && f[3] == 0x08) {
    const float v = (((uint16_t)f[4] << 8) | f[5]) / 100.0f;
    if (v >= 6.0f && v <= 18.0f) { bcBattV = v; bcBattMs = stamp(now); }
  } else if (m >= 6 && f[0] == 0xA8 && f[1] == 0x83 && f[2] == 0x10 && f[3] == 0x13) {
    bcFuel_ = (uint16_t)((f[4] << 8) | f[5]); bcFuelMs_ = stamp(now);
  }
}

// ---------------------------------------------------------------- requests
bool Gateway::inDpid(uint8_t id) const {
  return k_.def[id] >= 0 && !fallback_ && mgr_.slotOk(k_.def[id], k_.slot[id]);
}

bool Gateway::due(uint8_t id, uint32_t now) const {
  if (!on(id) || (holdoff_[id] && (int32_t)(now - holdoff_[id]) < 0)) return false;
  if (p_.s[id].mode == SLOW) return !reqMs_[id] || now - reqMs_[id] >= SLOW_MS;
  return INFO[id].src != PCM || !inDpid(id);
}

int Gateway::nextSingle(uint32_t now) const {
  for (uint8_t k = 0; k < COUNT; k++) {
    const uint8_t id = (robin_ + k) % COUNT;
    if (INFO[id].src != ABS && due(id, now)) return id;
  }
  return -1;
}

uint8_t Gateway::absDue(uint32_t now) const {
  uint8_t m = 0;
  for (uint8_t k = 0; k < 3; k++) if (due(ABS_IDS[k], now)) m |= 1 << k;
  if (absCombined_ || bits(m) < 2) return m;
  for (uint8_t k = 0; k < 3; k++) {                        // one at a time, in turn
    const uint8_t b = 1 << ((absRobin_ + k) % 3);
    if (m & b) return b;
  }
  return 0;
}

void Gateway::singleDone(uint8_t id, uint32_t now) {
  if (!awaiting_ || awaitAbs_ || awaitCh_ != id) return;
  awaiting_ = false; doneMs_ = now; pollsOk++;
  fails_[id] = 0; holdoff_[id] = 0;
}

void Gateway::absReply(uint8_t bit, uint32_t now) {
  if (!awaiting_ || !(awaitAbs_ & bit)) return;
  absGot_ |= bit;
  for (uint8_t k = 0; k < 3; k++) if (bit & (1 << k)) { fails_[ABS_IDS[k]] = 0; holdoff_[ABS_IDS[k]] = 0; }
  if (absGot_ != awaitAbs_) return;
  if (bits(awaitAbs_) > 1) absPartial_ = 0;
  awaiting_ = false; doneMs_ = now; pollsOk++;
}

void Gateway::timeouts(uint32_t now) {
  if (!awaiting_ || now - sentMs_ <= (awaitAbs_ ? ABS_TIMEOUT_MS : SINGLE_TIMEOUT_MS)) return;
  awaiting_ = false; doneMs_ = now; pollTimeouts++;
  if (!awaitAbs_) {
    if (++fails_[awaitCh_] >= 3) { fails_[awaitCh_] = 0; holdoff_[awaitCh_] = (now + HOLDOFF_MS) | 1; }
  } else if (absGot_) {
    // Some answered, some not: this ABS doesn't take lists, or lacks one of the DPIDs.
    // After 5 such requests ask for one at a time.
    if (++absPartial_ >= 5) absCombined_ = false;
  } else {
    for (uint8_t k = 0; k < 3; k++) {
      const uint8_t id = ABS_IDS[k];
      if ((awaitAbs_ & (1 << k)) && ++fails_[id] >= 3) { fails_[id] = 0; holdoff_[id] = (now + HOLDOFF_MS) | 1; }
    }
  }
}

bool Gateway::sendAbs(uint8_t mask, uint32_t now) {
  uint8_t r[8] = {0x6C, 0x28, NODE, 0x2A, 0x01}, len = 5;  // $2A rate 01 = one reply per DPID
  for (uint8_t k = 0; k < 3; k++) if (mask & (1 << k)) r[len++] = (uint8_t)INFO[ABS_IDS[k]].pid;
  if (!send_(ctx_, r, len)) return false;
  for (uint8_t k = 0; k < 3; k++) if (mask & (1 << k)) { reqMs_[ABS_IDS[k]] = stamp(now); absRobin_ = k + 1; }
  awaitAbs_ = mask; absGot_ = 0;
  return true;
}

bool Gateway::sendSingle(uint8_t id, uint32_t now) {
  const uint16_t pid = p_.s[id].pid;
  const uint8_t hi = pid >> 8, lo = pid & 0xFF;
  const uint8_t cl[] = {0x6C, 0x60, NODE, 0x2A, 0x01, lo}, m01[] = {0x68, 0x6A, NODE, 0x01, lo},
                m22[] = {0x6C, 0x10, NODE, 0x22, hi, lo, 0x01};
  const bool ok = INFO[id].src == CLUSTER ? send_(ctx_, cl, sizeof cl)
                : pid < 0x100             ? send_(ctx_, m01, sizeof m01)
                                          : send_(ctx_, m22, sizeof m22);
  if (!ok) return false;
  reqMs_[id] = stamp(now); robin_ = (id + 1) % COUNT;
  awaitCh_ = id; awaitAbs_ = 0;
  return true;
}

void Gateway::pollTask(uint32_t now) {
  // Go by packets, not by the RUN state: a PCM that accepts the setup but rejects $2A
  // passes through RUN without ever sending anything.
  if (mgr_.stats.packets != lastPackets_) { lastPackets_ = mgr_.stats.packets; lastRunMs_ = now; }
  fallback_ = k_.ndefs && now - lastRunMs_ > 3000;

  timeouts(now);

  // Turn-taking. In poll mode each $2A cycle gives one ABS turn and one single-poll turn.
  // Never transmit while the PCM's $2A replies are due, and hold its next $2A until our
  // turns are used up.
  const bool strict = mgr_.pollMode();
  if (!strict || mgr_.pollCount() != seenPolls_) { seenPolls_ = mgr_.pollCount(); absTurn_ = singleTurn_ = true; }
  const uint8_t abs = absTurn_ ? absDue(now) : 0;
  const int one = singleTurn_ ? nextSingle(now) : -1;
  const bool want = abs || one >= 0;
  mgr_.holdTx(awaiting_ || (strict && want));
  if (awaiting_ || !want || now - doneMs_ < GAP_MS || mgr_.busy(now)) return;

  const bool pickAbs = abs && (strict || one < 0 || !lastAbs_);
  if (!(pickAbs ? sendAbs(abs, now) : sendSingle((uint8_t)one, now))) return;
  lastAbs_ = pickAbs;
  if (strict) (pickAbs ? absTurn_ : singleTurn_) = false;
  awaiting_ = true; sentMs_ = now; pollsSent++;
  mgr_.holdTx(true);
}

// ---------------------------------------------------------------- values out
bool Gateway::valid(uint8_t id, uint32_t now) const {
  float x;
  if (id == BATT) return battery(now, x);
  if (id == FUEL) return fuel(now, x);
  uint32_t lim = INFO[id].freshMs;
  if (p_.s[id].mode == SLOW) lim = 5000;
  else if (INFO[id].src == PCM && !inDpid(id) && lim < 3000) lim = 3000;   // polled in turn with others
  return on(id) && ms_[id] && now - ms_[id] < lim;
}

// Battery and fuel: the PCM value while fresh, else the last broadcast. Broadcasts only
// come at key-on and on change, so they hold while the bus is active, then BATT_HOLD_MS.
bool Gateway::battery(uint32_t now, float& v) const {
  if (!on(BATT)) return false;
  if (ms_[BATT] && now - ms_[BATT] < (p_.s[BATT].mode == SLOW ? 5000u : 3000u)) { v = raw_[BATT] * INFO[BATT].scale; return true; }
  v = bcBattV;
  return bcBattMs && (busActive(now) || now - bcBattMs < BATT_HOLD_MS);
}

bool Gateway::fuel(uint32_t now, float& pct) const {
  if (!on(FUEL)) return false;
  if (ms_[FUEL] && now - ms_[FUEL] < (p_.s[FUEL].mode == SLOW ? 5000u : 3000u)) { pct = raw_[FUEL] * INFO[FUEL].scale; return true; }
  pct = bcFuel_ * 0.002878f / 18.5f * 100.0f;              // broadcast counts -> gallons -> % of the tank
  if (pct > 100.0f) pct = 100.0f;
  return bcFuelMs_ && (busActive(now) || now - bcFuelMs_ < BATT_HOLD_MS);
}

float Gateway::brakePct() const {
  const float v = raw_[BRAKE] * 5.0f / 255.0f;
  const float p = (v - BRAKE_V_REST) * BRAKE_PCT_AT_MAX / (BRAKE_V_MAX - BRAKE_V_REST);
  return p < 0 ? 0 : p > 100 ? 100 : p;
}

float Gateway::value(uint8_t id, uint32_t now) const {
  const Info& i = INFO[id];
  float v = 0;
  if (id == BATT) battery(now, v);
  else if (id == FUEL) fuel(now, v);
  else if (id == BRAKE) v = brakePct();
  else if (id == STEER) v = (int16_t)raw_[id] * i.scale;
  else v = (raw_[id] >> i.shift) * i.scale + i.offset;
  return v;
}

void Gateway::text(uint8_t id, uint32_t now, char* o, size_t n) const {
  if (!valid(id, now)) { snprintf(o, n, "%s", refused_[id] ? "!" : "-"); return; }
  if (id == WHEELS) {
    const uint32_t r = raw_[id];
    snprintf(o, n, "%u/%u/%u/%u", (unsigned)(r >> 24), (unsigned)(r >> 16) & 0xFF, (unsigned)(r >> 8) & 0xFF, (unsigned)r & 0xFF);
    return;
  }
  snprintf(o, n, "%.*f", INFO[id].decimals, value(id, now));
}

// Every frame is always sent. A channel that is off or has no fresh data is 0, valid bit 0.
void Gateway::build(uint32_t now, Frames& o, uint8_t statusFlags, float cps) {
  memset(&o, 0, sizeof o);
  for (uint8_t i = 0; i < Frames::N; i++) o.id[i] = 0x600 + i;
  auto put8 = [&](uint8_t id, uint8_t fr, uint8_t pos, uint8_t flagByte, uint8_t bit, uint8_t shift = 0) {
    if (!valid(id, now)) return;
    o.data[fr][pos] = (uint8_t)(raw_[id] >> shift);
    o.data[fr][flagByte] |= 1 << bit;
  };
  auto put16 = [&](uint8_t id, uint8_t fr, uint8_t pos, uint8_t flagByte, uint8_t bit) {
    if (!valid(id, now)) return;
    o.data[fr][pos] = (uint8_t)(raw_[id] >> 8); o.data[fr][pos + 1] = (uint8_t)raw_[id];
    o.data[fr][flagByte] |= 1 << bit;
  };
  float x;

  uint8_t* e = o.data[0];                                  // 0x600 engine
  if (valid(RPM, now)) { const uint16_t r = (uint16_t)((raw_[RPM] + 2) / 4); e[0] = r >> 8; e[1] = r & 0xFF; e[5] |= 1; }
  put8(SPEED, 0, 2, 5, 1);
  if (valid(TPS, now)) { e[3] = clampByte(raw_[TPS] * 200.0f / 255.0f + 0.5f, 200); e[5] |= 4; }
  put8(ECT, 0, 4, 5, 3);
  e[6] = counter_ >> 8; e[7] = counter_ & 0xFF;
  counter_++;

  uint8_t* c = o.data[1];                                  // 0x601 chassis
  if (valid(WHEELS, now)) { for (uint8_t k = 0; k < 4; k++) c[k] = (uint8_t)(raw_[WHEELS] >> (24 - 8 * k)); c[7] |= 1; }
  if (valid(BRAKE, now)) { c[4] = clampByte(brakePct() * 2.0f + 0.5f, 200); c[7] |= 2; }
  put8(OILT, 1, 5, 7, 2);
  if (battery(now, x)) { c[6] = clampByte(x * 10.0f + 0.5f, 255); c[7] |= 8; }

  put8(TRANS, 2, 0, 2, 0);                                 // 0x602 powertrain
  put8(OILP, 2, 1, 2, 1);
  put16(STEER, 2, 3, 2, 2);
  if (fuel(now, x)) { const uint16_t v = (uint16_t)(x * 100.0f + 0.5f); o.data[2][5] = v >> 8; o.data[2][6] = v & 0xFF; o.data[2][7] = 1; }

  put16(MAF, 3, 0, 7, 0);                                  // 0x603 airflow
  put8(MAP, 3, 2, 7, 1);
  put8(IAT, 3, 3, 7, 2);

  for (uint8_t k = 0; k < 7; k++) put8(LOAD + k, 4, k, 7, k);              // 0x604 fuel and spark
  for (uint8_t k = 0; k < 5; k++) put8(O2B1S1 + k, 5, k, 7, k, INFO[O2B1S1 + k].shift);   // 0x605 O2, pedal
  for (uint8_t k = 0; k < 6; k++) put16(C1 + k, 6 + k / 3, (k % 3) * 2, 7, k % 3);        // 0x606, 0x607 custom

  uint8_t* s = o.data[8];                                  // 0x608 status
  for (uint8_t i = 0; i < COUNT; i++) if (on(i)) s[i / 8] |= 1 << (i % 8);
  s[5] = k_.ndefs ? (uint8_t)mgr_.state() : 7;             // 7 = no DPIDs configured
  s[6] = clampByte(cps * 10.0f + 0.5f, 255);
  s[7] = (uint8_t)(statusFlags | (fallback_ ? 2 : 0));
}

}  // namespace ch
