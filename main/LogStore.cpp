#include "LogStore.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

using namespace ch;

namespace logs {

static const uint32_t MAGIC = 0x4C354331;       // changes with the record layout
static const uint8_t  MARK = 0xA5;              // first byte of a record; FF = nothing written
static const float    P10[4] = {1, 10, 100, 1000};

static bool isSigned(uint8_t id) { return INFO[id].offset < 0 || id == STEER; }
static bool masked(const uint8_t* m, uint8_t id) { return m[id / 8] & (1 << (id % 8)); }

static uint8_t crc8(const uint8_t* d, size_t n) {
  uint8_t c = 0xFF;
  while (n--) { c ^= *d++; for (int k = 0; k < 8; k++) c = c & 0x80 ? (uint8_t)(c << 1) ^ 0x1D : c << 1; }
  return c;
}

uint16_t Store::crc16(const void* d, size_t n) {
  const uint8_t* p = (const uint8_t*)d; uint16_t c = 0xFFFF;
  while (n--) { c ^= (uint16_t)(*p++ << 8); for (int k = 0; k < 8; k++) c = c & 0x8000 ? (uint16_t)(c << 1) ^ 0x1021 : c << 1; }
  return c;
}

bool Store::readHeader(uint32_t s, Header& h) const {
  return f_.read(s * SECTOR, &h, sizeof h) && h.magic == MAGIC && h.crc == crc16(&h, offsetof(Header, crc)) &&
         h.recLen >= 7 && h.recLen < 128;
}

void Store::begin(const Flash& f, uint32_t hidden) {
  f_ = f; hidden_ = hidden; next_ = seq_ = 0; session_ = hidden; on_ = failed_ = false;
  Header h;
  for (uint32_t s = 0; s < count(); s++) {
    if (!readHeader(s, h)) continue;
    if (h.seq > seq_) { seq_ = h.seq; next_ = (s + 1) % count(); }
    if (h.session > session_) session_ = h.session;
  }
}

// ---------------------------------------------------------------- writing
bool Store::newSector() {
  sector_ = next_;
  h_.seq = ++seq_;
  h_.crc = crc16(&h_, offsetof(Header, crc));
  h_.unixStart = unixStart_ ? unixStart_ : 0xFFFFFFFF;
  if (!f_.erase(sector_ * SECTOR) || !f_.write(sector_ * SECTOR, &h_, sizeof h_)) {
    on_ = false; failed_ = true;
    return false;
  }
  h_.index++;
  next_ = (sector_ + 1) % count();
  pos_ = DATA;
  return true;
}

bool Store::start(const Profile& p, uint32_t now, uint32_t unixNow) {
  memset(&h_, 0, sizeof h_);
  h_.magic = MAGIC;
  h_.session = session_ + 1;
  uint8_t n = 0, bytes = 0;
  for (uint8_t i = 0; i < COUNT; i++) {
    if (p.s[i].mode == OFF) continue;
    h_.mask[i / 8] |= 1 << (i % 8);
    n++; bytes += i == WHEELS ? 4 : 2;
    if (isCustom(i)) h_.custom[i - C1] = p.s[i].pid;
  }
  if (!n) return false;                                       // nothing to log
  h_.recLen = 1 + 4 + (n + 7) / 8 + bytes + 1;                // mark, time, valid bits, values, crc
  t0_ = now; unixStart_ = unixNow; failed_ = false;
  if (!newSector()) return false;
  session_ = h_.session;
  on_ = true;
  return true;
}

void Store::append(const Gateway& g, uint32_t now) {
  if (!on_ || (pos_ + h_.recLen > SECTOR && !newSector())) return;
  uint8_t r[128] = {0};
  uint8_t n = 0, enabled = 0;
  for (uint8_t i = 0; i < COUNT; i++) enabled += masked(h_.mask, i);
  const uint32_t t = now - t0_;
  r[0] = MARK; memcpy(r + 1, &t, 4);
  uint8_t* v = r + 5 + (enabled + 7) / 8;
  for (uint8_t i = 0; i < COUNT; i++) {
    if (!masked(h_.mask, i)) continue;
    const bool ok = g.valid(i, now);
    if (ok) r[5 + n / 8] |= 1 << (n % 8);
    n++;
    if (i == WHEELS) {
      const uint32_t w = ok ? g.raw(i) : 0;
      for (uint8_t k = 0; k < 4; k++) *v++ = (uint8_t)(w >> (24 - 8 * k));
    } else {
      long x = ok ? lroundf(g.value(i, now) * P10[INFO[i].decimals]) : 0;
      const long lo = isSigned(i) ? -32768 : 0, hi = isSigned(i) ? 32767 : 65535;
      x = x < lo ? lo : x > hi ? hi : x;
      *v++ = (uint8_t)x; *v++ = (uint8_t)(x >> 8);
    }
  }
  *v++ = crc8(r, h_.recLen - 1);
  if (!f_.write(sector_ * SECTOR + pos_, r, h_.recLen)) { on_ = false; failed_ = true; return; }
  pos_ += h_.recLen;
}

void Store::setTime(uint32_t now, uint32_t unixNow) {
  if (!on_ || unixStart_) return;
  unixStart_ = unixNow - (now - t0_) / 1000;
  f_.write(sector_ * SECTOR + offsetof(Header, unixStart), &unixStart_, 4);   // was left blank
}

// ---------------------------------------------------------------- reading
static uint32_t date(uint32_t u) { return u > 1700000000u && u < 4000000000u ? u : 0; }

uint32_t Store::lastTime(uint32_t s, const Header& h) const {
  uint32_t lo = 0, hi = (SECTOR - DATA) / h.recLen;            // records are packed: find the last one
  while (lo < hi) {
    const uint32_t m = (lo + hi) / 2; uint8_t b = 0xFF;
    f_.read(s * SECTOR + DATA + m * h.recLen, &b, 1);
    if (b == 0xFF) hi = m; else lo = m + 1;
  }
  while (lo--) {                                               // the very last may be cut off
    uint8_t r[128];
    if (f_.read(s * SECTOR + DATA + lo * h.recLen, r, h.recLen) && r[0] == MARK && crc8(r, h.recLen - 1) == r[h.recLen - 1]) {
      uint32_t t; memcpy(&t, r + 1, 4); return t;
    }
  }
  return 0;
}

size_t Store::list(Session* out, size_t max) const {
  size_t n = 0;
  const uint32_t end = next_, c = count();
  Header h;
  for (uint32_t k = 1; k <= c; k++) {                          // newest sector first
    const uint32_t s = (end + c - k) % c;
    if (!readHeader(s, h) || h.session <= hidden_) continue;
    if (n && out[n - 1].id == h.session) {
      out[n - 1].sectors++;
      if (date(h.unixStart)) out[n - 1].unixStart = h.unixStart;
      if (!out[n - 1].ms) out[n - 1].ms = lastTime(s, h);
      continue;
    }
    if (n && h.session > out[n - 1].id) continue;              // being overwritten right now
    if (n == max) break;
    out[n++] = {h.session, date(h.unixStart), lastTime(s, h), 1};
  }
  return n;
}

bool Store::csv(uint32_t id, uint8_t* b, Out out, void* ctx) const {
  if (id <= hidden_) return false;
  const uint32_t begin = next_, c = count();
  bool any = false;
  char l[512]; size_t k;
  for (uint32_t q = 0; q < c; q++) {                           // oldest sector first
    const uint32_t s = (begin + q) % c;
    Header h, again;
    if (!readHeader(s, h) || h.session != id) continue;
    if (!f_.read(s * SECTOR, b, SECTOR)) continue;
    if (!readHeader(s, again) || again.seq != h.seq) continue;  // overwritten while we read it
    if (!any) {
      any = true;
      k = snprintf(l, sizeof l, "Time (s)");
      for (uint8_t i = 0; i < COUNT; i++) {
        if (!masked(h.mask, i)) continue;
        if (i == WHEELS) k += snprintf(l + k, sizeof l - k, ",Wheel FL (km/h),Wheel FR (km/h),Wheel RL (km/h),Wheel RR (km/h)");
        else if (isCustom(i)) k += snprintf(l + k, sizeof l - k, ",%s PID %04X (raw)", INFO[i].name, h.custom[i - C1]);
        else k += snprintf(l + k, sizeof l - k, ",%s (%s)", INFO[i].name, INFO[i].unit);
        if (k > sizeof l - 100) { if (!out(ctx, l, k)) return true; k = 0; }
      }
      k += snprintf(l + k, sizeof l - k, "\r\n");
      if (!out(ctx, l, k)) return true;
    }
    uint8_t enabled = 0;
    for (uint8_t i = 0; i < COUNT; i++) enabled += masked(h.mask, i);
    for (uint32_t p = DATA; p + h.recLen <= SECTOR; p += h.recLen) {
      const uint8_t* r = b + p;
      if (r[0] == 0xFF) break;
      if (r[0] != MARK || crc8(r, h.recLen - 1) != r[h.recLen - 1]) continue;   // cut off by power loss
      uint32_t t; memcpy(&t, r + 1, 4);
      k = snprintf(l, sizeof l, "%lu.%03lu", (unsigned long)(t / 1000), (unsigned long)(t % 1000));
      const uint8_t* v = r + 5 + (enabled + 7) / 8;
      uint8_t n = 0;
      for (uint8_t i = 0; i < COUNT; i++) {
        if (!masked(h.mask, i)) continue;
        const bool ok = r[5 + n / 8] & (1 << (n % 8));
        n++;
        if (i == WHEELS) {
          for (uint8_t w = 0; w < 4; w++, v++) k += ok ? snprintf(l + k, sizeof l - k, ",%u", *v) : snprintf(l + k, sizeof l - k, ",");
        } else {
          const uint16_t u = (uint16_t)(v[0] | (v[1] << 8)); v += 2;
          const float x = (isSigned(i) ? (float)(int16_t)u : (float)u) / P10[INFO[i].decimals];
          k += ok ? snprintf(l + k, sizeof l - k, ",%.*f", INFO[i].decimals, x) : snprintf(l + k, sizeof l - k, ",");
        }
      }
      k += snprintf(l + k, sizeof l - k, "\r\n");
      if (!out(ctx, l, k)) return true;
    }
  }
  return any;
}

}  // namespace logs
