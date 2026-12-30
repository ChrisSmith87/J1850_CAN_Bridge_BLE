// Data logs in a ring of 4 KB flash sectors: the oldest log is overwritten when it is full.
// Each record is written as it is made, and each sector says for itself which session and
// channels it holds, so losing power costs at most the record being written.
// Portable C++; the flash is reached through a few functions so it can be tested on a PC.
#pragma once
#include "ChannelGateway.h"

namespace logs {

struct Flash {
  uint32_t size;                                             // bytes, multiple of 4096
  bool (*read)(uint32_t addr, void* d, size_t n);
  bool (*write)(uint32_t addr, const void* d, size_t n);     // only turns 1 bits into 0
  bool (*erase)(uint32_t addr);                              // one sector
};

struct Session { uint32_t id, unixStart, ms, sectors; };     // unixStart 0 = date not known

class Store {
 public:
  static const uint32_t SECTOR = 4096;
  typedef bool (*Out)(void* ctx, const char* s, size_t n);   // false = stop

  void begin(const Flash& f, uint32_t hiddenUpTo);           // finds the end of the ring
  bool start(const ch::Profile& p, uint32_t now, uint32_t unixNow);
  void append(const ch::Gateway& g, uint32_t now);
  void stop() { on_ = false; }
  bool active() const { return on_; }
  bool failed() const { return failed_; }                    // flash error: logging stopped
  uint32_t session() const { return session_; }              // newest one, running or not
  uint32_t seconds(uint32_t now) const { return on_ ? (now - t0_) / 1000 : 0; }
  void setTime(uint32_t now, uint32_t unixNow);              // the phone told us the date
  void hideUpTo(uint32_t id) { hidden_ = id; }

  // These may run in another task while records are being added.
  size_t list(Session* out, size_t max) const;               // newest first
  bool csv(uint32_t id, uint8_t* sector, Out out, void* ctx) const;   // sector = 4 KB buffer

 private:
  struct Header {
    uint32_t magic, seq, session, index;
    uint8_t  mask[5], recLen;
    uint16_t custom[6];
    uint16_t crc;                                            // over everything above
    uint32_t unixStart;                                      // all ones until the date is known
  };
  static const uint32_t DATA = 48;                           // records start here
  static uint16_t crc16(const void* d, size_t n);
  bool readHeader(uint32_t sector, Header& h) const;
  bool newSector();
  uint32_t lastTime(uint32_t sector, const Header& h) const;
  uint32_t count() const { return f_.size / SECTOR; }

  Flash f_ = {};
  Header h_ = {};
  uint32_t next_ = 0, seq_ = 0, session_ = 0, hidden_ = 0;
  uint32_t sector_ = 0, pos_ = 0, t0_ = 0, unixStart_ = 0;
  bool on_ = false, failed_ = false;
};

}  // namespace logs
