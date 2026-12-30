// Text commands, the same over Bluetooth, Wi-Fi and on the serial console. One per line.
#pragma once
#include <stddef.h>
#include <stdint.h>

typedef void (*Reply)(const char* line);        // one line, without the newline

struct LineBuffer {                             // collects received bytes into lines
  char b[100]; size_t n = 0; bool tooLong = false; uint32_t lastMs = 0;
  // Returns a finished line, or nullptr. Also ends a line after 300 ms without a newline,
  // because some phone apps do not send one.
  const char* add(char c, uint32_t now);
  const char* idle(uint32_t now);
  void clear() { n = 0; tooLong = false; }
 private:
  const char* finish();
};

struct Client {                                 // one remote link
  LineBuffer line; bool was = false, live = false; uint32_t liveMs = 0;
};

void command(const char* line, Reply out, Client* from);   // from = nullptr: serial console
void live_task(Client& c, Reply out);           // sends values while "live 1" is on
