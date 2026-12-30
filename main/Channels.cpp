#include "Channels.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

namespace ch {

static const float PCT = 100.0f / 255.0f, TRIM = 100.0f / 128.0f;

const Info INFO[COUNT] = {
  // key      name                     unit    src      pid     len def   tested scale    offset shift dec fresh
  {"rpm",    "Engine RPM",            "rpm",  PCM,     0x000C, 2, FAST, true,  0.25f,     0,      0, 0, 1000},
  {"speed",  "Vehicle speed",         "km/h", PCM,     0x000D, 1, FAST, true,  1,         0,      0, 0, 1000},
  {"tps",    "Throttle position",     "%",    PCM,     0x0011, 1, FAST, true,  PCT,       0,      0, 1, 1000},
  {"ect",    "Coolant temp",          "C",    PCM,     0x0005, 1, FAST, true,  1,         -40,    0, 0, 5000},
  {"map",    "Manifold pressure",     "kPa",  PCM,     0x000B, 1, FAST, true,  1,         0,      0, 0, 2000},
  {"maf",    "Mass air flow",         "g/s",  PCM,     0x0010, 2, FAST, true,  0.01f,     0,      0, 2, 2000},
  {"iat",    "Intake air temp",       "C",    PCM,     0x000F, 1, SLOW, true,  1,         -40,    0, 0, 3000},
  {"trans",  "Trans fluid temp",      "C",    PCM,     0x1940, 1, FAST, true,  1,         -40,    0, 0, 5000},
  {"oilp",   "Oil pressure",          "raw",  PCM,     0x115C, 1, FAST, true,  1,         0,      0, 0, 2000},
  {"batt",   "Battery voltage",       "V",    PCM,     0x1141, 1, FAST, true,  0.1f,      0,      0, 1, 2000},
  {"fuel",   "Fuel level",            "%",    PCM,     0x12C5, 1, FAST, true,  PCT,       0,      0, 1, 2000},
  {"load",   "Engine load",           "%",    PCM,     0x0004, 1, OFF,  false, PCT,       0,      0, 1, 2000},
  {"spark",  "Spark advance",         "deg",  PCM,     0x000E, 1, OFF,  false, 0.5f,      -64,    0, 1, 2000},
  {"stft1",  "Short fuel trim B1",    "%",    PCM,     0x0006, 1, OFF,  false, TRIM,      -100,   0, 1, 2000},
  {"ltft1",  "Long fuel trim B1",     "%",    PCM,     0x0007, 1, OFF,  false, TRIM,      -100,   0, 1, 2000},
  {"stft2",  "Short fuel trim B2",    "%",    PCM,     0x0008, 1, OFF,  false, TRIM,      -100,   0, 1, 2000},
  {"ltft2",  "Long fuel trim B2",     "%",    PCM,     0x0009, 1, OFF,  false, TRIM,      -100,   0, 1, 2000},
  {"knock",  "Knock retard",          "raw",  PCM,     0x11A6, 1, OFF,  false, 1,         0,      0, 0, 2000},
  {"o2b1s1", "O2 front bank 1",       "V",    PCM,     0x0014, 2, OFF,  false, 0.005f,    0,      8, 3, 2000},
  {"o2b2s1", "O2 front bank 2",       "V",    PCM,     0x0018, 2, OFF,  false, 0.005f,    0,      8, 3, 2000},
  {"o2b1s2", "O2 rear bank 1",        "V",    PCM,     0x1146, 1, OFF,  false, 1.107f / 255, 0,   0, 3, 2000},
  {"o2b2s2", "O2 rear bank 2",        "V",    PCM,     0x1149, 1, OFF,  false, 1.107f / 255, 0,   0, 3, 2000},
  {"pedal",  "Accelerator pedal",     "raw",  PCM,     0x12B0, 1, OFF,  false, 1,         0,      0, 0, 2000},
  {"c1",     "Custom 1",              "raw",  PCM,     0,      1, OFF,  false, 1,         0,      0, 0, 2000},
  {"c2",     "Custom 2",              "raw",  PCM,     0,      1, OFF,  false, 1,         0,      0, 0, 2000},
  {"c3",     "Custom 3",              "raw",  PCM,     0,      1, OFF,  false, 1,         0,      0, 0, 2000},
  {"c4",     "Custom 4",              "raw",  PCM,     0,      1, OFF,  false, 1,         0,      0, 0, 2000},
  {"c5",     "Custom 5",              "raw",  PCM,     0,      1, OFF,  false, 1,         0,      0, 0, 2000},
  {"c6",     "Custom 6",              "raw",  PCM,     0,      1, OFF,  false, 1,         0,      0, 0, 2000},
  {"wheels", "Wheel speeds LF/RF/LR/RR", "km/h", ABS,  0x20,   4, FAST, true,  1,         0,      0, 0, 2000},
  {"steer",  "Steering angle",        "deg",  ABS,     0x40,   2, FAST, true,  0.25f,     0,      0, 1, 2000},
  {"brake",  "Brake pedal",           "%",    ABS,     0x41,   1, FAST, true,  1,         0,      0, 1, 2000},
  {"oilt",   "Oil temp",              "C",    CLUSTER, 0x12,   1, SLOW, true,  1,         -40,    0, 0, 5000},
};

void setDefaults(Profile& p) {
  for (uint8_t i = 0; i < COUNT; i++) p.s[i] = {(uint8_t)INFO[i].def, INFO[i].len, INFO[i].pid};
}

bool same(const Profile& a, const Profile& b) {
  for (uint8_t i = 0; i < COUNT; i++)
    if (a.s[i].mode != b.s[i].mode || a.s[i].len != b.s[i].len || a.s[i].pid != b.s[i].pid) return false;
  return true;
}

int find(const char* key) {
  for (uint8_t i = 0; i < COUNT; i++) if (!strcmp(INFO[i].key, key)) return i;
  return -1;
}

const char* change(Profile& p, uint8_t id, Mode m, uint16_t pid, uint8_t len) {
  if (id >= COUNT || m > FAST) return "bad channel or mode";
  Setting& s = p.s[id];
  if (isCustom(id)) {
    if (len < 1 || len > 2) return "length must be 1 or 2";
    if (m != OFF && (pid == 0 || pid == 0xFFFF)) return "set a PID first";
    s.pid = pid; s.len = len;
  }
  s.mode = m;
  return nullptr;
}

size_t toText(const Profile& p, char* out, size_t n) {
  size_t k = 0;
  if (n) out[0] = 0;
  for (uint8_t i = 0; i < COUNT; i++) {
    char e[24];
    int w = isCustom(i) ? snprintf(e, sizeof e, "%s=%u:%04X:%u", INFO[i].key, p.s[i].mode, p.s[i].pid, p.s[i].len)
                        : snprintf(e, sizeof e, "%s=%u", INFO[i].key, p.s[i].mode);
    if (k + w + 2 > n) return 0;                    // buffer too small: caller must not save this
    if (k) out[k++] = ',';
    memcpy(out + k, e, w + 1);
    k += w;
  }
  return k;
}

void fromText(const char* t, Profile& p) {
  setDefaults(p);
  while (*t) {
    char e[24]; size_t n = strcspn(t, ",");
    if (n < sizeof e) {
      memcpy(e, t, n); e[n] = 0;
      char* eq = strchr(e, '=');
      if (eq) {
        *eq = 0;
        const int id = find(e);
        unsigned m = 9, pid = 0, len = 1;
        const int got = sscanf(eq + 1, "%u:%x:%u", &m, &pid, &len);
        if (id >= 0 && m <= FAST && (isCustom(id) ? got == 3 && pid <= 0xFFFF && len <= 2 : got == 1))
          change(p, id, (Mode)m, (uint16_t)pid, (uint8_t)len);
      }
    }
    t += n;
    if (*t) t++;
  }
}

void pack(const Profile& p, Packing& o) {
  memset(&o, 0, sizeof o);
  memset(o.def, -1, sizeof o.def);
  uint8_t used[dpid::Manager::kMaxDefs] = {0};
  for (uint8_t i = 0; i < COUNT; i++) {
    if (INFO[i].src != PCM || p.s[i].mode != FAST) continue;
    uint8_t d = 0;
    while (d < dpid::Manager::kMaxDefs && used[d] + p.s[i].len > 6) d++;   // first DPID with room
    if (d == dpid::Manager::kMaxDefs) { o.overflow++; continue; }
    dpid::DpidDef& def = o.defs[d];
    def.id = 0xFE - d;
    o.def[i] = d; o.slot[i] = def.nslots;
    o.chan[d][def.nslots] = i;
    def.slots[def.nslots++] = {p.s[i].pid, p.s[i].len};
    used[d] += p.s[i].len;
    if (d >= o.ndefs) o.ndefs = d + 1;
  }
}

}  // namespace ch
