// Runs the real main loop, commands, gateway, DPID engine and log store against a simulated
// car, phone, console and flash. Checks every CAN frame sent. From the project folder:
//   zig c++ -std=c++17 -O2 -Itest/stubs -Itest -Imain test/bridge_test.cpp main/main.cpp main/Commands.cpp main/Channels.cpp
//       main/ChannelGateway.cpp main/DpidManager.cpp main/UartHost.cpp main/LogStore.cpp -o bt && ./bt <test>
#include <stdlib.h>
#include <string.h>
#include <functional>
#include <string>
#include "car_sim.h"
#include "ChannelGateway.h"
#include "LogStore.h"
#include "app.h"
#include "ble_uart.h"
#include "bootloader_random.h"
#include "can_out.h"
#include "esp_timer.h"
#include "log_flash.h"
#include "settings.h"
#include "stub.h"
#include "vpw_link.h"
#include "web.h"
using namespace ch;
extern "C" void app_main(void);

static Car car;
static std::string test, phoneIn, phoneOut, webIn, webOut;
static bool phone = true, webOn = false, linkUp = true;
static std::map<std::string, std::string> nvs;
static uint32_t fails, checks, badBytes, longestGap, lastCan;
static ch::Frames can;
#define CHECK(c) do { checks++; if (!(c)) { fails++; fprintf(stderr, "FAIL line %d at %u ms: %s\n", __LINE__, now_ms(), #c); } } while (0)

// ---------------------------------------------------------------- hardware stand-ins
int64_t esp_timer_get_time(void) { return car.t; }
int esp_reset_reason(void) { return ESP_RST_POWERON; }
uint32_t esp_random(void) { return rand() * 32768u + rand(); }
void bootloader_random_enable(void) {}
void bootloader_random_disable(void) {}
int gpio_config(const gpio_config_t*) { return 0; }
int gpio_set_level(int, int) { return 0; }
int uart_driver_install(int, int, int, int, void*, int) { return 0; }
int uart_read_bytes(int, void*, uint32_t, int) { return 0; }
void uart_vfs_dev_use_driver(int) {}
void settings_init(void) {}
bool settings_load(const char* k, char* o, size_t n) { if (!nvs.count(k) || nvs[k].size() >= n) return false; strcpy(o, nvs[k].c_str()); return true; }
bool settings_save(const char* k, const char* v) { nvs[k] = v; return true; }
void ble_uart_init(const char*, uint32_t) {}
void ble_uart_set_pin(uint32_t) {}
void ble_uart_service(void) {}
bool ble_uart_ready(void) { return phone; }
static size_t take(std::string& s, char* o, size_t n) { n = n < s.size() ? n : s.size(); memcpy(o, s.data(), n); s.erase(0, n); return n; }
size_t ble_uart_read(char* o, size_t n) { return take(phoneIn, o, n); }
bool ble_uart_write(const char* s, size_t n) { phoneOut.append(s, n); return true; }
void web_init(const char*, const char*, const logs::Store*) {}
bool web_ready() { return webOn; }
size_t web_read(char* o, size_t n) { return take(webIn, o, n); }
bool web_write(const char* s, size_t n) { webOut.append(s, n); return true; }

static std::vector<uint8_t> flash(64 * 4096, 0x00);          // starts as garbage, not erased
static int cutAfter = -1;                                    // power fails after this many more bytes
bool log_flash_open(logs::Flash& f) {
  f.size = flash.size();
  f.read = [](uint32_t a, void* d, size_t n) { memcpy(d, &flash[a], n); return true; };
  f.write = [](uint32_t a, const void* d, size_t n) {
    for (size_t i = 0; i < n; i++) { if (cutAfter == 0) return true; if (cutAfter > 0) cutAfter--; flash[a + i] &= ((const uint8_t*)d)[i]; }
    return true; };
  f.erase = [](uint32_t a) { if (cutAfter) memset(&flash[a], 0xFF, 4096); return true; };
  return true;
}

// STM32 link
static link_frame_cb_t cb; static bool pending; static uint64_t ackAt; static link_stats_t ls;
void link_init(link_frame_cb_t c) { cb = c; }
bool link_up(void) { return linkUp; }
bool link_send(const uint8_t* f, uint8_t n) {
  if (!linkUp || pending) return false;
  CHECK(n <= 11);
  // Nothing but read requests, DPID definitions and tester present may ever go to the car
  const uint8_t m = f[3];
  CHECK((f[0] == 0x6C && f[2] == 0xF1 && (m == 0x22 || m == 0x2A || m == 0x2C)) || (f[0] == 0x68 && m == 0x01) || (f[0] == 0x8C && m == 0x3F));
  pending = true; ackAt = car.send(Car::F(f, f + n)); return true;
}
link_cmd_t link_result(void) { if (!pending) return LINK_CMD_IDLE; if (car.t < ackAt) return LINK_CMD_PENDING; pending = false; return LINK_CMD_ACK; }
const link_stats_t* link_stats(void) { return &ls; }
uint32_t link_resyncs(void) { return 0; }
static void script();
void link_poll(void) {
  car.t += 1000; car.tick();
  while (!car.bus.empty() && car.bus.front().end <= car.t) { Car::Msg m = car.bus.front(); car.bus.pop_front(); if (cb) cb(m.f.data(), m.f.size(), m.own); }
  script();
}

// ---------------------------------------------------------------- CAN: every byte checked
void can_out_init(void) {}
void can_out_service(void) {}
bool can_out_healthy(void) { return true; }
uint32_t can_out_sent(void) { return 1; }
uint32_t can_out_failed(void) { return 0; }
void can_out_print_status(void) {}

static uint32_t rawOf(uint8_t id) {
  const Setting& s = app_gateway().profile().s[id];
  uint32_t v = car.value(s.pid);
  return s.len == 1 ? v & 0xFF : v & 0xFFFF;
}
static bool flagged(uint8_t id) {                            // valid bit of a channel in the last frames
  static const uint8_t where[COUNT][3] = {
    {0,5,0},{0,5,1},{0,5,2},{0,5,3},{3,7,1},{3,7,0},{3,7,2},{2,2,0},{2,2,1},{1,7,3},{2,7,0},
    {4,7,0},{4,7,1},{4,7,2},{4,7,3},{4,7,4},{4,7,5},{4,7,6},{5,7,0},{5,7,1},{5,7,2},{5,7,3},{5,7,4},
    {6,7,0},{6,7,1},{6,7,2},{7,7,0},{7,7,1},{7,7,2},{1,7,0},{2,2,2},{1,7,1},{1,7,2}};
  return can.data[where[id][0]][where[id][1]] >> where[id][2] & 1;
}
static bool settling;                                        // a value may be from before a change of RPM
static void checkFrames() {
  const Profile& p = app_gateway().profile();
  uint8_t e[9][8]; memset(e, 0, sizeof e);
  auto v = [&](uint8_t i) { return flagged(i); };
  auto b = [&](int f, int k, uint32_t x) { e[f][k] = (uint8_t)x; };
  auto w = [&](int f, int k, uint32_t x) { e[f][k] = (uint8_t)(x >> 8); e[f][k + 1] = (uint8_t)x; };
  for (uint8_t i = 0; i < COUNT; i++) if (p.s[i].mode == OFF && v(i)) { badBytes++; fprintf(stderr, "%s is off but valid at %u\n", INFO[i].key, now_ms()); }
  if (v(RPM)) w(0, 0, settling ? can.data[0][0] << 8 | can.data[0][1] : car.rpm / 4);
  if (v(SPEED)) b(0, 2, rawOf(SPEED));
  if (v(TPS)) b(0, 3, (uint32_t)(rawOf(TPS) * 200 / 255.0 + 0.5));
  if (v(ECT)) b(0, 4, rawOf(ECT));
  if (v(WHEELS)) { b(1, 0, 10); b(1, 1, 20); b(1, 2, 30); b(1, 3, 40); }
  if (v(BRAKE)) b(1, 4, 65);
  if (v(OILT)) b(1, 5, 130);
  if (v(BATT)) b(1, 6, can.data[1][6] == 138 ? 138 : 125);   // broadcast or PCM
  if (v(TRANS)) b(2, 0, rawOf(TRANS));
  if (v(OILP)) b(2, 1, rawOf(OILP));
  if (v(STEER)) w(2, 3, 0xFF38);
  if (v(FUEL)) { const uint32_t x = can.data[2][5] << 8 | can.data[2][6], pcm = (uint32_t)(rawOf(FUEL) * 10000 / 255.0 + 0.5);
                 const uint32_t bc = (uint32_t)(0x1234 * 0.002878 / 18.5 * 10000 + 0.5); w(2, 5, x == bc ? bc : pcm); }
  if (v(MAF)) w(3, 0, rawOf(MAF));
  if (v(MAP)) b(3, 2, rawOf(MAP));
  if (v(IAT)) b(3, 3, rawOf(IAT));
  for (int k = 0; k < 7; k++) if (v(LOAD + k)) b(4, k, rawOf(LOAD + k));
  for (int k = 0; k < 5; k++) if (v(O2B1S1 + k)) b(5, k, k < 2 ? rawOf(O2B1S1 + k) >> 8 : rawOf(O2B1S1 + k));
  for (int k = 0; k < 6; k++) if (v(C1 + k)) w(6 + k / 3, k % 3 * 2, rawOf(C1 + k));
  static const int flags[8] = {5, 7, -1, 7, 7, 7, 7, 7};
  for (int f = 0; f < 8; f++) for (int k = 0; k < 8; k++) {
    if (k == flags[f] || (f == 0 && k >= 6) || (f == 2 && (k == 2 || k == 7))) continue;
    if (can.data[f][k] != e[f][k]) { if (badBytes++ < 10) fprintf(stderr, "wrong byte 0x60%d[%d] = %02X, expected %02X at %u ms\n", f, k, can.data[f][k], e[f][k], now_ms()); }
  }
}
bool can_out_send(int s, uint32_t id, const uint8_t d[8]) {
  if (id != 0x600u + s) badBytes++;
  can.id[s] = id; memcpy(can.data[s], d, 8);
  if (s == 0) { const uint32_t n = now_ms(); if (lastCan && n - lastCan > longestGap) longestGap = n - lastCan; lastCan = n; }
  if (s == CAN_SLOTS - 1) checkFrames();
  return true;
}

// ---------------------------------------------------------------- scripts
struct Step { uint32_t at; std::function<void()> f; };
static std::vector<Step> steps; static size_t stepNo;
static void at(uint32_t ms, std::function<void()> f) { steps.push_back({ms, f}); }
static void say(const std::string& s) { phoneOut.clear(); phoneIn += s; }
static bool heard(const char* s) { return phoneOut.find(s) != std::string::npos; }
static void allValid(int line, std::set<int> except = {}) {
  for (uint8_t i = 0; i < COUNT; i++) {
    const bool want = app_active().s[i].mode != OFF && !except.count(i);
    checks++;
    if (flagged(i) != want) { fails++; fprintf(stderr, "FAIL line %d at %u ms: %s valid=%d\n", line, now_ms(), INFO[i].key, flagged(i)); }
  }
}
static int dpidState() { return can.data[8][5]; }
static float rate() { return can.data[8][6] / 10.0f; }
static void done() {
  at(steps.empty() ? 1000 : steps.back().at + 10, [] {
    CHECK(badBytes == 0); CHECK(longestGap <= 60);
    fprintf(stderr, "%-9s %s  %u checks, %u failed | wrong CAN bytes %u | longest CAN gap %u ms | %.1f cycles/s | collisions %u\n",
            test.c_str(), fails ? "FAILED" : "ok", checks, fails, badBytes, longestGap, rate(), car.collisions);
    fflush(stdout); exit(fails ? 1 : 0); });
}
static void script() { while (stepNo < steps.size() && now_ms() >= steps[stepNo].at) steps[stepNo++].f(); }

static logs::Flash fl;
static std::string csvOf(const logs::Store& s, uint32_t id) {
  static uint8_t buf[4096]; std::string o;
  s.csv(id, buf, [](void* c, const char* d, size_t n) { ((std::string*)c)->append(d, n); return true; }, &o);
  return o;
}
static size_t rows(const std::string& s) { size_t n = 0; for (char c : s) n += c == '\n'; return n; }

static const char* EXTRA = "set load fast\nset spark fast\nset stft1 fast\nset ltft1 fast\nset stft2 fast\nset ltft2 fast\nset knock fast\n"
  "set o2b1s1 fast\nset o2b2s1 fast\nset o2b1s2 fast\nset o2b2s2 fast\nset pedal fast\nset iat fast\nset oilt fast\n"
  "set c1 fast 2001 2\nset c2 fast 2002 2\nset c3 fast 2003 2\nset c4 fast 2004 2\nset c5 fast 1205 1\nset c6 slow 1206 1\n";

int main(int argc, char** argv) {
  test = argc > 1 ? argv[1] : "standard";
  srand(argc > 2 ? atoi(argv[2]) : 1);
  if (test == "standard") {                                  // as in the fixed version: same DPIDs, nothing else sent
    at(5000, [] { allValid(__LINE__); CHECK(dpidState() == 4); CHECK(rate() > 9); CHECK(car.defs.size() == 2);
      for (int f = 4; f < 8; f++) for (int k = 0; k < 8; k++) CHECK(can.data[f][k] == 0);
      say("list\n"); });
    at(5100, [] { CHECK(heard("ch,rpm,PCM,fast,000C,2,tested,Engine RPM,rpm\n")); CHECK(heard("plan,dpids=2,unsaved=0,nofit=\n")); CHECK(heard("end\n")); say("get\nstatus\n"); });
    at(5200, [] { CHECK(heard("rpm=2500,")); CHECK(heard("wheels=10/20/30/40")); CHECK(heard("steer=-50.0")); CHECK(heard("maf=12.34")); CHECK(heard("dpid=RUN")); });
    at(20000, [] { allValid(__LINE__); });
  } else if (test == "all") {                                // everything on, more than the DPIDs hold
    at(4000, [] { say(std::string(EXTRA) + "apply\n"); });
    at(4500, [] { CHECK(!heard("err")); CHECK(heard("nofit=")); CHECK(heard("ok saved")); });
    at(16000, [] { allValid(__LINE__); CHECK(car.defs.size() == 6); CHECK(rate() > 3); });
    at(20000, [] { allValid(__LINE__); });
  } else if (test == "none") {                               // all off: frames still sent, all zero
    at(4000, [] { std::string s; for (auto& i : INFO) s += std::string("set ") + i.key + " off\n"; say(s + "apply\n"); });
    at(8000, [] { allValid(__LINE__); CHECK(dpidState() == 7);
      for (int f = 0; f < 8; f++) for (int k = 0; k < 8; k++) if (f || k < 6) CHECK(can.data[f][k] == 0);
      say("set spark slow\napply\n"); });
    at(14000, [] { allValid(__LINE__); CHECK(car.singles < 12); say("defaults\napply\n"); });
    at(20000, [] { allValid(__LINE__); CHECK(rate() > 9); });
  } else if (test == "refused") {                            // PIDs the PCM does not know
    car.reject2C = {0x1940, 0x12C5, 0x2001}; car.reject22 = {0x2001, 0x12C5};
    at(4000, [] { say("set c1 fast 2001 2\napply\n"); });
    at(12000, [] { allValid(__LINE__, {C1}); CHECK(rate() > 6); say("get\n"); });   // fuel falls back to the broadcast
    at(12100, [] { CHECK(heard("c1=!")); });
  } else if (test == "no2c" || test == "silent2c") {
    (test == "no2c" ? car.refuseAll2C : car.silent2C) = true;
    at(15000, [] { allValid(__LINE__); CHECK(can.data[8][7] & 2); });
    at(25000, [] { allValid(__LINE__); });
  } else if (test == "absfirst") {
    car.absFirstOnly = true;
    at(15000, [] { allValid(__LINE__); });
  } else if (test == "keycycle") {
    at(8000, [] { car.keyOff(); });
    at(16000, [] { for (int i = 0; i < COUNT; i++) if (i != BATT && i != FUEL) CHECK(!flagged(i)); car.awake = true; });
    at(26000, [] { allValid(__LINE__); });
  } else if (test == "random") {                             // many random setups, applied at random moments
    static uint32_t next = 3000;
    for (int k = 0; k < 40; k++) {
      at(next, [] {
        std::string s;
        for (uint8_t i = 0; i < COUNT; i++) {
          const int m = rand() % 3; const char* M[] = {"off", "slow", "fast"};
          s += std::string("set ") + INFO[i].key + " " + M[m];
          if (isCustom(i)) { char b[20]; const bool two = rand() & 1; snprintf(b, sizeof b, " %04X %d", (two ? 0x2000 : 0x1200) + rand() % 200, two ? 2 : 1); s += b; }
          s += "\n";
        }
        say(s + "apply\n"); });
      next += 9000 + rand() % 500;
      at(next, [] { CHECK(!heard("err")); allValid(__LINE__); });
      if (k % 3 == 0) { at(next += 1, [] { say("defaults\napply\nset rpm slow\napply\n"); }); next += rand() % 900; }   // change again straight away
    }
  } else if (test == "commands") {                           // nonsense must do no harm
    at(3000, [] { say("set\nset rpm\nset xyz fast\nset rpm quick\nset rpm fast 000C\nset c1 fast\nset c1 fast XYZ\nset c1 fast 12B0 3\nset c1 fast 12B0 -1\nscan 5\nscan 2000 1000\nscan 0001 0002\npin 12\npin abcdef\nwifi short\nlog\nlog what\n"); });
    at(3300, [] { size_t p = 0, n = 0; while ((p = phoneOut.find("err ", p)) != std::string::npos) { n++; p++; } CHECK(n == 17); CHECK(same(app_active(), app_staged()));
      say(std::string(5000, 'x') + "\nstatus\n"); });
    at(3600, [] { CHECK(heard("st,dpid=RUN")); CHECK(!heard("err")); std::string s; for (int i = 0; i < 20000; i++) s += (char)(rand() % 256); say(s + "\nstatus"); });
    at(8000, [] { CHECK(heard("st,dpid=")); say("wifi MixedCase99\npin 004321\ncancel\n"); });     // status had no newline
    at(8300, [] { CHECK(nvs["wifi"] == "MixedCase99"); CHECK(nvs["pin"] == "004321"); CHECK(app_pin() == 4321); webOn = true; webIn = "live 1\n"; phoneOut.clear(); });
    at(10000, [] { CHECK(webOut.find("v,rpm=") != std::string::npos); CHECK(phoneOut.empty()); webOn = false; });
    at(10100, [] { webOut.clear(); });
    at(12000, [] { CHECK(webOut.empty()); webOn = true; });
    at(13000, [] { CHECK(webOut.empty()); });                // live must not survive a reconnect
    // saved text survives a round trip, and damage to it does no harm
    at(13010, [] { for (int k = 0; k < 20000; k++) {
        Profile p, q; setDefaults(p);
        for (uint8_t i = 0; i < COUNT; i++) change(p, i, (Mode)(rand() % 3), 1 + rand() % 0xFFFE, 1 + rand() % 2);
        char t[512]; const size_t n = toText(p, t, sizeof t); if (!n) { CHECK(!"text too long"); break; }
        fromText(t, q); if (!same(p, q)) { CHECK(!"round trip"); break; }
        for (int j = 0; j < 5; j++) t[rand() % n] = 1 + rand() % 126;
        fromText(t, q); for (auto& s : q.s) if (s.mode > FAST || s.len < 1 || s.len > 4) CHECK(!"bad profile"); } });
  } else if (test == "scan") {
    for (int p = 0x1100; p < 0x1140; p++) if (p % 16) car.reject22.insert(p);
    at(4000, [] { say("scan 1100 113F\n"); });
    at(12000, [] { CHECK(heard("scan,hit,1100,")); CHECK(heard("scan,hit,1130,")); CHECK(heard("scan,done,113F,4 found")); });
    at(16000, [] { allValid(__LINE__); });
  } else if (test == "log") {
    car.rpm = 0;
    at(3000, [] { CHECK(!app_logs().active()); say("time 1800000000\n"); });
    at(4000, [] { settling = true; car.rpm = 10000; });
    at(4700, [] { settling = false; CHECK(app_logs().active()); });
    at(64000, [] { settling = true; car.rpm = 0; });
    at(65000, [] { settling = false; CHECK(app_logs().active()); });
    at(70000, [] { CHECK(!app_logs().active()); say("logs\n"); });
    at(70100, [] { CHECK(heard("log,1,18000000")); CHECK(heard("logend"));
      const std::string c = csvOf(app_logs(), 1); const size_t n = rows(c);
      CHECK(n > 600 && n < 660);
      CHECK(c.rfind("Time (s),Engine RPM (rpm),Vehicle speed (km/h),", 0) == 0);
      const size_t p = c.find("\n30."); const std::string l = c.substr(p + 1, c.find('\n', p + 1) - p);
      fprintf(stderr, "  sample row: %s", l.c_str());
      CHECK(l.find(",2500,") != std::string::npos); CHECK(l.find(",12.34,") != std::string::npos); CHECK(l.find("10,20,30,40,-50.0,") != std::string::npos);
      say("log start\n"); });                                // by hand, engine off
    at(80000, [] { CHECK(heard("ok logging")); CHECK(app_logs().active()); say("set spark fast\napply\n"); });
    at(90000, [] { CHECK(app_logs().active()); CHECK(app_logs().session() == 3); CHECK(csvOf(app_logs(), 3).find("Spark advance (deg)") != std::string::npos); say("log stop\nlogs clear\n"); });
    at(90100, [] { logs::Session s[5]; CHECK(app_logs().list(s, 5) == 0); CHECK(csvOf(app_logs(), 2).empty()); settling = true; car.rpm = 10000; });
    at(92000, [] { CHECK(app_logs().active()); CHECK(app_logs().session() == 4); say("log stop\n"); });
    at(99000, [] { settling = false; CHECK(!app_logs().active()); say("log auto off\n"); car.rpm = 0; settling = true; });
    at(110000, [] { car.rpm = 10000; });
    at(115000, [] { settling = false; CHECK(!app_logs().active()); });
  } else if (test == "ring") {                               // wrap-around and power cuts at random points
    at(4000, [] { log_flash_open(fl); const uint32_t now = now_ms();
      uint32_t cuts = 0;
      logs::Store s; s.begin(fl, 0);
      uint32_t expect = s.session();
      for (int k = 0; k < 400; k++) {
        if (s.session() != expect && !(cuts && s.session() == expect - 1)) { CHECK(!"session number"); fprintf(stderr, "  k=%d session %u expect %u next cut\n", k, s.session(), expect); } expect = s.session();
        cutAfter = -1;
        if (!s.start(app_active(), now, 0)) { CHECK(!"start"); break; }
        expect++;
        const int want = rand() % 900, cut = rand() % 2 ? rand() % (want * 40 + 60) : -1;
        cutAfter = cut;
        for (int r = 0; r < want; r++) s.append(app_gateway(), now + r * 100 > now + 900 ? now : now + r * 100);
        cutAfter = -1; cuts += cut >= 0;
        logs::Store t; t.begin(fl, 0);                       // power on again
        logs::Session l[40]; const size_t n = t.list(l, 40);
        for (size_t i = 1; i < n; i++) if (l[i].id >= l[i - 1].id) CHECK(!"order");
        const std::string c = csvOf(t, s.session());
        const size_t got = c.empty() ? 0 : rows(c) - 1;
        if (cut < 0) { CHECK(got == (size_t)want); CHECK(n && l[0].id == s.session()); }
        else CHECK(got + 1 >= (size_t)(cut > 40 ? (cut - 40) / 45 : 0) && got <= (size_t)want);
        s.begin(fl, 0);
      }
      fprintf(stderr, "  400 logs, %u power cuts\n", cuts); });
  } else { fprintf(stderr, "no such test\n"); return 2; }
  done();
  app_main();
}
