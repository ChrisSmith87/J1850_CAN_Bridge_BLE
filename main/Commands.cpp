#include "Commands.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "app.h"

using namespace ch;

static const char* const MODES[] = {"off", "slow", "fast"};

// ---------------------------------------------------------------- lines
const char* LineBuffer::finish() {
  b[n] = 0;
  const bool ok = n && !tooLong;
  clear();
  return ok ? b : nullptr;
}

const char* LineBuffer::add(char c, uint32_t now) {
  lastMs = now;
  if (c == '\n' || c == '\r') return finish();
  if (c < 0x20 || c > 0x7E) return nullptr;
  if (n + 1 < sizeof b) b[n++] = c; else tooLong = true;
  return nullptr;
}

const char* LineBuffer::idle(uint32_t now) { return n && now - lastMs > 300 ? finish() : nullptr; }

// ---------------------------------------------------------------- helpers
static bool number(const char* s, int base, uint32_t max, uint32_t& v) {
  if (!s || !*s || *s == '-' || *s == '+') return false;
  char* e;
  const unsigned long x = strtoul(s, &e, base);
  if (*e || x > max) return false;
  v = x;
  return true;
}

static void send_channel(uint8_t i, Reply out) {
  char l[120];
  const Info& c = INFO[i];
  const Setting& s = app_staged().s[i];
  snprintf(l, sizeof l, "ch,%s,%s,%s,%04X,%u,%s,%s,%s", c.key,
           c.src == PCM ? "PCM" : c.src == ABS ? "ABS" : "cluster", MODES[s.mode], s.pid, s.len,
           isCustom(i) ? "custom" : c.tested ? "tested" : "untested", c.name, c.unit);
  out(l);
}

// What the staged settings need: number of DPIDs, and what does not fit in them
static void send_plan(Reply out) {
  Packing k;
  pack(app_staged(), k);
  char l[200];
  int n = snprintf(l, sizeof l, "plan,dpids=%u,unsaved=%u,nofit=", k.ndefs, !same(app_staged(), app_active()));
  bool first = true;
  for (uint8_t i = 0; i < COUNT; i++) {
    if (INFO[i].src != PCM || app_staged().s[i].mode != FAST || k.def[i] >= 0) continue;
    n += snprintf(l + n, sizeof l - n, "%s%s", first ? "" : "|", INFO[i].key);
    first = false;
  }
  out(l);
}

static void send_values(Reply out) {
  char l[160]; size_t n = 0;
  const uint32_t now = now_ms();
  for (uint8_t i = 0; i < COUNT; i++) {
    if (app_active().s[i].mode == OFF) continue;
    char v[24], e[40];
    app_gateway().text(i, now, v, sizeof v);
    const size_t w = snprintf(e, sizeof e, ",%s=%s", INFO[i].key, v);
    if (n + w >= sizeof l) { out(l); n = 0; }
    if (!n) n = snprintf(l, sizeof l, "v");
    memcpy(l + n, e, w + 1); n += w;
  }
  if (n) out(l);
}

static void send_logs(Reply out) {
  static logs::Session s[40];
  const size_t n = app_logs().list(s, 40);
  for (size_t i = 0; i < n; i++) {
    char l[80];
    snprintf(l, sizeof l, "log,%lu,%lu,%lu,%d", (unsigned long)s[i].id, (unsigned long)s[i].unixStart,
             (unsigned long)(s[i].ms / 1000), app_logs().active() && s[i].id == app_logs().session());
    out(l);
  }
  out("logend");
}

static void help(Reply out, bool console) {
  static const char* const H[] = {
    "list                     all channels and their settings",
    "set <key> off|slow|fast  change a channel (slow = about once a second)",
    "set c1..c6 off|slow|fast <PID hex> [1|2 bytes]   custom PCM PID",
    "apply | cancel | defaults   save and use / undo / go back to standard",
    "get | live 1 | live 0    values once / twice a second / stop",
    "status                   state of the DPIDs, the links and CAN",
    "scan <first> <last> | stop   look for Mode 22 PIDs the PCM answers (hex)",
    "log start | stop | auto on|off   data log on the board; auto = while the engine runs",
    "logs | logs clear        saved logs (download them on the Wi-Fi page)",
    "wifi <password>          new Wi-Fi password",
    "pin <6 digits>           new Bluetooth PIN (forgets paired phones)",
  };
  for (const char* h : H) out(h);
  if (console) out("console only: pin (show it), can, frames, print on|off, mark");
}

// ---------------------------------------------------------------- commands
void command(const char* line, Reply out, Client* from) {
  const bool console = !from;
  char b[100], word[100] = "";
  snprintf(b, sizeof b, "%s", line);
  sscanf(line, "%*s %99s", word);                // second word as typed, for the password
  char* a[6] = {nullptr}; int n = 0;
  for (char* t = strtok(b, " \t"); t && n < 6; t = strtok(nullptr, " \t")) a[n++] = t;
  if (!n) return;
  for (int i = 0; i < n; i++) for (char* p = a[i]; *p; p++) if (*p >= 'A' && *p <= 'Z') *p += 32;
  auto is = [&](const char* s) { return !strcmp(a[0], s); };
  uint32_t x, y;

  if (is("help") || is("?")) help(out, console);
  else if (is("list")) {
    for (uint8_t i = 0; i < COUNT; i++) send_channel(i, out);
    send_plan(out);
    out("end");
  } else if (is("set")) {
    const int id = n >= 3 ? find(a[1]) : -1;
    if (n < 3) { out("err set <key> off|slow|fast"); return; }
    if (id < 0) { out("err no such channel, see list"); return; }
    int m = -1;
    for (int k = 0; k < 3; k++) if (!strcmp(a[2], MODES[k])) m = k;
    if (m < 0) { out("err mode must be off, slow or fast"); return; }
    uint32_t pid = app_staged().s[id].pid, len = app_staged().s[id].len;
    if (n > 3 && !isCustom(id)) { out("err only c1-c6 take a PID"); return; }
    if (n > 3 && !number(a[3], 16, 0xFFFF, pid)) { out("err PID must be hex, up to FFFF"); return; }
    if (n > 4 && !number(a[4], 10, 2, len)) { out("err length must be 1 or 2"); return; }
    const char* e = change(app_staged(), id, (Mode)m, pid, len);
    if (e) { char l[60]; snprintf(l, sizeof l, "err %s", e); out(l); return; }
    send_channel(id, out);
    send_plan(out);
  } else if (is("apply")) out(app_apply() ? "ok saved, restarting the requests" : "err could not save");
  else if (is("cancel")) { app_staged() = app_active(); out("ok"); send_plan(out); }
  else if (is("defaults")) { setDefaults(app_staged()); out("ok, not used until apply"); send_plan(out); }
  else if (is("get")) send_values(out);
  else if (is("live") && !console) { from->live = n < 2 || strcmp(a[1], "0"); out("ok"); }
  else if (is("status")) { char l[250]; app_status(l, sizeof l); out(l); }
  else if (is("time") && n == 2 && number(a[1], 10, 0xFFFFFFFF, x)) app_time(x);
  else if (is("logs")) {
    if (n > 1 && !strcmp(a[1], "clear")) { app_log_clear(); out("ok logs cleared"); }
    send_logs(out);
  }
  else if (is("log") && n >= 2) {
    if (!strcmp(a[1], "start")) out(app_log(true) ? "ok logging" : "err could not start a log");
    else if (!strcmp(a[1], "stop")) { app_log(false); out("ok log stopped"); send_logs(out); }
    else if (!strcmp(a[1], "auto") && n == 3) { app_log_auto(strcmp(a[2], "off")); out("ok"); }
    else out("err log start | stop | auto on|off");
  }
  else if (is("wifi") && n == 2) {
    const size_t k = strlen(word);
    if (k < 8 || k > 63) { out("err the password needs 8 to 63 characters"); return; }
    out(app_set_wifi_password(word) ? "ok new Wi-Fi password, used from the next start" : "err could not save");
  }
  else if (is("scan")) {
    if (n < 3 || !number(a[1], 16, 0xFFFE, x) || !number(a[2], 16, 0xFFFE, y) || x > y || x < 0x100) {
      out("err scan <first> <last>, hex, 0100-FFFE"); return;
    }
    out("ok scanning, the channels pause until it ends");
    app_scan(x, y);
  } else if (is("stop")) out(app_scan_stop() ? "ok" : "err no scan running");
  else if (is("pin") && n == 2) {
    if (strlen(a[1]) != 6 || !number(a[1], 10, 999999, x)) { out("err the PIN is 6 digits"); return; }
    out(app_set_pin(x) ? "ok new PIN, pair again" : "err could not save");
  }
  else if (console && is("pin")) {
    char l[120];
    snprintf(l, sizeof l, "Bluetooth PIN %06lu, Wi-Fi password %s", (unsigned long)app_pin(), app_wifi_password());
    out(l);
  }
  else if (console && is("can")) app_print_links();
  else if (console && is("frames")) app_print_frames();
  else if (console && is("print")) app_print(n < 2 || strcmp(a[1], "off"));
  else if (console && is("mark")) {
    static int marks;
    char l[40]; snprintf(l, sizeof l, "%8lu ---- MARK %d ----", (unsigned long)now_ms(), ++marks); out(l);
  }
  else out("err unknown command, see help");
}

void live_task(Client& c, Reply out) {
  if (!c.live || now_ms() - c.liveMs < 500) return;
  c.liveMs = now_ms();
  send_values(out);
  char l[250]; app_status(l, sizeof l); out(l);
}
