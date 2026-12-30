/*
 * C5 Corvette (GM Class 2 / J1850 VPW) -> CAN gateway for an AIM MXG, configured from
 * a phone over Wi-Fi or Bluetooth LE, with data logs in flash. Runs on the bridge board's ESP32-WROOM-32E.
 *
 *   car bus <-> STM32 (J1850 VPW) <-UART2-> ESP32 <-TWAI-> MXG
 *                                             ^-- phone: which channels to read, logs
 *
 * CAN out, 20 Hz: 0x600-0x608, always all of them (see c5_ble.dbc). Channels that are not
 * configured or have no data are sent as 0 with their valid bit 0.
 */
#include <new>
#include <stdio.h>
#include <string.h>

#include "ChannelGateway.h"
#include "Channels.h"
#include "Commands.h"
#include "LogStore.h"
#include "DpidManager.h"
#include "UartHost.h"
#include "app.h"
#include "ble_uart.h"
#include "board.h"
#include "bootloader_random.h"
#include "can_out.h"
#include "config.h"
#include "driver/uart_vfs.h"
#include "esp_attr.h"
#include "esp_check.h"
#include "esp_random.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "log_flash.h"
#include "settings.h"
#include "vpw_link.h"
#include "web.h"

uint32_t now_ms() { return (uint32_t)(esp_timer_get_time() / 1000); }

// ---------------------------------------------------------------- engine
static dpid::Config dpid_config() {
  dpid::Config c;
  c.skipRejected = true;                        // a refused PID is polled instead, the rest still works
  c.rate = 0x14;                                // streaming rate, only tried if poll mode gets no answer
  c.refreshMs = 4000;
  c.staleMs = 600;
  c.firstFormat = 4;                            // poll mode: $2A 01 <DPIDs> each cycle
  c.pollIntervalMs = 40;                        // floor only: PCM and other requests take turns
  c.disableNormalComms = false;                 // keep false: $28 would silence the broadcasts
  return c;
}

static UartHost* host;

// Everything that depends on the chosen channels. Built again when they change.
struct Engine {
  ch::Profile profile;
  ch::Packing packing;
  dpid::Manager mgr;
  ch::Gateway gw;
  explicit Engine(const ch::Profile& p)
      : profile(p), packing(packed(p)), mgr(*host, packing.defs, packing.ndefs, dpid_config()),
        gw(mgr, profile, packing, [](void*, const uint8_t* b, uint8_t n) { return host->sendRaw(b, n); }, nullptr, now_ms()) {
    mgr.onPacket([](void* e, uint8_t i, uint8_t, const uint8_t* d, uint32_t t) { static_cast<Engine*>(e)->gw.onDpid(i, d, t); }, this);
  }
  static ch::Packing packed(const ch::Profile& p) { ch::Packing k; ch::pack(p, k); return k; }
};
alignas(Engine) static uint8_t engine_mem[2][sizeof(Engine)];
static Engine* engine;
static ch::Profile active, staged;             // active = saved; staged = being edited
static bool swap_due;
static uint32_t swap_since;
static logs::Store store;

static void start_engine() {
  Engine* old = engine;
  store.stop();                                 // new channels, new log
  host->reset();
  host->muted = true;                           // no DPIDs at all is fine here, but DpidManager complains
  Engine* e = new (old == (Engine*)engine_mem[0] ? engine_mem[1] : engine_mem[0]) Engine(active);
  host->muted = false;
  if (old) { e->gw.inherit(old->gw); old->~Engine(); }
  engine = e;
  printf("Channels: %u DPIDs, %u polled one at a time because they do not fit\n", e->packing.ndefs, e->packing.overflow);
}

static void engine_task() {
  const uint32_t now = now_ms();
  engine->mgr.poll();
  if (!swap_due) { engine->gw.pollTask(now); return; }
  // Switch between requests, so a late answer can't be read with the new settings
  engine->gw.drain(now);
  const bool quiet = !engine->mgr.busy(now) && !engine->gw.awaiting() && host->idle();
  if (quiet || now - swap_since > 3000) { swap_due = false; start_engine(); }
}

const ch::Gateway& app_gateway() { return engine->gw; }
const ch::Profile& app_active() { return active; }
ch::Profile& app_staged() { return staged; }

bool app_apply() {
  char text[512];
  if (!ch::toText(staged, text, sizeof text) || !settings_save("channels", text)) return false;
  app_scan_stop();
  active = staged;
  if (!swap_due) { swap_due = true; swap_since = now_ms(); }
  return true;
}

static void load_channels() {
  char text[512];
  if (settings_load("channels", text, sizeof text)) ch::fromText(text, active);
  else ch::setDefaults(active);
  staged = active;
}

// ---------------------------------------------------------------- output to the phone and the console
static void to_console(const char* line) { printf("%s\n", line); }
static void to_ble(const char* line) {
  char b[256];
  const int n = snprintf(b, sizeof b, "%s\n", line);
  if (n > 0 && n < (int)sizeof b) ble_uart_write(b, n);
}
static void to_web(const char* line) {
  char b[256];
  const int n = snprintf(b, sizeof b, "%s\n", line);
  if (n > 0 && n < (int)sizeof b) web_write(b, n);
}
static void to_all(const char* line) { to_console(line); to_ble(line); to_web(line); }

// ---------------------------------------------------------------- battery across resets
// The broadcast only comes on change, so keep the last value in RTC memory (survives a
// reset or brownout, not a power-off).
RTC_NOINIT_ATTR static uint32_t rtc_batt_magic;
RTC_NOINIT_ATTR static float rtc_batt_v;
static const uint32_t BATT_MAGIC = 0xBA770001;

static void restore_battery() {
  if (esp_reset_reason() == ESP_RST_POWERON || rtc_batt_magic != BATT_MAGIC) return;
  if (!(rtc_batt_v >= 6.0f && rtc_batt_v <= 18.0f)) return;
  engine->gw.bcBattV = rtc_batt_v;
  engine->gw.bcBattMs = ch::stamp(now_ms());
}

static void save_battery() {
  if (!engine->gw.bcBattMs) return;
  rtc_batt_v = engine->gw.bcBattV;
  rtc_batt_magic = BATT_MAGIC;
}

// ---------------------------------------------------------------- PCM Mode 22 scan
// Read-only. The channels pause meanwhile; CAN keeps going with values running out.
static bool scan_on, scan_wait, scan_got;
static uint16_t scan_pid, scan_last, scan_hits;
static uint32_t scan_ms;

void app_scan(uint16_t first, uint16_t last) {
  scan_on = true; scan_wait = false; scan_pid = first; scan_last = last; scan_hits = 0;
}

static void scan_end(const char* why) {
  char l[80];
  scan_on = false;
  snprintf(l, sizeof l, "scan,%s,%04X,%u found", why, scan_pid, scan_hits);
  to_all(l);
}

bool app_scan_stop() {
  if (!scan_on) return false;
  scan_end("stopped");
  return true;
}

static void scan_task() {
  const uint32_t now = now_ms();
  if (scan_wait && (scan_got || now - scan_ms > 120)) {
    scan_wait = false;
    if (scan_pid >= scan_last) { scan_end("done"); return; }
    scan_pid++;
    if (scan_pid % 64 == 0) { char l[40]; snprintf(l, sizeof l, "scan,at,%04X", scan_pid); to_all(l); }
  }
  if (scan_wait || now - scan_ms < 10) return;
  const uint8_t req[] = {0x6C, 0x10, 0xF1, 0x22, (uint8_t)(scan_pid >> 8), (uint8_t)scan_pid, 0x01};
  if (host->sendRaw(req, sizeof req)) { scan_wait = true; scan_got = false; scan_ms = now; }
}

static void scan_frame(const uint8_t* f, uint8_t n) {     // n includes the CRC byte
  if (!scan_on || !scan_wait || n < 6 || f[1] != 0xF1 || f[2] != 0x10) return;
  if (f[3] == 0x62 && n >= 8 && f[4] == (uint8_t)(scan_pid >> 8) && f[5] == (uint8_t)scan_pid) {
    scan_got = true; scan_hits++;
    char l[80];
    int k = snprintf(l, sizeof l, "scan,hit,%04X,", scan_pid);
    for (uint8_t i = 6; i + 1 < n; i++) k += snprintf(l + k, sizeof l - k, "%02X", f[i]);
    to_all(l);
  } else if (f[3] == 0x7F && f[4] == 0x22) {
    scan_got = true;                                      // not supported: move on
  }
}

static void on_frame(const uint8_t* f, uint8_t n) {
  scan_frame(f, n);
  engine->gw.onFrame(f, n, now_ms());
}

// ---------------------------------------------------------------- CAN and LEDs
static_assert(ch::Frames::N == CAN_SLOTS, "one CAN slot per frame");

static float cycles_per_sec() {                 // measured over the last second
  static uint32_t t0, c0; static Engine* e0; static float cps;
  const uint32_t now = now_ms();
  if (e0 != engine) { e0 = engine; t0 = now; c0 = engine->mgr.pollCount(); cps = 0; }
  if (now - t0 >= 1000) {
    cps = (engine->mgr.pollCount() - c0) * 1000.0f / (now - t0);
    t0 = now; c0 = engine->mgr.pollCount();
  }
  return engine->mgr.state() == dpid::ST_RUN ? cps : 0;
}

static uint8_t status_flags() {                 // 0x608 byte 7 (bit 1 is added by the gateway)
  return (link_up() ? 1 : 0) | (ble_uart_ready() || web_ready() ? 4 : 0) | (scan_on ? 8 : 0) |
         (engine->gw.busActive(now_ms()) ? 16 : 0) | (store.active() ? 32 : 0);
}

static void can_task() {
  static uint32_t last;
  can_out_service();
  const uint32_t now = now_ms();
  if (now - last < CAN_PERIOD_MS) return;
  last = now;
  ch::Frames fr;
  engine->gw.build(now, fr, status_flags(), cycles_per_sec());
  for (int i = 0; i < CAN_SLOTS; i++) can_out_send(i, fr.id[i], fr.data[i]);
}

// Red: solid = CAN fault, 2 Hz blink = no STM32 link. Blue: flickers while CAN frames are acknowledged.
static void led_task() {
  static uint32_t last, last_sent;
  static bool blue;
  const uint32_t now = now_ms();
  if (now - last < 100) return;
  last = now;
  gpio_set_level(PIN_LED_FAULT, !link_up() ? (now / 250) & 1 : !can_out_healthy());
  const uint32_t sent = can_out_sent();
  blue = sent != last_sent && !blue;
  last_sent = sent;
  gpio_set_level(PIN_LED_CAN_ACT, blue);
}

// ---------------------------------------------------------------- data log
static bool log_auto = true;                    // start and stop with the engine
static bool log_manual;                         // started by hand: runs until stopped
static bool log_held;                           // stopped by hand: no automatic start until the engine stops
static bool clock_known;
static int64_t clock_offset;                    // unix time minus uptime, s

static uint32_t unix_now() { return clock_known ? (uint32_t)(clock_offset + now_ms() / 1000) : 0; }
const logs::Store& app_logs() { return store; }

void app_time(uint32_t unixNow) {
  if (unixNow < 1700000000u) return;
  clock_known = true; clock_offset = (int64_t)unixNow - now_ms() / 1000;
  store.setTime(now_ms(), unixNow);
}

static void log_start() { if (!store.active()) store.start(active, now_ms(), unix_now()); }

bool app_log(bool start) {
  log_manual = start; log_held = !start;
  if (start) log_start(); else store.stop();
  return store.active() == start;
}

void app_log_auto(bool on) { log_auto = on; settings_save("logauto", on ? "1" : "0"); }

void app_log_clear() {
  store.stop();
  const uint32_t id = store.session();
  char t[12];
  snprintf(t, sizeof t, "%lu", (unsigned long)id);
  settings_save("loghide", t);
  store.hideUpTo(id);
}

static void log_init() {
  char t[12]; unsigned long hide = 0;
  if (settings_load("logauto", t, sizeof t)) log_auto = t[0] != '0';
  if (settings_load("loghide", t, sizeof t)) sscanf(t, "%lu", &hide);
  logs::Flash f;
  if (log_flash_open(f)) store.begin(f, hide); else printf("No log partition: logging is off\n");
}

static void log_task() {
  static uint32_t last, engine_ms;
  const uint32_t now = now_ms();
  if (now - last < LOG_PERIOD_MS) return;
  last = now - last < 2 * LOG_PERIOD_MS ? last + LOG_PERIOD_MS : now;
  const ch::Gateway& g = engine->gw;
  // Engine running; if RPM is not one of the channels, the car's bus being awake has to do
  const bool running = active.s[ch::RPM].mode == ch::OFF ? g.busActive(now)
                                                        : g.valid(ch::RPM, now) && g.value(ch::RPM, now) > 300;
  if (running) engine_ms = ch::stamp(now);
  const bool recent = engine_ms && now - engine_ms < LOG_STOP_MS;
  if (!recent) log_held = false;
  if (scan_on || swap_due) return;
  if (log_manual || (log_auto && recent && !log_held)) { if (!store.active() && !store.failed()) log_start(); }
  else store.stop();
  store.append(g, now);
}

// ---------------------------------------------------------------- status
void app_status(char* o, size_t n) {
  const dpid::Manager& m = engine->mgr;
  snprintf(o, n, "st,dpid=%s,rate=%.1f,stm32=%d,bus=%d,polling=%d,nrc=%02X:%02X,canok=%d,sent=%lu,skipped=%lu,scan=%d,log=%lu,logsec=%lu,logauto=%d",
           engine->packing.ndefs ? m.stateName() : "NONE", cycles_per_sec(), link_up(), engine->gw.busActive(now_ms()),
           engine->gw.fallback(), m.stats.lastNrcMode, m.stats.lastNrc, can_out_healthy(),
           (unsigned long)can_out_sent(), (unsigned long)can_out_failed(), scan_on,
           store.active() ? (unsigned long)store.session() : 0ul, (unsigned long)store.seconds(now_ms()), log_auto);
}

void app_print_links() {
  can_out_print_status();
  const link_stats_t* s = link_stats();
  printf("STM32 link %s | frames %lu | sent %lu | nack %lu | ack timeouts %lu | crc errors %lu | resync bytes %lu | events dropped %lu\n",
         link_up() ? "UP" : "DOWN", (unsigned long)s->rx_frames, (unsigned long)s->tx_ok, (unsigned long)s->nacks,
         (unsigned long)s->ack_timeouts, (unsigned long)s->crc_err, (unsigned long)link_resyncs(),
         (unsigned long)host->eventsDropped);
}

void app_print_frames() {
  ch::Gateway copy = engine->gw;                // build() counts frames; leave the real counter alone
  ch::Frames fr;
  copy.build(now_ms(), fr, status_flags(), cycles_per_sec());
  for (uint8_t i = 0; i < ch::Frames::N; i++) {
    printf("  0x%03lX:", (unsigned long)fr.id[i]);
    for (uint8_t b = 0; b < 8; b++) printf(" %02X", fr.data[i][b]);
    printf("\n");
  }
}

static bool print_on = true;
void app_print(bool on) { print_on = on; }

static void print_task() {
  static uint32_t last;
  if (!print_on || now_ms() - last < 1000) return;
  last = now_ms();
  char l[250];
  app_status(l, sizeof l); to_console(l);
  command("get", to_console, nullptr);
}

// ---------------------------------------------------------------- PIN, commands
static uint32_t pin;
uint32_t app_pin() { return pin; }

bool app_set_pin(uint32_t p) {
  char t[8];
  snprintf(t, sizeof t, "%06lu", (unsigned long)p);
  if (!settings_save("pin", t)) return false;
  pin = p;
  ble_uart_set_pin(p);
  return true;
}

static char wifi_password[64];
const char* app_wifi_password() { return wifi_password; }
bool app_set_wifi_password(const char* p) { return settings_save("wifi", p); }

static void load_wifi_password() {
  if (settings_load("wifi", wifi_password, sizeof wifi_password) && strlen(wifi_password) >= 8) return;
  static const char SET[] = "abcdefghjkmnpqrstuvwxyz23456789";      // nothing easily misread
  for (int i = 0; i < 10; i++) wifi_password[i] = SET[esp_random() % (sizeof SET - 1)];
  wifi_password[10] = 0;
  if (!settings_save("wifi", wifi_password)) printf("Could not save the Wi-Fi password: it will change at the next start\n");
}

static void load_pin() {
  char t[8]; unsigned long p;
  if (settings_load("pin", t, sizeof t) && sscanf(t, "%lu", &p) == 1 && p <= 999999) { pin = p; return; }
  pin = esp_random() % 1000000;                 // first start: make one up and keep it
  snprintf(t, sizeof t, "%06lu", (unsigned long)pin);
  if (!settings_save("pin", t)) printf("Could not save the Bluetooth PIN: it will change at the next start\n");
}

static void client_task(Client& c, bool ready, size_t (*read)(char*, size_t), Reply out, const char* name) {
  if (ready != c.was) { c = Client(); c.was = ready; printf("%s %s\n", name, ready ? "connected" : "disconnected"); }
  char b[64];
  const char* l;
  const size_t n = read(b, sizeof b);
  if (!ready) return;
  for (size_t i = 0; i < n; i++) if ((l = c.line.add(b[i], now_ms()))) command(l, out, &c);
  if ((l = c.line.idle(now_ms()))) command(l, out, &c);
  live_task(c, out);
}

static void command_task() {
  static LineBuffer con;
  static Client ble, web;
  uint8_t c;
  const char* l;
  while (uart_read_bytes(CONSOLE_UART, &c, 1, 0) == 1) if ((l = con.add((char)c, now_ms()))) command(l, to_console, nullptr);
  ble_uart_service();
  client_task(ble, ble_uart_ready(), ble_uart_read, to_ble, "Bluetooth");
  client_task(web, web_ready(), web_read, to_web, "Wi-Fi page");
}

// ---------------------------------------------------------------- start
static void console_init() {
  // Buffered output, so printing does not stall the UART link and CAN timing
  ESP_ERROR_CHECK(uart_driver_install(CONSOLE_UART, 256, 4096, 0, NULL, 0));
  uart_vfs_dev_use_driver(CONSOLE_UART);
}

static void gpio_init() {
  gpio_set_level(PIN_LED_FAULT, 0);
  gpio_set_level(PIN_LED_CAN_ACT, 0);
  gpio_config_t leds = {};
  leds.pin_bit_mask = (1ULL << PIN_LED_FAULT) | (1ULL << PIN_LED_CAN_ACT);
  leds.mode = GPIO_MODE_OUTPUT;
  ESP_ERROR_CHECK(gpio_config(&leds));

  // SPI traces to the STM32, unused with the UART firmware: inputs without pulls
  gpio_config_t spi = {};
  spi.pin_bit_mask = (1ULL << 12) | (1ULL << 14) | (1ULL << 25) | (1ULL << 26) | (1ULL << 27);
  spi.mode = GPIO_MODE_INPUT;
  ESP_ERROR_CHECK(gpio_config(&spi));
}

extern "C" void app_main(void) {
  console_init();
  gpio_init();
  settings_init();
  load_channels();
  bootloader_random_enable();                   // real randomness before the radio is on
  load_pin();
  load_wifi_password();
  bootloader_random_disable();
  log_init();
  static UartHost the_host;
  host = &the_host;
  start_engine();
  host->onFrame(on_frame);
  restore_battery();
  can_out_init();
  link_init([](const uint8_t* f, uint8_t n, bool own) { host->linkFrame(f, n, own); });
  ble_uart_init(DEVICE_NAME, pin);
  web_init(DEVICE_NAME, wifi_password, &store);
  printf("C5 gateway started (CAN 0x600-0x608). Type help for commands.\n"
         "Wi-Fi \"%s\", password %s, then open http://192.168.4.1 | Bluetooth PIN %06lu\n",
         DEVICE_NAME, wifi_password, (unsigned long)pin);

  for (;;) {
    link_poll();
    host->pump();
    if (scan_on) scan_task(); else engine_task();
    save_battery();
    can_task();
    log_task();
    led_task();
    print_task();
    command_task();
  }
}
