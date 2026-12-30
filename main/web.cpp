#include "web.h"

#include <atomic>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "esp_check.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/stream_buffer.h"
#include "freertos/task.h"

static const char* TAG = "web";
extern const char page_start[] asm("_binary_index_html_start");
extern const char page_end[] asm("_binary_index_html_end");

static httpd_handle_t s_server;
static const logs::Store* s_store;
static std::atomic<int> s_fd{-1};              // the page's WebSocket; the last one to speak wins
static StreamBufferHandle_t s_rx, s_tx;
static std::atomic<bool> s_downloading{false};

// ---------------------------------------------------------------- pages
static esp_err_t get_page(httpd_req_t* r) {
  httpd_resp_set_type(r, "text/html; charset=utf-8");
  httpd_resp_set_hdr(r, "Cache-Control", "no-cache");
  return httpd_resp_send(r, page_start, page_end - page_start - 1);     // without the closing NUL
}

static esp_err_t on_ws(httpd_req_t* r) {                                // called for frames only, not for the handshake
  uint8_t buf[256];
  httpd_ws_frame_t f = {};
  f.payload = buf;
  const esp_err_t err = httpd_ws_recv_frame(r, &f, sizeof buf);
  if (err != ESP_OK) return err;                                        // too long or broken: closes it
  if (f.type != HTTPD_WS_TYPE_TEXT || !f.len) return ESP_OK;
  s_fd = httpd_req_to_sockfd(r);
  if (xStreamBufferSpacesAvailable(s_rx) >= f.len) xStreamBufferSend(s_rx, buf, f.len, 0);
  return ESP_OK;
}

static void on_close(httpd_handle_t, int fd) {
  int me = fd;
  s_fd.compare_exchange_strong(me, -1);
  close(fd);
}

// Sends what the main loop queued, so a slow phone never holds up the car side
static void send_task(void*) {
  static char b[1024];
  for (;;) {
    const size_t n = xStreamBufferReceive(s_tx, b, sizeof b, portMAX_DELAY);
    const int fd = s_fd;
    if (!n || fd < 0) continue;
    httpd_ws_frame_t f = {};
    f.final = true; f.type = HTTPD_WS_TYPE_TEXT; f.payload = (uint8_t*)b; f.len = n;
    if (httpd_ws_send_frame_async(s_server, fd, &f) != ESP_OK) {
      int me = fd;
      if (s_fd.compare_exchange_strong(me, -1)) httpd_sess_trigger_close(s_server, fd);
    }
  }
}

// ---------------------------------------------------------------- log download
struct Download { httpd_req_t* req; uint32_t id; uint8_t sector[logs::Store::SECTOR]; char text[4096]; size_t n; bool ok; };

static bool flush(Download* d) {
  if (d->n && d->ok) d->ok = httpd_resp_send_chunk(d->req, d->text, d->n) == ESP_OK;
  d->n = 0;
  return d->ok;
}

static bool add(void* ctx, const char* s, size_t n) {
  Download* d = static_cast<Download*>(ctx);
  if (d->n + n > sizeof d->text && !flush(d)) return false;
  memcpy(d->text + d->n, s, n);
  d->n += n;
  return true;
}

static void download_task(void* arg) {
  Download* d = static_cast<Download*>(arg);
  const bool found = s_store->csv(d->id, d->sector, add, d);
  if (!found) httpd_resp_send_err(d->req, HTTPD_404_NOT_FOUND, "No such log");
  else if (flush(d)) httpd_resp_send_chunk(d->req, nullptr, 0);
  else httpd_sess_trigger_close(s_server, httpd_req_to_sockfd(d->req));
  httpd_req_async_handler_complete(d->req);
  free(d);
  s_downloading = false;
  vTaskDelete(nullptr);
}

static esp_err_t busy(httpd_req_t* r, const char* why) {
  httpd_resp_set_status(r, "503 Service Unavailable");
  return httpd_resp_sendstr(r, why);
}

static esp_err_t get_log(httpd_req_t* r) {
  char q[64], v[16];
  if (httpd_req_get_url_query_str(r, q, sizeof q) != ESP_OK || httpd_query_key_value(q, "id", v, sizeof v) != ESP_OK)
    return httpd_resp_send_err(r, HTTPD_400_BAD_REQUEST, "id missing");
  const uint32_t id = strtoul(v, nullptr, 10);
  // name = date and time from the page, which knows the time zone. Digits and dashes only.
  char name[24] = "", file[96];
  if (httpd_query_key_value(q, "name", name, sizeof name) != ESP_OK) name[0] = 0;
  for (char* p = name; *p; p++) if (!((*p >= '0' && *p <= '9') || *p == '-')) { name[0] = 0; break; }
  snprintf(file, sizeof file, "attachment; filename=\"C5_log_%lu%s%s.csv\"", (unsigned long)id, name[0] ? "_" : "", name);

  if (s_downloading.exchange(true)) return busy(r, "Another download is running");
  Download* d = static_cast<Download*>(malloc(sizeof(Download)));
  if (!d) { s_downloading = false; return busy(r, "Out of memory"); }
  d->id = id; d->n = 0; d->ok = true;
  if (httpd_req_async_handler_begin(r, &d->req) != ESP_OK) { free(d); s_downloading = false; return ESP_FAIL; }
  httpd_resp_set_type(d->req, "text/csv");
  static char header[96];                                    // must outlive this function; one download at a time
  memcpy(header, file, sizeof header);
  httpd_resp_set_hdr(d->req, "Content-Disposition", header);
  if (xTaskCreatePinnedToCore(download_task, "download", 4096, d, 2, nullptr, 0) != pdPASS) {
    busy(d->req, "Out of memory");
    httpd_req_async_handler_complete(d->req);
    free(d);
    s_downloading = false;
  }
  return ESP_OK;
}

// ---------------------------------------------------------------- start
void web_init(const char* ssid, const char* password, const logs::Store* store) {
  s_store = store;
  s_rx = xStreamBufferCreate(1024, 1);
  s_tx = xStreamBufferCreate(8192, 1);
  ESP_ERROR_CHECK(s_rx && s_tx ? ESP_OK : ESP_ERR_NO_MEM);

  ESP_ERROR_CHECK(esp_netif_init());
  ESP_ERROR_CHECK(esp_event_loop_create_default());
  esp_netif_create_default_wifi_ap();                        // 192.168.4.1
  const wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
  ESP_ERROR_CHECK(esp_wifi_init(&init));
  ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
  wifi_config_t c = {};
  snprintf((char*)c.ap.ssid, sizeof c.ap.ssid, "%s", ssid);
  c.ap.ssid_len = strlen((char*)c.ap.ssid);
  snprintf((char*)c.ap.password, sizeof c.ap.password, "%s", password);
  c.ap.channel = 6;
  c.ap.authmode = WIFI_AUTH_WPA2_PSK;
  c.ap.max_connection = 3;
  c.ap.pmf_cfg.capable = true;
  ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
  ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &c));
  ESP_ERROR_CHECK(esp_wifi_start());

  httpd_config_t h = HTTPD_DEFAULT_CONFIG();
  h.core_id = 0;                                             // the car side runs on core 1
  h.lru_purge_enable = true;
  h.close_fn = on_close;
  ESP_ERROR_CHECK(httpd_start(&s_server, &h));
  httpd_uri_t page = {}; page.uri = "/"; page.method = HTTP_GET; page.handler = get_page;
  httpd_uri_t log = {}; log.uri = "/log"; log.method = HTTP_GET; log.handler = get_log;
  httpd_uri_t ws = {}; ws.uri = "/ws"; ws.method = HTTP_GET; ws.handler = on_ws; ws.is_websocket = true;
  ESP_ERROR_CHECK(httpd_register_uri_handler(s_server, &page));
  ESP_ERROR_CHECK(httpd_register_uri_handler(s_server, &log));
  ESP_ERROR_CHECK(httpd_register_uri_handler(s_server, &ws));
  ESP_ERROR_CHECK(xTaskCreatePinnedToCore(send_task, "ws_send", 3072, nullptr, 3, nullptr, 0) == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
  ESP_LOGI(TAG, "page at http://192.168.4.1");
}

bool web_ready() { return s_fd >= 0; }
size_t web_read(char* out, size_t n) { return xStreamBufferReceive(s_rx, out, n, 0); }

bool web_write(const char* s, size_t n) {
  if (!web_ready() || xStreamBufferSpacesAvailable(s_tx) < n) return false;
  xStreamBufferSend(s_tx, s, n, 0);
  return true;
}
