// QuarterHorse link: the box is the USB host (S3 native USB, GPIO19/20, the USB-A jack in the front wall).
// The QH is an FTDI USB serial chip, so this is a small FTDI driver on the ESP-IDF USB host library, plus the
// same READ-ONLY protocol as the laptop logger (eec-disassembly/tools/qh_ramdump.py, fast mode):
//   "VV"            -> version, last byte 'Q'
//   'Q' n (len 01 hi lo)*n checksum -> 'O'   set up the 16-block fast list once
//   'q'             -> data + 8-bit sum      one sample, ~50 per second
// Nothing that writes (W/R/H/J) is ever sent.
//
// Samples are logged to /logs/fastlog_YYYYMMDD_HHMMSS.qhr (or fastlog_NNNN.qhr before the phone has sent the
// time) in the laptop's QHR2 format, so the tuning app and the tune thread read them unchanged:
//   b'QHR2', u16 block count, (u16 start, u16 end) per block, then per sample f64 seconds + the block bytes.
// A log starts by itself when the QH answers and the engine turns (RPM > 300), and closes 20 s after the engine
// stops or the QH is unplugged. "qh stop" from the phone turns auto logging off until "qh start".
// RPM and speed for the phone come from the QH while it answers (50 per second instead of the OBD rate).
#include "box.h"
#include <SD.h>
#include "usb/usb_host.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

namespace {
struct Blk { uint16_t s, e; };
// = FAST_RANGES (v10) in qh_ramdump.py. Words are little endian.
const Blk FAST[16] = {
  {0x1011, 0x1018}, {0x1076, 0x1089}, {0x1205, 0x1214}, {0x1302, 0x1304}, {0x1322, 0x132C}, {0x135A, 0x135E},
  {0x138A, 0x138C}, {0x1456, 0x1460}, {0x13FC, 0x13FE}, {0x0482, 0x0484}, {0x1F5D, 0x1F5E}, {0xC078, 0xC07C},
  {0xC0D2, 0xC0D4}, {0xC180, 0xC18C}, {0xC1A4, 0xC1B2}, {0xC1C8, 0xC1CA}};
// The v5 list, proven on the car Dec 5; used if the QH refuses the full list.
const Blk FAST_V5[16] = {
  {0x1076, 0x1078}, {0x1088, 0x1089}, {0x1205, 0x1206}, {0x120E, 0x1214}, {0x1456, 0x1460}, {0x1302, 0x1304},
  {0x1322, 0x132C}, {0x135A, 0x135E}, {0x138A, 0x138C}, {0x1F5D, 0x1F5E}, {0xC078, 0xC07C}, {0xC0D2, 0xC0D4},
  {0xC180, 0xC18C}, {0xC1A4, 0xC1AA}, {0xC1B0, 0xC1B2}, {0xC1C8, 0xC1CA}};
constexpr int MAX_DATA = 128;
const Blk* blocks = FAST;
volatile int n_data = 0;            // bytes per sample for the list in use (0 = not set up)

struct Sample { uint32_t ms; uint8_t d[MAX_DATA]; };
QueueHandle_t q_samples;

// ---- shared state (USB task writes, main loop reads) ----
volatile bool usb_ok = false, qh_present = false, qh_answering = false;
volatile uint32_t glitches = 0, qh_rate = 0;
volatile uint16_t dev_vid = 0, dev_pid = 0;
char version[8] = "";

// ---- USB task state ----
usb_host_client_handle_t client = nullptr;
usb_device_handle_t dev = nullptr;
volatile uint8_t new_addr = 0;
volatile bool gone = false;
uint8_t ep_in = 0, ep_out = 0, intf = 0;
uint16_t mps_in = 64;
usb_transfer_t *xin = nullptr, *xout = nullptr, *xctl = nullptr;
volatile bool out_done = false, ctl_done = false, in_running = false;
volatile usb_transfer_status_t ctl_status;
uint8_t ring[2048];
volatile int rh = 0, rt = 0;        // written and read only inside the USB task (callbacks run in it too)

void client_cb(const usb_host_client_event_msg_t* m, void*) {
  if (m->event == USB_HOST_CLIENT_EVENT_NEW_DEV) new_addr = m->new_dev.address;
  else if (m->event == USB_HOST_CLIENT_EVENT_DEV_GONE) gone = true;
}

void in_cb(usb_transfer_t* t) {
  if (t->status == USB_TRANSFER_STATUS_COMPLETED) {
    // Every FTDI packet starts with 2 modem-status bytes.
    for (int off = 0; off < t->actual_num_bytes; off += mps_in) {
      int end = min(off + (int)mps_in, t->actual_num_bytes);
      for (int i = off + 2; i < end; i++) { int nh = (rh + 1) % sizeof(ring); if (nh != rt) { ring[rh] = t->data_buffer[i]; rh = nh; } }
    }
  }
  if (!gone && dev && t->status != USB_TRANSFER_STATUS_NO_DEVICE && t->status != USB_TRANSFER_STATUS_CANCELED) {
    if (usb_host_transfer_submit(t) != ESP_OK) in_running = false;
  } else in_running = false;
}
void out_cb(usb_transfer_t*) { out_done = true; }
void ctl_cb(usb_transfer_t* t) { ctl_status = t->status; ctl_done = true; }

void pump(int ms) { usb_host_client_handle_events(client, pdMS_TO_TICKS(ms)); }

bool wait_flag(volatile bool& f, int timeout_ms) {
  uint32_t t = millis();
  while (!f && millis() - t < (uint32_t)timeout_ms && !gone) pump(1);
  return f;
}

// FTDI vendor request (host to device).
bool ftdi(uint8_t req, uint16_t val, uint16_t idx) {
  usb_setup_packet_t* s = (usb_setup_packet_t*)xctl->data_buffer;
  s->bmRequestType = 0x40; s->bRequest = req; s->wValue = val; s->wIndex = idx; s->wLength = 0;
  xctl->num_bytes = sizeof(usb_setup_packet_t);
  xctl->device_handle = dev; xctl->bEndpointAddress = 0; xctl->callback = ctl_cb;
  ctl_done = false;
  if (usb_host_transfer_submit_control(client, xctl) != ESP_OK) return false;
  return wait_flag(ctl_done, 500) && ctl_status == USB_TRANSFER_STATUS_COMPLETED;
}

bool usb_write(const uint8_t* b, int n) {
  memcpy(xout->data_buffer, b, n);
  xout->num_bytes = n; xout->device_handle = dev; xout->bEndpointAddress = ep_out; xout->callback = out_cb;
  out_done = false;
  if (usb_host_transfer_submit(xout) != ESP_OK) return false;
  return wait_flag(out_done, 200);
}

void flush_rx() { pump(2); rt = rh; }

// Read exactly n bytes (or fewer on timeout).
int read_n(uint8_t* out, int n, int timeout_ms) {
  int got = 0; uint32_t t = millis();
  while (got < n && millis() - t < (uint32_t)timeout_ms && !gone) {
    while (got < n && rt != rh) { out[got++] = ring[rt]; rt = (rt + 1) % sizeof(ring); }
    if (got < n) pump(1);
  }
  return got;
}

void close_dev() {
  if (dev) {
    if (in_running) { usb_host_endpoint_halt(dev, ep_in); usb_host_endpoint_flush(dev, ep_in); usb_host_endpoint_clear(dev, ep_in); }
    uint32_t t = millis();
    while (in_running && millis() - t < 200) pump(1);
    usb_host_interface_release(client, dev, intf);
    usb_host_device_close(client, dev);
  }
  dev = nullptr; in_running = false; qh_present = qh_answering = false; n_data = 0; gone = false;
}

bool open_dev(uint8_t addr) {
  if (usb_host_device_open(client, addr, &dev) != ESP_OK) { dev = nullptr; return false; }
  const usb_device_desc_t* dd; usb_host_get_device_descriptor(dev, &dd);
  dev_vid = dd->idVendor; dev_pid = dd->idProduct;
  Serial.printf("QH: USB device %04X:%04X plugged in\n", dev_vid, dev_pid);
  if (dd->idVendor != 0x0403) { Serial.println("QH: not an FTDI chip, ignoring it"); usb_host_device_close(client, dev); dev = nullptr; return false; }
  const usb_config_desc_t* cd; usb_host_get_active_config_descriptor(dev, &cd);
  int off = 0;
  const usb_intf_desc_t* id = usb_parse_interface_descriptor(cd, 0, 0, &off);
  if (!id) { usb_host_device_close(client, dev); dev = nullptr; return false; }
  intf = id->bInterfaceNumber; ep_in = ep_out = 0;
  for (int i = 0; i < id->bNumEndpoints; i++) {
    int o = off;
    const usb_ep_desc_t* ep = usb_parse_endpoint_descriptor_by_index(id, i, cd->wTotalLength, &o);
    if (!ep || (ep->bmAttributes & USB_BM_ATTRIBUTES_XFERTYPE_MASK) != USB_BM_ATTRIBUTES_XFER_BULK) continue;
    if (ep->bEndpointAddress & 0x80) { ep_in = ep->bEndpointAddress; mps_in = ep->wMaxPacketSize; } else ep_out = ep->bEndpointAddress;
  }
  if (!ep_in || !ep_out || usb_host_interface_claim(client, dev, intf, 0) != ESP_OK) {
    Serial.println("QH: couldn't claim the FTDI interface"); usb_host_device_close(client, dev); dev = nullptr; return false;
  }
  // 921600 8N1, no flow control, 1 ms latency. FT232R/FT-X: 3 MHz / 3.25 (value 0x8003). H chips: 120 MHz / 10 / 13.
  bool h = dd->bcdDevice >= 0x0700;
  bool ok = ftdi(0, 0, 0) && ftdi(3, h ? 13 : 0x8003, h ? 0x0200 : 0) && ftdi(4, 0x0008, 0) && ftdi(2, 0, 0) &&
            ftdi(9, 1, 0) && ftdi(1, 0x0303, 0);
  if (!ok) { Serial.println("QH: FTDI setup failed"); close_dev(); return false; }
  xin->num_bytes = mps_in; xin->device_handle = dev; xin->bEndpointAddress = ep_in; xin->callback = in_cb;
  rh = rt = 0;
  in_running = usb_host_transfer_submit(xin) == ESP_OK;
  qh_present = in_running;
  return in_running;
}

bool hello() {
  flush_rx();
  const uint8_t vv[2] = {'V', 'V'};
  if (!usb_write(vv, 2)) return false;
  uint8_t r[3]; int n = read_n(r, 3, 300);
  if (n < 1 || r[n - 1] != 'Q') { Serial.printf("QH: version reply %d bytes, not a QuarterHorse answer\n", n); return false; }
  for (int i = 0; i < n && i < 7; i++) version[i] = (r[i] >= 32 && r[i] < 127) ? r[i] : '.';
  version[n < 7 ? n : 7] = 0;
  return true;
}

bool setup_list(const Blk* b) {
  uint8_t c[2 + 16 * 4 + 1]; int k = 0, total = 0;
  c[k++] = 'Q'; c[k++] = 16;
  for (int i = 0; i < 16; i++) { int n = b[i].e - b[i].s; total += n; c[k++] = n; c[k++] = 0x01; c[k++] = b[i].s >> 8; c[k++] = b[i].s & 0xFF; }
  uint8_t sum = 0; for (int i = 0; i < k; i++) sum += c[i];
  c[k++] = sum;
  flush_rx();
  if (!usb_write(c, k)) return false;
  uint8_t ok; if (read_n(&ok, 1, 300) != 1 || ok != 'O') return false;
  blocks = b; n_data = total;
  return true;
}

bool fetch(uint8_t* out) {
  const uint8_t qq = 'q';
  if (!usb_write(&qq, 1)) return false;
  int n = n_data;
  uint8_t buf[MAX_DATA + 1];
  if (read_n(buf, n + 1, 150) != n + 1) return false;
  uint8_t sum = 0; for (int i = 0; i < n; i++) sum += buf[i];
  if (sum != buf[n]) return false;
  memcpy(out, buf, n);
  return true;
}

void lib_task(void*) {
  for (;;) { uint32_t f; usb_host_lib_handle_events(portMAX_DELAY, &f); }
}

void qh_task(void*) {
  usb_host_client_config_t cc = {};
  cc.is_synchronous = false; cc.max_num_event_msg = 5;
  cc.async.client_event_callback = client_cb; cc.async.callback_arg = nullptr;
  if (usb_host_client_register(&cc, &client) != ESP_OK) { usb_ok = false; vTaskDelete(nullptr); }
  usb_host_transfer_alloc(512, 0, &xin);
  usb_host_transfer_alloc(256, 0, &xout);
  usb_host_transfer_alloc(64, 0, &xctl);
  int fails = 0; uint32_t next = 0, cnt = 0, cnt_ms = 0;
  Sample s;
  for (;;) {
    pump(dev ? 0 : 20);
    if (gone) { Serial.println("QH: unplugged"); close_dev(); }
    if (new_addr && !dev) { uint8_t a = new_addr; new_addr = 0; open_dev(a); fails = 0; }
    if (!dev || !in_running) { qh_answering = false; vTaskDelay(pdMS_TO_TICKS(20)); continue; }
    if (!n_data) {
      // Hello and fast list, retried every 2 s while it doesn't answer (QH not powered, PCM key off).
      if (hello() && (setup_list(FAST) || setup_list(FAST_V5))) {
        Serial.printf("QH: answering (version %s), fast list %s, %d bytes per sample\n", version, blocks == FAST ? "v10" : "v5", n_data);
        fails = 0; qh_answering = true;
      } else { qh_answering = false; vTaskDelay(pdMS_TO_TICKS(2000)); continue; }
    }
    // 50 samples a second.
    uint32_t now = millis();
    if ((int32_t)(now - next) < 0) { vTaskDelay(1); continue; }
    next = max(next + 20, now - 20);
    s.ms = now;
    if (fetch(s.d)) {
      fails = 0; qh_answering = true;
      xQueueSend(q_samples, &s, 0);
      cnt++;
    } else {
      glitches++; fails++;
      vTaskDelay(pdMS_TO_TICKS(30)); flush_rx();
      if (fails >= 3) { const Blk* b = blocks; if (!setup_list(b)) n_data = (fails >= 10) ? 0 : n_data; }
      if (fails >= 10) { qh_answering = false; n_data = 0; }
    }
    if (now - cnt_ms >= 1000) { qh_rate = cnt; cnt = 0; cnt_ms = now; }
  }
}

// ---- clock: the phone sends "time <unix> <minutes east of UTC>" when it connects ----
int64_t clock_base = 0; uint32_t clock_ms = 0; int clock_tz = 0;
}  // namespace
void clock_set(uint32_t unix_s, int tz_min) { clock_base = unix_s; clock_ms = millis(); clock_tz = tz_min; }
bool clock_ok() { return clock_base > 1700000000; }
time_t clock_now() { return (time_t)(clock_base + (millis() - clock_ms) / 1000 + clock_tz * 60); }   // local time
namespace {
// ---- main loop side: live values + the log file ----
File lf;
bool logging = false, auto_on = true;
uint32_t log_t0 = 0, last_sample_ms = 0, engine_off_ms = 0, last_flush = 0;
String log_name;
const Blk* log_blocks = nullptr;

int pos_of(const Blk* b, uint16_t a) {
  int off = 0;
  for (int i = 0; i < 16; i++) { if (a >= b[i].s && a < b[i].e) return off + a - b[i].s; off += b[i].e - b[i].s; }
  return -1;
}

String new_name() {
  char n[48];
  if (clock_ok()) {
    time_t t = clock_now(); struct tm tm; gmtime_r(&t, &tm);   // clock_now() is already local time
    snprintf(n, sizeof n, "/logs/fastlog_%04d%02d%02d_%02d%02d%02d.qhr", tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday, tm.tm_hour, tm.tm_min, tm.tm_sec);
    if (!SD.exists(n)) return String(n);
  }
  for (int i = 1; i < 10000; i++) { snprintf(n, sizeof n, "/logs/fastlog_%04d.qhr", i); if (!SD.exists(n)) return String(n); }
  return "/logs/fastlog.qhr";
}

void start_log() {
  if (logging || !log_sd_ok() || !n_data) return;
  log_name = new_name();
  lf = SD.open(log_name, FILE_WRITE);
  if (!lf) return;
  log_blocks = blocks;
  uint8_t h[6 + 16 * 4]; int k = 0;
  memcpy(h, "QHR2", 4); k = 4; h[k++] = 16; h[k++] = 0;
  for (int i = 0; i < 16; i++) { h[k++] = log_blocks[i].s & 0xFF; h[k++] = log_blocks[i].s >> 8; h[k++] = log_blocks[i].e & 0xFF; h[k++] = log_blocks[i].e >> 8; }
  lf.write(h, k); lf.flush();
  logging = true; log_t0 = 0; live.qh_samples = 0;
  Serial.println("QH: logging to " + log_name);
}

void stop_log() {
  if (!logging) return;
  lf.close(); logging = false;
  Serial.println("QH: log closed, " + String(live.qh_samples) + " samples: " + log_name);
}
}  // namespace

void qh_begin() {
  q_samples = xQueueCreate(64, sizeof(Sample));
  usb_host_config_t hc = {};
  hc.skip_phy_setup = false; hc.intr_flags = ESP_INTR_FLAG_LEVEL1;
  if (usb_host_install(&hc) != ESP_OK) { Serial.println("QH: USB host didn't start"); return; }
  usb_ok = true;
  xTaskCreatePinnedToCore(lib_task, "usblib", 4096, nullptr, 5, nullptr, 0);
  xTaskCreatePinnedToCore(qh_task, "qh", 6144, nullptr, 4, nullptr, 0);
}

void qh_loop() {
  if (!q_samples) return;
  Sample s;
  while (xQueueReceive(q_samples, &s, 0) == pdTRUE) {
    const Blk* b = blocks;
    int pr = pos_of(b, 0x1302), ps = pos_of(b, 0x1205), pk = pos_of(b, 0x13FC), pw = pos_of(b, 0xC1A4);
    if (pr >= 0) live.rpm = (s.d[pr] | (s.d[pr + 1] << 8)) / 4.0f;
    if (ps >= 0) { live.mph = s.d[ps] * 0.5f; live.mph_ms = millis(); }
    if (pk >= 0) { live.knock_all = s.d[pk]; live.knock_ctl = s.d[pk + 1]; }
    if (pw >= 0) { float v = (s.d[pw] | (s.d[pw + 1] << 8)) / 12800.0f; live.wb_pcm_v = v; wb_from_pcm(v, 2); }   // IEGR = wideband
    live.qh_ms = millis(); last_sample_ms = s.ms;
    if (logging && log_blocks == b) {
      if (!log_t0) log_t0 = s.ms;
      double t = (s.ms - log_t0) / 1000.0;
      lf.write((const uint8_t*)&t, 8);     // little endian f64, like struct.pack("<d")
      lf.write(s.d, n_data);
      live.qh_samples++;
    }
  }
  uint32_t now = millis();
  bool fresh = live.qh_ms && now - live.qh_ms < 1000;
  bool engine = fresh && !isnan(live.rpm) && live.rpm > 300;
  if (engine) engine_off_ms = 0; else if (!engine_off_ms) engine_off_ms = now;
  if (auto_on && engine && !logging) start_log();
  if (logging && engine_off_ms && now - engine_off_ms > 20000) stop_log();
  if (logging && !fresh && now - live.qh_ms > 5000) stop_log();
  if (logging && now - last_flush > 1000) { lf.flush(); last_flush = now; }
}

bool qh_logging() { return logging; }

String qh_status() {
  if (!usb_ok) return "USB host off";
  if (!qh_present) return dev_vid ? "unplugged" : "not plugged in";
  if (!qh_answering) return "plugged in, not answering";
  return String((int)qh_rate) + "/s" + (logging ? ", logging " + log_name.substring(6) : String(", not logging")) +
         (glitches ? ", " + String((int)glitches) + " glitches" : String(""));
}

String qh_cmd(const String& c) {
  if (c == "start") { auto_on = true; start_log(); return logging ? "QH logging to " + log_name.substring(6) : "QH: " + qh_status(); }
  if (c == "stop") { auto_on = false; stop_log(); return "QH log closed (auto logging off until qh start)"; }
  return "QH " + qh_status();
}

// "Mark" button: note the moment in /logs/marks.csv (QH log name + its time, drive log name) for the tune thread.
String qh_mark() {
  static int n = 0; n++;
  float t = (logging && log_t0) ? (last_sample_ms - log_t0) / 1000.0f : -1;
  File m = SD.open("/logs/marks.csv", FILE_APPEND);
  if (m) {
    if (m.size() == 0) m.println("mark,qh_log,qh_time_s,drive_log,box_ms,rpm,mph");
    m.println(String(n) + "," + (logging ? log_name.substring(6) : String("-")) + "," + (t >= 0 ? String(t, 2) : String("")) + "," +
              log_current_name() + "," + String(millis()) + "," + (isnan(live.rpm) ? String("") : String(live.rpm, 0)) + "," + (isnan(live.mph) ? String("") : String(live.mph, 1)));
    m.close();
  }
  return String(n) + (t >= 0 ? " at " + String(t, 1) + " s in " + log_name.substring(6) : String(" (no QuarterHorse log running)"));
}
