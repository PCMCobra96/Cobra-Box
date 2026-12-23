// USB host + QuarterHorse link (firmware v2, Dec 19 2026). The box is the USB host (S3 native USB, GPIO19 D- blue (hole A3),
// GPIO20 D+ green, the USB-A jack in the front wall, 5 V from the box regulator).
//
// v2: every USB event is logged (host start result, each device plugged in with its IDs and speed, unplug), and
// ANY device is reported, not just the QuarterHorse. A USB mouse in the jack proves the jack's 5 V and data wires.
// "usb" on the laptop prints everything seen since power-up.
//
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
//
// OBD adapter on the jack (Dec 19): the OBDLink EX (FTDI FT-X, 0403:6015, an STN2232 inside) plugged into the car's
// OBD port with its USB in this jack replaces the SparkFun OBD board. For it this file is only a USB serial cable:
// bytes from obd.cpp go out unchanged, bytes from the adapter come back unchanged (FTDI status bytes removed), and
// obd.cpp picks the baud rate. Nothing QuarterHorse-related is ever sent to it.
#include "box.h"
#include <SD.h>
#include "usb/usb_host.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/stream_buffer.h"
#include <Preferences.h>
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"
#include "soc/usb_wrap_reg.h"
#include "soc/usb_serial_jtag_reg.h"
#include "soc/io_mux_reg.h"
#include "soc/gpio_reg.h"
#include "soc/gpio_sig_map.h"

// ---- USB jack diagnostics (v2.2, Dec 19 2026) ----
// On v2.0/v2.1 every device on the jack (OBDLink, thumb drive) attaches, then every first read fails
// ("HUB: Bad transfer status 1: CHECK_SHORT_DEV_DESC" = no answer / CRC errors), while the same wires work with
// the ESP32 as a USB device (laptop test, 5:54 PM) and the jack has 5.12 V. So the fault is in host mode only.
// "usb regs" prints the ESP32's USB pin, PHY and host-port registers (also printed by itself at start-up and on
// the first failed read), and "usb opt N" saves test options and restarts the box, so the laptop can try fixes
// without a new flash. N adds up:
//   1 start the USB host before Bluetooth        2 (removed: "no Bluetooth" crash-looped in NimBLE, Dec 19)
//   4 PHY sends on the other clock edge           8 swap D+ and D- inside the ESP32
//  16 clear the RTC-level USB pad overrides      32 switch off the USB-Serial-JTAG pull-up and pad first
// "usb opt 0" goes back to normal.
static uint32_t usb_opt_v = 0xFFFFFFFF;
uint32_t usb_diag_opt() {
  // Key "opt2": v2.2's first build saved 3 under "opt" on the box, and that value crash-looped it; it is ignored.
  if (usb_opt_v == 0xFFFFFFFF) { Preferences p; p.begin("usbdiag", true); usb_opt_v = p.getUInt("opt2", 0) & ~2u; p.end(); }
  return usb_opt_v;
}
void usb_diag_set(uint32_t v) { v &= ~2u; Preferences p; p.begin("usbdiag", false); p.remove("opt"); p.putUInt("opt2", v); p.end(); usb_opt_v = v; }
static bool host_clock_on = false;     // the host controller's registers read only after usb_host_install
static int bit_(uint32_t v, int b) { return (v >> b) & 1; }
String usb_regs() {
  char b[256]; String s;
  uint32_t rtc = REG_READ(RTC_CNTL_USB_CONF_REG);
  snprintf(b, sizeof b, "USB regs: options %u\n  RTC_USB_CONF %08X: pins to %s (sw_hw %d sw %d) | overrides: pull %d (D+ up %d dn %d, D- up %d dn %d) pad_en %d/%d tx_en %d/%d txp %d txm %d vref %d",
           (unsigned)usb_diag_opt(), (unsigned)rtc, bit_(rtc, 20) ? (bit_(rtc, 19) ? "host controller" : "serial/JTAG") : "default (serial/JTAG)",
           bit_(rtc, 20), bit_(rtc, 19), bit_(rtc, 5), bit_(rtc, 6), bit_(rtc, 7), bit_(rtc, 8), bit_(rtc, 9), bit_(rtc, 11), bit_(rtc, 12),
           bit_(rtc, 16), bit_(rtc, 15), bit_(rtc, 14), bit_(rtc, 13), bit_(rtc, 4));
  s += b;
  uint32_t w = REG_READ(USB_WRAP_OTG_CONF_REG), t = REG_READ(USB_WRAP_TEST_CONF_REG);
  snprintf(b, sizeof b, "\n  WRAP_OTG_CONF %08X: phy_sel %d pad_en %d pull_ovr %d (D+ up %d dn %d, D- up %d dn %d) swap %d/%d tx_edge %d dbnce_byp %d vref %d/%d/%d clk %d | TEST %02X",
           (unsigned)w, bit_(w, 2), bit_(w, 18), bit_(w, 12), bit_(w, 13), bit_(w, 14), bit_(w, 15), bit_(w, 16), bit_(w, 5), bit_(w, 6), bit_(w, 21), bit_(w, 4),
           bit_(w, 11), (int)((w >> 7) & 3), (int)((w >> 9) & 3), bit_(w, 31), (unsigned)(t & 0x7F));
  s += b;
  uint32_t j = REG_READ(USB_SERIAL_JTAG_CONF0_REG);
  snprintf(b, sizeof b, "\n  USJ_CONF0 %08X: phy_sel %d pad_en %d pull_ovr %d D+ up %d swap %d/%d", (unsigned)j, bit_(j, 0), bit_(j, 14), bit_(j, 8), bit_(j, 9), bit_(j, 1), bit_(j, 2));
  s += b;
  uint32_t m19 = REG_READ(IO_MUX_GPIO19_REG), m20 = REG_READ(IO_MUX_GPIO20_REG);
  snprintf(b, sizeof b, "\n  IO_MUX 19: %08X func %d drv %d ie %d pu %d pd %d | 20: %08X func %d drv %d ie %d pu %d pd %d",
           (unsigned)m19, (int)((m19 >> 12) & 7), (int)((m19 >> 10) & 3), bit_(m19, 9), bit_(m19, 8), bit_(m19, 7),
           (unsigned)m20, (int)((m20 >> 12) & 7), (int)((m20 >> 10) & 3), bit_(m20, 9), bit_(m20, 8), bit_(m20, 7));
  s += b;
  snprintf(b, sizeof b, "\n  OTG inputs (in_sel, 38 = 1, 3C = 0): IDDIG %02X AVALID %02X BVALID %02X VBUSVALID %02X SESSEND %02X",
           (unsigned)(REG_READ(GPIO_FUNC0_IN_SEL_CFG_REG + 4 * USB_OTG_IDDIG_IN_IDX) & 0xFF), (unsigned)(REG_READ(GPIO_FUNC0_IN_SEL_CFG_REG + 4 * USB_OTG_AVALID_IN_IDX) & 0xFF),
           (unsigned)(REG_READ(GPIO_FUNC0_IN_SEL_CFG_REG + 4 * USB_SRP_BVALID_IN_IDX) & 0xFF), (unsigned)(REG_READ(GPIO_FUNC0_IN_SEL_CFG_REG + 4 * USB_OTG_VBUSVALID_IN_IDX) & 0xFF),
           (unsigned)(REG_READ(GPIO_FUNC0_IN_SEL_CFG_REG + 4 * USB_SRP_SESSEND_IN_IDX) & 0xFF));
  s += b;
  if (host_clock_on) {
    const uint32_t U = 0x60080000;   // USB OTG (DWC2) registers
    uint32_t hprt = REG_READ(U + 0x440);
    int spd = (hprt >> 17) & 3;
    snprintf(b, sizeof b, "\n  HPRT %08X: connected %d enabled %d reset %d power %d speed %s lines D+ %d D- %d | GUSBCFG %08X GOTGCTL %08X GINTSTS %08X HCFG %08X HFIR %08X",
             (unsigned)hprt, bit_(hprt, 0), bit_(hprt, 2), bit_(hprt, 8), bit_(hprt, 12), spd == 1 ? "full" : spd == 2 ? "LOW" : spd == 0 ? "high?" : "?",
             bit_(hprt, 10), bit_(hprt, 11), (unsigned)REG_READ(U + 0x0C), (unsigned)REG_READ(U + 0x00), (unsigned)REG_READ(U + 0x14),
             (unsigned)REG_READ(U + 0x400), (unsigned)REG_READ(U + 0x404));
    s += b;
  }
  return s;
}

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
volatile uint16_t dev_vid = 0, dev_pid = 0; uint16_t dev_bcd = 0;
// What is plugged in: nothing, a QuarterHorse (FT232R 0403:6001) or an OBD adapter (FT-X 0403:6015 / name has "OBD").
enum Kind : uint8_t { KD_NONE, KD_QH, KD_OBD };
volatile Kind kind = KD_NONE;
// OBD adapter link: the USB task fills obd_rx and empties obd_tx; obd.cpp (main loop) does the opposite.
StreamBufferHandle_t obd_rx = nullptr, obd_tx = nullptr;
volatile bool obd_ready = false;
volatile uint32_t obd_baud_req = 115200, obd_baud_cur = 0;   // main loop asks, USB task applies
volatile uint32_t tx_queued = 0, tx_sent = 0;                  // bytes handed in by the main loop / sent by the USB task
volatile uint32_t obd_usb_errors = 0;
char obd_name[28] = "";
char version[8] = "";
esp_err_t install_err = ESP_FAIL; bool install_tried = false; esp_err_t client_err = ESP_FAIL;
volatile uint32_t n_new = 0, n_gone = 0;    // device plugged in / removed events since power-up
// Last few devices seen (written by the USB task, read by the main loop for "usb").
struct Seen { uint32_t ms; uint16_t vid, pid; uint8_t cls, speed, addr; uint16_t bcd; char prod[28]; };
Seen seen[4]; volatile int seen_n = 0;
// One message for the phone, handed from the USB task to the main loop.
char umsg[120]; volatile bool umsg_new = false;
// A device the box can't read shows up only in the USB library's own log ("E HUB: Bad transfer status ...",
// "Root port reset failed"), on the serial port. Count those lines so the phone can be told as well.
volatile uint32_t hub_errs = 0;
static vprintf_like_t prev_log = nullptr;
static int log_hook(const char* fmt, va_list ap) {
  if (fmt && (strstr(fmt, "transfer status") || strstr(fmt, "reset failed") || strstr(fmt, "Stage failed"))) hub_errs++;
  return prev_log ? prev_log(fmt, ap) : vprintf(fmt, ap);
}
void usb_say(const char* s) { Serial.println(s); strncpy(umsg, s, sizeof(umsg) - 1); umsg[sizeof(umsg) - 1] = 0; umsg_new = true; }
void str_desc(const usb_str_desc_t* d, char* out, int max) {
  int k = 0;
  if (d) for (int i = 0; i < (d->bLength - 2) / 2 && k < max - 1; i++) { uint16_t c = d->wData[i]; out[k++] = (c >= 32 && c < 127) ? (char)c : '?'; }
  out[k] = 0;
}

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
  if (m->event == USB_HOST_CLIENT_EVENT_NEW_DEV) { new_addr = m->new_dev.address; n_new++; }
  else if (m->event == USB_HOST_CLIENT_EVENT_DEV_GONE) { gone = true; n_gone++; }
}

void in_cb(usb_transfer_t* t) {
  if (t->status == USB_TRANSFER_STATUS_COMPLETED) {
    // Every FTDI packet starts with 2 modem-status bytes.
    if (kind == KD_OBD) {
      uint8_t b[512]; int k = 0;
      for (int off = 0; off < t->actual_num_bytes; off += mps_in) {
        int end = min(off + (int)mps_in, t->actual_num_bytes);
        for (int i = off + 2; i < end && k < (int)sizeof(b); i++) b[k++] = t->data_buffer[i];
      }
      if (k && obd_rx) xStreamBufferSend(obd_rx, b, k, 0);
    } else {
      for (int off = 0; off < t->actual_num_bytes; off += mps_in) {
        int end = min(off + (int)mps_in, t->actual_num_bytes);
        for (int i = off + 2; i < end; i++) { int nh = (rh + 1) % sizeof(ring); if (nh != rt) { ring[rh] = t->data_buffer[i]; rh = nh; } }
      }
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

// FTDI baud rate divisor, same math as libftdi. FT232R / FT-X (QuarterHorse, OBDLink EX): 3 MHz base in 1/8 steps.
// FT2232H / FT4232H / FT232H (bcdDevice 0x0700 / 0x0800 / 0x0900): 12 MHz base, flagged by bit 17.
// v1 called every chip with bcdDevice >= 0x0700 an H chip, which would have set the FT-X (0x1000) to a wrong rate.
void ftdi_divisor(uint32_t baud, uint16_t bcd, uint16_t& value, uint16_t& index) {
  static const uint8_t FRAC[8] = {0, 3, 2, 4, 1, 5, 6, 7};
  bool h = bcd == 0x0700 || bcd == 0x0800 || bcd == 0x0900;
  uint32_t clk = h ? 120000000u : 48000000u, div = h ? 10 : 16, enc;
  if (baud >= clk / div) enc = 0;
  else if (baud >= clk / (div + div / 2)) enc = 1;
  else if (baud >= clk / (2 * div)) enc = 2;
  else {
    uint32_t d = clk / div * 16 / baud;
    uint32_t best = (d & 1) ? d / 2 + 1 : d / 2;
    if (best > 0x20000) best = 0x1FFFF;
    enc = (best >> 3) | ((uint32_t)FRAC[best & 7] << 14);
  }
  if (h) enc |= 0x20000;
  value = enc & 0xFFFF;
  index = h ? (uint16_t)((enc >> 8) & 0xFF00) : (uint16_t)(enc >> 16);
}
bool ftdi_baud(uint32_t baud) { uint16_t v, i; ftdi_divisor(baud, dev_bcd, v, i); return ftdi(3, v, i); }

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
  obd_ready = false; kind = KD_NONE; obd_baud_cur = 0;
}

bool open_dev(uint8_t addr) {
  esp_err_t e = usb_host_device_open(client, addr, &dev);
  if (e != ESP_OK) { char m[96]; snprintf(m, sizeof m, "USB: a device was plugged in (address %u) but couldn't be opened: %s", addr, esp_err_to_name(e)); usb_say(m); dev = nullptr; return false; }
  const usb_device_desc_t* dd; usb_host_get_device_descriptor(dev, &dd);
  usb_device_info_t info = {}; usb_host_device_info(dev, &info);
  dev_vid = dd->idVendor; dev_pid = dd->idProduct; dev_bcd = dd->bcdDevice;
  Seen& sn = seen[seen_n % 4];
  sn.ms = millis(); sn.vid = dd->idVendor; sn.pid = dd->idProduct; sn.cls = dd->bDeviceClass; sn.bcd = dd->bcdDevice;
  sn.speed = info.speed; sn.addr = addr;
  str_desc(info.str_desc_product, sn.prod, sizeof(sn.prod));
  seen_n++;
  bool is_obd = dd->idVendor == 0x0403 && (dd->idProduct == 0x6015 || strstr(sn.prod, "OBD"));
  {
    char m[120];
    snprintf(m, sizeof m, "USB: device %04X:%04X plugged in (%s, class %u, %s speed)%s", dd->idVendor, dd->idProduct, sn.prod[0] ? sn.prod : "no name",
             dd->bDeviceClass, info.speed == USB_SPEED_FULL ? "full" : "low",
             is_obd ? ": OBD adapter, the box reads the PCM through it" : dd->idVendor == 0x0403 ? ": FTDI chip = QuarterHorse cable" : ": not a QuarterHorse, but the USB jack works");
    usb_say(m);
  }
  if (dd->idVendor != 0x0403) { usb_host_device_close(client, dev); dev = nullptr; return false; }
  const usb_config_desc_t* cd; usb_host_get_active_config_descriptor(dev, &cd);
  int off = 0;
  const usb_intf_desc_t* id = usb_parse_interface_descriptor(cd, 0, 0, &off);
  if (!id) { usb_say("USB: FTDI device has no interface 0"); usb_host_device_close(client, dev); dev = nullptr; return false; }
  intf = id->bInterfaceNumber; ep_in = ep_out = 0;
  for (int i = 0; i < id->bNumEndpoints; i++) {
    int o = off;
    const usb_ep_desc_t* ep = usb_parse_endpoint_descriptor_by_index(id, i, cd->wTotalLength, &o);
    if (!ep || (ep->bmAttributes & USB_BM_ATTRIBUTES_XFERTYPE_MASK) != USB_BM_ATTRIBUTES_XFER_BULK) continue;
    if (ep->bEndpointAddress & 0x80) { ep_in = ep->bEndpointAddress; mps_in = ep->wMaxPacketSize; } else ep_out = ep->bEndpointAddress;
  }
  if (!ep_in || !ep_out || usb_host_interface_claim(client, dev, intf, 0) != ESP_OK) {
    usb_say("USB: couldn't claim the FTDI interface"); usb_host_device_close(client, dev); dev = nullptr; return false;
  }
  if (is_obd) {
    // 8N1, no flow control, 1 ms latency, DTR + RTS on (what the laptop's serial port did in Test 1), baud from obd.cpp.
    kind = KD_OBD;
    strncpy(obd_name, sn.prod[0] ? sn.prod : "USB OBD adapter", sizeof(obd_name) - 1); obd_name[sizeof(obd_name) - 1] = 0;
    uint32_t b = obd_baud_req;
    bool ok = ftdi(0, 0, 0) && ftdi_baud(b) && ftdi(4, 0x0008, 0) && ftdi(2, 0, 0) && ftdi(9, 1, 0) && ftdi(1, 0x0303, 0);
    if (!ok) { usb_say("USB: OBD adapter setup (baud, latency) failed"); close_dev(); return false; }
    obd_baud_cur = b;
    xStreamBufferReset(obd_rx); xStreamBufferReset(obd_tx); tx_sent = tx_queued;
    xin->num_bytes = mps_in; xin->device_handle = dev; xin->bEndpointAddress = ep_in; xin->callback = in_cb;
    in_running = usb_host_transfer_submit(xin) == ESP_OK;
    obd_ready = in_running;
    if (!in_running) usb_say("USB: OBD adapter: couldn't start reading from it");
    return in_running;
  }
  kind = KD_QH;
  // 921600 8N1, no flow control, 1 ms latency. FT232R: 3 MHz / 3.25 (value 0x8003).
  bool ok = ftdi(0, 0, 0) && ftdi_baud(921600) && ftdi(4, 0x0008, 0) && ftdi(2, 0, 0) && ftdi(9, 1, 0) && ftdi(1, 0x0303, 0);
  if (!ok) { usb_say("QH: FTDI setup (921600 baud) failed"); close_dev(); return false; }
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

// OBD adapter: apply a baud change, send what obd.cpp queued. Called from the USB task loop.
void obd_service() {
  if (obd_baud_req != obd_baud_cur) {
    uint32_t b = obd_baud_req;
    if (!ftdi_baud(b)) obd_usb_errors++;
    obd_baud_cur = b;              // even on failure, so the main loop never waits forever
  }
  uint8_t b[64];
  size_t n = xStreamBufferReceive(obd_tx, b, sizeof b, 0);
  if (n) {
    if (!usb_write(b, (int)n)) obd_usb_errors++;
    tx_sent += n;
  } else vTaskDelay(1);
}

void lib_task(void*) {
  for (;;) { uint32_t f; usb_host_lib_handle_events(portMAX_DELAY, &f); }
}

void qh_task(void*) {
  usb_host_client_config_t cc = {};
  cc.is_synchronous = false; cc.max_num_event_msg = 5;
  cc.async.client_event_callback = client_cb; cc.async.callback_arg = nullptr;
  client_err = usb_host_client_register(&cc, &client);
  if (client_err != ESP_OK) { usb_ok = false; Serial.printf("USB: client register failed: %s\n", esp_err_to_name(client_err)); vTaskDelete(nullptr); }
  usb_host_transfer_alloc(512, 0, &xin);
  usb_host_transfer_alloc(256, 0, &xout);
  usb_host_transfer_alloc(64, 0, &xctl);
  int fails = 0; uint32_t next = 0, cnt = 0, cnt_ms = 0;
  Sample s;
  for (;;) {
    pump(dev ? 0 : 20);
    if (gone) { usb_say(!dev ? "USB: device unplugged" : kind == KD_OBD ? "USB: OBD adapter unplugged" : "USB: QuarterHorse unplugged"); close_dev(); }
    if (new_addr && !dev) { uint8_t a = new_addr; new_addr = 0; open_dev(a); fails = 0; }
    if (!dev || !in_running) { qh_answering = false; obd_ready = false; vTaskDelay(pdMS_TO_TICKS(20)); continue; }
    if (kind == KD_OBD) { obd_service(); continue; }
    if (!n_data) {
      // Hello and fast list, retried every 2 s while it doesn't answer (QH not powered, PCM key off).
      if (hello() && (setup_list(FAST) || setup_list(FAST_V5))) {
        { char m[100]; snprintf(m, sizeof m, "QH: answering (version %s), fast list %s, %d bytes per sample", version, blocks == FAST ? "v10" : "v5", n_data); usb_say(m); }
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

}  // namespace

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
  char n[64];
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
  obd_rx = xStreamBufferCreate(2048, 1);
  obd_tx = xStreamBufferCreate(256, 1);
  prev_log = esp_log_set_vprintf(log_hook);
  uint32_t o = usb_diag_opt();
  if (o) Serial.printf("USB: TEST OPTIONS %u on (usb opt 0 = normal)\n", (unsigned)o);
  if (o & 16) { REG_CLR_BIT(RTC_CNTL_USB_CONF_REG, 0x1FFFF); REG_WRITE(USB_WRAP_TEST_CONF_REG, 0); }
  if (o & 32) {
    uint32_t j = REG_READ(USB_SERIAL_JTAG_CONF0_REG);
    j |= BIT(8); j &= ~(BIT(9) | BIT(10) | BIT(11) | BIT(12) | BIT(14));   // pull override on, all pulls off, pad off
    REG_WRITE(USB_SERIAL_JTAG_CONF0_REG, j);
  }
  usb_host_config_t hc = {};
  hc.skip_phy_setup = false; hc.intr_flags = ESP_INTR_FLAG_LEVEL1;
  install_err = usb_host_install(&hc); install_tried = true;
  Serial.printf("USB: host start (GPIO19 D-, GPIO20 D+): %s\n", esp_err_to_name(install_err));
  if (install_err != ESP_OK) return;
  host_clock_on = true;
  // Before the library task runs, so nothing has been enumerated yet.
  if (o & 4) REG_SET_BIT(USB_WRAP_OTG_CONF_REG, BIT(21));
  if (o & 8) REG_SET_BIT(USB_WRAP_OTG_CONF_REG, BIT(5) | BIT(6));
  Serial.println(usb_regs());
  usb_ok = true;
  xTaskCreatePinnedToCore(lib_task, "usblib", 4096, nullptr, 5, nullptr, 0);
  xTaskCreatePinnedToCore(qh_task, "qh", 6144, nullptr, 4, nullptr, 0);
}

void qh_loop() {
  if (umsg_new) { umsg_new = false; ble_evt(String("obd:") + umsg); }
  // Read failures on the jack: tell the phone on the first one, then at most every 30 s while they go on.
  static uint32_t errs_told = 0, told_ms = 0;
  // Register dump on the first failed read and once more 10 s later (serial only, for the laptop).
  static uint8_t dumps = 0; static uint32_t dump_ms = 0;
  if (hub_errs && dumps < 2 && (!dumps || millis() - dump_ms > 10000)) {
    dumps++; dump_ms = millis();
    Serial.printf("USB: failed reads so far %u\n", (unsigned)hub_errs);
    Serial.println(usb_regs());
  }
  if (hub_errs != errs_told && !dev && (!told_ms || millis() - told_ms >= 30000)) {
    errs_told = hub_errs; told_ms = millis();
    // v2.3: on this DevKit the usual cause is no power on the ESP32's USB-C (its hub chip shares pins 19/20 with the jack).
    ble_evt("obd:USB: something is plugged into the jack, but the box can't read it (" + String(errs_told) +
            " failed reads). Most likely the ESP32's USB-C has no power: plug in the USB-C power lead. "
            "If it is in: check the jack's wires (D- on pin 19, D+ on pin 20, VBUS on 5 V)");
  }
  // v2.3: the same device dropping off and coming back again and again = the laptop is in the ESP32's USB-C. The
  // board's hub passes the jack's device to the laptop too, and the two hosts keep knocking it off.
  static uint32_t win_ms = 0, win_n = 0, flap_ms = 0;
  if (millis() - win_ms >= 20000) { win_ms = millis(); win_n = n_new; }
  else if (n_new - win_n >= 4 && (!flap_ms || millis() - flap_ms >= 60000)) {
    flap_ms = millis();
    ble_evt("obd:USB: the device on the jack keeps dropping off and coming back (" + String((unsigned)(n_new - win_n)) +
            " times in 20 s). Is the laptop plugged into the ESP32's USB-C? It grabs the device too: unplug it and "
            "put the USB-C power lead back in");
    win_ms = millis(); win_n = n_new;
  }
  if (!q_samples) return;
  Sample s;
  while (xQueueReceive(q_samples, &s, 0) == pdTRUE) {
    const Blk* b = blocks;
    int pr = pos_of(b, 0x1302), ps = pos_of(b, 0x1205), pk = pos_of(b, 0x13FC), pw = pos_of(b, 0xC1A4);
    if (pr >= 0) { live.rpm = (s.d[pr] | (s.d[pr + 1] << 8)) / 4.0f; live.rpm_ms = millis(); }
    if (ps >= 0) { live.mph = s.d[ps] * 0.5f; live.mph_ms = millis(); }
    if (pk >= 0) { live.knock_all = s.d[pk]; live.knock_ctl = s.d[pk + 1]; }
    if (pw >= 0) { float v = (s.d[pw] | (s.d[pw + 1] << 8)) / 12800.0f; live.wb_pcm_v = v; wb_from_pcm(v, 2); }   // IEGR = wideband
    live.qh_ms = millis(); last_sample_ms = s.ms;
    if (logging && log_blocks == b) {
      if (!log_t0) log_t0 = s.ms;
      double t = (s.ms - log_t0) / 1000.0;
      lf.write((const uint8_t*)&t, 8);     // little endian f64, like struct.pack("<d")
      if (lf.write(s.d, n_data) != n_data) { stop_log(); ble_evt("obd:The SD card stopped answering, so the QuarterHorse log is closed"); }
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
  if (kind == KD_OBD) return "not plugged in (the OBD adapter is on the USB jack)";
  if (!qh_present) return seen_n ? (dev_vid == 0x0403 ? "unplugged" : "not plugged in (other USB device seen)") : "not plugged in (no USB device seen)";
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
  bool card = log_sd_ok() && log_card_lock(200);
  File m; if (card) m = SD.open("/logs/marks.csv", FILE_APPEND);
  if (m) {
    if (m.size() == 0) m.println("mark,qh_log,qh_time_s,drive_log,box_ms,rpm,mph");
    m.println(String(n) + "," + (logging ? log_name.substring(6) : String("-")) + "," + (t >= 0 ? String(t, 2) : String("")) + "," +
              log_current_name() + "," + String(millis()) + "," + (isnan(live.rpm) ? String("") : String(live.rpm, 0)) + "," + (isnan(live.mph) ? String("") : String(live.mph, 1)));
    m.close();
  }
  if (card) log_card_unlock();
  return String(n) + (t >= 0 ? " at " + String(t, 1) + " s in " + log_name.substring(6) : String(" (no QuarterHorse log running)"));
}

// Everything the USB host has seen since power-up, for "usb" / "test bench" on the laptop.
String usb_report() {
  String s = "USB host: " + String(install_tried ? esp_err_to_name(install_err) : "not started");
  s += ", client " + String(usb_ok ? "running" : esp_err_to_name(client_err));
  s += ", plug-in events " + String((unsigned)n_new) + ", unplug events " + String((unsigned)n_gone);
  int n = seen_n;
  if (!n) s += "\n  No USB device seen since power-up (check 5 V on the jack, D- (blue) -> GPIO19 hole A3, D+ (green) -> GPIO20 hole A4)";
  for (int i = max(0, n - 4); i < n; i++) {
    const Seen& d = seen[i % 4]; char b[140];
    snprintf(b, sizeof b, "\n  %.1f s: %04X:%04X \"%s\" class %u bcdDevice %04X %s speed address %u%s", d.ms / 1000.0f, d.vid, d.pid, d.prod, d.cls, d.bcd,
             d.speed == USB_SPEED_FULL ? "full" : "low", d.addr,
             d.vid != 0x0403 ? "" : (d.pid == 0x6015 || strstr(d.prod, "OBD")) ? " (FTDI = OBD adapter)" : " (FTDI = QuarterHorse)");
    s += b;
  }
  s += "\n  QuarterHorse: " + qh_status() + (version[0] ? String(", version ") + version : String(""));
  s += "\n  OBD adapter: " + (obd_ready ? String(obd_name) + ", " + String((unsigned)obd_baud_cur) + " baud, " + String((unsigned)tx_sent) + " bytes sent" +
                                             (obd_usb_errors ? ", " + String((unsigned)obd_usb_errors) + " USB errors" : String(""))
                                           : String("not plugged in"));
  return s;
}

// ---- OBD adapter link for obd.cpp (main loop side) ----
bool usb_obd_ready() { return obd_ready; }
int usb_obd_read(uint8_t* b, int max) { return (obd_ready && obd_rx) ? (int)xStreamBufferReceive(obd_rx, b, max, 0) : 0; }
int usb_obd_write(const uint8_t* b, int n) {
  if (!obd_ready || !obd_tx) return 0;
  size_t k = xStreamBufferSend(obd_tx, b, n, pdMS_TO_TICKS(50));
  tx_queued += k;
  return (int)k;
}
bool usb_obd_tx_idle() { return !obd_ready || tx_sent == tx_queued; }
bool usb_obd_baud(uint32_t baud) {
  if (!obd_ready) return false;
  obd_baud_req = baud;
  uint32_t t = millis();
  while (obd_ready && obd_baud_cur != baud && millis() - t < 500) delay(1);
  return obd_baud_cur == baud;
}
String usb_obd_name() { return String(obd_name); }
