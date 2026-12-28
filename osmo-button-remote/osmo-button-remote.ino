// osmo-button-remote: a standalone push-button remote for DJI Osmo Action cameras.
//
// One ESP32 and one push button, no phone. The ESP32 scans for the camera,
// pairs once, speaks DJI's R SDK protocol over BLE and sends commands.
//
// Protocol: ported from osmo-action-remote (docs/PROTOCOL.md), which in turn
// follows DJI's Osmo-GPS-Controller-Demo. Verified upstream on an Osmo Action
// 5 Pro. Tested on an Osmo Action 4 (device id 0xFF33, firmware 01.07.06.10):
// pairing, record start/stop, Quick Switch, sleep and wake all work.
//
// Board:    ESP32 DevKit V1 (original ESP32), CP2102 USB.
// Library:  NimBLE-Arduino 2.x (tested target: 2.5.1), esp32 core 3.x.
// Wiring:   push button between GPIO 4 and GND (internal pull-up used).
//           LED on GPIO 2 (on-board LED on most DevKit V1 boards).
//
// Button:
//   short press            start/stop recording (or take a photo in Photo mode)
//   hold 1.2 s             put the camera to sleep; if it already sleeps, wake it
//   short press, asleep    wake the camera
//   hold at power-up (8 s) forget the paired camera
//
// Optional single-function buttons (each GPIO to GND), one per serial command:
//   GPIO 16 (l)  sleep, or wake if asleep
//   GPIO 17 (w)  send the wake advertisement
//   GPIO 18 (q)  next Quick Switch profile; ignored while recording or asleep
//   GPIO 19 (f)  hold 3 s: forget the paired camera and reboot
//
// On-board BOOT button (GPIO 0), after boot only:
//   tap = short press, double tap = Quick Switch, hold 1.2-5 s = long press (on release),
//   hold 5 s = forget camera and reboot
//
// External LEDs (GPIO -> 220-330 ohm -> LED -> GND):
//   GPIO 23  status, same pattern as the on-board LED
//   GPIO 25  recording, on while the camera records
//
// LED:
//   slow blink   scanning for the camera
//   fast blink   connecting / pairing (confirm on the camera when asked)
//   solid        ready
//   double blink recording
//
// Serial monitor, 115200 baud, prints everything that happens.
// Serial commands (no button needed): s=short press, l=long press, q=quick switch, w=wake advert,
// f=forget camera and reboot, ?=help.

#include <NimBLEDevice.h>
#include <Preferences.h>

// ---------------------------------------------------------------- config ----

// Buttons: each between its GPIO and GND (internal pull-up). All but GPIO 4 are optional.
#define BUTTON_PIN 4         // s: short press = record/stop/shutter, hold 1.2 s = sleep/wake
#define SLEEP_BUTTON_PIN 16  // l: same as a long press (sleep, or wake if asleep)
#define WAKE_BUTTON_PIN 17   // w: send the wake advertisement
#define QS_BUTTON_PIN 18     // q: next Quick Switch profile
#define FORGET_BUTTON_PIN 19 // f: hold 3 s = forget the paired camera and reboot
// On-board BOOT button (GPIO 0, pull-up on the board). Multi-function, usable only after boot:
// holding it while powering up or resetting puts the ESP32 in flash mode instead.
#define BOOT_BUTTON_PIN 0

// LEDs: each from its GPIO through a 330 ohm - 1 kohm resistor to the LED anode, cathode to GND.
#define LED_PIN 2            // on-board LED: status
#define STATUS_LED_PIN 23    // external status LED (same pattern as GPIO 2), for the case
#define REC_LED_PIN 25       // external recording LED: on while the camera records

// Brightness of the external LEDs (GPIO 23 and 25), in percent, 1-100.
// Dimmed by PWM so the LEDs inform without glaring. The on-board LED stays full.
#define LED_BRIGHTNESS 10
static const uint8_t LED_LEVEL =
    (LED_BRIGHTNESS * 255 / 100) < 1 ? 1 : (LED_BRIGHTNESS >= 100 ? 255 : LED_BRIGHTNESS * 255 / 100);

static const uint32_t DEBOUNCE_MS = 30;
static const uint32_t LONG_PRESS_MS = 1200;
static const uint32_t FORGET_HOLD_MS = 8000;
static const uint32_t COMMAND_TIMEOUT_MS = 3000;
static const uint32_t PAIRED_HANDSHAKE_MS = 10000;
static const uint32_t FIRST_PAIRING_MS = 90000;
static const uint32_t WAKE_ADVERT_MS = 3000;

// Used until the camera tells us its own id during the handshake.
// Osmo Action 4 = 0xFF33, Action 5 Pro = 0xFF44, Action 6 = 0xFF55, Osmo 360 = 0xFF66.
static const uint32_t DEFAULT_DEVICE_ID = 0xFF33;

static const NimBLEUUID SERVICE_UUID("fff0");
static const NimBLEUUID NOTIFY_UUID("fff4");
static const NimBLEUUID WRITE_UUID("fff5");

// Declared up here because the Arduino build generates function prototypes
// before the first function and needs to know this type.
enum BtnEvt { BTN_NONE, BTN_SHORT, BTN_LONG, BTN_QS, BTN_WAKE, BTN_FORGET };

// A single-function button. holdMs 0 = fires on release; otherwise fires once after holding.
struct SimpleBtn { uint8_t pin; BtnEvt evt; uint32_t holdMs; bool down; bool fired; uint32_t at; uint32_t edge; };

// ------------------------------------------------------------------ CRC -----
// CRC16: ARC (reflected poly 0xA001), init 0x3AA3, no final xor.
// CRC32: reflected poly 0xEDB88320, init 0x00003AA3, no final xor.

static uint16_t crc16(const uint8_t* d, size_t n) {
  uint16_t crc = 0x3AA3;
  for (size_t i = 0; i < n; i++) {
    crc ^= d[i];
    for (int b = 0; b < 8; b++) crc = (crc & 1) ? (uint16_t)((crc >> 1) ^ 0xA001) : (uint16_t)(crc >> 1);
  }
  return crc;
}

static uint32_t crc32(const uint8_t* d, size_t n) {
  uint32_t crc = 0x00003AA3;
  for (size_t i = 0; i < n; i++) {
    crc ^= d[i];
    for (int b = 0; b < 8; b++) crc = (crc & 1) ? ((crc >> 1) ^ 0xEDB88320u) : (crc >> 1);
  }
  return crc;
}

static void putU16(uint8_t* p, uint16_t v) { p[0] = v & 0xFF; p[1] = v >> 8; }
static void putU32(uint8_t* p, uint32_t v) { for (int i = 0; i < 4; i++) p[i] = (v >> (8 * i)) & 0xFF; }
static uint16_t getU16(const uint8_t* p) { return p[0] | (p[1] << 8); }
static uint32_t getU32(const uint8_t* p) { return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24); }

// ----------------------------------------------------------- R SDK frame ---
// [0xAA][Ver/Len:2][CmdType:1][Enc:1][Res:3][Seq:2][CRC16:2][CmdSet][CmdId][payload][CRC32:4]

static const uint8_t SOF = 0xAA;
static const uint8_t CMD_NONE = 0x00;      // response not wanted
static const uint8_t CMD_OPTIONAL = 0x01;
static const uint8_t CMD_REQUIRED = 0x02;  // response wanted
static const uint8_t FRAME_RESPONSE = 0x20;

static const size_t MAX_FRAME = 96;

static size_t buildFrame(uint8_t* out, uint8_t cmdType, uint16_t seq, uint8_t cmdSet, uint8_t cmdId,
                         const uint8_t* payload, size_t plen) {
  size_t total = 12 + 2 + plen + 4;
  memset(out, 0, total);
  out[0] = SOF;
  putU16(out + 1, total & 0x3FF);
  out[3] = cmdType;
  out[4] = 0;  // not encrypted
  putU16(out + 8, seq);
  putU16(out + 10, crc16(out, 10));
  out[12] = cmdSet;
  out[13] = cmdId;
  if (plen) memcpy(out + 14, payload, plen);
  putU32(out + total - 4, crc32(out, total - 4));
  return total;
}

// Connection Request 0x00/0x19. verifyMode 1 = first pairing, 0 = already paired.
static size_t frameConnectionRequest(uint8_t* out, uint16_t seq, uint8_t verifyMode, uint16_t verifyCode) {
  uint8_t p[33] = {0};
  putU32(p + 0, 0);       // sender device id
  p[4] = 0;               // mac length (empty identity, same as the Android app)
  // p[5..20] mac, zero
  putU32(p + 21, 0);      // firmware version
  p[25] = 0;              // conidx
  p[26] = verifyMode;
  putU16(p + 27, verifyCode);
  // p[29..32] reserved
  return buildFrame(out, CMD_REQUIRED, seq, 0x00, 0x19, p, sizeof(p));
}

// Our reply to the camera's own Connection Request. Echoes the camera's seq.
static size_t frameConnectionResponse(uint8_t* out, uint16_t cameraSeq, uint32_t deviceId) {
  uint8_t p[9] = {0};
  putU32(p, deviceId);
  p[4] = 0;               // ret
  putU32(p + 5, 0);       // camera number
  return buildFrame(out, FRAME_RESPONSE | CMD_NONE, cameraSeq, 0x00, 0x19, p, sizeof(p));
}

static size_t frameStatusSubscribe(uint8_t* out, uint16_t seq) {
  uint8_t p[6] = {3, 20, 0, 0, 0, 0};  // push mode 3 (periodic + on change), 2 Hz
  return buildFrame(out, CMD_REQUIRED, seq, 0x1D, 0x05, p, sizeof(p));
}

// Record control 0x1D/0x03: arg 0 = start (also the photo shutter in Photo mode), 1 = stop.
static size_t frameRecordControl(uint8_t* out, uint16_t seq, uint32_t deviceId, bool start) {
  uint8_t p[9] = {0};
  putU32(p, deviceId);
  p[4] = start ? 0 : 1;
  return buildFrame(out, CMD_REQUIRED, seq, 0x1D, 0x03, p, sizeof(p));
}

// Power mode 0x00/0x1A: 3 = sleep.
static size_t frameSleep(uint8_t* out, uint16_t seq) {
  uint8_t p[1] = {3};
  return buildFrame(out, CMD_REQUIRED, seq, 0x00, 0x1A, p, sizeof(p));
}

// Key Report 0x00/0x11: key code, mode 1 = key event, value 0 = short press.
// Key 0x02 is the camera's QS button: Quick Switch when idle, highlight tag while recording.
static const uint8_t KEY_QS = 0x02;
static size_t frameKeyReport(uint8_t* out, uint16_t seq, uint8_t keyCode) {
  uint8_t p[4] = {keyCode, 1, 0, 0};
  return buildFrame(out, CMD_OPTIONAL, seq, 0x00, 0x11, p, sizeof(p));
}

// ------------------------------------------------------- frame reassembly ---
// Notifications can split a frame, and the camera interleaves DUML (0x55)
// telemetry on the same characteristic. Skip DUML, validate R SDK frames.

struct Frame {
  uint8_t cmdSet, cmdId, cmdType;
  uint16_t seq;
  const uint8_t* payload;
  size_t plen;
};

static uint8_t asmBuf[1024];
static size_t asmLen = 0;

static void asmDrop(size_t n) {
  if (n >= asmLen) { asmLen = 0; return; }
  memmove(asmBuf, asmBuf + n, asmLen - n);
  asmLen -= n;
}

static void onFrame(const Frame& f);

static void asmFeed(const uint8_t* data, size_t n) {
  if (n > sizeof(asmBuf)) { data += n - sizeof(asmBuf); n = sizeof(asmBuf); }
  if (asmLen + n > sizeof(asmBuf)) asmDrop(asmLen + n - sizeof(asmBuf));
  memcpy(asmBuf + asmLen, data, n);
  asmLen += n;
  while (true) {
    size_t start = 0;
    while (start < asmLen && asmBuf[start] != 0xAA && asmBuf[start] != 0x55) start++;
    if (start) asmDrop(start);
    if (asmLen < 3) return;
    bool rsdk = asmBuf[0] == SOF;
    size_t len = rsdk ? (getU16(asmBuf + 1) & 0x3FF) : (asmBuf[1] | ((asmBuf[2] & 0x03) << 8));
    size_t minLen = rsdk ? 18 : 13;
    if (len < minLen || len > 1000) { asmDrop(1); continue; }
    if (asmLen < len) return;
    if (rsdk) {
      bool ok = crc16(asmBuf, 10) == getU16(asmBuf + 10) && crc32(asmBuf, len - 4) == getU32(asmBuf + len - 4);
      if (!ok) { asmDrop(1); continue; }
      Frame f;
      f.cmdSet = asmBuf[12];
      f.cmdId = asmBuf[13];
      f.cmdType = asmBuf[3];
      f.seq = getU16(asmBuf + 8);
      f.payload = asmBuf + 14;
      f.plen = len - 18;
      onFrame(f);
    }
    asmDrop(len);
  }
}

// ------------------------------------------------------------ BLE state -----

static NimBLEClient* client = nullptr;
static NimBLERemoteCharacteristic* writeChar = nullptr;
static QueueHandle_t rxQueue;
struct RxChunk { uint16_t len; uint8_t data[256]; };

static Preferences prefs;
static String savedAddr;         // camera we pair with ("aa:bb:cc:dd:ee:ff"), empty = first DJI camera seen
static uint8_t savedType = BLE_ADDR_PUBLIC;
static bool paired = false;

// Filled by the scan callback (BLE host task), consumed by loop().
static volatile bool scanFound = false;
static volatile bool scanRunning = false;
static String foundAddr;
static uint8_t foundType = 0;
static String foundName;

static uint32_t deviceId = DEFAULT_DEVICE_ID;
static uint16_t seqCounter = 0;
static uint16_t nextSeq() { return ++seqCounter; }

// Camera status (0x1D/0x02 push)
static volatile bool haveStatus = false;
static volatile uint8_t stMode = 0;
static volatile uint8_t stState = 0;       // 1 idle, 3 recording/capturing
static volatile bool stSleeping = false;
static volatile uint8_t stBattery = 0;

// Handshake and command bookkeeping (touched only from loop())
static bool verifyDone = false;
static bool verifyAllowed = false;
static uint32_t lastAckMs = 0;
static uint16_t waitSeq = 0;
static bool respGot = false;
static uint8_t respData[32];
static size_t respLen = 0;

enum State { ST_SCAN, ST_CONNECT, ST_HANDSHAKE, ST_READY };
static State state = ST_SCAN;
static volatile bool linkLost = false;

static void logHex(const char* tag, const uint8_t* d, size_t n) {
  Serial.print(tag);
  for (size_t i = 0; i < n; i++) Serial.printf("%02x", d[i]);
  Serial.println();
}

// ------------------------------------------------------------------ LED -----

static void setStatusLed(bool on) {
  digitalWrite(LED_PIN, on ? HIGH : LOW);
  analogWrite(STATUS_LED_PIN, on ? LED_LEVEL : 0);
}

static void updateLed() {
  uint32_t t = millis();
  bool on = false;
  switch (state) {
    case ST_SCAN:      on = (t / 500) % 2 == 0; break;
    case ST_CONNECT:
    case ST_HANDSHAKE: on = (t / 120) % 2 == 0; break;
    case ST_READY:
      if (haveStatus && stState == 3) { uint32_t p = t % 1000; on = p < 100 || (p > 250 && p < 350); }
      else on = true;
      break;
  }
  setStatusLed(on);
  analogWrite(REC_LED_PIN, (state == ST_READY && haveStatus && stState == 3) ? LED_LEVEL : 0);
}

// ----------------------------------------------------------- BLE callbacks --

static bool looksLikeDji(const NimBLEAdvertisedDevice* d) {
  std::string mfr = d->haveManufacturerData() ? d->getManufacturerData() : std::string();
  bool djiMfr = mfr.size() >= 2 && (uint8_t)mfr[0] == 0xAA && (uint8_t)mfr[1] == 0x08;  // DJI company id 0x08AA
  std::string name = d->getName();
  String lower = String(name.c_str());
  lower.toLowerCase();
  return djiMfr || lower.indexOf("osmo") >= 0;
}

class ScanCb : public NimBLEScanCallbacks {
  void onResult(const NimBLEAdvertisedDevice* d) override {
    if (scanFound || !looksLikeDji(d)) return;
    String addr = String(d->getAddress().toString().c_str());
    addr.toLowerCase();
    if (savedAddr.length() && addr != savedAddr) return;
    foundAddr = addr;
    foundType = d->getAddress().getType();
    foundName = String(d->getName().c_str());
    scanFound = true;
  }
  void onScanEnd(const NimBLEScanResults&, int) override { scanRunning = false; }
};
static ScanCb scanCb;

class ClientCb : public NimBLEClientCallbacks {
  void onDisconnect(NimBLEClient*, int reason) override {
    writeChar = nullptr;
    linkLost = true;
    Serial.printf("link down (reason %d)\r\n", reason);
  }
};
static ClientCb clientCb;

static void onNotify(NimBLERemoteCharacteristic*, uint8_t* data, size_t len, bool) {
  RxChunk c;
  c.len = len > sizeof(c.data) ? sizeof(c.data) : len;
  memcpy(c.data, data, c.len);
  xQueueSend(rxQueue, &c, 0);
}

static int advEvent(struct ble_gap_event* ev, void*) {
  if (ev->type == BLE_GAP_EVENT_CONNECT && ev->connect.status == 0) {
    // The camera may connect back to us on the wake advert. We do not use that link.
    ble_gap_terminate(ev->connect.conn_handle, BLE_ERR_REM_USER_CONN_TERM);
  }
  return 0;
}

// -------------------------------------------------------------- I/O helpers -

static void pumpRx() {
  RxChunk c;
  while (xQueueReceive(rxQueue, &c, 0) == pdTRUE) asmFeed(c.data, c.len);
}

static bool writeFrame(const uint8_t* buf, size_t n) {
  if (!writeChar || !client || !client->isConnected()) return false;
  size_t mtu = client->getMTU();
  size_t chunk = mtu > 3 ? mtu - 3 : 20;
  for (size_t off = 0; off < n; off += chunk) {
    size_t len = (n - off) < chunk ? (n - off) : chunk;
    if (!writeChar->writeValue(buf + off, len, false)) return false;
  }
  return true;
}

// Sends a frame and waits for the response with the same seq. Returns false on timeout.
static bool sendAndWait(const uint8_t* buf, size_t n, uint16_t seq, uint32_t timeoutMs) {
  respGot = false;
  waitSeq = seq;
  if (!writeFrame(buf, n)) { Serial.println("write failed"); return false; }
  uint32_t until = millis() + timeoutMs;
  while (!respGot && millis() < until && !linkLost) { pumpRx(); updateLed(); delay(2); }
  waitSeq = 0;
  return respGot;
}

// Handles one validated frame from the camera.
static void onFrame(const Frame& f) {
  bool isResponse = (f.cmdType & FRAME_RESPONSE) != 0;

  if (f.cmdSet == 0x1D && f.cmdId == 0x02) {  // status push
    if (f.plen >= 38) {
      stMode = f.payload[0];
      stState = f.payload[1];
      stSleeping = f.payload[28] == 3;
      stBattery = f.payload[37];
      haveStatus = true;
    }
    return;
  }

  if (f.cmdSet == 0x00 && f.cmdId == 0x19 && !isResponse) {
    // The camera's own Connection Request. verify_mode (byte 26) == 2 carries the verdict in byte 27.
    if (f.plen > 27 && f.payload[26] == 2) {
      verifyAllowed = f.payload[27] == 0;
      verifyDone = true;
      if (verifyAllowed && millis() - lastAckMs >= 300) {  // without this ack the camera keeps resending
        lastAckMs = millis();
        uint8_t out[MAX_FRAME];
        size_t n = frameConnectionResponse(out, f.seq, deviceId);
        writeFrame(out, n);
      }
    }
    return;
  }

  if (isResponse && f.seq == waitSeq) {
    respLen = f.plen > sizeof(respData) ? sizeof(respData) : f.plen;
    memcpy(respData, f.payload, respLen);
    respGot = true;
  }
}

// ----------------------------------------------------------- connect flow ---

static void loadPairing() {
  prefs.begin("osmoremote", false);
  savedAddr = prefs.getString("addr", "");
  savedType = prefs.getUChar("atype", BLE_ADDR_PUBLIC);
  paired = prefs.getBool("paired", false);
}

static void forgetPairing() {
  prefs.remove("addr");
  prefs.remove("atype");
  prefs.remove("paired");
  savedAddr = "";
  paired = false;
  Serial.println("pairing forgotten");
}

static void startScan() {
  NimBLEScan* s = NimBLEDevice::getScan();
  scanFound = false;
  s->clearResults();
  scanRunning = s->start(8000, false, true);
  Serial.printf("scanning for %s ...\r\n", savedAddr.length() ? savedAddr.c_str() : "any DJI camera");
}

static bool connectToCamera() {
  if (client && client->isConnected()) client->disconnect();
  if (!client) {
    client = NimBLEDevice::createClient();
    client->setClientCallbacks(&clientCb, false);
    client->setConnectTimeout(10 * 1000);
  }
  linkLost = false;
  NimBLEAddress peer(std::string(foundAddr.c_str()), foundType);
  Serial.printf("connecting to %s (%s) ...\r\n", foundAddr.c_str(), foundName.c_str());
  if (!client->connect(peer)) { Serial.println("connect failed"); return false; }
  NimBLERemoteService* svc = client->getService(SERVICE_UUID);
  NimBLERemoteCharacteristic* notify = svc ? svc->getCharacteristic(NOTIFY_UUID) : nullptr;
  writeChar = svc ? svc->getCharacteristic(WRITE_UUID) : nullptr;
  if (!svc || !notify || !writeChar) {
    Serial.println("service fff0 / fff4 / fff5 not found");
    client->disconnect();
    return false;
  }
  if (!notify->subscribe(true, onNotify)) { Serial.println("subscribe failed"); client->disconnect(); return false; }
  asmLen = 0;
  Serial.printf("link up, mtu %u\r\n", client->getMTU());
  return true;
}

static bool handshake() {
  haveStatus = false;
  verifyDone = false;
  verifyAllowed = false;
  deviceId = DEFAULT_DEVICE_ID;
  uint8_t out[MAX_FRAME];

  uint16_t code = 1000 + (esp_random() % 9000);
  uint16_t seq = nextSeq();
  size_t n = frameConnectionRequest(out, seq, paired ? 0 : 1, code);
  if (!sendAndWait(out, n, seq, COMMAND_TIMEOUT_MS)) { Serial.println("no reply to connection request"); return false; }
  if (respLen >= 4) {
    deviceId = getU32(respData);
    Serial.printf("camera device id 0x%04x\r\n", (unsigned)deviceId);
  }
  if (!paired) Serial.printf("FIRST PAIRING: confirm on the camera now (code %u if it asks)\r\n", code);

  uint32_t until = millis() + (paired ? PAIRED_HANDSHAKE_MS : FIRST_PAIRING_MS);
  while (!verifyDone && millis() < until && !linkLost) { pumpRx(); updateLed(); delay(2); }
  if (!verifyDone) { Serial.println(paired ? "camera did not finish the handshake" : "pairing was not confirmed on the camera"); return false; }
  if (!verifyAllowed) { Serial.println("camera rejected the connection"); return false; }

  seq = nextSeq();
  n = frameStatusSubscribe(out, seq);
  sendAndWait(out, n, seq, 2000);  // best effort: pushes arrive either way

  prefs.putString("addr", foundAddr);
  prefs.putUChar("atype", foundType);
  prefs.putBool("paired", true);
  savedAddr = foundAddr;
  savedType = foundType;
  paired = true;
  Serial.println("handshake complete");
  return true;
}

// -------------------------------------------------------------- commands ----

static void blinkOnce() {
  setStatusLed(false);
  delay(60);
  setStatusLed(true);
}

static void cmdToggleRecord() {
  bool capturing = haveStatus && stState == 3;
  uint8_t out[MAX_FRAME];
  uint16_t seq = nextSeq();
  size_t n = frameRecordControl(out, seq, deviceId, !capturing);
  Serial.printf("-> %s\r\n", capturing ? "stop" : "start / shutter");
  if (!sendAndWait(out, n, seq, COMMAND_TIMEOUT_MS)) { Serial.println("camera did not answer"); return; }
  uint8_t ret = respLen ? respData[0] : 0xFF;
  if (ret == 0) Serial.println("ok");
  else Serial.printf("camera returned error 0x%02x (playback screen? wrong mode?)\r\n", ret);
}

// Presses the camera's QS button: each press moves to the next Quick Switch
// profile, the same as pressing QS on the camera. While recording the camera
// treats QS as a highlight tag instead, so we refuse then.
// The camera never acknowledges a key report; watch its screen.
static void cmdQuickSwitch() {
  if (haveStatus && stState == 3) { Serial.println("QS ignored: camera is recording (QS would add a highlight)"); return; }
  uint8_t out[MAX_FRAME];
  size_t n = frameKeyReport(out, nextSeq(), KEY_QS);
  Serial.println("-> QS key (next quick switch profile)");
  if (!writeFrame(out, n)) Serial.println("QS: write failed");
}

static void cmdSleep() {
  uint8_t out[MAX_FRAME];
  uint16_t seq = nextSeq();
  size_t n = frameSleep(out, seq);
  Serial.println("-> sleep");
  if (!sendAndWait(out, n, seq, COMMAND_TIMEOUT_MS)) { Serial.println("camera did not answer"); return; }
  Serial.println(respLen && respData[0] == 0 ? "ok" : "camera refused");
}

// DJI's wake advertisement: 0A FF 'W' 'K' 'P' <camera address reversed>, connectable undirected,
// from the ESP32's PUBLIC address (the camera ignores random addresses).
static void cmdWake() {
  uint8_t mac[6];
  int got = 0;
  for (size_t i = 0; i + 1 < savedAddr.length() && got < 6;) {
    if (savedAddr[i] == ':') { i++; continue; }
    char tmp[3] = { savedAddr[i], savedAddr[i + 1], 0 };
    mac[got++] = (uint8_t)strtoul(tmp, nullptr, 16);
    i += 2;
  }
  if (got != 6) { Serial.println("wake: no camera address saved yet (pair first)"); return; }

  uint8_t adv[11] = { 0x0A, 0xFF, 'W', 'K', 'P' };
  for (int i = 0; i < 6; i++) adv[5 + i] = mac[5 - i];

  if (scanRunning) { NimBLEDevice::getScan()->stop(); scanRunning = false; }
  int rc = ble_gap_adv_set_data(adv, sizeof(adv));
  if (rc != 0) { Serial.printf("wake: set_data rc=%d\r\n", rc); return; }
  ble_gap_adv_params p = {};
  p.conn_mode = BLE_GAP_CONN_MODE_UND;
  p.disc_mode = BLE_GAP_DISC_MODE_GEN;
  p.itvl_min = 0x20;  // 20 ms
  p.itvl_max = 0x40;  // 40 ms
  rc = ble_gap_adv_start(BLE_OWN_ADDR_PUBLIC, nullptr, WAKE_ADVERT_MS, &p, advEvent, nullptr);
  if (rc != 0) { Serial.printf("wake: adv_start rc=%d\r\n", rc); return; }
  logHex("-> wake advert ", adv, sizeof(adv));
  uint32_t until = millis() + WAKE_ADVERT_MS + 500;
  while (millis() < until) { pumpRx(); updateLed(); delay(20); }
  ble_gap_adv_stop();
  Serial.println("wake advert done");
}

// ----------------------------------------------------------------- button ---

static BtnEvt readButton() {
  static bool down = false;
  static bool longFired = false;
  static uint32_t pressedAt = 0;
  static uint32_t lastEdge = 0;
  uint32_t now = millis();
  bool pressed = digitalRead(BUTTON_PIN) == LOW;

  if (pressed && !down) {
    if (now - lastEdge >= DEBOUNCE_MS) { down = true; longFired = false; pressedAt = now; lastEdge = now; }
  } else if (pressed && down) {
    if (!longFired && now - pressedAt >= LONG_PRESS_MS) { longFired = true; return BTN_LONG; }
  } else if (!pressed && down) {
    down = false;
    lastEdge = now;
    if (!longFired) return BTN_SHORT;
  }
  return BTN_NONE;
}

// Optional single-function buttons, one per serial command.
static SimpleBtn extraBtns[] = {
  { SLEEP_BUTTON_PIN,  BTN_LONG,   0,    false, false, 0, 0 },
  { WAKE_BUTTON_PIN,   BTN_WAKE,   0,    false, false, 0, 0 },
  { QS_BUTTON_PIN,     BTN_QS,     0,    false, false, 0, 0 },
  { FORGET_BUTTON_PIN, BTN_FORGET, 3000, false, false, 0, 0 },  // hold 3 s, avoids accidents
};

static BtnEvt readSimpleBtn(SimpleBtn& b) {
  uint32_t now = millis();
  bool pressed = digitalRead(b.pin) == LOW;
  if (pressed != b.down && now - b.edge >= DEBOUNCE_MS) {
    b.down = pressed;
    b.edge = now;
    if (pressed) { b.at = now; b.fired = false; }
    else if (b.holdMs == 0) return b.evt;
  }
  if (b.down && b.holdMs && !b.fired && now - b.at >= b.holdMs) { b.fired = true; return b.evt; }
  return BTN_NONE;
}

static BtnEvt readExtraButtons() {
  BtnEvt got = BTN_NONE;
  for (auto& b : extraBtns) {  // poll all so each keeps its debounce state
    BtnEvt e = readSimpleBtn(b);
    if (got == BTN_NONE) got = e;
  }
  return got;
}

// On-board BOOT button, multi-function:
//   single tap        = short press (s)   -- sent after the double-tap window expires
//   double tap        = Quick Switch (q)
//   hold 1.2-5 s      = long press (l)    -- sent on release
//   hold 5 s          = forget camera and reboot (f)
static const uint32_t BOOT_DOUBLE_TAP_MS = 350;
static const uint32_t BOOT_FORGET_MS = 5000;

static BtnEvt readBootButton() {
  static bool down = false;
  static bool forgetFired = false;
  static uint8_t taps = 0;
  static uint32_t edge = 0, pressedAt = 0, releasedAt = 0;
  uint32_t now = millis();
  bool pressed = digitalRead(BOOT_BUTTON_PIN) == LOW;

  if (pressed != down && now - edge >= DEBOUNCE_MS) {
    down = pressed;
    edge = now;
    if (pressed) {
      pressedAt = now;
      forgetFired = false;
    } else {
      uint32_t held = now - pressedAt;
      if (forgetFired) { taps = 0; return BTN_NONE; }
      if (held >= LONG_PRESS_MS) { taps = 0; return BTN_LONG; }
      taps++;
      releasedAt = now;
      if (taps >= 2) { taps = 0; return BTN_QS; }
    }
  }
  if (down && !forgetFired && now - pressedAt >= BOOT_FORGET_MS) { forgetFired = true; taps = 0; return BTN_FORGET; }
  if (!down && taps == 1 && now - releasedAt >= BOOT_DOUBLE_TAP_MS) { taps = 0; return BTN_SHORT; }
  return BTN_NONE;
}

// Serial commands, for testing from a PC without a button:
//   s = short press, l = long press, q = quick switch, w = send wake advert,
//   f = forget camera and reboot, ? = help
static BtnEvt readSerialCmd() {
  while (Serial.available()) {
    int c = Serial.read();
    switch (c) {
      case 's': case 'S': Serial.println("[serial] short press"); return BTN_SHORT;
      case 'l': case 'L': Serial.println("[serial] long press"); return BTN_LONG;
      case 'q': case 'Q': Serial.println("[serial] quick switch"); return BTN_QS;
      case 'w': case 'W': Serial.println("[serial] wake advert"); return BTN_WAKE;
      case 'f': case 'F': Serial.println("[serial] forget camera"); return BTN_FORGET;
      case '?': case 'h': case 'H':
        Serial.println("commands: s=short press  l=long press  q=quick switch  w=wake advert  f=forget camera  ?=help");
        break;
      default: break;  // ignore newlines and anything else
    }
  }
  return BTN_NONE;
}

// ------------------------------------------------------------------- main ---

void setup() {
  Serial.begin(115200);
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  for (auto& b : extraBtns) pinMode(b.pin, INPUT_PULLUP);
  pinMode(BOOT_BUTTON_PIN, INPUT_PULLUP);
  pinMode(LED_PIN, OUTPUT);
  // External LEDs are driven by analogWrite (LEDC PWM, 1 kHz, no flicker visible).
  setStatusLed(false);
  analogWrite(REC_LED_PIN, 0);
  delay(200);
  Serial.println("\nosmo-button-remote");

  loadPairing();
  // Button held while powering up: keep holding for 8 s to forget the paired camera.
  if (digitalRead(BUTTON_PIN) == LOW) {
    Serial.println("button held: keep holding 8 s to forget the paired camera");
    uint32_t t0 = millis();
    while (digitalRead(BUTTON_PIN) == LOW) {
      setStatusLed((millis() / 80) % 2);
      if (millis() - t0 >= FORGET_HOLD_MS) { forgetPairing(); break; }
      delay(10);
    }
  }

  rxQueue = xQueueCreate(16, sizeof(RxChunk));
  NimBLEDevice::init("osmo-button-remote");
  NimBLEDevice::setOwnAddrType(BLE_OWN_ADDR_PUBLIC);  // the camera only wakes for a public address
  NimBLEDevice::setMTU(247);
  NimBLEDevice::createServer();  // DJI cameras expect GAP/GATT services on the remote
  NimBLEScan* s = NimBLEDevice::getScan();
  s->setScanCallbacks(&scanCb, false);
  s->setActiveScan(true);
  s->setInterval(100);
  s->setWindow(99);
  Serial.printf("own address %s, paired camera: %s\r\n", NimBLEDevice::getAddress().toString().c_str(),
                savedAddr.length() ? savedAddr.c_str() : "none");
  state = ST_SCAN;
  startScan();
}

void loop() {
  updateLed();
  BtnEvt btn = readButton();
  BtnEvt extra = readExtraButtons();
  BtnEvt boot = readBootButton();  // polled every loop so its timing stays right
  if (btn == BTN_NONE) btn = extra;
  if (btn == BTN_NONE) btn = boot;
  if (btn == BTN_NONE) btn = readSerialCmd();

  // Same in every state.
  if (btn == BTN_FORGET) {
    Serial.println("forget camera, rebooting");
    forgetPairing();
    delay(200);
    ESP.restart();
  }
  if (btn == BTN_WAKE) {
    cmdWake();
    if (state == ST_SCAN) startScan();
    btn = BTN_NONE;
  }

  switch (state) {
    case ST_SCAN:
      if (btn == BTN_QS) {
        Serial.println("QS ignored: not connected to the camera");
      } else if (btn != BTN_NONE) {
        // Camera asleep: it may not be advertising, so a press sends the wake advert instead.
        Serial.println("not connected: sending wake advert");
        cmdWake();
        startScan();
      }
      if (scanFound) {
        NimBLEDevice::getScan()->stop();
        scanRunning = false;
        state = ST_CONNECT;
      } else if (!scanRunning) {
        startScan();
      }
      break;

    case ST_CONNECT:
      if (connectToCamera()) state = ST_HANDSHAKE;
      else { delay(1000); state = ST_SCAN; startScan(); }
      break;

    case ST_HANDSHAKE:
      if (handshake()) { state = ST_READY; Serial.println("READY: press the button"); }
      else { if (client && client->isConnected()) client->disconnect(); delay(1000); state = ST_SCAN; startScan(); }
      break;

    case ST_READY:
      pumpRx();
      if (linkLost || !client || !client->isConnected()) {
        Serial.println("connection lost, reconnecting");
        haveStatus = false;
        state = ST_SCAN;
        startScan();
        break;
      }
      if (btn == BTN_SHORT) {
        if (haveStatus && stSleeping) cmdWake();
        else cmdToggleRecord();
        blinkOnce();
      } else if (btn == BTN_LONG) {
        if (haveStatus && stSleeping) cmdWake();
        else cmdSleep();
        blinkOnce();
      } else if (btn == BTN_QS) {
        if (haveStatus && stSleeping) Serial.println("QS ignored: camera is asleep");
        else { cmdQuickSwitch(); blinkOnce(); }
      }
      break;
  }
  delay(2);
}
