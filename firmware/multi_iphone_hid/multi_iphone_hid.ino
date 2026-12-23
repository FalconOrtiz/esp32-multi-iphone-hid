// SPDX-License-Identifier: MIT
//
// One ESP32, up to three iPhones: a BLE HID keyboard, pointer and consumer
// control driven over USB serial with one JSON object per line.
// Protocol: see README.md. Settings that matter: see build_opt.h.

#include <Arduino.h>
#include <ArduinoJson.h>
#include <NimBLEDevice.h>
#include <NimBLEHIDDevice.h>
#include <Preferences.h>
#if CONFIG_IDF_TARGET_ESP32
#include "esp_bt.h"
#endif
#include "report_map.h"

#if __has_include("ble_name.h")
#include "ble_name.h"
#endif
#ifndef HID_BLE_NAME
#define HID_BLE_NAME "BLE Keyboard"
#endif

String gBleName = HID_BLE_NAME;
static const char *kMfr = "ESP32 HID";
static const uint16_t kVid = 0xFFFF;
static const uint16_t kPid = 0x0002;
static const uint16_t kVersion = 0x0100;
static const char *kFirmware = "multi-iphone-hid/1.1.0";
static uint32_t lastAdvCheck = 0;
static uint8_t advFails = 0;
static uint16_t recoveries = 0;

static NimBLEServer *server;
static NimBLEHIDDevice *hid;
static NimBLECharacteristic *inKeyboard;
static NimBLECharacteristic *inMouse;
static NimBLECharacteristic *inConsumer;
static NimBLECharacteristic *outLeds;
// Every timed order becomes a job that loop() advances with millis(), so the
// phones run in parallel. A phone with a job in progress answers "peer busy".
enum PeerJobType : uint8_t {
  JOB_NONE = 0,
  JOB_KEY,
  JOB_TEXT,
  JOB_GLIDE,
  JOB_FLICK,
  JOB_CLICK,
  JOB_CONSUMER,
  JOB_EJECT
};

struct PeerJob {
  PeerJobType type = JOB_NONE;
  uint8_t phase = 0;
  uint64_t reqId = 0;
  uint8_t slot = 0;
  uint8_t usages[6] = {0};
  uint8_t usageCount = 0;
  bool keysMode = false;
  uint8_t mods = 0;
  uint8_t button = 0;
  uint16_t consumerUsage = 0;
  uint16_t holdMs = 40;
  String text;
  size_t idx = 0;
  uint8_t gapMs = 12;
  uint16_t typed = 0;
  String skipped;
  bool budgetHit = false;
  uint32_t startAt = 0;
  int dx = 0;
  int dy = 0;
  uint8_t step = 16;
  uint16_t stepsDone = 0;
  uint16_t totalSteps = 0;
  int ax = 0;
  int ay = 0;
  bool stalled = false;
  uint32_t stalledSince = 0;
  uint32_t nextAt = 0;
  bool okAcc = true;
};

struct LinkState {
  bool connected = false;
  bool encrypted = false;
  bool bonded = false;
  bool idResolved = false;
  bool subKeyboard = false;
  bool subMouse = false;
  bool subConsumer = false;
  uint16_t connHandle = BLE_HS_CONN_HANDLE_NONE;
  char idAddr[18] = {0};
  char otaAddr[18] = {0};
  uint8_t kbReport[8] = {0};
  uint8_t mouseButtons = 0;
  uint8_t leds = 0;
  uint32_t connectedAt = 0;
  uint32_t pressReleaseAt = 0;
  uint32_t connParamsAt = 0;
  bool connParamsSent = false;
  uint16_t connIntervalUnits = 0;
  uint16_t mtu = 23;
  uint32_t notifyOk = 0;
  uint32_t notifyFail = 0;
  int lastNotifyRc = 0;
  PeerJob job;
};

static constexpr uint8_t kMaxPeers = 3;
static LinkState peers[kMaxPeers];
static uint8_t activePeer = 0;
// NimBLE callbacks run on core 0 and loop() on core 1.
static portMUX_TYPE peersMux = portMUX_INITIALIZER_UNLOCKED;

// Should stay at 0. If it grows, build_opt.h was not applied and NimBLE is
// evicting bonds: the first iPhone drops when the next one pairs.
static volatile uint32_t storeOverflows = 0;

// Callbacks never touch Serial: their bytes would interleave with loop() replies.
static constexpr size_t kEvtQueueCap = 24;
static String evtQueue[kEvtQueueCap];
static volatile size_t evtQHead = 0;
static volatile size_t evtQTail = 0;
static portMUX_TYPE evtQMux = portMUX_INITIALIZER_UNLOCKED;

// Lock: once on, only phones that are already paired can stay connected.
static constexpr uint32_t kStrangerGraceMs = 8000;  // a known phone encrypts in 1-2 s
static Preferences prefs;
static volatile bool locked = false;
static volatile bool pairWindowOpen = false;
static uint32_t pairWindowUntil = 0;
static volatile uint32_t rejectedPairings = 0;
static uint32_t rejectedStrangers = 0;
static ble_store_read_fn *storeReadBase = nullptr;
static ble_hs_reset_fn *hostResetBase = nullptr;
static ble_hs_sync_fn *hostSyncBase = nullptr;
static volatile bool hostUp = false;  // false while NimBLE restores identities after a reset

static bool pairingAllowed() { return !locked || pairWindowOpen; }

// NimBLE scans the peer keys (address ANY) in two cases: at start, to restore
// identities, and on a pairing request, to see if there is room. An error in the
// second case rejects the request before any key is created and before an existing
// bond is replaced. A known phone reconnecting is looked up by its own address.
static int lockedStoreRead(int objType, const union ble_store_key *key, union ble_store_value *value) {
  static const ble_addr_t any = {0, {0}};
  if (objType == BLE_STORE_OBJ_TYPE_PEER_SEC && hostUp && !pairingAllowed() &&
      ble_addr_cmp(&key->sec.peer_addr, &any) == 0) {
    rejectedPairings++;
    return BLE_HS_EREJECT;
  }
  return storeReadBase(objType, key, value);
}
static void onHostReset(int reason) { hostUp = false; if (hostResetBase) hostResetBase(reason); }
static void onHostSync() { hostUp = true; if (hostSyncBase) hostSyncBase(); }

static bool enqueueEvent(const String &json) {
  bool ok = false;
  portENTER_CRITICAL(&evtQMux);
  size_t next = (evtQHead + 1) % kEvtQueueCap;
  if (next != evtQTail) { evtQueue[evtQHead] = json; evtQHead = next; ok = true; }
  portEXIT_CRITICAL(&evtQMux);
  return ok;
}
static bool dequeueEvent(String &out) {
  bool ok = false;
  portENTER_CRITICAL(&evtQMux);
  if (evtQTail != evtQHead) { out = evtQueue[evtQTail]; evtQueue[evtQTail] = ""; evtQTail = (evtQTail + 1) % kEvtQueueCap; ok = true; }
  portEXIT_CRITICAL(&evtQMux);
  return ok;
}

static void fmtAddrLower(const NimBLEAddress &addr, char out[18]) {
  String s(addr.toString().c_str());
  s.toLowerCase();
  strncpy(out, s.c_str(), 17);
  out[17] = 0;
}

static uint8_t countConnected() {
  uint8_t n = 0;
  for (uint8_t i = 0; i < kMaxPeers; i++) if (peers[i].connected) n++;
  return n;
}
static uint8_t firstConnectedIdx() {
  for (uint8_t i = 0; i < kMaxPeers; i++) if (peers[i].connected) return i;
  return 0;
}
static LinkState *peerByHandle(uint16_t h) {
  for (uint8_t i = 0; i < kMaxPeers; i++)
    if (peers[i].connected && peers[i].connHandle == h) return &peers[i];
  return nullptr;
}
static LinkState *peerByAddress(const String &a) {
  String key = a;
  key.trim();
  key.toLowerCase();
  for (uint8_t i = 0; i < kMaxPeers; i++) {
    if (!peers[i].connected) continue;
    if (key == peers[i].idAddr || key == peers[i].otaAddr) return &peers[i];
  }
  return nullptr;
}
static bool readyFor(uint8_t slot) {
  LinkState &p = peers[slot];
  return p.connected && (p.subKeyboard || p.subMouse);
}

static String line;

static void emit(JsonDocument &doc) {
  String out;
  serializeJson(doc, out);
  Serial.println(out);
}

static void eventFor(uint8_t slot, const char *name) {
  JsonDocument doc;
  doc["event"] = name;
  LinkState &p = peers[slot];
  doc["peer"] = p.idAddr[0] ? p.idAddr : p.otaAddr;
  doc["handle"] = p.connHandle;
  doc["connected"] = p.connected;
  doc["encrypted"] = p.encrypted;
  doc["bonded"] = p.bonded;
  doc["subscribed"] = p.subKeyboard || p.subMouse || p.subConsumer;
  String out;
  serializeJson(doc, out);
  enqueueEvent(out);
}

static bool startAdv() {
  NimBLEAdvertising *adv = NimBLEDevice::getAdvertising();
  if (!adv) return false;
  if (adv->isAdvertising()) return true;
  return adv->start();
}

// Fast while empty, slower with free slots, off when full so links get the airtime.
static void syncAdvertising() {
  NimBLEAdvertising *adv = NimBLEDevice::getAdvertising();
  if (!adv) return;
  uint8_t n = countConnected();
  if (n >= kMaxPeers) {
    if (adv->isAdvertising()) adv->stop();
    return;
  }
  if (n == 0) { adv->setMinInterval(0x20); adv->setMaxInterval(0x40); }
  else { adv->setMinInterval(0xA0); adv->setMaxInterval(0x140); }
  if (!adv->isAdvertising()) adv->start();
}

// A bonded iPhone can encrypt and restore its subscriptions BEFORE NimBLE delivers
// onConnect. Whichever event comes first creates the slot; the rest reuse it.
static LinkState *adoptPeer(NimBLEConnInfo &info) {
  uint16_t h = info.getConnHandle();
  if (LinkState *known = peerByHandle(h)) return known;
  uint8_t slot = kMaxPeers;
  for (uint8_t i = 0; i < kMaxPeers; i++) if (!peers[i].connected) { slot = i; break; }
  if (slot == kMaxPeers) return nullptr;
  char ota[18], id[18];
  fmtAddrLower(info.getAddress(), ota);
  fmtAddrLower(info.getIdAddress(), id);
  uint16_t itvl = info.getConnInterval();
  uint16_t mtu = info.getMTU();
  bool enc = info.isEncrypted(), bond = info.isBonded();
  uint32_t now = millis();
  portENTER_CRITICAL(&peersMux);
  peers[slot] = LinkState();
  peers[slot].connHandle = h;
  peers[slot].encrypted = enc;
  peers[slot].bonded = bond;
  strcpy(peers[slot].otaAddr, ota);
  strcpy(peers[slot].idAddr, id);
  peers[slot].idResolved = id[0] != 0;
  peers[slot].connectedAt = now;
  peers[slot].connParamsAt = now + 1500;
  peers[slot].connIntervalUnits = itvl;
  peers[slot].mtu = mtu;
  peers[slot].connected = true;
  portEXIT_CRITICAL(&peersMux);
  return &peers[slot];
}

class ServerCallbacks : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer *srv, NimBLEConnInfo &info) override {
    LinkState *p = adoptPeer(info);
    if (!p) { srv->disconnect(info.getConnHandle()); return; }
    uint8_t slot = (uint8_t)(p - peers);
    // Do not steal the target from a phone that is already in use.
    if (!readyFor(activePeer)) activePeer = slot;
    advFails = 0;
    eventFor(slot, "connected");
    syncAdvertising();
  }
  void onDisconnect(NimBLEServer *, NimBLEConnInfo &info, int reason) override {
    LinkState *p = peerByHandle(info.getConnHandle());
    uint8_t slot = p ? (uint8_t)(p - peers) : 0;
    char peerAddr[18] = {0};
    if (p) {
      strcpy(peerAddr, p->idAddr[0] ? p->idAddr : p->otaAddr);
      portENTER_CRITICAL(&peersMux);
      *p = LinkState();
      portEXIT_CRITICAL(&peersMux);
    }
    activePeer = countConnected() ? firstConnectedIdx() : 0;
    JsonDocument doc;
    doc["event"] = "disconnected";
    doc["reason"] = reason;
    if (peerAddr[0]) doc["peer"] = peerAddr;
    String out;
    serializeJson(doc, out);
    enqueueEvent(out);
    lastAdvCheck = millis();
    syncAdvertising();
  }
  void onAuthenticationComplete(NimBLEConnInfo &info) override {
    LinkState *p = adoptPeer(info);
    if (!p) return;
    uint8_t slot = (uint8_t)(p - peers);
    char id[18], ota[18];
    fmtAddrLower(info.getIdAddress(), id);
    fmtAddrLower(info.getAddress(), ota);
    uint16_t itvl = info.getConnInterval();
    uint16_t mtu = info.getMTU();
    bool enc = info.isEncrypted(), bond = info.isBonded();
    portENTER_CRITICAL(&peersMux);
    p->encrypted = enc;
    p->bonded = bond;
    strcpy(p->idAddr, id);
    strcpy(p->otaAddr, ota);
    p->idResolved = id[0] != 0;
    p->connIntervalUnits = itvl;
    p->mtu = mtu;
    portEXIT_CRITICAL(&peersMux);
    eventFor(slot, enc ? "authenticated" : "auth-failed");
    if (!pairingAllowed() && !(enc && bond)) server->disconnect(info.getConnHandle());
  }
  void onIdentity(NimBLEConnInfo &info) override {
    LinkState *p = adoptPeer(info);
    if (!p) return;
    uint8_t slot = (uint8_t)(p - peers);
    char id[18], ota[18];
    fmtAddrLower(info.getIdAddress(), id);
    fmtAddrLower(info.getAddress(), ota);
    portENTER_CRITICAL(&peersMux);
    strcpy(p->idAddr, id);
    strcpy(p->otaAddr, ota);
    p->idResolved = id[0] != 0;
    portEXIT_CRITICAL(&peersMux);
    eventFor(slot, "identity");
  }
  void onConnParamsUpdate(NimBLEConnInfo &info) override {
    LinkState *p = peerByHandle(info.getConnHandle());
    if (!p) return;
    portENTER_CRITICAL(&peersMux);
    p->connIntervalUnits = info.getConnInterval();
    portEXIT_CRITICAL(&peersMux);
  }
  void onMTUChange(uint16_t MTU, NimBLEConnInfo &info) override {
    LinkState *p = peerByHandle(info.getConnHandle());
    if (!p) return;
    portENTER_CRITICAL(&peersMux);
    p->mtu = MTU;
    portEXIT_CRITICAL(&peersMux);
  }
};

class ReportCallbacks : public NimBLECharacteristicCallbacks {
  void onSubscribe(NimBLECharacteristic *chr, NimBLEConnInfo &info, uint16_t subValue) override {
    bool on = subValue != 0;
    // Unsubscribe also fires on disconnect and must not create a ghost slot.
    LinkState *p = on ? adoptPeer(info) : peerByHandle(info.getConnHandle());
    if (!p) return;
    const char *chrName = chr == inKeyboard ? "keyboard" : chr == inMouse ? "mouse" :
                          chr == inConsumer ? "consumer" : "other";
    uint16_t rid = chr == inKeyboard ? RID_KEYBOARD : chr == inMouse ? RID_MOUSE :
                   chr == inConsumer ? RID_CONSUMER : 0;
    portENTER_CRITICAL(&peersMux);
    if (chr == inKeyboard) p->subKeyboard = on;
    else if (chr == inMouse) p->subMouse = on;
    else if (chr == inConsumer) p->subConsumer = on;
    portEXIT_CRITICAL(&peersMux);
    JsonDocument doc;
    doc["event"] = on ? "subscribed" : "unsubscribed";
    doc["peer"] = p->idAddr[0] ? p->idAddr : p->otaAddr;
    doc["handle"] = info.getConnHandle();
    doc["chr"] = chrName;
    doc["rid"] = rid;
    doc["subValue"] = subValue;
    String out;
    serializeJson(doc, out);
    enqueueEvent(out);
  }
};

class LedCallbacks : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic *chr, NimBLEConnInfo &info) override {
    NimBLEAttValue v = chr->getValue();
    LinkState *p = peerByHandle(info.getConnHandle());
    if (!p) return;
    if (v.size()) {
      portENTER_CRITICAL(&peersMux);
      p->leds = v[0];
      portEXIT_CRITICAL(&peersMux);
    }
    JsonDocument doc;
    doc["event"] = "leds";
    doc["peer"] = p->idAddr[0] ? p->idAddr : p->otaAddr;
    doc["value"] = p->leds;
    String out;
    serializeJson(doc, out);
    enqueueEvent(out);
  }
};

class DeviceCallbacks : public NimBLEDeviceCallbacks {
public:
  int onStoreStatus(struct ble_store_status_event *event, void *arg) override {
    if (event->event_code == BLE_STORE_EVENT_OVERFLOW) {
      storeOverflows++;
    }
    return NimBLEDeviceCallbacks::onStoreStatus(event, arg);
  }
};

// The phones share one BLE queue. Wait for room instead of dropping the report: a
// lost release leaves a key or a finger held down.
static constexpr uint32_t kNotifyWaitMs = 90;  // three 30 ms connection intervals
static bool sendHidNotify(uint8_t slot, NimBLECharacteristic *chr, const uint8_t *data, size_t len, bool requireSub, uint32_t waitMs = kNotifyWaitMs) {
  LinkState &p = peers[slot];
  if (!p.connected || p.connHandle == BLE_HS_CONN_HANDLE_NONE) return false;
  if (requireSub) {
    bool sub = (chr == inKeyboard) ? p.subKeyboard : (chr == inMouse) ? p.subMouse : p.subConsumer;
    if (!sub) { p.lastNotifyRc = -1; return false; }
  }
  bool ok = chr->notify(data, len, p.connHandle);
  for (uint32_t t0 = millis(); !ok && p.connected && millis() - t0 < waitMs;) {
    delay(3);
    ok = chr->notify(data, len, p.connHandle);
  }
  if (ok) { p.notifyOk++; p.lastNotifyRc = 0; }
  else { p.notifyFail++; p.lastNotifyRc = -2; }
  return ok;
}

static bool keyboardPress(uint8_t slot, uint8_t mods, const uint8_t *usages, size_t n) {
  LinkState &p = peers[slot];
  memset(p.kbReport, 0, sizeof(p.kbReport));
  p.kbReport[0] = mods;
  for (size_t i = 0; i < n && i < 6; i++) p.kbReport[2 + i] = usages[i];
  return sendHidNotify(slot, inKeyboard, p.kbReport, sizeof(p.kbReport), true);
}

static bool keyboardRelease(uint8_t slot) {
  LinkState &p = peers[slot];
  memset(p.kbReport, 0, sizeof(p.kbReport));
  return sendHidNotify(slot, inKeyboard, p.kbReport, sizeof(p.kbReport), true);
}

static bool mouseReport(uint8_t slot, int16_t dx, int16_t dy, int8_t wheel, uint32_t waitMs = kNotifyWaitMs) {
  LinkState &p = peers[slot];
  uint8_t r[6] = {p.mouseButtons, (uint8_t)(dx & 0xFF), (uint8_t)((dx >> 8) & 0xFF),
                  (uint8_t)(dy & 0xFF), (uint8_t)((dy >> 8) & 0xFF), (uint8_t)wheel};
  return sendHidNotify(slot, inMouse, r, sizeof(r), true, waitMs);
}

static bool consumerReport(uint8_t slot, uint16_t usage) {
  uint8_t r[2] = {(uint8_t)(usage & 0xFF), (uint8_t)(usage >> 8)};
  return sendHidNotify(slot, inConsumer, r, sizeof(r), true);
}

static bool asciiToUsage(char c, uint8_t &usage, uint8_t &mods) {
  mods = 0;
  if (c >= 'a' && c <= 'z') { usage = 0x04 + (c - 'a'); return true; }
  if (c >= 'A' && c <= 'Z') { usage = 0x04 + (c - 'A'); mods = 0x02; return true; }
  if (c >= '1' && c <= '9') { usage = 0x1E + (c - '1'); return true; }
  if (c == '0') { usage = 0x27; return true; }
  switch (c) {
    case '\n': usage = 0x28; return true;
    case '\t': usage = 0x2B; return true;
    case ' ': usage = 0x2C; return true;
    case '-': usage = 0x2D; return true;
    case '=': usage = 0x2E; return true;
    case '[': usage = 0x2F; return true;
    case ']': usage = 0x30; return true;
    case '\\': usage = 0x31; return true;
    case ';': usage = 0x33; return true;
    case '\'': usage = 0x34; return true;
    case '`': usage = 0x35; return true;
    case ',': usage = 0x36; return true;
    case '.': usage = 0x37; return true;
    case '/': usage = 0x38; return true;
    case '!': usage = 0x1E; mods = 2; return true;
    case '@': usage = 0x1F; mods = 2; return true;
    case '#': usage = 0x20; mods = 2; return true;
    case '$': usage = 0x21; mods = 2; return true;
    case '%': usage = 0x22; mods = 2; return true;
    case '^': usage = 0x23; mods = 2; return true;
    case '&': usage = 0x24; mods = 2; return true;
    case '*': usage = 0x25; mods = 2; return true;
    case '(': usage = 0x26; mods = 2; return true;
    case ')': usage = 0x27; mods = 2; return true;
    case '_': usage = 0x2D; mods = 2; return true;
    case '+': usage = 0x2E; mods = 2; return true;
    case '{': usage = 0x2F; mods = 2; return true;
    case '}': usage = 0x30; mods = 2; return true;
    case '|': usage = 0x31; mods = 2; return true;
    case ':': usage = 0x33; mods = 2; return true;
    case '"': usage = 0x34; mods = 2; return true;
    case '~': usage = 0x35; mods = 2; return true;
    case '<': usage = 0x36; mods = 2; return true;
    case '>': usage = 0x37; mods = 2; return true;
    case '?': usage = 0x38; mods = 2; return true;
  }
  return false;
}

static uint8_t nameToUsage(const String &n) {
  if (n == "tab") return 0x2B;
  if (n == "space") return 0x2C;
  if (n == "enter" || n == "return") return 0x28;
  if (n == "esc" || n == "escape") return 0x29;
  if (n == "backspace") return 0x2A;
  if (n == "delete") return 0x4C;
  if (n == "up") return 0x52;
  if (n == "down") return 0x51;
  if (n == "left") return 0x50;
  if (n == "right") return 0x4F;
  if (n == "home") return 0x4A;
  if (n == "end") return 0x4D;
  if (n == "pageup") return 0x4B;
  if (n == "pagedown") return 0x4E;
  return 0;
}

static void fillStatus(JsonDocument &doc) {
  doc["ok"] = true;
  doc["backend"] = "esp32-hogp";
#if CONFIG_IDF_TARGET_ESP32S3
  doc["chip"] = "esp32-s3";
#elif CONFIG_IDF_TARGET_ESP32C3
  doc["chip"] = "esp32-c3";
#else
  doc["chip"] = "esp32";
#endif
  doc["firmware"] = kFirmware;
  doc["name"] = gBleName.c_str();
  doc["advertising"] = NimBLEDevice::getAdvertising()->isAdvertising();
  LinkState &a = peers[activePeer];
  doc["connected"] = a.connected;
  doc["encrypted"] = a.encrypted;
  doc["bonded"] = a.bonded;
  doc["subscribed"] = a.subKeyboard || a.subMouse || a.subConsumer;
  doc["subscribedKeyboard"] = a.subKeyboard;
  doc["subscribedMouse"] = a.subMouse;
  doc["subscribedConsumer"] = a.subConsumer;
  doc["bonds"] = NimBLEDevice::getNumBonds();
  doc["leds"] = a.leds;
  doc["mac"] = NimBLEDevice::getAddress().toString().c_str();
  if (a.idAddr[0]) doc["peer"] = a.idAddr;
  else if (a.otaAddr[0]) doc["peer"] = a.otaAddr;
  doc["peerCount"] = countConnected();
  JsonArray peerArr = doc["peers"].to<JsonArray>();
  for (uint8_t i = 0; i < kMaxPeers; i++) {
    if (!peers[i].connected) continue;
    JsonObject pe = peerArr.add<JsonObject>();
    pe["peer"] = peers[i].idAddr[0] ? peers[i].idAddr : peers[i].otaAddr;
    pe["idAddr"] = peers[i].idAddr;
    pe["otaAddr"] = peers[i].otaAddr;
    pe["handle"] = peers[i].connHandle;
    pe["connected"] = peers[i].connected;
    pe["bonded"] = peers[i].bonded;
    pe["encrypted"] = peers[i].encrypted;
    pe["subscribed"] = peers[i].subKeyboard || peers[i].subMouse || peers[i].subConsumer;
    pe["subscribedKeyboard"] = peers[i].subKeyboard;
    pe["subscribedMouse"] = peers[i].subMouse;
    pe["subscribedConsumer"] = peers[i].subConsumer;
    pe["connIntervalMs"] = peers[i].connIntervalUnits * 1.25f;
    pe["mtu"] = peers[i].mtu;
    pe["notifyOk"] = peers[i].notifyOk;
    pe["notifyFail"] = peers[i].notifyFail;
    pe["lastNotifyRc"] = peers[i].lastNotifyRc;
    pe["active"] = (i == activePeer);
  }
  doc["locked"] = locked;
  doc["pairWindow"] = pairWindowOpen;
  doc["rejectedPairings"] = rejectedPairings;
  doc["rejectedStrangers"] = rejectedStrangers;
  doc["recoveries"] = recoveries;
  doc["advFails"] = advFails;
  doc["maxConns"] = CONFIG_BT_NIMBLE_MAX_CONNECTIONS;
  doc["maxBonds"] = CONFIG_BT_NIMBLE_MAX_BONDS;
  doc["maxCccds"] = CONFIG_BT_NIMBLE_MAX_CCCDS;
  doc["storeOverflows"] = storeOverflows;
  doc["freeHeap"] = ESP.getFreeHeap();
  doc["uptimeMs"] = millis();
}

static void fail(JsonDocument &reply, const char *msg) {
  reply["ok"] = false;
  reply["error"] = msg;
}

static void notReady(JsonDocument &reply) {
  LinkState &a = peers[activePeer];
  fail(reply, a.connected ? "connected but not subscribed yet — wait for iOS to finish pairing"
                          : "not connected — pair it from the iPhone Bluetooth settings");
  reply["connected"] = a.connected;
  reply["bonded"] = a.bonded;
}

static bool startJob(uint8_t slot, PeerJobType type, uint64_t reqId) {
  LinkState &p = peers[slot];
  if (p.job.type != JOB_NONE) return false;
  p.job = PeerJob();
  p.job.type = type;
  p.job.reqId = reqId;
  p.job.slot = slot;
  return true;
}

static void busy(JsonDocument &reply) {
  reply["ok"] = false;
  reply["error"] = "peer busy";
}

static constexpr uint32_t kGlideStallMs = 400;
static bool glideStep(uint8_t slot, PeerJob &j) {
  int i = (int)j.stepsDone + 1;
  int tx = (int)lroundf(((float)j.dx * (float)i) / (float)j.totalSteps);
  int ty = (int)lroundf(((float)j.dy * (float)i) / (float)j.totalSteps);
  int16_t sx = (int16_t)constrain(tx - j.ax, -32767, 32767);
  int16_t sy = (int16_t)constrain(ty - j.ay, -32767, 32767);
  // Queue full: repeat this step on the next turn, or the pointer would fall short.
  if ((sx != 0 || sy != 0) && !mouseReport(slot, sx, sy, 0, 0)) {
    if (!j.stalled) { j.stalled = true; j.stalledSince = millis(); }
    if (millis() - j.stalledSince < kGlideStallMs) return true;
    j.okAcc = false;
    return false;
  }
  j.stalled = false;
  j.ax = tx;
  j.ay = ty;
  j.stepsDone = (uint16_t)i;
  return j.stepsDone < j.totalSteps;
}

static void finishJob(PeerJob &j, bool ok, const char *error) {
  LinkState &p = peers[j.slot];
  JsonDocument doc;
  doc["ok"] = ok;
  if (error) doc["error"] = error;
  switch (j.type) {
    case JOB_KEY:
      if (j.keysMode) { doc["n"] = j.usageCount; }
      else { doc["usage"] = j.usages[0]; doc["mods"] = j.mods; }
      break;
    case JOB_TEXT:
      doc["n"] = j.typed;
      if (j.skipped.length()) {
        doc["skipped"] = j.skipped;
        doc["error"] = "non-ASCII chars skipped; map on host";
      }
      break;
    case JOB_GLIDE:
      doc["dx"] = j.dx; doc["dy"] = j.dy; doc["steps"] = (int)j.totalSteps; doc["buttons"] = p.mouseButtons;
      break;
    case JOB_FLICK:
      doc["steps"] = (int)j.totalSteps;
      break;
    case JOB_CLICK:
      doc["button"] = j.button;
      break;
    case JOB_CONSUMER:
      doc["usage"] = j.consumerUsage;
      break;
    default:
      break;
  }
  if (j.reqId != 0) doc["id"] = j.reqId;
  emit(doc);
  j.type = JOB_NONE;
  j.phase = 0;
}

static void advanceJobs() {
  uint32_t now = millis();
  for (uint8_t slot = 0; slot < kMaxPeers; slot++) {
    LinkState &p = peers[slot];
    PeerJob &j = p.job;
    if (j.type == JOB_NONE) continue;
    if (!p.connected) { j.type = JOB_NONE; j.phase = 0; continue; }
    if ((int32_t)(now - j.nextAt) < 0) continue;

    switch (j.type) {
      case JOB_KEY: {
        bool ok = keyboardRelease(slot);
        j.okAcc = j.okAcc && ok;
        finishJob(j, j.okAcc, j.okAcc ? nullptr : "notify failed");
        break;
      }
      case JOB_CLICK: {
        p.mouseButtons = 0;
        bool ok = mouseReport(slot, 0, 0, 0);
        j.okAcc = j.okAcc && ok;
        finishJob(j, j.okAcc, j.okAcc ? nullptr : "notify failed");
        break;
      }
      case JOB_CONSUMER:
      case JOB_EJECT: {
        bool ok = consumerReport(slot, 0);
        j.okAcc = j.okAcc && ok;
        finishJob(j, j.okAcc, j.okAcc ? nullptr : "notify failed");
        break;
      }
      case JOB_TEXT: {
        if (!j.budgetHit && (now - j.startAt) > 4000) j.budgetHit = true;
        if (j.budgetHit) { finishJob(j, false, "text budget exceeded"); break; }
        if (j.idx >= j.text.length()) {
          bool ok = (j.skipped.length() == 0);
          finishJob(j, ok, nullptr);
          break;
        }
        char c = j.text[j.idx];
        uint8_t usage, mods;
        if (!asciiToUsage(c, usage, mods)) {
          j.skipped += c;
          j.idx++;
          j.nextAt = now;
          break;
        }
        if (j.phase == 0) {
          bool ok = keyboardPress(slot, mods, &usage, 1);
          if (!ok) { finishJob(j, false, "notify failed"); break; }
          j.phase = 1;
          uint16_t holdPerChar = (j.holdMs > 40) ? 40 : j.holdMs;
          j.nextAt = now + holdPerChar;
        } else if (j.phase == 1) {
          if (!keyboardRelease(slot)) { finishJob(j, false, "notify failed"); break; }
          j.phase = 2;
          j.nextAt = now + j.gapMs;
        } else {
          j.idx++;
          j.typed++;
          j.phase = 0;
          j.nextAt = now;
        }
        break;
      }
      case JOB_GLIDE: {
        if (!glideStep(slot, j)) {
          finishJob(j, j.okAcc, j.okAcc ? nullptr : "notify failed");
        } else {
          j.nextAt = now + j.gapMs;
        }
        break;
      }
      case JOB_FLICK: {
        if (j.phase == 1) {
          j.phase = 2;
          j.nextAt = now;
        }
        if (j.phase == 2) {
          if (!glideStep(slot, j)) {
            j.phase = 3;
            j.nextAt = now;
          } else {
            j.nextAt = now + j.gapMs;
          }
        }
        if (j.phase == 3) {
          p.mouseButtons = 0;
          p.pressReleaseAt = 0;
          bool ok = mouseReport(slot, 0, 0, 0);
          j.okAcc = j.okAcc && ok;
          finishJob(j, j.okAcc, j.okAcc ? nullptr : "notify failed");
        }
        break;
      }
      default:
        j.type = JOB_NONE;
        break;
    }
  }
}

static void handle(const String &raw) {
  JsonDocument req;
  JsonDocument reply;
  DeserializationError err = deserializeJson(req, raw);
  if (err) {
    if (raw == "status") { fillStatus(reply); emit(reply); return; }
    fail(reply, "bad json");
    reply["detail"] = err.c_str();
    emit(reply);
    return;
  }
  if (!req["id"].isNull()) reply["id"] = req["id"];
  const uint64_t replyId = req["id"].isNull() ? 0 : req["id"].as<uint64_t>();
  String op = req["op"] | "";
  if (op.length() == 0 && !req["name"].isNull()) op = "name";
  if (op.length() == 0 && !req["text"].isNull()) op = "text";
  if (op.length() == 0 && !req["usage"].isNull()) op = "key";

  // Before the peer lookup: "forget" also works on phones that are not connected.
  if (op == "lock" || op == "pair_window" || op == "forget") {
    if (op == "lock") {
      locked = req["enabled"] | true;
      pairWindowOpen = false;
      prefs.begin("hid", false);
      prefs.putBool("locked", locked);
      prefs.end();
    } else if (op == "pair_window") {
      uint32_t secs = req["seconds"] | 120;
      if (secs > 300) secs = 300;
      pairWindowUntil = millis() + secs * 1000;
      pairWindowOpen = secs > 0;
      reply["seconds"] = secs;
    } else {
      String target = req["peer"] | "";
      target.trim();
      target.toLowerCase();
      bool found = false;
      for (int i = NimBLEDevice::getNumBonds() - 1; i >= 0; i--) {
        NimBLEAddress addr = NimBLEDevice::getBondedAddress(i);
        char text[18];
        fmtAddrLower(addr, text);
        if (target == text) found = NimBLEDevice::deleteBond(addr);
      }
      if (!found) { fail(reply, "bond not found"); emit(reply); return; }
    }
    fillStatus(reply);
    emit(reply);
    return;
  }
  if (locked && (op == "unpair" || op == "allow")) {
    fail(reply, "locked: send {\"op\":\"lock\",\"enabled\":false} first");
    emit(reply);
    return;
  }

  String peerArg = req["peer"] | "";
  peerArg.trim();
  if (peerArg.length()) {
    LinkState *p = peerByAddress(peerArg);
    if (!p) { fail(reply, "peer not connected"); reply["peer"] = peerArg; emit(reply); return; }
    activePeer = (uint8_t)(p - peers);
  }
  if (op == "select") {
    LinkState &a = peers[activePeer];
    if (peerArg.length()) { reply["selected"] = peerArg; }
    else { reply["selected"] = a.idAddr[0] ? a.idAddr : a.otaAddr; }
    reply["activePeer"] = activePeer;
    fillStatus(reply);
    emit(reply);
    return;
  }

  if (op == "status" || op == "ping") { fillStatus(reply); emit(reply); return; }
  if (op == "unpair") {
    for (uint8_t i = 0; i < kMaxPeers; i++) {
      if (peers[i].connected) server->disconnect(peers[i].connHandle);
    }
    bool ok = NimBLEDevice::deleteAllBonds();
    reply["ok"] = ok;
    reply["bonds"] = NimBLEDevice::getNumBonds();
    reply["next"] = "Forget the keyboard on each iPhone too, then pair again";
    emit(reply);
    return;
  }
  if (op == "reboot") { reply["ok"] = true; emit(reply); delay(50); ESP.restart(); return; }
  if (op == "advertise") {
    if (countConnected() == 0) startAdv();
    syncAdvertising();
    fillStatus(reply);
    emit(reply);
    return;
  }
  if (op == "disconnect") {
    LinkState &a = peers[activePeer];
    if (a.connected) server->disconnect(a.connHandle);
    syncAdvertising();
    fillStatus(reply);
    emit(reply);
    return;
  }
  if (op == "allow") {
    String peer = req["peer"] | "";
    peer.trim();
    if (peer.length() == 0) {
      NimBLEDevice::getAdvertising()->setScanFilter(false, false);
      reply["ok"] = true;
      reply["allow"] = "any";
    } else {
      NimBLEAddress addr(peer.c_str(), BLE_ADDR_PUBLIC);
      NimBLEDevice::whiteListAdd(addr);
      NimBLEDevice::getAdvertising()->setScanFilter(true, true);
      reply["ok"] = true;
      reply["allow"] = peer;
    }
    emit(reply);
    return;
  }
  if (!readyFor(activePeer)) { notReady(reply); emit(reply); return; }

  const uint8_t tgt = activePeer;

  int hold = req["holdMs"] | 40;
  if (hold < 8) hold = 8;
  if (hold > 2000) hold = 2000;

  if (op == "key" || op == "name") {
    uint8_t usage = req["usage"] | 0;
    uint8_t mods = req["mods"] | 0;
    if (op == "name") {
      String n = req["name"] | "";
      n.toLowerCase();
      usage = nameToUsage(n);
      if (!usage) { fail(reply, "unknown name"); emit(reply); return; }
    }
    if (!startJob(tgt, JOB_KEY, replyId)) { busy(reply); emit(reply); return; }
    PeerJob &j = peers[tgt].job;
    j.usages[0] = usage;
    j.usageCount = usage ? 1 : 0;
    j.keysMode = false;
    j.mods = mods;
    j.holdMs = (uint16_t)hold;
    bool ok = keyboardPress(tgt, mods, j.usages, j.usageCount);
    j.okAcc = ok;
    j.nextAt = millis() + hold;
    return;
  }
  if (op == "keys") {
    uint8_t usages[6] = {0};
    size_t n = 0;
    for (JsonVariant v : req["usages"].as<JsonArray>()) { if (n < 6) usages[n++] = v.as<uint8_t>(); }
    uint8_t mods = req["mods"] | 0;
    if (!startJob(tgt, JOB_KEY, replyId)) { busy(reply); emit(reply); return; }
    PeerJob &j = peers[tgt].job;
    for (size_t i = 0; i < n && i < 6; i++) j.usages[i] = usages[i];
    j.usageCount = (uint8_t)n;
    j.keysMode = true;
    j.mods = mods;
    j.holdMs = (uint16_t)hold;
    bool ok = keyboardPress(tgt, mods, j.usages, j.usageCount);
    j.okAcc = ok;
    j.nextAt = millis() + hold;
    return;
  }
  if (op == "press") {
    uint8_t usage = req["usage"] | 0;
    uint8_t mods = req["mods"] | 0;
    bool ok = keyboardPress(tgt, mods, &usage, usage ? 1 : 0);
    reply["ok"] = ok;
    if (!ok) reply["error"] = "notify failed";
    emit(reply);
    return;
  }
  if (op == "release") { bool ok = keyboardRelease(tgt); reply["ok"] = ok; if (!ok) reply["error"] = "notify failed"; emit(reply); return; }
  if (op == "text") {
    String text = req["text"] | "";
    int gap = req["gapMs"] | 12;
    if (!startJob(tgt, JOB_TEXT, replyId)) { busy(reply); emit(reply); return; }
    PeerJob &j = peers[tgt].job;
    j.text = text;
    j.gapMs = (uint8_t)constrain(gap, 0, 250);
    j.holdMs = (uint16_t)hold;
    j.startAt = millis();
    j.nextAt = millis();
    return;
  }
  if (op == "reset") {
    peers[tgt].pressReleaseAt = 0;
    peers[tgt].mouseButtons = 0;
    keyboardRelease(tgt);
    mouseReport(tgt, 0, 0, 0);
    consumerReport(tgt, 0);
    reply["ok"] = true;
    emit(reply);
    return;
  }
  if (op == "eject") {
    if (!startJob(tgt, JOB_EJECT, replyId)) { busy(reply); emit(reply); return; }
    PeerJob &j = peers[tgt].job;
    bool ok = consumerReport(tgt, 0x00B8);
    j.okAcc = ok;
    j.nextAt = millis() + 40;
    return;
  }
  if (op == "press_for") {
    int button = req["button"] | 1;
    uint32_t ms = (uint32_t)constrain(req["ms"] | 1000, 1, 60000);
    peers[tgt].mouseButtons = (uint8_t)(button & 0x07);
    bool ok = mouseReport(tgt, 0, 0, 0);
    peers[tgt].pressReleaseAt = millis() + ms;
    reply["ok"] = ok;
    if (!ok) reply["error"] = "notify failed";
    reply["ms"] = ms;
    emit(reply);
    return;
  }
  if (op == "flick") {
    int dx = constrain(req["dx"] | 0, -32767, 32767);
    int dy = constrain(req["dy"] | 0, -32767, 32767);
    int step = constrain(req["step"] | 16, 4, 24);
    int gapMs = constrain(req["delayMs"] | 8, 4, 25);
    if (!startJob(tgt, JOB_FLICK, replyId)) { busy(reply); emit(reply); return; }
    PeerJob &j = peers[tgt].job;
    j.dx = dx; j.dy = dy; j.step = (uint8_t)step; j.gapMs = (uint8_t)gapMs;
    float dist = sqrtf((float)dx * (float)dx + (float)dy * (float)dy);
    int n = (int)ceilf(dist / (float)step);
    if (n < 1) n = 1;
    j.totalSteps = (uint16_t)n;
    j.stepsDone = 0;
    j.ax = 0; j.ay = 0;
    peers[tgt].mouseButtons = 1;
    bool ok = mouseReport(tgt, 0, 0, 0);
    j.okAcc = ok;
    j.phase = 1;
    j.nextAt = millis() + 10;
    return;
  }
  if (op == "mouse") {
    int dx = req["dx"] | 0;
    int dy = req["dy"] | 0;
    int wheel = req["wheel"] | 0;
    if (!req["buttons"].isNull()) peers[tgt].mouseButtons = (uint8_t)(req["buttons"].as<int>() & 0x07);
    dx = constrain(dx, -32767, 32767);
    dy = constrain(dy, -32767, 32767);
    wheel = constrain(wheel, -127, 127);
    bool ok = mouseReport(tgt, (int16_t)dx, (int16_t)dy, (int8_t)wheel);
    reply["ok"] = ok;
    if (!ok) reply["error"] = "notify failed";
    reply["dx"] = dx;
    reply["dy"] = dy;
    reply["wheel"] = wheel;
    reply["buttons"] = peers[tgt].mouseButtons;
    emit(reply);
    return;
  }
  if (op == "glide") {
    int dx = constrain(req["dx"] | 0, -32767, 32767);
    int dy = constrain(req["dy"] | 0, -32767, 32767);
    int step = constrain(req["step"] | 16, 4, 24);
    int gapMs = constrain(req["delayMs"] | 9, 4, 25);
    if (!req["buttons"].isNull()) peers[tgt].mouseButtons = (uint8_t)(req["buttons"].as<int>() & 0x07);
    if (!startJob(tgt, JOB_GLIDE, replyId)) { busy(reply); emit(reply); return; }
    PeerJob &j = peers[tgt].job;
    j.dx = dx; j.dy = dy; j.step = (uint8_t)step; j.gapMs = (uint8_t)gapMs;
    float dist = sqrtf((float)dx * (float)dx + (float)dy * (float)dy);
    int n = (int)ceilf(dist / (float)step);
    if (n < 1) n = 1;
    j.totalSteps = (uint16_t)n;
    j.stepsDone = 0;
    j.ax = 0; j.ay = 0;
    j.phase = 1;
    j.nextAt = millis();
    return;
  }
  if (op == "click") {
    int button = req["button"] | 1;
    if (!startJob(tgt, JOB_CLICK, replyId)) { busy(reply); emit(reply); return; }
    PeerJob &j = peers[tgt].job;
    j.button = (uint8_t)button;
    j.holdMs = (uint16_t)(hold < 60 ? 60 : hold);
    peers[tgt].mouseButtons = (uint8_t)(button & 0x07);
    bool ok = mouseReport(tgt, 0, 0, 0);
    j.okAcc = ok;
    j.nextAt = millis() + j.holdMs;
    return;
  }
  if (op == "down") {
    int button = req["button"] | 1;
    peers[tgt].mouseButtons = (uint8_t)(button & 0x07);
    bool ok = mouseReport(tgt, 0, 0, 0);
    reply["ok"] = ok;
    if (!ok) reply["error"] = "notify failed";
    emit(reply);
    return;
  }
  if (op == "up") { peers[tgt].mouseButtons = 0; bool ok = mouseReport(tgt, 0, 0, 0); reply["ok"] = ok; if (!ok) reply["error"] = "notify failed"; emit(reply); return; }
  if (op == "consumer") {
    uint16_t usage = req["usage"] | 0;
    if (!startJob(tgt, JOB_CONSUMER, replyId)) { busy(reply); emit(reply); return; }
    PeerJob &j = peers[tgt].job;
    j.consumerUsage = usage;
    j.holdMs = (uint16_t)hold;
    bool ok = consumerReport(tgt, usage);
    j.okAcc = ok;
    j.nextAt = millis() + hold;
    return;
  }
  fail(reply, "unknown op");
  emit(reply);
}

void setup() {
  Serial.setRxBufferSize(2048);
  Serial.begin(115200);
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
  Serial.setTxTimeoutMs(0);
#endif
#if defined(ESP32)
  enableLoopWDT();
#endif
  delay(400);
#if CONFIG_IDF_TARGET_ESP32
  esp_bt_controller_mem_release(ESP_BT_MODE_CLASSIC_BT);
#endif

  // Must come before init() to catch store events from boot.
  NimBLEDevice::setDeviceCallbacks(new DeviceCallbacks());

  NimBLEDevice::init(gBleName.c_str());
  NimBLEDevice::setPower(ESP_PWR_LVL_P9);
  // No display or buttons, so pairing is "Just Works".
  NimBLEDevice::setSecurityAuth(true, false, true);
  NimBLEDevice::setSecurityIOCap(BLE_HS_IO_NO_INPUT_OUTPUT);

  prefs.begin("hid", true);
  locked = prefs.getBool("locked", false);
  prefs.end();
  storeReadBase = ble_hs_cfg.store_read_cb;
  hostResetBase = ble_hs_cfg.reset_cb;
  hostSyncBase = ble_hs_cfg.sync_cb;
  hostUp = true;  // init() returns once the host is synced
  ble_hs_cfg.reset_cb = onHostReset;
  ble_hs_cfg.sync_cb = onHostSync;
  ble_hs_cfg.store_read_cb = lockedStoreRead;

  server = NimBLEDevice::createServer();
  server->setCallbacks(new ServerCallbacks(), false);
  server->advertiseOnDisconnect(true);

  hid = new NimBLEHIDDevice(server);
  inKeyboard = hid->getInputReport(RID_KEYBOARD);
  outLeds = hid->getOutputReport(RID_KEYBOARD);
  inMouse = hid->getInputReport(RID_MOUSE);
  inConsumer = hid->getInputReport(RID_CONSUMER);
  static ReportCallbacks reportCb;
  static LedCallbacks ledCb;
  inKeyboard->setCallbacks(&reportCb);
  inMouse->setCallbacks(&reportCb);
  inConsumer->setCallbacks(&reportCb);
  outLeds->setCallbacks(&ledCb);

  hid->setManufacturer(kMfr);
  hid->setPnp(0x02, kVid, kPid, kVersion);
  hid->setHidInfo(0x00, 0x01);
  hid->setReportMap((uint8_t *)HID_REPORT_MAP, sizeof(HID_REPORT_MAP));
  hid->startServices();
  hid->setBatteryLevel(100);

  NimBLEAdvertising *adv = NimBLEDevice::getAdvertising();
  // iOS Settings reads the name from the advertising packet, not the scan response.
  adv->enableScanResponse(false);
  adv->setAppearance(0x03C1);
  adv->addServiceUUID(hid->getHidService()->getUUID());
  {
    String bleAddr = String(NimBLEDevice::getAddress().toString().c_str());
    String tail = bleAddr.substring(9);
    tail.replace(":", "");
    gBleName = String(HID_BLE_NAME) + "-" + tail;
  }
  adv->setName(gBleName.c_str());
  adv->setMinInterval(0x20);
  adv->setMaxInterval(0x40);
  adv->start();

  JsonDocument boot;
  boot["event"] = "boot";
  fillStatus(boot);
  emit(boot);
}

void loop() {
#if defined(ESP32)
  feedLoopWDT();
#endif
  advanceJobs();
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n') {
      line.trim();
      if (line.length()) {
        handle(line);
      }
      line = "";
    } else if (c != '\r') {
      line += c;
      if (line.length() > 1024) line = "";
    }
  }
  String evt;
  while (dequeueEvent(evt)) {
    Serial.println(evt);
  }
  if (pairWindowOpen && (int32_t)(millis() - pairWindowUntil) >= 0) pairWindowOpen = false;
  for (uint8_t i = 0; i < kMaxPeers; i++) {
    if (!peers[i].connected) continue;
    if (peers[i].pressReleaseAt != 0 && (int32_t)(millis() - peers[i].pressReleaseAt) >= 0) {
      peers[i].pressReleaseAt = 0;
      peers[i].mouseButtons = 0;
      mouseReport(i, 0, 0, 0);
    }
    if (!pairingAllowed() && !(peers[i].encrypted && peers[i].bonded) &&
        (millis() - peers[i].connectedAt) > kStrangerGraceMs) {
      rejectedStrangers++;
      peers[i].connectedAt = millis();
      eventFor(i, "stranger-rejected");
      server->disconnect(peers[i].connHandle);
      continue;
    }
    if (!readyFor(i) && peers[i].connectedAt && (millis() - peers[i].connectedAt) > 15000) {
      recoveries++;
      peers[i].connectedAt = millis();
      eventFor(i, "recover-unstick");
      server->disconnect(peers[i].connHandle);
    }
    if (!peers[i].connParamsSent && (int32_t)(millis() - peers[i].connParamsAt) >= 0) {
      peers[i].connParamsSent = true;
      server->updateConnParams(peers[i].connHandle, 12, 24, 0, 400);
    }
  }
  if ((millis() - lastAdvCheck) > 2000) {
    lastAdvCheck = millis();
    syncAdvertising();
    if (countConnected() == 0 && !NimBLEDevice::getAdvertising()->isAdvertising()) {
      advFails++;
      if (advFails >= 8) {
        recoveries++;
        eventFor(activePeer, "recover-restart");
        delay(50);
        ESP.restart();
      }
    } else {
      advFails = 0;
    }
  }
  delay(1);
}
