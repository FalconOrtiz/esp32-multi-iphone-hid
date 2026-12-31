// Falcon HID digitizer PoC - ESP32-C3 (also ESP32 / ESP32-S3) BLE HOGP:
// absolute touch screen (five-finger map, one finger driven) + keyboard + consumer keys.
// The multi-peer NimBLE core (event queue, lock, store limits, conn params) comes from v3.5.0.
//
// iPhone: Settings > Accessibility > Zoom ON, kept at 1x. Pair from Settings > Bluetooth
// after opening a pairing window. Coordinates are in the portrait frame of the panel.
//
// USB serial 115200, one JSON object per line. "id" is echoed; "peer" picks the phone.
// Lines with "event" are unsolicited.
//   {"op":"status"}
//   {"op":"pair_window","seconds":120}   admits ONE new phone (max 300, 0 closes)
//   {"op":"lock"} / {"op":"unlock"}      every boot starts locked
//   {"op":"forget","peer":"aa:bb:cc:dd:ee:ff"}
//   {"op":"touch_tap","x":0.5,"y":0.5,"holdMs":45}
//   {"op":"touch_swipe","x1":0.5,"y1":0.8,"x2":0.5,"y2":0.2,"ms":260,"steps":18}
//   {"op":"touch_down","x":0.5,"y":0.5} / {"op":"touch_move","x":..,"y":..} / {"op":"touch_up"}
//   {"op":"text","text":"Hello"}         US ASCII, 15 ms hold + 15 ms gap
//   {"op":"key","usage":4,"mods":2}      usage may be a name: "enter", "h", "cmd+h", "home"
//   {"op":"key","usage":"home"}          Cmd+H; "via":"consumer" = 0x0223, "via":"menu" = 0x0040
//   {"op":"consumer","usage":233}        or a name: "home", "menu", "vol_up", "vol_down", ...
//   {"op":"reset"}                       aborts jobs and releases everything (all phones without "peer")
//
// Coordinates: 0.0..1.0 normalized. If any coordinate of the command is > 1.0, all of them
// are raw 0..10000. Values outside the range are clamped.
// Release, always in two steps: Tip=0, Count=1 at the last (x, y), then 12 ms later an
// all-zero frame (Count=0). Skipping the first step makes iOS jump toward (0, 0).

#include <Arduino.h>
#include <ArduinoJson.h>
#include <NimBLEDevice.h>
#include <NimBLEHIDDevice.h>
#include <Preferences.h>
#include <math.h>
#if CONFIG_IDF_TARGET_ESP32
#include "esp_bt.h"
#endif

#include "report_map.h"

#if __has_include("ble_name.h")
#include "ble_name.h"
#endif
#ifndef FARM_BLE_NAME
#define FARM_BLE_NAME "FarmTouch"
#endif
// 0 keeps the factory public address.
#ifndef FARM_OWN_ADDR
#define FARM_OWN_ADDR 1
#endif

// --- NimBLE limits (build_opt.h) ---
static_assert(MYNEWT_VAL(BLE_STORE_MAX_BONDS) >= 6, "build_opt.h not applied: need 6 bonds (rebuild with --clean)");
static_assert(MYNEWT_VAL(BLE_STORE_MAX_CCCDS) >= 48, "build_opt.h not applied: need 48 CCCDs (rebuild with --clean)");
static_assert(MYNEWT_VAL(BLE_MAX_CONNECTIONS) >= 3, "need 3 BLE connections");
#ifndef FARM_MSYS_1_BLOCK_COUNT
#error "build_opt.h not applied: FARM_MSYS_1_BLOCK_COUNT missing"
#endif
static_assert(FARM_MSYS_1_BLOCK_COUNT >= 48, "need 48 msys_1 blocks");
static_assert(MYNEWT_VAL(MSYS_1_BLOCK_COUNT) > 0, "msys_1 pool disabled");
static_assert(sizeof(FARM_BLE_NAME) - 1 <= 11, "FARM_BLE_NAME: 11 characters at most");

static String gBleName = FARM_BLE_NAME;
static const char *kMfr = "IRE Falcon";
static const uint16_t kVid = 0xFFFF;
static const uint16_t kPid = 0x000D;  // v3.5.0 uses 0x0002
static const uint16_t kVersion = 0x0010;
static const char *kFirmware = "falcon-hid-digitizer/0.1.0";

// --- Lock: only already paired phones ---
static constexpr uint32_t kStrangerGraceMs = 8000;  // a known phone encrypts within 1-2 s
static volatile bool locked = true;
static volatile bool pairWindowOpen = false;
static uint32_t pairWindowUntil = 0;
static volatile uint32_t rejectedPairings = 0;
static uint32_t rejectedStrangers = 0;
static ble_store_read_fn *storeReadBase = nullptr;
static ble_store_write_fn *storeWriteBase = nullptr;
static ble_hs_reset_fn *hostResetBase = nullptr;
static ble_hs_sync_fn *hostSyncBase = nullptr;
static volatile bool hostUp = false;  // false while NimBLE restores identities after a reset
static uint32_t lastAdvCheck = 0;
static uint8_t advFails = 0;
static uint16_t recoveries = 0;
static uint8_t staleBonds = 0;
static uint8_t ownAddr[6];
static bool ownAddrSet = false;

static NimBLEServer *server;
static NimBLEHIDDevice *hid;
static NimBLECharacteristic *inTouch;
static NimBLECharacteristic *inKeyboard;
static NimBLECharacteristic *outLeds;
static NimBLECharacteristic *inConsumer;
static volatile uint32_t mapReads = 0;

// --- Per-peer non-blocking jobs ---
enum PeerJobType : uint8_t { JOB_NONE = 0, JOB_TAP, JOB_SWIPE, JOB_KEY, JOB_CONSUMER, JOB_TEXT };
enum JobPhase : uint8_t { PH_PRESS = 0, PH_HOLD, PH_MOVE, PH_RELEASE };

struct PeerJob {
  PeerJobType type = JOB_NONE;
  uint8_t phase = PH_PRESS;
  String reqId;
  uint8_t slot = 0;
  uint32_t gen = 0;  // slot generation at start: another phone in the slot never inherits it
  uint32_t nextAt = 0;
  uint32_t startAt = 0;
  bool stalled = false;
  uint32_t stalledSince = 0;
  bool okAcc = true;
  uint16_t holdMs = 0;
  // touch
  uint16_t x1 = 0, y1 = 0, x2 = 0, y2 = 0;
  uint16_t ms = 0;
  uint16_t steps = 0;
  uint16_t stepsDone = 0;
  bool touched = false;
  // key / consumer
  uint8_t usage = 0;
  uint8_t mods = 0;
  uint16_t consumerUsage = 0;
  // text
  String text;
  String skipped;
  size_t idx = 0;
  uint8_t gapMs = 15;
  uint16_t typed = 0;
};

// pending_release bits: channels that still owe a "release" report.
enum : uint8_t { REL_TOUCH = 1, REL_KEYBOARD = 2, REL_CONSUMER = 4 };
enum ConnParamsState : uint8_t { CP_IDLE = 0, CP_WAITING = 1, CP_DONE = 2 };
enum MtuState : uint8_t { MTU_IDLE = 0, MTU_PENDING, MTU_SENT, MTU_DONE };
// TS_LIFT owes the Count=1 lift frame, TS_CLEAR owes the empty Count=0 frame.
enum TouchState : uint8_t { TS_UP = 0, TS_DOWN, TS_LIFT, TS_CLEAR };

struct LinkState {
  uint32_t generation = 0;  // bumped on every slot claim and clear; survives the clear
  uint32_t epoch = 0;       // live BLE link in this slot (see liveLinks)
  bool connected = false;
  bool encrypted = false;
  bool bonded = false;
  bool subTouch = false;
  bool subKeyboard = false;
  bool subConsumer = false;
  uint16_t connHandle = BLE_HS_CONN_HANDLE_NONE;
  char idAddr[18] = {0};   // permanent identity (resolved via IRK)
  char otaAddr[18] = {0};  // current over-the-air address (rotating RPA)
  uint8_t touch = TS_UP;
  uint16_t touchX = 0;
  uint16_t touchY = 0;
  bool touchLifted = false;  // the Count=1 lift frame is out
  uint32_t touchNextAt = 0;
  uint8_t pending_release = 0;  // loop() retries until every bit is out
  uint32_t releaseRetryAt = 0;
  uint8_t leds = 0;
  uint32_t connectedAt = 0;
  uint32_t connParamsAt = 0;
  uint8_t connParamsState = CP_IDLE;
  uint8_t connParamsTries = 0;
  uint16_t connIntervalUnits = 0;  // 1.25 ms units
  uint16_t connLatency = 0;
  uint16_t connTimeoutUnits = 0;   // 10 ms units
  uint16_t mtu = 23;
  uint32_t mtuAt = 0;
  uint8_t mtuState = MTU_IDLE;
  uint8_t mtuTries = 0;
  uint32_t notifyOk = 0;
  uint32_t notifyFail = 0;
  uint32_t txDrops = 0;  // input reports given up on
  uint8_t connParamsBusy = 0;
  uint8_t osProfile = 0;  // OsProfile in effect, 0 until resolved
  uint8_t osProbe = 0;
  bool osPinned = false;
  PeerJob job;
};

// loop() is the ONLY owner of peers[]. NimBLE callbacks only enqueue POD events.
static constexpr uint8_t kMaxPeers = 3;
static LinkState peers[kMaxPeers];
static uint8_t activePeer = 0;

#ifndef FARM_EXPECTED_PEERS
#define FARM_EXPECTED_PEERS 2
#endif
static_assert(FARM_EXPECTED_PEERS >= 1 && FARM_EXPECTED_PEERS <= kMaxPeers, "FARM_EXPECTED_PEERS: 1..3");
static uint8_t expected_peers = FARM_EXPECTED_PEERS;

static volatile uint32_t storeOverflows = 0;

enum BleEvtType : uint8_t {
  EVT_CONNECT, EVT_DISCONNECT, EVT_AUTH, EVT_IDENTITY, EVT_CONN_PARAMS, EVT_MTU,
  EVT_SUBSCRIBE, EVT_LEDS, EVT_PAIRED, EVT_OS_PROBE
};
enum ChrId : uint8_t { CHR_OTHER, CHR_TOUCH, CHR_KEYBOARD, CHR_CONSUMER };

// --- BLE events: NimBLE host task -> loop() ---
struct BleEvt {
  uint8_t type;
  uint8_t chr;
  bool encrypted;
  bool bonded;
  uint16_t handle;
  uint16_t interval;
  uint16_t latency;
  uint16_t timeout;
  uint16_t mtu;
  uint16_t value;
  int32_t reason;
  uint32_t epoch;
  uint32_t at;
  ble_addr_t id;
  ble_addr_t ota;
};
static constexpr UBaseType_t kBleEvtCap = 64;
static constexpr UBaseType_t kBleEvtReserve = 16;
static QueueHandle_t bleEvtQueue = nullptr;
static volatile uint32_t bleEvtDropped = 0;
static volatile bool bleEvtLost = false;

// NimBLE reuses handles: the epoch keeps loop() off the next phone before the drop is seen.
struct LiveLink { uint16_t handle; uint32_t epoch; };
static constexpr uint8_t kLiveLinks = MYNEWT_VAL(BLE_MAX_CONNECTIONS) + 1;
static LiveLink liveLinks[kLiveLinks];
static uint32_t liveEpochSeq = 0;
static portMUX_TYPE liveMux = portMUX_INITIALIZER_UNLOCKED;

static uint32_t liveEpoch(uint16_t h, bool create) {
  uint32_t e = 0;
  portENTER_CRITICAL(&liveMux);
  for (uint8_t i = 0; i < kLiveLinks && !e; i++)
    if (liveLinks[i].epoch && liveLinks[i].handle == h) e = liveLinks[i].epoch;
  if (!e && create) {
    for (uint8_t i = 0; i < kLiveLinks && !e; i++) {
      if (liveLinks[i].epoch) continue;
      if (++liveEpochSeq == 0) liveEpochSeq = 1;
      e = liveEpochSeq;
      liveLinks[i].handle = h;
      liveLinks[i].epoch = e;
    }
  }
  portEXIT_CRITICAL(&liveMux);
  return e;
}
static uint32_t liveDrop(uint16_t h) {
  uint32_t e = 0;
  portENTER_CRITICAL(&liveMux);
  for (uint8_t i = 0; i < kLiveLinks; i++) {
    if (liveLinks[i].epoch && liveLinks[i].handle == h) { e = liveLinks[i].epoch; liveLinks[i].epoch = 0; }
  }
  portEXIT_CRITICAL(&liveMux);
  return e;
}
static bool linkAlive(uint16_t h, uint32_t epoch) { return epoch != 0 && liveEpoch(h, false) == epoch; }

static bool pairingAllowed() { return !locked || pairWindowOpen; }

// NimBLE scans peer keys (address ANY) when a pairing request arrives. Failing that scan
// rejects the request before any key exists. Reconnecting a known phone looks up its address.
static int lockedStoreRead(int objType, const union ble_store_key *key, union ble_store_value *value) {
  static const ble_addr_t any = {0, {0}};
  if (objType == BLE_STORE_OBJ_TYPE_PEER_SEC && hostUp && !pairingAllowed() &&
      ble_addr_cmp(&key->sec.peer_addr, &any) == 0) {
    rejectedPairings = rejectedPairings + 1;
    return BLE_HS_EREJECT;
  }
  return storeReadBase(objType, key, value);
}
static void postBleEvt(const BleEvt &ev, bool critical) {
  if (!bleEvtQueue) return;
  if (!critical && uxQueueSpacesAvailable(bleEvtQueue) <= kBleEvtReserve) { bleEvtDropped = bleEvtDropped + 1; return; }
  if (xQueueSend(bleEvtQueue, &ev, 0) != pdTRUE) {
    bleEvtDropped = bleEvtDropped + 1;
    if (critical) bleEvtLost = true;
  }
}

// A bond is only written when pairing completes: close the window at once.
static int pairStoreWrite(int objType, const union ble_store_value *value) {
  int rc = storeWriteBase(objType, value);
  if (rc == 0 && objType == BLE_STORE_OBJ_TYPE_PEER_SEC && pairWindowOpen) {
    pairWindowOpen = false;
    BleEvt ev = {};
    ev.type = EVT_PAIRED;
    ev.id = value->sec.peer_addr;
    postBleEvt(ev, false);
  }
  return rc;
}

static void onHostReset(int reason) { hostUp = false; if (hostResetBase) hostResetBase(reason); }
static void onHostSync() {
  hostUp = true;
  if (hostSyncBase) hostSyncBase();
  if (ownAddrSet) ble_hs_id_set_rnd(ownAddr);  // a host reset wipes the random address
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
static LinkState *peerByEpoch(uint32_t e) {
  if (!e) return nullptr;
  for (uint8_t i = 0; i < kMaxPeers; i++)
    if (peers[i].connected && peers[i].epoch == e) return &peers[i];
  return nullptr;
}
static const char *peerName(const LinkState &p) { return p.idAddr[0] ? p.idAddr : p.otaAddr; }

static bool readyFor(uint8_t slot) {
  const LinkState &p = peers[slot];
  return p.connected && (p.subTouch || p.subKeyboard || p.subConsumer);
}

static void emit(JsonDocument &doc) {
  String out;
  serializeJson(doc, out);
  Serial.println(out);
}

static void eventFor(uint8_t slot, const char *name) {
  JsonDocument doc;
  doc["event"] = name;
  LinkState &p = peers[slot];
  doc["peer"] = peerName(p);
  doc["handle"] = p.connHandle;
  doc["connected"] = p.connected;
  doc["encrypted"] = p.encrypted;
  doc["bonded"] = p.bonded;
  doc["subscribed"] = readyFor(slot);
  emit(doc);
}

static constexpr uint32_t kAdvBoostMs = 10000;  // fast advertising after a peer drops
static constexpr uint32_t kAdvRetryMs = 200;
static bool advBoost = false;
static uint32_t advBoostUntil = 0;
static bool advFast = true;  // setup() starts fast
static bool advRetry = false;
static uint32_t advRetryAt = 0;

static void boostAdvertising() {
  advBoost = true;
  advBoostUntil = millis() + kAdvBoostMs;
}

// Off once expected_peers are connected and pairing is closed; never above kMaxPeers.
// Fast with no peers, while pairing or after a drop; moderate otherwise.
static void syncAdvertising() {
  NimBLEAdvertising *adv = NimBLEDevice::getAdvertising();
  if (!adv) return;
  const uint32_t now = millis();
  const uint8_t n = countConnected();
  const bool pairing = pairingAllowed();
  advRetry = false;
  if (advBoost && (int32_t)(now - advBoostUntil) >= 0) advBoost = false;
  if (n >= kMaxPeers || (n >= expected_peers && !pairing)) {
    if (adv->isAdvertising()) adv->stop();
    advBoost = false;
    return;
  }
  const bool fast = n == 0 || pairing || advBoost;
  if (adv->isAdvertising()) {
    if (fast == advFast) return;
    adv->stop();  // intervals only apply on start
  }
  if (fast) { adv->setMinInterval(0x20); adv->setMaxInterval(0x40); }
  else { adv->setMinInterval(0xA0); adv->setMaxInterval(0x140); }
  advFast = fast;
  if (!adv->start()) {
    advRetry = true;
    advRetryAt = now + kAdvRetryMs;
  }
}

// ble_gap_unpair returns EBUSY for a bond with IRK while advertising.
static void stopAdv() {
  NimBLEAdvertising *adv = NimBLEDevice::getAdvertising();
  if (adv) adv->stop();
}
static int unpairBond(const NimBLEAddress &addr) {
  stopAdv();
  int rc = ble_gap_unpair(addr.getBase());
  if (rc == BLE_HS_EBUSY) {
    stopAdv();
    rc = ble_gap_unpair(addr.getBase());
  }
  return rc;
}

// --- NimBLE callbacks (host task): copy state into a POD event and return ---
static void postLinkEvt(uint8_t type, NimBLEConnInfo &info, bool create, bool critical,
                        uint8_t chr = CHR_OTHER, uint16_t value = 0, int32_t reason = 0) {
  BleEvt ev = {};
  ev.type = type;
  ev.handle = info.getConnHandle();
  ev.epoch = type == EVT_DISCONNECT ? liveDrop(ev.handle) : liveEpoch(ev.handle, create);
  if (!ev.epoch && type != EVT_DISCONNECT) {
    if (create) { bleEvtDropped = bleEvtDropped + 1; server->disconnect(ev.handle); }
    return;
  }
  ev.chr = chr;
  ev.value = value;
  ev.reason = reason;
  ev.encrypted = info.isEncrypted();
  ev.bonded = info.isBonded();
  ev.interval = info.getConnInterval();
  ev.latency = info.getConnLatency();
  ev.timeout = info.getConnTimeout();
  ev.mtu = type == EVT_DISCONNECT ? 0 : info.getMTU();
  ev.at = millis();
  ev.id = *info.getIdAddress().getBase();
  ev.ota = *info.getAddress().getBase();
  postBleEvt(ev, critical);
}

class ServerCallbacks : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer *, NimBLEConnInfo &info) override { postLinkEvt(EVT_CONNECT, info, true, true); }
  void onDisconnect(NimBLEServer *, NimBLEConnInfo &info, int reason) override {
    postLinkEvt(EVT_DISCONNECT, info, false, true, CHR_OTHER, 0, reason);
  }
  void onAuthenticationComplete(NimBLEConnInfo &info) override {
    postLinkEvt(EVT_AUTH, info, true, true);
    if (!pairingAllowed() && !(info.isEncrypted() && info.isBonded())) server->disconnect(info.getConnHandle());
  }
  void onIdentity(NimBLEConnInfo &info) override { postLinkEvt(EVT_IDENTITY, info, true, true); }
  void onConnParamsUpdate(NimBLEConnInfo &info) override { postLinkEvt(EVT_CONN_PARAMS, info, false, false); }
  void onMTUChange(uint16_t MTU, NimBLEConnInfo &info) override {
    postLinkEvt(EVT_MTU, info, false, false, CHR_OTHER, MTU);
  }
};

static uint8_t chrIdOf(NimBLECharacteristic *chr) {
  if (chr == inTouch) return CHR_TOUCH;
  if (chr == inKeyboard) return CHR_KEYBOARD;
  if (chr == inConsumer) return CHR_CONSUMER;
  return CHR_OTHER;
}

class ReportCallbacks : public NimBLECharacteristicCallbacks {
  void onSubscribe(NimBLECharacteristic *chr, NimBLEConnInfo &info, uint16_t subValue) override {
    postLinkEvt(EVT_SUBSCRIBE, info, subValue != 0, true, chrIdOf(chr), subValue);
  }
};

class LedCallbacks : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic *chr, NimBLEConnInfo &info) override {
    NimBLEAttValue v = chr->getValue();
    postLinkEvt(EVT_LEDS, info, false, false, CHR_OTHER, v.size() ? (uint16_t)(v[0] + 1) : 0);
  }
};

class MapCallbacks : public NimBLECharacteristicCallbacks {
  void onRead(NimBLECharacteristic *, NimBLEConnInfo &) override { mapReads = mapReads + 1; }
};

// Full store: refuse the new record instead of evicting the oldest bond.
class DeviceCallbacks : public NimBLEDeviceCallbacks {
public:
  int onStoreStatus(struct ble_store_status_event *event, void *arg) override {
    (void)arg;
    if (event->event_code == BLE_STORE_EVENT_OVERFLOW || event->event_code == BLE_STORE_EVENT_FULL) {
      storeOverflows = storeOverflows + 1;
    }
    return BLE_HS_ENOMEM;
  }
};

// Grows msys_1 up to FARM_MSYS_1_BLOCK_COUNT. nimconfig.h and sdkconfig.h redefine the
// msys macros, so build_opt.h cannot raise the pool with a -D.
static uint16_t msysBlocks = 0;
static void growMsysPool() {
  struct os_mempool_info info;
  struct os_mempool *mp = nullptr;
  while ((mp = os_mempool_info_get_next(mp, &info)) != nullptr) {
    if (strcmp(info.omi_name, "msys_1") != 0) continue;
#if MYNEWT_VAL(MSYS_1_BLOCK_COUNT) < FARM_MSYS_1_BLOCK_COUNT
    static os_membuf_t extra[OS_MEMPOOL_SIZE(FARM_MSYS_1_BLOCK_COUNT - MYNEWT_VAL(MSYS_1_BLOCK_COUNT),
                                             OS_MEMPOOL_BLOCK_SZ(MYNEWT_VAL(MSYS_1_BLOCK_SIZE)))];
    const uint32_t stride = OS_ALIGN(OS_MEMPOOL_BLOCK_SZ(mp->mp_block_size), OS_ALIGNMENT);
    uint8_t *blk = (uint8_t *)extra;
    while (mp->mp_num_blocks < FARM_MSYS_1_BLOCK_COUNT && blk + stride <= (uint8_t *)extra + sizeof(extra)) {
      os_sr_t sr;
      OS_ENTER_CRITICAL(sr);
      mp->mp_num_blocks++;
      mp->mp_min_free++;
      OS_EXIT_CRITICAL(sr);
      os_memblock_put(mp, blk);
      blk += stride;
    }
#endif
    msysBlocks = mp->mp_num_blocks;
    return;
  }
}

// --- HID transport ---
static constexpr uint32_t kDirectWaitMs = 30;     // only synchronous touch_down/touch_move wait
static constexpr uint32_t kStallMs = 400;         // a job gives up on a full BLE queue after this
static constexpr uint32_t kReleaseStallMs = 1000; // then the job answers; retries go on
static constexpr uint32_t kLiftGapMs = 12;        // between the lift frame and the empty frame

static bool due(uint32_t now, uint32_t at) { return (int32_t)(now - at) >= 0; }

// One connection interval in ms, rounded up (15 ms while unknown).
static uint32_t intervalMs(const LinkState &p) {
  return p.connIntervalUnits ? ((uint32_t)p.connIntervalUnits * 5 + 3) / 4 : 15;
}

static bool isSubscribed(const LinkState &p, NimBLECharacteristic *chr) {
  return chr == inTouch ? p.subTouch : chr == inKeyboard ? p.subKeyboard : p.subConsumer;
}

static bool sendHid(LinkState &p, NimBLECharacteristic *chr, const void *data, size_t len, uint32_t waitMs = 0) {
  if (!p.connected || p.connHandle == BLE_HS_CONN_HANDLE_NONE || !isSubscribed(p, chr)) return false;
  const uint8_t *bytes = (const uint8_t *)data;
  if (len + 3 > ble_att_mtu(p.connHandle)) {  // NimBLE would truncate the notification
    p.notifyFail++;
    return false;
  }
  bool ok = linkAlive(p.connHandle, p.epoch) && chr->notify(bytes, len, p.connHandle);
  for (uint32_t t0 = millis(); !ok && millis() - t0 < waitMs && linkAlive(p.connHandle, p.epoch);) {
    delay(3);
    ok = linkAlive(p.connHandle, p.epoch) && chr->notify(bytes, len, p.connHandle);
  }
  if (ok) p.notifyOk++;
  else p.notifyFail++;
  return ok;
}

static bool sendTouch(LinkState &p, const TouchReport &r, uint32_t waitMs = 0) {
  return sendHid(p, inTouch, &r, sizeof(r), waitMs);
}

static bool touchPress(LinkState &p, uint16_t x, uint16_t y, uint32_t waitMs = 0) {
  if (!sendTouch(p, touchFrame(true, x, y), waitMs)) return false;
  p.touchX = x;
  p.touchY = y;
  p.touch = TS_DOWN;
  return true;
}

// Sends the next owed touch frame. True once the finger is fully released.
// `force` skips the retry backoff and waits out the lift gap (at most kLiftGapMs).
static bool serviceTouchRelease(LinkState &p, bool force = false) {
  if (!(p.pending_release & REL_TOUCH)) return true;
  uint32_t now = millis();
  if (!due(now, p.touchNextAt)) {
    if (!force) return false;
    if (p.touch == TS_CLEAR && p.touchLifted) {
      const uint32_t left = p.touchNextAt - now;
      delay(left < kLiftGapMs ? left : kLiftGapMs);
      now = millis();
    }
  }
  p.touchNextAt = now + intervalMs(p);
  if (p.touch == TS_LIFT) {
    if (sendTouch(p, touchFrame(false, p.touchX, p.touchY))) {
      p.touch = TS_CLEAR;
      p.touchLifted = true;
      p.touchNextAt = millis() + kLiftGapMs;
    }
    return false;
  }
  if (!sendTouch(p, touchEmptyFrame())) return false;
  p.touch = TS_UP;
  p.pending_release &= (uint8_t)~REL_TOUCH;
  return true;
}

// Starts the release. `always` also sends an empty frame when nothing is held.
static void touchRelease(LinkState &p, bool always = false) {
  if (p.touch == TS_DOWN) p.touch = TS_LIFT;
  else if (p.touch == TS_UP && always) p.touch = TS_CLEAR;
  else return;
  p.touchLifted = false;
  p.pending_release |= REL_TOUCH;
  p.touchNextAt = millis();
  serviceTouchRelease(p);
}

static bool keyboardPress(LinkState &p, uint8_t mods, uint8_t usage) {
  KeyboardReport r = {};
  r.mods = mods;
  r.keys[0] = usage;
  return sendHid(p, inKeyboard, &r, sizeof(r));
}

static bool consumerPress(LinkState &p, uint16_t usage) {
  ConsumerReport r = {usage};
  return sendHid(p, inConsumer, &r, sizeof(r));
}

static bool keyRelease(LinkState &p, uint8_t bit) {
  static const uint8_t zero[sizeof(KeyboardReport)] = {0};
  const bool kb = bit == REL_KEYBOARD;
  NimBLECharacteristic *chr = kb ? inKeyboard : inConsumer;
  if (sendHid(p, chr, zero, kb ? sizeof(KeyboardReport) : sizeof(ConsumerReport))) {
    p.pending_release &= (uint8_t)~bit;
    return true;
  }
  if (p.connected && isSubscribed(p, chr)) {
    p.pending_release |= bit;
    p.releaseRetryAt = millis() + intervalMs(p);
  }
  return false;
}

// Owed releases that can go out now (an unsubscribed channel waits until it returns).
static uint8_t releasable(const LinkState &p) {
  uint8_t m = 0;
  if (p.subTouch) m |= REL_TOUCH;
  if (p.subKeyboard) m |= REL_KEYBOARD;
  if (p.subConsumer) m |= REL_CONSUMER;
  return p.pending_release & m;
}

static void retryReleases(LinkState &p, bool force) {
  const uint8_t m = releasable(p);
  if (!m) return;
  if ((m & REL_TOUCH) && !serviceTouchRelease(p, force) && force && p.touch == TS_CLEAR)
    serviceTouchRelease(p, true);
  if ((m & ~REL_TOUCH) && (force || due(millis(), p.releaseRetryAt))) {
    if (m & REL_KEYBOARD) keyRelease(p, REL_KEYBOARD);
    if (m & REL_CONSUMER) keyRelease(p, REL_CONSUMER);
  }
}

// --- Coordinates and easing ---

// Reads n coordinates. Returns nullptr or the error text.
static const char *readCoords(JsonDocument &req, const char *const *names, uint16_t *out, size_t n) {
  double v[4];
  bool raw = false;
  for (size_t i = 0; i < n; i++) {
    JsonVariant c = req[names[i]];
    if (!c.is<double>()) return "missing or non-numeric coordinate";
    v[i] = c.as<double>();
    if (isnan(v[i])) return "missing or non-numeric coordinate";
    if (v[i] > 1.0) raw = true;
  }
  for (size_t i = 0; i < n; i++) {
    double s = raw ? v[i] : v[i] * TOUCH_AXIS_MAX;
    if (s < 0) s = 0;
    if (s > TOUCH_AXIS_MAX) s = TOUCH_AXIS_MAX;
    out[i] = (uint16_t)lround(s);
  }
  return nullptr;
}

static int intArg(JsonDocument &req, const char *name, int def, int lo, int hi) {
  JsonVariant v = req[name];
  if (!v.is<double>()) return def;
  const double d = v.as<double>();
  if (isnan(d)) return def;
  if (d <= lo) return lo;
  if (d >= hi) return hi;
  return (int)lround(d);
}

// Half linear, half smoothstep: eases in and out but keeps half speed at both ends,
// so a flick still carries momentum.
static float easeInOut(float t) {
  const float s = t * t * (3.0f - 2.0f * t);
  return 0.5f * t + 0.5f * s;
}

static uint16_t lerpAxis(uint16_t a, uint16_t b, float t) {
  return (uint16_t)lroundf((float)a + ((float)b - (float)a) * t);
}

// US layout, ASCII 0x20..0x7E → (usage, shift). Host may bypass with raw usages.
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

// --- Named keys ---
static constexpr uint8_t kModCmd = 0x08;
static constexpr uint8_t kKeyH = 0x0B;
static constexpr uint16_t kConsumerAcHome = 0x0223;

struct NamedKey { const char *name; uint16_t usage; };

static const NamedKey kKeyNames[] = {
  {"enter", 0x28}, {"return", 0x28}, {"esc", 0x29}, {"escape", 0x29}, {"backspace", 0x2A},
  {"tab", 0x2B}, {"space", 0x2C}, {"insert", 0x49}, {"homekey", 0x4A}, {"pageup", 0x4B},
  {"delete", 0x4C}, {"end", 0x4D}, {"pagedown", 0x4E}, {"right", 0x4F}, {"left", 0x50},
  {"down", 0x51}, {"up", 0x52},
};
static const NamedKey kConsumerNames[] = {
  {"home", kConsumerAcHome}, {"ac_home", kConsumerAcHome},
  {"menu", 0x0040},  // the usage iOS itself maps to the Home button
  {"power", 0x0030}, {"eject", 0x00B8}, {"play", 0x00CD}, {"next", 0x00B5}, {"prev", 0x00B6},
  {"mute", 0x00E2}, {"vol_up", 0x00E9}, {"volume_up", 0x00E9}, {"volup", 0x00E9},
  {"vol_down", 0x00EA}, {"volume_down", 0x00EA}, {"voldown", 0x00EA},
};
static const NamedKey kModNames[] = {
  {"ctrl", 0x01}, {"control", 0x01}, {"shift", 0x02}, {"alt", 0x04}, {"opt", 0x04},
  {"option", 0x04}, {"cmd", 0x08}, {"command", 0x08}, {"gui", 0x08}, {"meta", 0x08},
};

template <size_t N>
static uint16_t lookup(const NamedKey (&table)[N], const String &name) {
  for (size_t i = 0; i < N; i++)
    if (name == table[i].name) return table[i].usage;
  return 0;
}

// Integer or "0x.." string. -1 when absent or invalid.
static long numberArg(JsonVariant v) {
  if (v.is<long>()) return v.as<long>();
  if (v.is<const char *>()) {
    const char *s = v.as<const char *>();
    if (s[0] == '0' && (s[1] == 'x' || s[1] == 'X') && s[2]) {
      char *end = nullptr;
      const long n = strtol(s, &end, 16);
      if (*end == 0) return n;
    }
  }
  return -1;
}

// Splits leading "cmd+shift+" off `name`. False on an unknown modifier.
static bool takeMods(String &name, uint8_t &mods) {
  for (int plus = name.indexOf('+'); plus > 0 && plus < (int)name.length() - 1; plus = name.indexOf('+')) {
    const uint16_t m = lookup(kModNames, name.substring(0, plus));
    if (!m) return false;
    mods |= (uint8_t)m;
    name = name.substring(plus + 1);
  }
  return true;
}

static bool readMods(JsonVariant v, uint8_t &mods) {
  mods = 0;
  if (v.isNull()) return true;
  const long n = numberArg(v);
  if (n >= 0) {
    if (n > 0xFF) return false;
    mods = (uint8_t)n;
    return true;
  }
  if (!v.is<const char *>()) return false;
  String s = v.as<const char *>();
  s.trim();
  s.toLowerCase();
  if (!s.length()) return true;
  s += "+?";
  return takeMods(s, mods) && s == "?";
}

// --- Status ---
static void fillStatus(JsonDocument &doc) {
  doc["ok"] = true;
  doc["firmware"] = kFirmware;
#if CONFIG_IDF_TARGET_ESP32S3
  doc["chip"] = "esp32-s3";
#elif CONFIG_IDF_TARGET_ESP32C3
  doc["chip"] = "esp32-c3";
#else
  doc["chip"] = "esp32";
#endif
  doc["name"] = gBleName.c_str();
  doc["mac"] = NimBLEDevice::getAddress().toString().c_str();
  doc["advertising"] = NimBLEDevice::getAdvertising()->isAdvertising();
  doc["locked"] = (bool)locked;
  doc["pairWindow"] = (bool)pairWindowOpen;
  const LinkState &a = peers[activePeer];
  doc["connected"] = a.connected;
  doc["subscribedTouch"] = a.subTouch;
  doc["subscribedKeyboard"] = a.subKeyboard;
  doc["subscribedConsumer"] = a.subConsumer;
  if (a.connected) doc["peer"] = peerName(a);
  doc["peerCount"] = countConnected();
  JsonArray arr = doc["peers"].to<JsonArray>();
  for (uint8_t i = 0; i < kMaxPeers; i++) {
    const LinkState &p = peers[i];
    if (!p.connected) continue;
    JsonObject pe = arr.add<JsonObject>();
    pe["peer"] = peerName(p);
    pe["otaAddr"] = p.otaAddr;
    pe["handle"] = p.connHandle;
    pe["bonded"] = p.bonded;
    pe["encrypted"] = p.encrypted;
    pe["subscribedTouch"] = p.subTouch;
    pe["subscribedKeyboard"] = p.subKeyboard;
    pe["subscribedConsumer"] = p.subConsumer;
    pe["connIntervalMs"] = p.connIntervalUnits * 1.25f;
    pe["connTimeoutMs"] = p.connTimeoutUnits * 10;
    pe["mtu"] = p.mtu;
    pe["busy"] = p.job.type != JOB_NONE;
    pe["touchDown"] = p.touch == TS_DOWN;
    pe["leds"] = p.leds;
    pe["pendingRelease"] = p.pending_release;
    pe["notifyOk"] = p.notifyOk;
    pe["notifyFail"] = p.notifyFail;
    pe["txDrops"] = p.txDrops;
    pe["active"] = i == activePeer;
  }
  doc["bonds"] = NimBLEDevice::getNumBonds();
  doc["maxConns"] = MYNEWT_VAL(BLE_MAX_CONNECTIONS);
  doc["maxBonds"] = MYNEWT_VAL(BLE_STORE_MAX_BONDS);
  doc["maxCccds"] = MYNEWT_VAL(BLE_STORE_MAX_CCCDS);
  doc["msysBlocks"] = msysBlocks;
  doc["storeOverflows"] = (uint32_t)storeOverflows;
  doc["bleEvtDropped"] = (uint32_t)bleEvtDropped;
  doc["rejectedPairings"] = (uint32_t)rejectedPairings;
  doc["rejectedStrangers"] = rejectedStrangers;
  doc["staleBonds"] = staleBonds;
  doc["reportMapBytes"] = sizeof(FALCON_REPORT_MAP);
  doc["reportMapReads"] = (uint32_t)mapReads;
  doc["axisMax"] = TOUCH_AXIS_MAX;
  doc["touchSlots"] = TOUCH_MAX_CONTACTS;
  doc["recoveries"] = recoveries;
  doc["freeHeap"] = ESP.getFreeHeap();
  doc["uptimeMs"] = millis();
}

static void fail(JsonDocument &reply, const char *msg) {
  reply["ok"] = false;
  reply["error"] = msg;
}

// --- Jobs ---
static String currentReqId;
static constexpr uint32_t kTextBudgetMs = 4000;
static constexpr int kTextHoldMs = 15;
static constexpr int kTextGapMs = 15;

static PeerJob &startJob(uint8_t slot, PeerJobType type) {
  PeerJob &j = peers[slot].job;
  j = PeerJob();
  j.type = type;
  j.reqId = currentReqId;
  j.slot = slot;
  j.gen = peers[slot].generation;
  j.startAt = j.nextAt = millis();
  return j;
}

static void finishJob(PeerJob &j, bool ok, const char *error) {
  LinkState &p = peers[j.slot];
  if (!ok && p.connected && !linkAlive(p.connHandle, p.epoch)) error = "peer dropped";
  if (!ok && error && !strcmp(error, "notify failed")) p.txDrops++;
  JsonDocument doc;
  doc["ok"] = ok;
  if (error) doc["error"] = error;
  switch (j.type) {
    case JOB_TAP:
      doc["x"] = j.x1; doc["y"] = j.y1;
      doc["holdMs"] = j.holdMs;
      doc["touched"] = j.touched;
      break;
    case JOB_SWIPE:
      doc["x1"] = j.x1; doc["y1"] = j.y1; doc["x2"] = j.x2; doc["y2"] = j.y2;
      doc["ms"] = j.ms;
      doc["steps"] = j.stepsDone;
      doc["touched"] = j.touched;
      break;
    case JOB_KEY:
      doc["via"] = "keyboard"; doc["usage"] = j.usage; doc["mods"] = j.mods;
      break;
    case JOB_CONSUMER:
      doc["via"] = "consumer"; doc["usage"] = j.consumerUsage;
      break;
    case JOB_TEXT:
      doc["n"] = j.typed;
      if (j.skipped.length()) {
        doc["skipped"] = j.skipped;
        if (!error) doc["error"] = "non-ASCII chars skipped; map on host";
      }
      break;
    default:
      break;
  }
  if (p.pending_release) doc["pendingRelease"] = p.pending_release;
  if (j.reqId.length()) doc["id"] = serialized(j.reqId);
  emit(doc);
  j = PeerJob();
}

// True while a failed send may still be retried.
static bool mayRetry(PeerJob &j, uint32_t now, uint32_t limit) {
  if (!j.stalled) { j.stalled = true; j.stalledSince = now; }
  j.nextAt = now + 5;
  return now - j.stalledSince < limit;
}

static uint32_t stepAt(const PeerJob &j, uint16_t i) {
  return j.startAt + ((uint32_t)j.ms * i) / j.steps;
}

static void beginTouchRelease(LinkState &p, PeerJob &j, uint32_t now) {
  touchRelease(p);
  j.phase = PH_RELEASE;
  j.stalled = false;
  j.nextAt = now;
}

static void advanceTouch(LinkState &p, PeerJob &j, uint32_t now) {
  switch (j.phase) {
    case PH_PRESS:
      if (!touchPress(p, j.x1, j.y1)) {
        if (!mayRetry(j, now, kStallMs)) finishJob(j, false, "notify failed");
        return;
      }
      j.stalled = false;
      j.touched = true;
      j.startAt = now;
      if (j.type == JOB_SWIPE) { j.phase = PH_MOVE; j.nextAt = stepAt(j, 1); }
      else { j.phase = PH_HOLD; j.nextAt = now + j.holdMs; }
      return;
    case PH_HOLD:
      beginTouchRelease(p, j, now);
      break;
    case PH_MOVE: {
      const uint16_t i = j.stepsDone + 1;
      const float t = easeInOut((float)i / (float)j.steps);
      const uint16_t x = i == j.steps ? j.x2 : lerpAxis(j.x1, j.x2, t);
      const uint16_t y = i == j.steps ? j.y2 : lerpAxis(j.y1, j.y2, t);
      if (!touchPress(p, x, y)) {
        if (mayRetry(j, now, kStallMs)) return;
        j.okAcc = false;
        beginTouchRelease(p, j, now);
        break;
      }
      j.stalled = false;
      j.stepsDone = i;
      if (i < j.steps) { j.nextAt = stepAt(j, i + 1); return; }
      // The endpoint gets one connection interval before the lift.
      j.phase = PH_HOLD;
      j.nextAt = now + intervalMs(p);
      return;
    }
    default:
      break;
  }
  // PH_RELEASE
  if (serviceTouchRelease(p)) {
    finishJob(j, j.okAcc, j.okAcc ? nullptr : "notify failed");
  } else if (!mayRetry(j, now, kReleaseStallMs)) {
    finishJob(j, false, "release pending");
  } else if (p.touch == TS_CLEAR && p.touchLifted) {
    j.nextAt = p.touchNextAt;
  }
}

static void advanceKey(LinkState &p, PeerJob &j, uint32_t now) {
  const bool kb = j.type == JOB_KEY;
  const uint8_t bit = kb ? REL_KEYBOARD : REL_CONSUMER;
  if (j.phase == PH_PRESS) {
    if (!(kb ? keyboardPress(p, j.mods, j.usage) : consumerPress(p, j.consumerUsage))) {
      if (!mayRetry(j, now, kStallMs)) finishJob(j, false, "notify failed");
      return;
    }
    j.stalled = false;
    j.phase = PH_HOLD;
    j.nextAt = now + j.holdMs;
    return;
  }
  if (keyRelease(p, bit)) finishJob(j, true, nullptr);
  else if (!mayRetry(j, now, kReleaseStallMs)) finishJob(j, false, "release pending");
}

static void advanceText(LinkState &p, PeerJob &j, uint32_t now) {
  if (j.phase != PH_PRESS) {  // a held key is always released; the budget waits
    if (!keyRelease(p, REL_KEYBOARD)) {
      if (!mayRetry(j, now, kReleaseStallMs)) finishJob(j, false, "release pending");
      return;
    }
    j.stalled = false;
    j.idx++;
    j.typed++;
    j.phase = PH_PRESS;
    j.nextAt = now + j.gapMs;
    return;
  }
  uint8_t usage = 0, mods = 0;
  while (j.idx < j.text.length() && !asciiToUsage(j.text[j.idx], usage, mods)) {
    j.skipped += j.text[j.idx];
    j.idx++;
  }
  if (j.idx >= j.text.length()) { finishJob(j, j.skipped.length() == 0, nullptr); return; }
  if (now - j.startAt > kTextBudgetMs) { finishJob(j, false, "text budget exceeded"); return; }
  if (!keyboardPress(p, mods, usage)) {
    if (!mayRetry(j, now, kStallMs)) finishJob(j, false, "notify failed");
    return;
  }
  j.stalled = false;
  j.phase = PH_HOLD;
  j.nextAt = now + j.holdMs;
}

static void advanceJob(uint8_t slot) {
  LinkState &p = peers[slot];
  PeerJob &j = p.job;
  if (j.type == JOB_NONE) return;
  if (!p.connected || j.gen != p.generation || !linkAlive(p.connHandle, p.epoch)) {
    finishJob(j, false, "peer dropped");
    return;
  }
  const uint32_t now = millis();
  if (!due(now, j.nextAt)) return;
  switch (j.type) {
    case JOB_TAP:
    case JOB_SWIPE: advanceTouch(p, j, now); break;
    case JOB_KEY:
    case JOB_CONSUMER: advanceKey(p, j, now); break;
    case JOB_TEXT: advanceText(p, j, now); break;
    default: j = PeerJob(); break;
  }
}

// Aborts the job and releases every channel. True if a job was running.
static bool resetPeer(uint8_t slot) {
  LinkState &p = peers[slot];
  touchRelease(p, p.subTouch);
  keyRelease(p, REL_KEYBOARD);
  keyRelease(p, REL_CONSUMER);
  const bool aborted = p.job.type != JOB_NONE;
  if (aborted) finishJob(p.job, false, "aborted");
  return aborted;
}

// --- BLE event consumer: loop() only ---

// --- OS profile: 0 auto (ANCS probe), 1 iOS, 2 Android ---
enum OsProfile : uint8_t { OS_AUTO = 0, OS_IOS = 1, OS_ANDROID = 2 };
enum OsProbe : uint8_t { PROBE_IDLE = 0, PROBE_WAIT, PROBE_DONE };
#ifndef FARM_CONN_OS
#define FARM_CONN_OS 0
#endif
static_assert(FARM_CONN_OS >= 0 && FARM_CONN_OS <= 2, "FARM_CONN_OS: 0 auto, 1 iOS, 2 Android");
static uint8_t defaultOs = FARM_CONN_OS;
static constexpr uint32_t kOsProbeGraceMs = 3000;
static constexpr uint32_t kOsProbeWaitMs = 1000;

// ANCS 7905F431-B5CE-4E99-A40F-4B1E122D00D0, little endian.
static const uint8_t kAncsUuid[16] = {0xD0, 0x00, 0x2D, 0x12, 0x1E, 0x4B, 0x0F, 0xA4,
                                      0x99, 0x4E, 0xCE, 0xB5, 0x31, 0xF4, 0x05, 0x79};

// NimBLE host task. One event per probe: a match ends the discovery.
static int onAncsProbe(uint16_t handle, const struct ble_gatt_error *error,
                       const struct ble_gatt_svc *service, void *arg) {
  BleEvt ev = {};
  ev.type = EVT_OS_PROBE;
  ev.handle = handle;
  ev.epoch = (uint32_t)(uintptr_t)arg;
  ev.value = OS_AUTO;
  int rc = 0;
  if (error->status == 0) {
    if (!service) return 0;
    ev.value = OS_IOS;
    rc = BLE_HS_EDONE;
  } else if (error->status == BLE_HS_EDONE) {
    ev.value = OS_ANDROID;
  }
  postBleEvt(ev, false);
  return rc;
}

// True once the profile is known. Anything inconclusive falls back to iOS.
static bool resolveOs(LinkState &p, uint32_t now) {
  if (p.osProfile != OS_AUTO) return true;
  if (!p.osPinned && defaultOs != OS_AUTO) { p.osProfile = defaultOs; return true; }
  if (p.osProbe == PROBE_IDLE) {
    if (p.encrypted) {
      static ble_uuid128_t ancs;
      ancs.u.type = BLE_UUID_TYPE_128;
      memcpy(ancs.value, kAncsUuid, sizeof(kAncsUuid));
      if (ble_gattc_disc_svc_by_uuid(p.connHandle, &ancs.u, onAncsProbe, (void *)(uintptr_t)p.epoch) == 0) {
        p.osProbe = PROBE_WAIT;
        p.connParamsAt = now + kOsProbeWaitMs;
        return false;
      }
    } else if (now - p.connectedAt < kOsProbeGraceMs) {
      p.connParamsAt = now + 200;
      return false;
    }
  }
  p.osProbe = PROBE_DONE;
  p.osProfile = OS_IOS;
  return true;
}

// --- Interval ladder in 1.25 ms units. One entry per attempt, so retries are bounded. ---
struct ConnRung { uint8_t lo; uint8_t hi; };
static const ConnRung kIosLadder[] = {{9, 9}, {12, 12}, {12, 24}};     // 11.25 -> 15 -> 15-30 ms
static const ConnRung kAndroidLadder[] = {{6, 12}, {6, 12}, {6, 12}};  // 7.5-15 ms
static constexpr uint16_t kConnTimeout = 600;
static constexpr uint8_t kConnParamsMaxBusy = 3;
static constexpr uint32_t kConnParamsWaitMs = 1500;
static constexpr uint32_t kConnParamsRetryMs = 300;

static const struct ConnRung *connLadder(const LinkState &p, uint8_t &n) {
  if (p.osProfile == OS_ANDROID) {
    n = sizeof(kAndroidLadder) / sizeof(kAndroidLadder[0]);
    return kAndroidLadder;
  }
  n = sizeof(kIosLadder) / sizeof(kIosLadder[0]);
  return kIosLadder;
}

// The central owns the supervision timeout, so it is not a condition.
static bool connParamsAccepted(const LinkState &p, const struct ConnRung &r) {
  return p.connIntervalUnits != 0 && p.connIntervalUnits <= r.hi && p.connLatency == 0;
}

static void connParamsSettle(LinkState &p, uint32_t now) {
  uint8_t n = 0;
  const ConnRung *ladder = connLadder(p, n);
  const uint8_t t = p.connParamsTries;
  if (t >= n || (t > 0 && connParamsAccepted(p, ladder[t - 1])) || connParamsAccepted(p, ladder[t])) {
    p.connParamsState = CP_DONE;
  } else {
    p.connParamsState = CP_IDLE;
    p.connParamsAt = now + kConnParamsRetryMs;
  }
}

static void serviceConnParams(LinkState &p, uint32_t now) {
  if (p.connParamsState == CP_DONE || !due(now, p.connParamsAt)) return;
  if (!linkAlive(p.connHandle, p.epoch)) return;
  struct ble_gap_conn_desc d;
  if (ble_gap_conn_find(p.connHandle, &d) == 0) {  // EVT_CONN_PARAMS may have been dropped
    p.connIntervalUnits = d.conn_itvl;
    p.connLatency = d.conn_latency;
    p.connTimeoutUnits = d.supervision_timeout;
  }
  if (p.connParamsState == CP_WAITING) { connParamsSettle(p, now); return; }
  if (!resolveOs(p, now)) return;
  uint8_t n = 0;
  const ConnRung *ladder = connLadder(p, n);
  if (p.connParamsTries >= n || connParamsAccepted(p, ladder[p.connParamsTries])) {
    p.connParamsState = CP_DONE;
    return;
  }
  const ConnRung &r = ladder[p.connParamsTries];
  struct ble_gap_upd_params cp = {};
  cp.itvl_min = r.lo;
  cp.itvl_max = r.hi;
  cp.latency = 0;
  cp.supervision_timeout = kConnTimeout;
  cp.min_ce_len = BLE_GAP_INITIAL_CONN_MIN_CE_LEN;
  cp.max_ce_len = BLE_GAP_INITIAL_CONN_MAX_CE_LEN;
  const int rc = ble_gap_update_params(p.connHandle, &cp);
  if (rc == BLE_HS_ENOTCONN) { p.connParamsState = CP_DONE; return; }
  if ((rc == BLE_HS_EALREADY || rc == BLE_HS_EBUSY || rc == BLE_HS_ENOMEM) &&
      p.connParamsBusy < kConnParamsMaxBusy) {
    p.connParamsBusy++;  // nothing was sent: keep this rung
    p.connParamsAt = now + kConnParamsRetryMs;
    return;
  }
  p.connParamsTries++;
  if (rc == 0) {
    p.connParamsState = CP_WAITING;
    p.connParamsAt = now + kConnParamsWaitMs;
  } else {
    connParamsSettle(p, now);
  }
}

static void selectOs(LinkState &p, uint8_t os, bool pinned) {
  p.osPinned = pinned;
  p.osProfile = os;
  p.osProbe = PROBE_IDLE;
  p.connParamsTries = 0;
  p.connParamsBusy = 0;
  p.connParamsState = CP_IDLE;
  p.connParamsAt = millis();
}

// {"op":"set_expected_peers","count":3} / {"op":"set_os","os":"android"[,"peer":..]}. RAM only.
static void handleTuning(const String &op, const String &who, JsonDocument &req, JsonDocument &reply) {
  if (op == "set_expected_peers") {
    const long n = numberArg(req["count"]);
    if (n < 1 || n > kMaxPeers) { fail(reply, "count must be 1..3"); return; }
    expected_peers = (uint8_t)n;
    syncAdvertising();
    reply["ok"] = true;
    reply["expectedPeers"] = expected_peers;
    reply["advertising"] = NimBLEDevice::getAdvertising()->isAdvertising();
    return;
  }
  const char *s = req["os"] | "";
  uint8_t os = OS_AUTO;
  if (!strcmp(s, "ios")) os = OS_IOS;
  else if (!strcmp(s, "android")) os = OS_ANDROID;
  else if (strcmp(s, "auto") != 0) { fail(reply, "os must be auto, ios or android"); return; }
  if (who.length()) {
    LinkState *p = peerByAddress(who);
    if (!p) { fail(reply, "peer not connected"); reply["peer"] = who; return; }
    selectOs(*p, os, true);
    reply["peer"] = peerName(*p);
  } else {
    defaultOs = os;
    for (uint8_t i = 0; i < kMaxPeers; i++)
      if (peers[i].connected && !peers[i].osPinned) selectOs(peers[i], os, false);
  }
  reply["ok"] = true;
  reply["os"] = os == OS_IOS ? "ios" : os == OS_ANDROID ? "android" : "auto";
}

// Some Android HID hosts never exchange MTU and stay at 23 bytes, too small for a
// TouchReport. The phone gets a head start (iOS exchanges on its own), then we ask.
static constexpr uint16_t kPreferredMtu = 256;
static constexpr uint16_t kMinMtu = sizeof(TouchReport) + 3;  // report + ATT header = 34
static constexpr uint32_t kMtuDelayMs = 500;
static constexpr uint32_t kMtuRetryMs = 500;
static constexpr uint8_t kMtuMaxTries = 1 + 5;
static constexpr uint32_t kMtuWaitMs = 2000;
static_assert(kPreferredMtu >= kMinMtu, "preferred MTU too small for TouchReport");

static void serviceMtu(LinkState &p, uint32_t now) {
  if (p.mtuState == MTU_DONE) return;
  if (p.mtuState == MTU_IDLE) {
    // Armed here so every adoption path (connect, auth, identity, subscribe) is covered.
    if (!(p.encrypted || p.subTouch || p.subKeyboard || p.subConsumer)) return;
    p.mtuState = MTU_PENDING;
    p.mtuAt = now + kMtuDelayMs;
    return;
  }
  if (p.mtu >= kMinMtu) { p.mtuState = MTU_DONE; return; }
  if (!due(now, p.mtuAt) || !linkAlive(p.connHandle, p.epoch)) return;

  const uint16_t mtu = ble_att_mtu(p.connHandle);  // EVT_MTU may have been dropped
  if (mtu) p.mtu = mtu;
  if (!mtu || mtu >= kMinMtu || p.mtuState == MTU_SENT) { p.mtuState = MTU_DONE; return; }

  p.mtuTries++;
  // The negotiated value arrives as EVT_MTU. NimBLE allows one exchange per link.
  const int rc = ble_gattc_exchange_mtu(p.connHandle, nullptr, nullptr);
  switch (rc) {
    case 0:
    case BLE_HS_EALREADY:  // the phone exchanged first
      p.mtuState = MTU_SENT;
      p.mtuAt = now + kMtuWaitMs;
      return;
    case BLE_HS_ENOTCONN:
    case BLE_HS_EINVAL:
    case BLE_HS_ENOTSUP:
      p.mtuState = MTU_DONE;
      return;
    default:  // BLE_HS_EBUSY, BLE_HS_ENOMEM, BLE_HS_EAGAIN...: nothing was sent
      if (p.mtuTries >= kMtuMaxTries) p.mtuState = MTU_DONE;
      else p.mtuAt = now + kMtuRetryMs;
      return;
  }
}

static void clearSlot(uint8_t slot) {
  const uint32_t gen = peers[slot].generation + 1;
  peers[slot] = LinkState();
  peers[slot].generation = gen;
}

static void dropPeer(uint8_t slot) {
  LinkState &p = peers[slot];
  if (p.job.type != JOB_NONE) finishJob(p.job, false, "peer dropped");
  clearSlot(slot);
  if (activePeer == slot) activePeer = countConnected() ? firstConnectedIdx() : 0;
}

static void copyLink(LinkState &p, const BleEvt &ev) {
  fmtAddrLower(NimBLEAddress(ev.ota), p.otaAddr);
  fmtAddrLower(NimBLEAddress(ev.id), p.idAddr);
  p.encrypted = ev.encrypted;
  p.bonded = ev.bonded;
  p.connIntervalUnits = ev.interval;
  p.connLatency = ev.latency;
  p.connTimeoutUnits = ev.timeout;
  if (ev.mtu) p.mtu = ev.mtu;
}

// A bonded iPhone may encrypt and restore subscriptions before onConnect arrives.
static LinkState *adoptPeer(const BleEvt &ev) {
  if (LinkState *known = peerByEpoch(ev.epoch)) return known;
  if (LinkState *stale = peerByHandle(ev.handle)) dropPeer((uint8_t)(stale - peers));
  uint8_t slot = kMaxPeers;
  for (uint8_t i = 0; i < kMaxPeers; i++) if (!peers[i].connected) { slot = i; break; }
  if (slot == kMaxPeers) return nullptr;
  clearSlot(slot);
  LinkState &p = peers[slot];
  p.epoch = ev.epoch;
  p.connHandle = ev.handle;
  copyLink(p, ev);
  p.connectedAt = ev.at;
  p.connParamsAt = ev.at + 1500;
  p.connected = true;
  return &p;
}

static void emitDisconnected(int reason, const char *addr) {
  JsonDocument doc;
  doc["event"] = "disconnected";
  doc["reason"] = reason;
  if (addr && addr[0]) doc["peer"] = addr;
  emit(doc);
}

static void applyBleEvt(const BleEvt &ev) {
  LinkState *p = peerByEpoch(ev.epoch);
  switch (ev.type) {
    case EVT_CONNECT: {
      p = adoptPeer(ev);
      if (!p) { if (linkAlive(ev.handle, ev.epoch)) server->disconnect(ev.handle); return; }
      const uint8_t slot = (uint8_t)(p - peers);
      // Never steal the active target from a ready phone.
      if (!readyFor(activePeer)) activePeer = slot;
      advFails = 0;
      eventFor(slot, "connected");
      syncAdvertising();
      return;
    }
    case EVT_DISCONNECT: {
      char addr[18] = {0};
      if (p) {
        strcpy(addr, peerName(*p));
        dropPeer((uint8_t)(p - peers));
      }
      lastAdvCheck = millis();
      boostAdvertising();
      syncAdvertising();
      emitDisconnected(ev.reason, addr);
      return;
    }
    case EVT_AUTH: {
      p = adoptPeer(ev);
      if (!p) return;
      copyLink(*p, ev);
      eventFor((uint8_t)(p - peers), ev.encrypted ? "authenticated" : "auth-failed");
      return;
    }
    case EVT_IDENTITY: {
      p = adoptPeer(ev);
      if (!p) return;
      fmtAddrLower(NimBLEAddress(ev.id), p->idAddr);
      fmtAddrLower(NimBLEAddress(ev.ota), p->otaAddr);
      eventFor((uint8_t)(p - peers), "identity");
      return;
    }
    case EVT_CONN_PARAMS: {
      if (!p) return;
      p->connIntervalUnits = ev.interval;
      p->connLatency = ev.latency;
      p->connTimeoutUnits = ev.timeout;
      if (p->connParamsState == CP_WAITING) connParamsSettle(*p, millis());
      return;
    }
    case EVT_MTU:
      if (p) p->mtu = ev.value;
      return;
    case EVT_SUBSCRIBE: {
      const bool on = ev.value != 0;
      if (on) p = adoptPeer(ev);
      if (!p) return;
      const char *chrName = "other";
      uint8_t rid = 0;
      switch (ev.chr) {
        case CHR_TOUCH: p->subTouch = on; chrName = "touch"; rid = RID_TOUCH; break;
        case CHR_KEYBOARD: p->subKeyboard = on; chrName = "keyboard"; rid = RID_KEYBOARD; break;
        case CHR_CONSUMER: p->subConsumer = on; chrName = "consumer"; rid = RID_CONSUMER; break;
      }
      if (on && !readyFor(activePeer)) activePeer = (uint8_t)(p - peers);
      JsonDocument doc;
      doc["event"] = on ? "subscribed" : "unsubscribed";
      doc["peer"] = peerName(*p);
      doc["handle"] = ev.handle;
      doc["chr"] = chrName;
      doc["rid"] = rid;
      doc["subValue"] = ev.value;
      emit(doc);
      return;
    }
    case EVT_LEDS:
      if (p && ev.value) p->leds = (uint8_t)(ev.value - 1);
      return;
    case EVT_PAIRED: {
      char addr[18];
      fmtAddrLower(NimBLEAddress(ev.id), addr);
      JsonDocument doc;
      doc["event"] = "pair-window-closed";
      doc["peer"] = addr;
      syncAdvertising();
      emit(doc);
      return;
    }
    case EVT_OS_PROBE:
      if (p && p->osProbe == PROBE_WAIT) {
        p->osProbe = PROBE_DONE;
        p->osProfile = ev.value == OS_ANDROID ? OS_ANDROID : OS_IOS;
        p->connParamsAt = millis();
      }
      return;
  }
}

// A critical event was lost: drop dead slots and cut live links so they reconnect clean.
static void reconcileLinks() {
  for (uint8_t i = 0; i < kMaxPeers; i++) {
    if (!peers[i].connected) continue;
    if (linkAlive(peers[i].connHandle, peers[i].epoch)) { server->disconnect(peers[i].connHandle); continue; }
    char addr[18];
    strcpy(addr, peerName(peers[i]));
    dropPeer(i);
    emitDisconnected(0, addr);
  }
  for (uint8_t i = 0; i < kLiveLinks; i++) {
    portENTER_CRITICAL(&liveMux);
    LiveLink l = liveLinks[i];
    portEXIT_CRITICAL(&liveMux);
    if (l.epoch && !peerByEpoch(l.epoch)) server->disconnect(l.handle);
  }
  boostAdvertising();
  syncAdvertising();
}

static void drainBleEvents() {
  BleEvt ev;
  for (UBaseType_t n = 0; n < kBleEvtCap && xQueueReceive(bleEvtQueue, &ev, 0) == pdTRUE; n++) applyBleEvt(ev);
  if (bleEvtLost) { bleEvtLost = false; reconcileLinks(); }
}

// Recovers the top-level "id" of a broken JSON line.
static void salvageId(const String &raw, JsonDocument &reply) {
  const char *s = raw.c_str();
  const size_t n = raw.length();
  int depth = 0;
  for (size_t i = 0; i < n; i++) {
    const char c = s[i];
    if (c == '{' || c == '[') { depth++; continue; }
    if (c == '}' || c == ']') { depth--; continue; }
    if (c != '"') continue;
    const size_t start = i;
    for (i++; i < n && s[i] != '"'; i++) if (s[i] == '\\') i++;
    if (i >= n) return;
    if (depth != 1 || i - start != 3 || strncmp(s + start, "\"id\"", 4) != 0) continue;
    size_t k = i + 1;
    while (k < n && isspace((unsigned char)s[k])) k++;
    if (k >= n || s[k] != ':') continue;
    k++;
    while (k < n && isspace((unsigned char)s[k])) k++;
    size_t e = k;
    if (e < n && s[e] == '"') {
      for (e++; e < n && s[e] != '"'; e++) if (s[e] == '\\') e++;
      if (e >= n) return;
      e++;
    } else {
      while (e < n && (isdigit((unsigned char)s[e]) || strchr("+-.eE", s[e]))) e++;
      if (e == k || e >= n) return;
    }
    JsonDocument v;
    if (deserializeJson(v, s + k, e - k) || v.isNull()) return;
    reply["id"] = v.as<JsonVariantConst>();
    return;
  }
}

// --- Commands ---

// iOS drops HID reports for the first seconds after (re)connecting.
static constexpr uint32_t kPeerSettleMs = 7000;

static bool sendsInput(const String &op) {
  static const char *const ops[] = {"touch_tap", "touch_swipe", "touch_down", "touch_move",
                                    "text", "key", "name", "home", "consumer"};
  for (const char *o : ops)
    if (op == o) return true;
  return false;
}

// The two-step lift is the only one; "lift":"staged" is still accepted.
static bool liftOk(JsonDocument &req) {
  return req["lift"].isNull() || !strcmp(req["lift"] | "", "staged");
}

static void startConsumer(uint8_t slot, uint16_t usage, int hold, JsonDocument &reply) {
  if (!peers[slot].subConsumer) { fail(reply, "consumer not subscribed"); return; }
  PeerJob &j = startJob(slot, JOB_CONSUMER);
  j.consumerUsage = usage;
  j.holdMs = (uint16_t)hold;
}

static void startKey(uint8_t slot, uint8_t usage, uint8_t mods, int hold, JsonDocument &reply) {
  if (!peers[slot].subKeyboard) { fail(reply, "keyboard not subscribed"); return; }
  PeerJob &j = startJob(slot, JOB_KEY);
  j.usage = usage;
  j.mods = mods;
  j.holdMs = (uint16_t)hold;
}

static void handleHome(uint8_t slot, JsonDocument &req, int hold, JsonDocument &reply) {
  const char *via = req["via"] | "";
  if (!strcmp(via, "consumer")) startConsumer(slot, kConsumerAcHome, hold, reply);
  else if (!strcmp(via, "menu")) startConsumer(slot, 0x0040, hold, reply);
  else if (!strcmp(via, "keyboard")) startKey(slot, kKeyH, kModCmd, hold, reply);
  else if (via[0]) fail(reply, "via must be keyboard, consumer or menu");
  else if (!peers[slot].subKeyboard && peers[slot].subConsumer) startConsumer(slot, kConsumerAcHome, hold, reply);
  else startKey(slot, kKeyH, kModCmd, hold, reply);
}

static JsonVariant usageArg(JsonDocument &req) {
  if (!req["usage"].isNull()) return req["usage"];
  if (!req["key"].isNull()) return req["key"];
  return req["name"];
}

static void handleKey(uint8_t slot, JsonDocument &req, JsonDocument &reply) {
  const int hold = intArg(req, "holdMs", 40, 8, 2000);
  uint8_t mods = 0;
  if (!readMods(req["mods"], mods)) { fail(reply, "bad mods"); return; }
  JsonVariant u = usageArg(req);
  const long n = numberArg(u);
  if (n == kConsumerAcHome) { startConsumer(slot, kConsumerAcHome, hold, reply); return; }
  if (n >= 0) {
    if (n > KEY_USAGE_MAX) { fail(reply, "usage out of range (0..101)"); return; }
    if (n == 0 && !mods) { fail(reply, "missing usage"); return; }
    startKey(slot, (uint8_t)n, mods, hold, reply);
    return;
  }
  if (u.isNull()) {
    if (mods) startKey(slot, 0, mods, hold, reply);
    else fail(reply, "missing usage");
    return;
  }
  if (!u.is<const char *>()) { fail(reply, "bad usage"); return; }
  String name = u.as<const char *>();
  if (name.length() > 1) { name.trim(); name.toLowerCase(); }
  if (!takeMods(name, mods)) { fail(reply, "bad mods"); return; }
  if (name == "home") {
    if (mods) startKey(slot, 0x4A, mods, hold, reply);  // e.g. shift+home selects text
    else handleHome(slot, req, hold, reply);
    return;
  }
  uint8_t usage = (uint8_t)lookup(kKeyNames, name);
  uint8_t shift = 0;
  if (!usage && name.length() == 1 && asciiToUsage(name[0], usage, shift)) mods |= shift;
  if (usage) { startKey(slot, usage, mods, hold, reply); return; }
  const uint16_t c = lookup(kConsumerNames, name);
  if (c) { startConsumer(slot, c, hold, reply); return; }
  fail(reply, "unknown key");
}

static void handleConsumer(uint8_t slot, JsonDocument &req, JsonDocument &reply) {
  const int hold = intArg(req, "holdMs", 40, 8, 2000);
  JsonVariant u = usageArg(req);
  long n = numberArg(u);
  if (n < 0 && u.is<const char *>()) {
    String name = u.as<const char *>();
    name.trim();
    name.toLowerCase();
    n = lookup(kConsumerNames, name);
  }
  if (n <= 0 || n > CONSUMER_USAGE_MAX) { fail(reply, "bad consumer usage"); return; }
  startConsumer(slot, (uint16_t)n, hold, reply);
}

static void handleTouch(uint8_t slot, const String &op, JsonDocument &req, JsonDocument &reply) {
  LinkState &p = peers[slot];
  if (!p.subTouch) { fail(reply, "touch not subscribed"); return; }
  if (!liftOk(req)) { fail(reply, "lift is always staged"); return; }
  if (ble_att_mtu(p.connHandle) < kMinMtu) { fail(reply, "mtu too small"); return; }

  if (op == "touch_swipe") {
    static const char *const names[] = {"x1", "y1", "x2", "y2"};
    uint16_t c[4];
    if (const char *err = readCoords(req, names, c, 4)) { fail(reply, err); return; }
    if (p.touch == TS_DOWN) { fail(reply, "touch already down"); return; }
    const int ms = intArg(req, "ms", 260, 30, 10000);
    int steps = intArg(req, "steps", 18, 2, 200);
    if (steps > ms / 8) steps = ms / 8;  // at least 8 ms between reports
    PeerJob &j = startJob(slot, JOB_SWIPE);
    j.x1 = c[0]; j.y1 = c[1]; j.x2 = c[2]; j.y2 = c[3];
    j.ms = (uint16_t)ms;
    j.steps = (uint16_t)steps;
    return;
  }

  static const char *const names[] = {"x", "y"};
  uint16_t c[2];
  if (const char *err = readCoords(req, names, c, 2)) { fail(reply, err); return; }
  const bool move = op == "touch_move";
  if (move && p.touch != TS_DOWN) { fail(reply, "touch not down"); return; }
  if (!move && p.touch == TS_DOWN) { fail(reply, "touch already down"); return; }

  if (op == "touch_tap") {
    PeerJob &j = startJob(slot, JOB_TAP);
    j.x1 = c[0]; j.y1 = c[1];
    j.holdMs = (uint16_t)intArg(req, "holdMs", 45, 10, 10000);
    return;
  }
  if (!touchPress(p, c[0], c[1], kDirectWaitMs)) { p.txDrops++; fail(reply, "notify failed"); return; }
  reply["ok"] = true;
  reply["x"] = c[0];
  reply["y"] = c[1];
}

static void handleTouchUp(LinkState &p, JsonDocument &req, JsonDocument &reply) {
  if (p.job.type != JOB_NONE) { fail(reply, "peer busy"); return; }
  if (!liftOk(req)) { fail(reply, "lift is always staged"); return; }
  const bool wasDown = p.touch == TS_DOWN;
  touchRelease(p, p.subTouch);
  reply["wasDown"] = wasDown;
  // The empty frame that follows a delivered lift goes out from loop().
  const bool delivered = p.touch == TS_UP || (p.touch == TS_CLEAR && p.touchLifted);
  if (delivered) reply["ok"] = true;
  else {
    fail(reply, p.subTouch ? "release pending" : "touch not subscribed");
    reply["pendingRelease"] = p.pending_release;
  }
}

static void handleAdmin(const String &op, String who, JsonDocument &req, JsonDocument &reply) {
  if (op == "lock" || op == "unlock") {
    locked = op == "lock" ? (req["enabled"] | true) : false;
    pairWindowOpen = false;
  } else if (op == "pair_window") {
    const uint32_t secs = (uint32_t)intArg(req, "seconds", 120, 0, 300);
    pairWindowUntil = millis() + secs * 1000;
    pairWindowOpen = secs > 0;
    reply["seconds"] = secs;
  } else {
    if (!who.length()) { fail(reply, "peer required"); return; }
    who.toLowerCase();
    if (LinkState *c = peerByAddress(who)) who = c->idAddr;
    for (int i = NimBLEDevice::getNumBonds() - 1; i >= 0; i--) {
      NimBLEAddress addr = NimBLEDevice::getBondedAddress(i);
      char text[18];
      fmtAddrLower(addr, text);
      if (who != text) continue;
      const int rc = unpairBond(addr);
      drainBleEvents();
      syncAdvertising();
      if (rc != 0) { fail(reply, "unpair failed"); reply["rc"] = rc; return; }
      fillStatus(reply);
      return;
    }
    fail(reply, "bond not found");
    return;
  }
  syncAdvertising();
  fillStatus(reply);
}

// Fills `reply`, or starts a job on the target peer and leaves `reply` without "ok".
static void dispatch(JsonDocument &req, JsonDocument &reply) {
  const String op = req["op"] | "";
  String peerArg = req["peer"] | "";
  peerArg.trim();

  if (op == "lock" || op == "unlock" || op == "pair_window" || op == "forget") {
    handleAdmin(op, peerArg, req, reply);
    return;
  }
  if (op == "set_expected_peers" || op == "set_os") {
    handleTuning(op, peerArg, req, reply);
    return;
  }
  if (peerArg.length()) {
    LinkState *p = peerByAddress(peerArg);
    if (!p) { fail(reply, "peer not connected"); reply["peer"] = peerArg; return; }
    activePeer = (uint8_t)(p - peers);
  }
  if (op == "status" || op == "ping" || op == "select") { fillStatus(reply); return; }
  if (op == "reboot") { reply["ok"] = true; emit(reply); delay(50); ESP.restart(); return; }
  if (op == "reset") {
    bool aborted = false;
    uint8_t pending = 0;
    for (uint8_t i = 0; i < kMaxPeers; i++) {
      if (!peers[i].connected || (peerArg.length() && i != activePeer)) continue;
      aborted |= resetPeer(i);
      pending |= peers[i].pending_release;
    }
    reply["ok"] = true;
    if (aborted) reply["aborted"] = true;
    if (pending) reply["pendingRelease"] = pending;
    return;
  }

  const bool input = sendsInput(op);
  if (!input && op != "touch_up") { fail(reply, "unknown op"); return; }

  const uint8_t tgt = activePeer;
  LinkState &p = peers[tgt];
  if (!p.connected) { fail(reply, "not connected"); return; }
  if (!input) { handleTouchUp(p, req, reply); return; }

  const uint32_t age = millis() - p.connectedAt;
  if (age < kPeerSettleMs) {
    fail(reply, "peer settling");
    reply["waitMs"] = kPeerSettleMs - age;
    return;
  }
  if (!readyFor(tgt)) { fail(reply, "not subscribed"); return; }
  // No new input mixes with a running job or overtakes an owed release.
  if (p.job.type == JOB_NONE) retryReleases(p, true);
  if (p.job.type != JOB_NONE || releasable(p)) { fail(reply, "peer busy"); return; }

  if (op.startsWith("touch_")) handleTouch(tgt, op, req, reply);
  else if (op == "key" || op == "name") handleKey(tgt, req, reply);
  else if (op == "home") handleHome(tgt, req, intArg(req, "holdMs", 40, 8, 2000), reply);
  else if (op == "consumer") handleConsumer(tgt, req, reply);
  else if (op == "text") {
    if (!p.subKeyboard) { fail(reply, "keyboard not subscribed"); return; }
    if (!req["text"].is<const char *>()) { fail(reply, "missing text"); return; }
    PeerJob &j = startJob(tgt, JOB_TEXT);
    j.text = req["text"].as<const char *>();
    j.holdMs = (uint16_t)intArg(req, "holdMs", kTextHoldMs, 8, 40);
    j.gapMs = (uint8_t)intArg(req, "gapMs", kTextGapMs, 0, 250);
  }
}

static void handle(const String &raw) {
  JsonDocument req;
  JsonDocument reply;
  DeserializationError err = deserializeJson(req, raw);
  if (err) {
    if (raw == "status") { fillStatus(reply); emit(reply); return; }
    salvageId(raw, reply);
    fail(reply, "bad json");
    reply["detail"] = err.c_str();
    emit(reply);
    return;
  }
  if (!req.is<JsonObject>()) { fail(reply, "bad json"); emit(reply); return; }
  currentReqId = "";
  if (!req["id"].isNull()) {
    reply["id"] = req["id"];
    serializeJson(req["id"], currentReqId);
  }
  dispatch(req, reply);
  if (!reply["ok"].isNull()) emit(reply);
  else advanceJob(activePeer);  // first report goes out now; the job answers later
}

// --- Identity ---

// iOS caches the report map per bonded device, not per name. A static random address
// derived from the factory MAC and the map hash makes every map a new device.
static void setupIdentity(const ble_addr_t &factory) {
#if FARM_OWN_ADDR
  uint32_t h = kReportLayout.hash;
  for (int i = 0; i < 6; i++) {
    h = (h ^ factory.val[i]) * 16777619u;
    ownAddr[i] = (uint8_t)(factory.val[i] ^ (h >> 16));
  }
  ownAddr[5] |= 0xC0;  // static random
  ownAddrSet = NimBLEDevice::setOwnAddr(ownAddr) && NimBLEDevice::setOwnAddrType(BLE_OWN_ADDR_RANDOM);
#else
  (void)factory;
#endif
  // Bonds left by other firmware (or another map) point at stale CCCD handles.
  const uint32_t tag = (kReportLayout.hash ^ (ownAddrSet ? 0x5A5A5A5Au : 0)) | 1u;
  Preferences prefs;
  if (!prefs.begin("farmtouch", false)) return;
  if (prefs.getUInt("map", 0) != tag) {
    bool clean = true;
    for (int i = NimBLEDevice::getNumBonds() - 1; i >= 0; i--) {
      if (unpairBond(NimBLEDevice::getBondedAddress(i)) == 0) staleBonds++;
      else clean = false;
    }
    if (clean) prefs.putUInt("map", tag);
  }
  prefs.end();
}

void setup() {
  Serial.setRxBufferSize(4096);
  Serial.setTxBufferSize(4096);  // before begin: a long status must not block loop()
  Serial.begin(921600);
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
  Serial.setTxTimeoutMs(0);
#endif
  enableLoopWDT();
  delay(400);
#if CONFIG_IDF_TARGET_ESP32
  esp_bt_controller_mem_release(ESP_BT_MODE_CLASSIC_BT);  // HOGP is BLE only
#endif

  // Registered before init so the store overflow hook is ours from the start.
  static DeviceCallbacks deviceCb;
  NimBLEDevice::setDeviceCallbacks(&deviceCb);

  bleEvtQueue = xQueueCreate(kBleEvtCap, sizeof(BleEvt));
  if (!bleEvtQueue) { delay(100); ESP.restart(); }

  NimBLEDevice::init(gBleName.c_str());
  growMsysPool();
  NimBLEDevice::setPower(9);  // dBm
  NimBLEDevice::setMTU(kPreferredMtu);  // after init(): ble_att_init() resets it
  // Bonding + Secure Connections, no MITM: Just Works, as iOS bonds HID.
  NimBLEDevice::setSecurityAuth(true, false, true);
  NimBLEDevice::setSecurityIOCap(BLE_HS_IO_NO_INPUT_OUTPUT);

  const ble_addr_t factory = *NimBLEDevice::getAddress().getBase();
  setupIdentity(factory);

  storeReadBase = ble_hs_cfg.store_read_cb;
  storeWriteBase = ble_hs_cfg.store_write_cb;
  hostResetBase = ble_hs_cfg.reset_cb;
  hostSyncBase = ble_hs_cfg.sync_cb;
  hostUp = true;  // init() returns once the host is synced
  ble_hs_cfg.reset_cb = onHostReset;
  ble_hs_cfg.sync_cb = onHostSync;
  ble_hs_cfg.store_read_cb = lockedStoreRead;
  ble_hs_cfg.store_write_cb = pairStoreWrite;

  static ServerCallbacks serverCb;
  server = NimBLEDevice::createServer();
  server->setCallbacks(&serverCb, false);
  server->advertiseOnDisconnect(false);  // loop() resumes it

  static ReportCallbacks reportCb;
  static LedCallbacks ledCb;
  static MapCallbacks mapCb;
  static const uint8_t zero[sizeof(TouchReport)] = {0};
  static_assert(sizeof(zero) >= sizeof(KeyboardReport), "zero buffer");
  hid = new NimBLEHIDDevice(server);
  inTouch = hid->getInputReport(RID_TOUCH);
  inKeyboard = hid->getInputReport(RID_KEYBOARD);
  outLeds = hid->getOutputReport(RID_KEYBOARD);
  inConsumer = hid->getInputReport(RID_CONSUMER);
  inTouch->setValue(zero, sizeof(TouchReport));
  inKeyboard->setValue(zero, sizeof(KeyboardReport));
  outLeds->setValue(zero, 1);
  inConsumer->setValue(zero, sizeof(ConsumerReport));
  inTouch->setCallbacks(&reportCb);
  inKeyboard->setCallbacks(&reportCb);
  inConsumer->setCallbacks(&reportCb);
  outLeds->setCallbacks(&ledCb);
  hid->getReportMap()->setCallbacks(&mapCb);

  hid->setManufacturer(kMfr);
  hid->setPnp(0x02, kVid, kPid, kVersion);
  hid->setHidInfo(0x00, 0x01);
  hid->setReportMap((uint8_t *)FALCON_REPORT_MAP, sizeof(FALCON_REPORT_MAP));
  hid->setBatteryLevel(100);
  server->start();

  // Suffix from the factory MAC, the same one v3.5.0 shows for this board.
  char suffix[9];
  snprintf(suffix, sizeof(suffix), "-%02x%02x%02x", factory.val[2], factory.val[1], factory.val[0]);
  gBleName = String(FARM_BLE_NAME) + suffix;
  NimBLEDevice::setDeviceName(gBleName.c_str());

  NimBLEAdvertising *adv = NimBLEDevice::getAdvertising();
  adv->enableScanResponse(true);
  adv->setAppearance(0x03C1);
  adv->addServiceUUID(hid->getHidService()->getUUID());
  adv->setName(gBleName.c_str());
  adv->setMinInterval(0x20);
  adv->setMaxInterval(0x40);
  adv->start();

  JsonDocument boot;
  boot["event"] = "boot";
  fillStatus(boot);
  emit(boot);
}

static constexpr uint8_t kMaxCmdsPerTick = 4;
static constexpr size_t kMaxLine = 1024;
static String line;
static bool lineOverflow = false;

static void pollSerial() {
  uint8_t handled = 0;
  while (handled < kMaxCmdsPerTick && Serial.available()) {
    const char c = (char)Serial.read();
    if (c == '\n') {
      if (lineOverflow) {
        JsonDocument reply;
        salvageId(line, reply);
        fail(reply, "line too long");
        emit(reply);
        handled++;
      } else {
        line.trim();
        if (line.length()) {
          drainBleEvents();
          handle(line);
          handled++;
        }
      }
      line = "";
      lineOverflow = false;
    } else if (c != '\r' && !lineOverflow) {
      if (line.length() >= kMaxLine) lineOverflow = true;
      else line += c;
    }
  }
}

void loop() {
  feedLoopWDT();
  drainBleEvents();
  for (uint8_t i = 0; i < kMaxPeers; i++) advanceJob(i);
  pollSerial();
  drainBleEvents();
  if (pairWindowOpen && due(millis(), pairWindowUntil)) pairWindowOpen = false;

  for (uint8_t i = 0; i < kMaxPeers; i++) {
    LinkState &p = peers[i];
    if (!p.connected) continue;
    if (p.pending_release && p.job.type == JOB_NONE) retryReleases(p, false);
    if (!pairingAllowed() && !(p.encrypted && p.bonded) && millis() - p.connectedAt > kStrangerGraceMs) {
      rejectedStrangers++;
      p.connectedAt = millis();
      eventFor(i, "stranger-rejected");
      server->disconnect(p.connHandle);
      continue;
    }
    if (!readyFor(i) && p.connectedAt && millis() - p.connectedAt > 15000) {
      recoveries++;
      p.connectedAt = millis();  // one attempt per 15 s
      eventFor(i, "recover-unstick");
      server->disconnect(p.connHandle);
    }
    serviceMtu(p, millis());
    serviceConnParams(p, millis());
  }

  if (millis() - lastAdvCheck > 2000) {
    lastAdvCheck = millis();
    syncAdvertising();
    if (countConnected() == 0 && !NimBLEDevice::getAdvertising()->isAdvertising()) {
      if (++advFails >= 8) {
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
