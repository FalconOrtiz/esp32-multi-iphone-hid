// Falcon HID dongle — ESP32-S3 (USB-C) BLE HOGP: keyboard + mouse + consumer.
// NimBLE-Arduino 2.x directly (no T-vK). The host owns all intelligence
// (layouts, absolute pointer, calibration); this firmware only emits raw reports.
//
// Pair FROM the iPhone: Settings → Bluetooth → Farm Keyboard. Just Works, bonded.
// VoiceOver stays off. AssistiveTouch must be ON on iOS for the pointer to show.
//
// USB serial 115200, one JSON object per line. Every request may carry "id";
// the reply echoes it. Unsolicited lines carry "event".
//   {"op":"status"}
//   {"op":"key","usage":4,"mods":2,"holdMs":40}      one press+release
//   {"op":"keys","usages":[4,5],"mods":0}             chord
//   {"op":"press","usage":4,"mods":0} / {"op":"release"}
//   {"op":"text","text":"Hola"}                        US ASCII, host may pre-map instead
//   {"op":"mouse","dx":-5,"dy":10,"wheel":0,"buttons":0}
//   {"op":"click","button":1,"holdMs":60} / {"op":"down","button":1} / {"op":"up"}
//   {"op":"consumer","usage":184,"holdMs":40}          0xB8 = Eject (toggles iOS soft keyboard)
//   {"op":"unpair"}  {"op":"reset"}  {"op":"ping"}
// Toque nativo (status: "tapOnce":1 y "boot"): esquina, recorrido y pulsacion en una orden.
//   {"op":"tap","order":N,"boot":B,"pin":8,"pinCounts":4000,"settleMs":45,
//    "dx":200,"dy":400,"step":16,"delayMs":9,"holdMs":60}
// "order" (tap, click, flick): numero unico por toque. Cada numero se ejecuta como mucho
// una vez desde este arranque; repetirlo devuelve el resultado guardado. Con "ask":true
// nunca ejecuta: si el numero no habia llegado, queda anulado.
// Seguridad (solo por USB; el candado viene puesto de fabrica y se guarda en flash):
//   {"op":"lock","enabled":true}      solo ordenes por USB y ningun emparejamiento nuevo
//   {"op":"pair_window","seconds":120} admite un telefono nuevo durante ese rato (0 = cerrar)
//   {"op":"forget","peer":"aa:.."}    borra el emparejamiento de un telefono
//   {"op":"group","name":"Group A"}   nombre del grupo que sirve este dongle
//   {"op":"wol","mac":"YOUR_PC_MAC"}   magic packet (WiFi STA, then off)
//   {"op":"disconnect"}                      drop current BLE host, keep advertising
//   {"op":"allow","peer":"aa:bb:cc:dd:ee:ff"} whitelist one peer (empty = anyone)
//   legacy: {"op":"name","name":"tab"}

#include <Arduino.h>
#include <ArduinoJson.h>
#include <NimBLEDevice.h>
#include <NimBLEHIDDevice.h>
#include <Preferences.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#if CONFIG_IDF_TARGET_ESP32
#include "esp_bt.h"
#endif
#if __has_include("secrets.h")
#include "secrets.h"
#endif
#ifndef TARGET_MAC
#define TARGET_MAC "YOUR_PC_MAC"
#endif
#ifndef WIFI_SSID
#define WIFI_SSID ""
#endif
#ifndef WIFI_PASSWORD
#define WIFI_PASSWORD ""
#endif

#include "report_map.h"

#if __has_include("ble_name.h")
#include "ble_name.h"
#endif
#ifndef FARM_BLE_NAME
#define FARM_BLE_NAME "Farm Keyboard"
#endif

String gBleName = FARM_BLE_NAME;
static const char *kMfr = "IRE Falcon";
static const uint16_t kVid = 0xFFFF;
static const uint16_t kPid = 0x0002;
static const uint16_t kVersion = 0x0302;
static const char *kFirmware = "falcon-hid-dongle/3.4.2";
// IreOS Agent Remote Mode GATT Service (f41c0001-...):
//  - f41c0002 (READ|NOTIFY): 1 Hz keepalive keeps IreOS Agent alive in iOS background (zero Screen Recording)
//  - f41c0003 (WRITE|WRITE_NR): Direct BLE JSON-line command ingress from iPhone (no PC/USB needed!)
//  - f41c0004 (NOTIFY): Direct BLE JSON-line reply egress to iPhone
static const char *kKeepaliveSvcUuid = "f41c0001-7e52-4b1a-9a40-10e500000000";
static const char *kKeepaliveChrUuid = "f41c0002-7e52-4b1a-9a40-10e500000000";
static const char *kRemoteCmdChrUuid = "f41c0003-7e52-4b1a-9a40-10e500000000";
static const char *kRemoteRepChrUuid = "f41c0004-7e52-4b1a-9a40-10e500000000";
static const uint16_t kTcpBridgePort = 7300;
static WiFiUDP wolUdp;
static WiFiServer tcpServer(kTcpBridgePort);
static WiFiClient tcpClient;
static Preferences prefs;
static bool wifiRemoteEnabled = false;
static String wifiSsid;
static String wifiPass;
static uint32_t lastWifiCheckMs = 0;

// --- Candado: ordenes solo por USB y solo los telefonos ya emparejados ---
static constexpr uint32_t kStrangerGraceMs = 8000;  // un telefono conocido cifra en 1-2 s
static volatile bool locked = true;
static volatile bool pairWindowOpen = false;
static uint32_t pairWindowUntil = 0;
static String groupName;
static volatile uint32_t rejectedPairings = 0;
static volatile uint32_t rejectedCommands = 0;
static uint32_t rejectedStrangers = 0;
static ble_store_read_fn *storeReadBase = nullptr;
static ble_hs_reset_fn *hostResetBase = nullptr;
static ble_hs_sync_fn *hostSyncBase = nullptr;
static volatile bool hostUp = false;  // falso mientras NimBLE restaura identidades tras un reset
static uint32_t lastAdvCheck = 0;
static uint32_t lastHeartbeatMs = 0;
static uint32_t heartbeatTick = 0;
static uint8_t advFails = 0;
static uint16_t recoveries = 0;

static NimBLEServer *server;
static NimBLEHIDDevice *hid;
static NimBLECharacteristic *inKeyboard;
static NimBLECharacteristic *inMouse;
static NimBLECharacteristic *inConsumer;
static NimBLECharacteristic *outLeds;
static NimBLECharacteristic *keepaliveChr;
static NimBLECharacteristic *remoteCmdChr;
static NimBLECharacteristic *remoteRepChr;

// Sink de respuesta: por donde vuelve el JSON (USB serie, GATT BLE, o TCP Wi-Fi).
enum ReplySink : uint8_t { SINK_SERIAL = 0, SINK_BLE = 1, SINK_TCP = 2 };

// --- Fase 3: trabajo HID no bloqueante por peer (concurrencia real de 3 iPhones) ---
// Cada orden con temporizacion (text/key/keys/glide/flick/click/consumer/eject) se
// convierte en un job que `loop()` avanza con millis() sin delay(). Un peer con job
// activo responde "peer busy" a la siguiente orden hasta terminar el job en curso.
enum PeerJobType : uint8_t {
  JOB_NONE = 0,
  JOB_KEY,      // key/keys/name: press -> hold -> release
  JOB_TEXT,     // text: press/hold/release/gap por caracter, presupuesto 4000 ms
  JOB_GLIDE,    // glide: pasos DDA de raton con gap, sin press/release
  JOB_FLICK,    // flick: press -> 10 ms -> pasos DDA -> release
  JOB_CLICK,    // click: press -> hold (min 60) -> release
  JOB_CONSUMER, // consumer: usage -> hold -> 0
  JOB_EJECT,    // eject: 0x00B8 -> 40 ms -> 0
  JOB_TAP       // tap: esquina -> pausa -> pasos DDA -> press -> hold -> release
};

// --- Ordenes numeradas: cada numero se ejecuta como mucho una vez ---
// Solo en RAM. "boot" cambia en cada arranque, y una orden con el "boot" de antes se
// rechaza: asi un reinicio no puede repetir un toque que ya se habia dado.
enum OrderState : uint8_t { ORDER_RUNNING = 1, ORDER_DONE = 2 };
struct OrderSlot {
  uint64_t order = 0;
  uint32_t fp = 0;
  uint8_t state = 0;
  bool ok = false;
  bool touched = false;
};
static constexpr size_t kOrderSlots = 48;
static OrderSlot orderLog[kOrderSlots];
static size_t orderNext = 0;
static uint64_t orderFloor = 0;  // mayor numero ya olvidado: de ahi abajo no se admite nada
static uint32_t bootId = 1;

struct PeerJob {
  PeerJobType type = JOB_NONE;
  uint8_t phase = 0;
  uint64_t reqId = 0;           // id del request para el reply correlacionado (0 = sin id)
  ReplySink sink = SINK_SERIAL; // sink de origen donde vuelve el reply
  uint8_t slot = 0;             // peer dueno de este job
  // key / keys / click / consumer / eject
  uint8_t usages[6] = {0};
  uint8_t usageCount = 0;
  bool keysMode = false;        // true = reply con "n"; false = reply con "usage"+"mods"
  uint8_t mods = 0;
  uint8_t button = 0;
  uint16_t consumerUsage = 0;  // usage de 16 bits para JOB_CONSUMER
  uint16_t holdMs = 40;
  // tap y orden numerada
  uint64_t order = 0;          // 0 = orden sin numero
  bool touched = false;        // true = ya se envio la pulsacion al telefono
  uint8_t pinLeft = 0;
  uint16_t pinCounts = 0;
  uint16_t settleMs = 0;
  // text
  String text;
  size_t idx = 0;
  uint8_t gapMs = 12;
  uint16_t typed = 0;
  String skipped;
  bool budgetHit = false;
  uint32_t startAt = 0;
  // glide / flick
  int dx = 0;
  int dy = 0;
  uint8_t step = 16;
  uint16_t stepsDone = 0;
  uint16_t totalSteps = 0;
  int ax = 0;
  int ay = 0;
  bool stalled = false;
  uint32_t stalledSince = 0;
  // timing y resultado acumulado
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
  bool subKeepalive = false;
  bool subRemoteRep = false;
  uint16_t connHandle = BLE_HS_CONN_HANDLE_NONE;
  char idAddr[18] = {0};    // identidad permanente (resuelta via IRK); estable ante RPA
  char otaAddr[18] = {0};   // direccion OTA actual (RPA rotativa de iOS)
  uint8_t kbReport[8] = {0};  // reporte de teclado PROPIO de este peer
  uint8_t mouseButtons = 0;   // botones de raton PROPIOS de este peer
  uint8_t leds = 0;
  uint32_t connectedAt = 0;
  uint32_t pressReleaseAt = 0;   // auto-release de press_for (por peer)
  uint32_t connParamsAt = 0;     // momento diferido para pedir connParams
  bool connParamsSent = false;
  uint16_t connIntervalUnits = 0; // en pasos de 1.25 ms
  uint16_t mtu = 23;
  uint32_t notifyOk = 0;
  uint32_t notifyFail = 0;
  int lastNotifyRc = 0;
  PeerJob job;  // Fase 3: trabajo HID en curso (no bloqueante)
};

// --- Multi-bond: varios iPhones conectados al MISMO dongle a la vez ---
// `peers[]` guarda hasta kMaxPeers conexiones BLE independientes. Cada orden HID
// se enruta por slot explicito (`activePeer` = objetivo de la orden serie actual);
// no hay macro alias para evitar carreras Core0/Core1 sobre el peer "activo".
static constexpr uint8_t kMaxPeers = 3;
static LinkState peers[kMaxPeers];
static uint8_t activePeer = 0;                                // slot objetivo de la orden actual
static uint16_t lastBleWriterHandle = BLE_HS_CONN_HANDLE_NONE; // sink de respuesta para cmds BLE
static portMUX_TYPE peersMux = portMUX_INITIALIZER_UNLOCKED;  // protege peers[] (Core0 callbacks vs Core1 loop)

// Contador de desbordes del store NVS de CCCDs. Con build_opt.h (MAX_CCCDS=48)
// deberia quedar en 0; si crece, el 2/3er iPhone esta expulsando bonds via
// ble_gap_unpair_oldest_except (la causa raiz del 1er iPhone que "se cae").
static volatile uint32_t storeOverflows = 0;

// Cola de eventos Core0 -> Core1: ningun callback NimBLE toca Serial directamente
// (intercalaba bytes con las respuestas de loop() y corrompia las linhas JSON).
static constexpr size_t kEvtQueueCap = 24;
static String evtQueue[kEvtQueueCap];
static volatile size_t evtQHead = 0;
static volatile size_t evtQTail = 0;
static portMUX_TYPE evtQMux = portMUX_INITIALIZER_UNLOCKED;

static bool pairingAllowed() { return !locked || pairWindowOpen; }

// NimBLE recorre las claves de los telefonos (direccion ANY) en dos casos: al arrancar,
// para restaurar identidades, y al recibir una peticion de emparejamiento, para ver si
// queda sitio. Un error en el segundo rechaza la peticion antes de crear claves y antes
// de borrar un emparejamiento repetido. Reconectar un telefono conocido busca por su
// direccion y no pasa por aqui.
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

// MAC permanente (resuelta via IRK) vs RPA actual. idAddr es estable entre
// reconexiones; otaAddr rota. Ambas se guardan en minusculas (17 chars + NUL).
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
  // Normaliza a minusculas y busca contra idAddr (permanente) u otaAddr (RPA actual).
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

// Thread-safe command ring buffer so BLE GATT onWrite never blocks inside NimBLE callback task.
static ReplySink activeSink = SINK_SERIAL;
static constexpr size_t kBleQueueCap = 12;
static String bleCmdQueue[kBleQueueCap];
static volatile size_t bleQHead = 0;
static volatile size_t bleQTail = 0;
static portMUX_TYPE bleQMux = portMUX_INITIALIZER_UNLOCKED;

static bool enqueueBleCmd(const String &cmd) {
  bool ok = false;
  portENTER_CRITICAL(&bleQMux);
  size_t next = (bleQHead + 1) % kBleQueueCap;
  if (next != bleQTail) {
    bleCmdQueue[bleQHead] = cmd;
    bleQHead = next;
    ok = true;
  }
  portEXIT_CRITICAL(&bleQMux);
  return ok;
}

static bool dequeueBleCmd(String &out) {
  bool ok = false;
  portENTER_CRITICAL(&bleQMux);
  if (bleQTail != bleQHead) {
    out = bleCmdQueue[bleQTail];
    bleCmdQueue[bleQTail] = "";
    bleQTail = (bleQTail + 1) % kBleQueueCap;
    ok = true;
  }
  portEXIT_CRITICAL(&bleQMux);
  return ok;
}

static String line;
static String tcpLine;

static void emit(JsonDocument &doc) {
  String out;
  serializeJson(doc, out);
  if (activeSink == SINK_BLE) {
    LinkState *w = peerByHandle(lastBleWriterHandle);
    if (w && w->subRemoteRep && remoteRepChr) {
      remoteRepChr->setValue((uint8_t *)out.c_str(), out.length());
      remoteRepChr->notify(lastBleWriterHandle);
    }
    // Mirror compact reply to USB Serial when attached for diagnostics.
    Serial.println(out);
    return;
  }
  if (activeSink == SINK_TCP) {
    if (tcpClient && tcpClient.connected()) {
      tcpClient.println(out);
    }
    return;
  }
  Serial.println(out);
}

// Evento desde un callback NimBLE (Core 0): se encola y loop() (Core 1) lo
// imprime por Serial. Ningun callback toca Serial directamente (intercalaba
// bytes con las respuestas de loop y corrompia las linhas JSON de UART0).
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

// Advertising adaptativo: 0 peers = rapido (20-40 ms, detectable al instante);
// 1..kMaxPeers-1 = moderado (100-200 ms, el 2/3er iPhone lo ve sin saturar la
// radio de los enlaces activos); kMaxPeers = apagado (100% airtime para los 3).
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

// Slot de esta conexion; lo crea si aun no existe. Un iPhone con bond puede cifrar y
// restaurar sus suscripciones ANTES de que NimBLE entregue onConnect: el primer evento
// que llegue crea el slot y los siguientes lo reutilizan sin borrarlo.
static LinkState *adoptPeer(NimBLEConnInfo &info) {
  uint16_t h = info.getConnHandle();
  if (LinkState *known = peerByHandle(h)) return known;
  uint8_t slot = kMaxPeers;
  for (uint8_t i = 0; i < kMaxPeers; i++) if (!peers[i].connected) { slot = i; break; }
  if (slot == kMaxPeers) return nullptr; // lleno: NUNCA pisa a otro peer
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
  peers[slot].connParamsAt = now + 1500; // connParams diferidos (tras SMP/discovery)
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
    // No secuestrar la sesion activa: solo cambiar el objetivo si el peer activo
    // no esta conectado/suscrito (evita desviar teclas del 1er iPhone al conectar el 2o).
    if (!readyFor(activePeer)) activePeer = slot;
    advFails = 0;
    eventFor(slot, "connected");
    syncAdvertising(); // reanudar anuncio si quedan slots libres (multi-bond)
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
    // NimBLE restarts advertising after this callback (advertiseOnDisconnect).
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
    // Una baja llega tambien al desconectar: no debe crear un slot fantasma.
    LinkState *p = on ? adoptPeer(info) : peerByHandle(info.getConnHandle());
    if (!p) return;
    const char *chrName = chr == inKeyboard ? "keyboard" : chr == inMouse ? "mouse" :
                          chr == inConsumer ? "consumer" : chr == keepaliveChr ? "keepalive" :
                          chr == remoteRepChr ? "remote_rep" : "other";
    uint16_t rid = chr == inKeyboard ? RID_KEYBOARD : chr == inMouse ? RID_MOUSE :
                   chr == inConsumer ? RID_CONSUMER : 0;
    portENTER_CRITICAL(&peersMux);
    if (chr == inKeyboard) p->subKeyboard = on;
    else if (chr == inMouse) p->subMouse = on;
    else if (chr == inConsumer) p->subConsumer = on;
    else if (chr == keepaliveChr) p->subKeepalive = on;
    else if (chr == remoteRepChr) p->subRemoteRep = on;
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

// Callbacks de dispositivo: cuenta los desbordes del store NVS de CCCDs y registra
// el ultimo obj_type. Se registra ANTES de NimBLEDevice::init (ver setup).
class DeviceCallbacks : public NimBLEDeviceCallbacks {
public:
  int onStoreStatus(struct ble_store_status_event *event, void *arg) override {
    if (event->event_code == BLE_STORE_EVENT_OVERFLOW) {
      storeOverflows++;
    }
    return NimBLEDeviceCallbacks::onStoreStatus(event, arg);
  }
};

// Envio HID directo por peer con validacion REAL de notify(): payload propio en
// os_mbuf (sin buffer compartido), espera a que la cola se vacie (los 3 peers
// comparten mbufs; un release perdido deja la tecla o el dedo pulsados), y
// contador notifyOk/notifyFail por peer (cero falsos "ok: true").
static const uint32_t kNotifyWaitMs = 90;  // 3 intervalos de conexion de 30 ms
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

static bool parseMacStr(const char *s, uint8_t out[6]) {
  unsigned int b[6];
  if (sscanf(s, "%02x:%02x:%02x:%02x:%02x:%02x",
             &b[0], &b[1], &b[2], &b[3], &b[4], &b[5]) != 6 &&
      sscanf(s, "%02x-%02x-%02x-%02x-%02x-%02x",
             &b[0], &b[1], &b[2], &b[3], &b[4], &b[5]) != 6) {
    return false;
  }
  for (int i = 0; i < 6; i++) out[i] = static_cast<uint8_t>(b[i]);
  return true;
}

static bool sendMagicPacket(const char *macStr) {
  uint8_t mac[6];
  if (!parseMacStr(macStr, mac)) return false;
  if (strlen(WIFI_SSID) == 0) return false;
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  uint32_t start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 12000) {
    delay(200);
  }
  if (WiFi.status() != WL_CONNECTED) {
    WiFi.disconnect(true, true);
    WiFi.mode(WIFI_OFF);
    return false;
  }
  uint8_t pkt[102];
  memset(pkt, 0xFF, 6);
  for (int i = 0; i < 16; i++) memcpy(pkt + 6 + i * 6, mac, 6);
  wolUdp.begin(9);
  IPAddress bcast(255, 255, 255, 255);
  for (int n = 0; n < 3; n++) {
    wolUdp.beginPacket(bcast, 9);
    wolUdp.write(pkt, sizeof(pkt));
    wolUdp.endPacket();
    wolUdp.beginPacket(bcast, 7);
    wolUdp.write(pkt, sizeof(pkt));
    wolUdp.endPacket();
    delay(80);
  }
  wolUdp.stop();
  WiFi.disconnect(true, true);
  WiFi.mode(WIFI_OFF);
  return true;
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
  doc["tapOnce"] = 1;
  doc["boot"] = bootId;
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
  // Multi-bond: lista completa de iPhones conectados al dongle.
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
  doc["voiceover"] = "off";
  doc["remoteBleCmd"] = !locked;
  doc["group"] = groupName;
  doc["locked"] = locked;
  doc["pairWindow"] = pairWindowOpen;
  doc["rejectedPairings"] = rejectedPairings;
  doc["rejectedCommands"] = rejectedCommands;
  doc["rejectedStrangers"] = rejectedStrangers;
  doc["subKeepalive"] = a.subKeepalive;
  doc["subRemoteRep"] = a.subRemoteRep;
  doc["wifiEnabled"] = wifiRemoteEnabled;
  doc["wifiConnected"] = wifiRemoteEnabled && WiFi.status() == WL_CONNECTED;
  if (wifiRemoteEnabled && WiFi.status() == WL_CONNECTED) {
    doc["wifiIp"] = WiFi.localIP().toString();
    doc["wifiRssi"] = WiFi.RSSI();
    doc["tcpPort"] = kTcpBridgePort;
  }
  doc["recoveries"] = recoveries;
  doc["advFails"] = advFails;
  // Diagnostico de compile-time NimBLE (verifica que build_opt.h se aplico de verdad).
  doc["maxConns"] = CONFIG_BT_NIMBLE_MAX_CONNECTIONS;
  doc["maxBonds"] = CONFIG_BT_NIMBLE_MAX_BONDS;
  doc["maxCccds"] = CONFIG_BT_NIMBLE_MAX_CCCDS;
  doc["storeOverflows"] = storeOverflows;
  doc["freeHeap"] = ESP.getFreeHeap();
  doc["uptimeMs"] = millis();
}

static void startOrStopWifiRemote() {
  if (locked || !wifiRemoteEnabled || wifiSsid.length() == 0) {
    if (tcpClient) tcpClient.stop();
    tcpServer.stop();
    WiFi.disconnect(true, true);
    WiFi.mode(WIFI_OFF);
    return;
  }
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(true); // Modem-sleep saves ~0.35W while keeping TCP bridge responsive.
  WiFi.begin(wifiSsid.c_str(), wifiPass.c_str());
  tcpServer.begin();
  tcpServer.setNoDelay(true);
}

class RemoteCmdCallbacks : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic *chr, NimBLEConnInfo &info) override {
    if (locked) { rejectedCommands++; return; } // con candado, ordenes solo por USB
    lastBleWriterHandle = info.getConnHandle(); // la respuesta vuelve a quien escribio
    std::string val = chr->getValue();
    if (val.empty() || val.size() > 1024) return;
    String s(val.c_str(), val.size());
    s.trim();
    if (s.length()) enqueueBleCmd(s);
  }
};

static void fail(JsonDocument &reply, const char *msg) {
  reply["ok"] = false;
  reply["error"] = msg;
}

// iOS acepta y descarta informes HID en los primeros segundos tras reconectar
// (medido el 25-12: hasta ~6 s tras un corte real). Rechazar es mejor que un "ok" falso.
static const uint32_t kPeerSettleMs = 7000;

static bool sendsInput(const String &op) {
  static const char *const ops[] = {"key", "name", "keys", "press", "text", "press_for", "flick",
                                    "mouse", "glide", "tap", "click", "down", "consumer", "eject"};
  for (const char *o : ops)
    if (op == o) return true;
  return false;
}

static void notReady(JsonDocument &reply) {
  LinkState &a = peers[activePeer];
  fail(reply, a.connected ? "connected but not subscribed yet — wait for iOS to finish pairing"
                          : "not connected — pair Farm Keyboard on the iPhone Bluetooth sheet");
  reply["connected"] = a.connected;
  reply["bonded"] = a.bonded;
}

// --- Fase 3: helpers del planificador no bloqueante por peer ---

static OrderSlot *findOrder(uint64_t order) {
  for (size_t i = 0; i < kOrderSlots; i++) {
    if (orderLog[i].order == order) return &orderLog[i];
  }
  return nullptr;
}

// El mayor numero visto. Saltar solo por encima de orderFloor caeria sobre los numeros
// aun guardados, y un toque nuevo se contestaria con el resultado de otro.
static uint64_t highestOrder() {
  uint64_t top = orderFloor;
  for (const OrderSlot &s : orderLog) if (s.order > top) top = s.order;
  return top;
}

static OrderSlot *addOrder(uint64_t order, uint32_t fp) {
  OrderSlot &s = orderLog[orderNext];
  orderNext = (orderNext + 1) % kOrderSlots;
  if (s.order > orderFloor) orderFloor = s.order;
  s = OrderSlot();
  s.order = order;
  s.fp = fp;
  s.state = ORDER_RUNNING;
  return &s;
}

// Lo que distingue un toque de otro: el mismo numero con otra orden es un error del host.
static uint32_t orderFingerprint(JsonDocument &req, const String &op) {
  String key = op;
  static const char *const fields[] = {"peer", "pin", "dx", "dy", "holdMs", "button"};
  for (const char *f : fields) {
    key += '|';
    key += req[f].as<String>();
  }
  uint32_t h = 2166136261u;
  for (size_t i = 0; i < key.length(); i++) { h ^= (uint8_t)key[i]; h *= 16777619u; }
  return h;
}

// true = la orden numerada ya queda contestada en `reply` y no hay que ejecutar nada.
static bool answerOrder(JsonDocument &req, JsonDocument &reply, const String &op, uint64_t order) {
  reply["order"] = order;
  reply["boot"] = bootId;
  if (op != "tap" && op != "click" && op != "flick") {
    reply["ok"] = false;
    reply["error"] = "op takes no order";
    return true;
  }
  const uint32_t fp = orderFingerprint(req, op);
  if (OrderSlot *s = findOrder(order)) {
    if (s->fp != fp) {
      reply["ok"] = false;
      reply["error"] = "order reused";
      return true;
    }
    if (s->state == ORDER_RUNNING) {
      bool alive = false;
      for (uint8_t i = 0; i < kMaxPeers; i++) {
        alive = alive || (peers[i].job.type != JOB_NONE && peers[i].job.order == order);
      }
      if (alive) {
        reply["ok"] = false;
        reply["running"] = true;
        reply["error"] = "order running";
        return true;
      }
      s->state = ORDER_DONE;  // el telefono se cayo a mitad: no se sabe si llego
      s->touched = true;
    }
    reply["ok"] = s->ok;
    reply["touched"] = s->touched;
    reply["replayed"] = true;
    if (!s->ok) reply["error"] = "order failed";
    return true;
  }
  const char *refuse = nullptr;
  if ((req["boot"] | (uint32_t)0) != bootId) refuse = "boot changed";
  else if (order <= orderFloor) {
    refuse = "order expired";
    reply["floor"] = highestOrder();  // el host salta por encima (reloj atrasado)
  }
  else if (req["ask"] | false) {
    // Se anula el numero: si la orden original llegara despues, ya no se ejecuta.
    addOrder(order, fp)->state = ORDER_DONE;
    refuse = "order unknown";
    reply["unknown"] = true;
  } else if (String(req["peer"] | "").length() == 0 && countConnected() > 1) {
    refuse = "peer required";
  }
  if (!refuse) return false;
  reply["ok"] = false;
  reply["error"] = refuse;
  return true;
}

// Anota la orden en el job recien arrancado. Una orden rechazada antes no se anota.
static void claimOrder(PeerJob &j, JsonDocument &req, const String &op) {
  j.order = req["order"] | (uint64_t)0;
  if (j.order) addOrder(j.order, orderFingerprint(req, op));
}

// Arranca un job si el slot esta libre; false si el peer ya tiene uno en curso.
static bool startJob(uint8_t slot, PeerJobType type, uint64_t reqId, ReplySink sink) {
  LinkState &p = peers[slot];
  if (p.job.type != JOB_NONE) return false;  // peer ocupado
  p.job = PeerJob();
  p.job.type = type;
  p.job.reqId = reqId;
  p.job.sink = sink;
  p.job.slot = slot;
  return true;
}

static void busy(JsonDocument &reply) {
  reply["ok"] = false;
  reply["error"] = "peer busy";
}

// Emite el reply de un job en su sink de origen (recordando el handle BLE del peer).
static void emitOn(ReplySink sink, uint8_t slot, JsonDocument &doc) {
  ReplySink prevSink = activeSink;
  uint16_t prevHandle = lastBleWriterHandle;
  activeSink = sink;
  if (sink == SINK_BLE) lastBleWriterHandle = peers[slot].connHandle;
  emit(doc);
  activeSink = prevSink;
  lastBleWriterHandle = prevHandle;
}

// Un paso DDA de glide/flick; devuelve true si aun quedan pasos pendientes.
static const uint32_t kGlideStallMs = 400;
static bool glideStep(uint8_t slot, PeerJob &j) {
  int i = (int)j.stepsDone + 1;
  int tx = (int)lroundf(((float)j.dx * (float)i) / (float)j.totalSteps);
  int ty = (int)lroundf(((float)j.dy * (float)i) / (float)j.totalSteps);
  int16_t sx = (int16_t)constrain(tx - j.ax, -32767, 32767);
  int16_t sy = (int16_t)constrain(ty - j.ay, -32767, 32767);
  // Cola BLE llena: se repite el mismo paso en el siguiente turno. Avanzar aqui
  // perderia recorrido y dejaria el puntero corto respondiendo ok.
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

// Finaliza el job emitiendo el reply correlacionado (mismos campos que el handler sincrono).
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
    case JOB_TAP:
      doc["steps"] = (int)j.totalSteps;
      doc["touched"] = j.touched;
      break;
    default:
      break;
  }
  if (j.order != 0) {
    if (OrderSlot *s = findOrder(j.order)) {
      s->state = ORDER_DONE;
      s->ok = ok;
      s->touched = j.touched;
    }
    doc["order"] = j.order;
    doc["boot"] = bootId;
    doc["touched"] = j.touched;
  }
  if (j.reqId != 0) doc["id"] = j.reqId;
  emitOn(j.sink, j.slot, doc);
  j.type = JOB_NONE;
  j.phase = 0;
}

// Avanza los jobs de los 3 peers en paralelo (1 paso por peer por iteracion, sin delay()).
static void advanceJobs() {
  uint32_t now = millis();
  for (uint8_t slot = 0; slot < kMaxPeers; slot++) {
    LinkState &p = peers[slot];
    PeerJob &j = p.job;
    if (j.type == JOB_NONE) continue;
    if (!p.connected) {  // peer caido: descarta; una orden numerada se contesta y queda anotada
      if (j.order) finishJob(j, false, "peer dropped");
      j.type = JOB_NONE;
      j.phase = 0;
      continue;
    }
    if ((int32_t)(now - j.nextAt) < 0) continue;  // aun no toca

    switch (j.type) {
      case JOB_KEY: {
        // Press ya emitido al arrancar; aqui soltamos y respondemos.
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
          finishJob(j, ok, nullptr);  // JOB_TEXT anade skipped/error si hubo chars no-ASCII
          break;
        }
        char c = j.text[j.idx];
        uint8_t usage, mods;
        if (!asciiToUsage(c, usage, mods)) {
          j.skipped += c;
          j.idx++;
          j.nextAt = now;  // reintento inmediato con el siguiente caracter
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
        } else {  // phase 2: caracter terminado, avanzar al siguiente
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
        if (j.phase == 1) {  // 10 ms tras el press: arranca el DDA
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
      case JOB_TAP: {
        if (j.phase == 0) {  // esquina: un informe grande por vuelta
          if (j.pinLeft) {
            const int16_t c = -(int16_t)j.pinCounts;
            if (!mouseReport(slot, c, c, 0, 0)) {  // cola llena: se repite
              if (!j.stalled) { j.stalled = true; j.stalledSince = now; }
              if (now - j.stalledSince >= kGlideStallMs) finishJob(j, false, "notify failed");
              break;
            }
            j.stalled = false;
            if (--j.pinLeft == 0) { j.phase = 1; j.nextAt = now + j.settleMs; }
          } else {
            j.phase = 1;
          }
        } else if (j.phase == 1) {  // recorrido
          if (j.totalSteps && glideStep(slot, j)) {
            j.nextAt = now + j.gapMs;
          } else if (!j.okAcc) {
            finishJob(j, false, "notify failed");  // no llego: no se pulsa
          } else {
            j.phase = 2;
            j.nextAt = now + 15;
          }
        } else if (j.phase == 2) {  // press
          p.mouseButtons = (uint8_t)(j.button & 0x07);
          if (!mouseReport(slot, 0, 0, 0)) {
            p.mouseButtons = 0;
            finishJob(j, false, "notify failed");
            break;
          }
          j.touched = true;
          j.phase = 3;
          j.nextAt = now + j.holdMs;
        } else {  // release
          p.mouseButtons = 0;
          bool ok = mouseReport(slot, 0, 0, 0);
          finishJob(j, ok, ok ? nullptr : "notify failed");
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
  // Fase 3: id del request para correlacionar el reply async del job (0 = sin id).
  const uint64_t replyId = req["id"].isNull() ? 0 : req["id"].as<uint64_t>();
  String op = req["op"] | "";
  if (op.length() == 0 && !req["name"].isNull()) op = "name";
  if (op.length() == 0 && !req["text"].isNull()) op = "text";
  if (op.length() == 0 && !req["usage"].isNull()) op = "key";

  const uint64_t order = req["order"] | (uint64_t)0;
  if (order != 0 && answerOrder(req, reply, op, order)) { emit(reply); return; }

  // Enrutado por peer: "peer":"aa:bb:..." fija el objetivo de esta orden (y lo deja selected).
  String peerArg = req["peer"] | "";
  peerArg.trim();
  if (peerArg.length()) {
    LinkState *p = peerByAddress(peerArg);
    if (!p) { fail(reply, "peer not connected"); reply["peer"] = peerArg; emit(reply); return; }
    activePeer = (uint8_t)(p - peers);
  }
  const LinkState &target = peers[activePeer];
  if (sendsInput(op) && target.connected && millis() - target.connectedAt < kPeerSettleMs) {
    fail(reply, "peer settling");
    reply["waitMs"] = kPeerSettleMs - (millis() - target.connectedAt);
    emit(reply);
    return;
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
  if (op == "lock" || op == "pair_window" || op == "forget" || op == "group") {
    if (activeSink != SINK_SERIAL) { fail(reply, "usb only"); emit(reply); return; }
    if (op == "lock") {
      locked = req["enabled"] | true;
      pairWindowOpen = false;
      prefs.begin("ireos", false);
      prefs.putBool("locked", locked);
      prefs.end();
      startOrStopWifiRemote();
    } else if (op == "pair_window") {
      uint32_t secs = req["seconds"] | 120;
      if (secs > 300) secs = 300;
      pairWindowUntil = millis() + secs * 1000;
      pairWindowOpen = secs > 0;
      reply["seconds"] = secs;
    } else if (op == "group") {
      groupName = String((const char *)(req["name"] | "")).substring(0, 32);
      prefs.begin("ireos", false);
      prefs.putString("group", groupName);
      prefs.end();
    } else {
      String target = req["peer"] | "";
      target.toLowerCase();
      bool found = false;
      for (int i = NimBLEDevice::getNumBonds() - 1; i >= 0; i--) {
        NimBLEAddress addr = NimBLEDevice::getBondedAddress(i);
        char text[18];
        fmtAddrLower(addr, text);
        if (target != text) continue;
        found = NimBLEDevice::deleteBond(addr);
      }
      if (!found) { fail(reply, "bond not found"); emit(reply); return; }
    }
    reply["ok"] = true;
    fillStatus(reply);
    emit(reply);
    return;
  }
  if (locked && (op == "unpair" || op == "allow" || op == "wifi_set")) {
    fail(reply, "locked: send {\"op\":\"lock\",\"enabled\":false} over USB first");
    emit(reply);
    return;
  }
  if (op == "unpair") {
    // Desconecta todos los peers y borra todos los bonds (limpieza limpia).
    for (uint8_t i = 0; i < kMaxPeers; i++) {
      if (peers[i].connected) server->disconnect(peers[i].connHandle);
    }
    bool ok = NimBLEDevice::deleteAllBonds();
    reply["ok"] = ok;
    reply["bonds"] = NimBLEDevice::getNumBonds();
    reply["next"] = "Forget 'Farm Keyboard' on the iPhone too, then pair again";
    emit(reply);
    return;
  }
  if (op == "reboot") { reply["ok"] = true; emit(reply); delay(50); ESP.restart(); return; }
  if (op == "wifi_status") {
    reply["ok"] = true;
    reply["enabled"] = wifiRemoteEnabled;
    reply["ssid"] = wifiSsid;
    reply["connected"] = wifiRemoteEnabled && WiFi.status() == WL_CONNECTED;
    if (wifiRemoteEnabled && WiFi.status() == WL_CONNECTED) {
      reply["ip"] = WiFi.localIP().toString();
      reply["rssi"] = WiFi.RSSI();
      reply["tcpPort"] = kTcpBridgePort;
    }
    emit(reply);
    return;
  }
  if (op == "wifi_set") {
    wifiRemoteEnabled = req["enabled"] | true;
    if (!req["ssid"].isNull()) wifiSsid = String((const char *)(req["ssid"] | ""));
    if (!req["password"].isNull()) wifiPass = String((const char *)(req["password"] | ""));
    prefs.begin("ireos", false);
    prefs.putBool("wifi_on", wifiRemoteEnabled);
    prefs.putString("wifi_ssid", wifiSsid);
    prefs.putString("wifi_pass", wifiPass);
    prefs.end();
    startOrStopWifiRemote();
    reply["ok"] = true;
    reply["enabled"] = wifiRemoteEnabled;
    reply["ssid"] = wifiSsid;
    reply["tcpPort"] = kTcpBridgePort;
    emit(reply);
    return;
  }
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
  if (op == "wol") {
    String mac = req["mac"] | TARGET_MAC;
    bool ok = sendMagicPacket(mac.c_str());
    reply["ok"] = ok;
    reply["mac"] = mac;
    if (!ok) {
      reply["error"] = strlen(WIFI_SSID) == 0 ? "no wifi secrets.h" : "wifi/wol failed";
    }
    emit(reply);
    return;
  }

  if (!readyFor(activePeer)) { notReady(reply); emit(reply); return; }

  // tgt = slot destino de esta orden (ya fijado por "peer" o el activo previo).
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
    if (!startJob(tgt, JOB_KEY, replyId, activeSink)) { busy(reply); emit(reply); return; }
    PeerJob &j = peers[tgt].job;
    j.usages[0] = usage;
    j.usageCount = usage ? 1 : 0;
    j.keysMode = false;
    j.mods = mods;
    j.holdMs = (uint16_t)hold;
    bool ok = keyboardPress(tgt, mods, j.usages, j.usageCount);
    j.okAcc = ok;
    j.nextAt = millis() + hold;  // fase 0: press emitido; advanceJobs suelta tras hold
    return;  // el reply correlacionado lo emite advanceJobs() al soltar
  }
  if (op == "keys") {
    uint8_t usages[6] = {0};
    size_t n = 0;
    for (JsonVariant v : req["usages"].as<JsonArray>()) { if (n < 6) usages[n++] = v.as<uint8_t>(); }
    uint8_t mods = req["mods"] | 0;
    if (!startJob(tgt, JOB_KEY, replyId, activeSink)) { busy(reply); emit(reply); return; }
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
    // Fase 3: job no bloqueante — advanceJobs() teclea caracter a caracter (press/hold/release/gap)
    // sin delay(), con presupuesto de 4000 ms y salto de no-ASCII igual que el handler sincrono.
    String text = req["text"] | "";
    int gap = req["gapMs"] | 12;
    if (!startJob(tgt, JOB_TEXT, replyId, activeSink)) { busy(reply); emit(reply); return; }
    PeerJob &j = peers[tgt].job;
    j.text = text;
    j.gapMs = (uint8_t)constrain(gap, 0, 250);
    j.holdMs = (uint16_t)hold;
    j.startAt = millis();
    j.nextAt = millis();  // fase 0: empieza a teclear ya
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
    // Consumer Control Eject (0x00B8): cleanly toggles iOS virtual keyboard.
    // Fase 3: job no bloqueante (0xB8 -> 40 ms -> 0).
    if (!startJob(tgt, JOB_EJECT, replyId, activeSink)) { busy(reply); emit(reply); return; }
    PeerJob &j = peers[tgt].job;
    bool ok = consumerReport(tgt, 0x00B8);
    j.okAcc = ok;
    j.nextAt = millis() + 40;  // fase 0: 0xB8 emitido; advanceJobs suelta (0) tras 40 ms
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
    // Atomic zero-pause fast swipe: press -> linear DDA glide -> release.
    // Fase 3: job no bloqueante (press -> 10 ms -> DDA -> release).
    int dx = constrain(req["dx"] | 0, -32767, 32767);
    int dy = constrain(req["dy"] | 0, -32767, 32767);
    int step = constrain(req["step"] | 16, 4, 24);
    int gapMs = constrain(req["delayMs"] | 8, 4, 25);
    if (!startJob(tgt, JOB_FLICK, replyId, activeSink)) { busy(reply); emit(reply); return; }
    PeerJob &j = peers[tgt].job;
    j.dx = dx; j.dy = dy; j.step = (uint8_t)step; j.gapMs = (uint8_t)gapMs;
    float dist = sqrtf((float)dx * (float)dx + (float)dy * (float)dy);
    int n = (int)ceilf(dist / (float)step);
    if (n < 1) n = 1;
    j.totalSteps = (uint16_t)n;
    j.stepsDone = 0;
    j.ax = 0; j.ay = 0;
    claimOrder(j, req, op);
    peers[tgt].mouseButtons = 1;
    bool ok = mouseReport(tgt, 0, 0, 0);  // press inicial
    j.okAcc = ok;
    j.touched = ok;
    j.phase = 1;
    j.nextAt = millis() + 10;  // 10 ms tras el press; luego arranca el DDA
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
    // Firmware-side constant-velocity Euclidean DDA glide: 1 serial command per tap/swipe,
    // keeping each BLE report <= step counts (default 16) so iOS AssistiveTouch stays linear.
    // Fase 3: job no bloqueante (pasos DDA con gap, sin press/release).
    int dx = constrain(req["dx"] | 0, -32767, 32767);
    int dy = constrain(req["dy"] | 0, -32767, 32767);
    int step = constrain(req["step"] | 16, 4, 24);
    int gapMs = constrain(req["delayMs"] | 9, 4, 25);
    if (!req["buttons"].isNull()) peers[tgt].mouseButtons = (uint8_t)(req["buttons"].as<int>() & 0x07);
    if (!startJob(tgt, JOB_GLIDE, replyId, activeSink)) { busy(reply); emit(reply); return; }
    PeerJob &j = peers[tgt].job;
    j.dx = dx; j.dy = dy; j.step = (uint8_t)step; j.gapMs = (uint8_t)gapMs;
    float dist = sqrtf((float)dx * (float)dx + (float)dy * (float)dy);
    int n = (int)ceilf(dist / (float)step);
    if (n < 1) n = 1;
    j.totalSteps = (uint16_t)n;
    j.stepsDone = 0;
    j.ax = 0; j.ay = 0;
    j.phase = 1;
    j.nextAt = millis();  // primer paso DDA inmediato
    return;
  }
  if (op == "tap") {
    // Toque completo en una orden. holdMs admite pulsacion larga (hasta 5 s).
    const int dx = constrain(req["dx"] | 0, -32767, 32767);
    const int dy = constrain(req["dy"] | 0, -32767, 32767);
    const int step = constrain(req["step"] | 16, 4, 24);
    if (!startJob(tgt, JOB_TAP, replyId, activeSink)) { busy(reply); emit(reply); return; }
    PeerJob &j = peers[tgt].job;
    claimOrder(j, req, op);
    j.button = 1;
    j.dx = dx; j.dy = dy; j.step = (uint8_t)step;
    j.gapMs = (uint8_t)constrain(req["delayMs"] | 9, 4, 25);
    j.holdMs = (uint16_t)constrain(req["holdMs"] | 60, 60, 5000);
    j.pinLeft = (uint8_t)constrain(req["pin"] | 0, 0, 16);
    j.pinCounts = (uint16_t)constrain(req["pinCounts"] | 4000, 1, 32767);
    j.settleMs = (uint16_t)constrain(req["settleMs"] | 45, 0, 500);
    const float dist = sqrtf((float)dx * (float)dx + (float)dy * (float)dy);
    j.totalSteps = (uint16_t)ceilf(dist / (float)step);
    peers[tgt].mouseButtons = 0;  // se llega sin arrastrar
    j.nextAt = millis();
    return;
  }
  if (op == "click") {
    // Fase 3: job no bloqueante (press -> hold min 60 -> release).
    int button = req["button"] | 1;
    if (!startJob(tgt, JOB_CLICK, replyId, activeSink)) { busy(reply); emit(reply); return; }
    PeerJob &j = peers[tgt].job;
    j.button = (uint8_t)button;
    j.holdMs = (uint16_t)(hold < 60 ? 60 : hold);
    claimOrder(j, req, op);
    peers[tgt].mouseButtons = (uint8_t)(button & 0x07);
    bool ok = mouseReport(tgt, 0, 0, 0);  // press
    j.okAcc = ok;
    j.touched = ok;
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
    // Fase 3: job no bloqueante (usage -> hold -> 0).
    uint16_t usage = req["usage"] | 0;
    if (!startJob(tgt, JOB_CONSUMER, replyId, activeSink)) { busy(reply); emit(reply); return; }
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
  Serial.setRxBufferSize(2048); // antes de begin: evita perder bytes con 3 iPhones escribiendo
  Serial.begin(115200);
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
  Serial.setTxTimeoutMs(0);
#endif
#if defined(ESP32)
  enableLoopWDT();
#endif
  delay(400);
  bootId = esp_random() | 1u;  // nunca 0
#if CONFIG_IDF_TARGET_ESP32
  // Classic ESP32 is dual-mode; HOGP is BLE-only. Free BR/EDR controller RAM.
  esp_bt_controller_mem_release(ESP_BT_MODE_CLASSIC_BT);
#endif

  // Registrar los callbacks de dispositivo (store overflow) ANTES de init, para que
  // el store_status_cb apunte a nuestro contador desde el arranque.
  NimBLEDevice::setDeviceCallbacks(new DeviceCallbacks());

  NimBLEDevice::init(gBleName.c_str());
  NimBLEDevice::setPower(ESP_PWR_LVL_P9);
  // Bond + Secure Connections, no MITM: NoInputNoOutput → Just Works. iOS bonds HID this way.
  NimBLEDevice::setSecurityAuth(true, false, true);
  NimBLEDevice::setSecurityIOCap(BLE_HS_IO_NO_INPUT_OUTPUT);

  storeReadBase = ble_hs_cfg.store_read_cb;
  hostResetBase = ble_hs_cfg.reset_cb;
  hostSyncBase = ble_hs_cfg.sync_cb;
  hostUp = true;  // init() no vuelve hasta que el host esta sincronizado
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
  hid->setReportMap((uint8_t *)FALCON_REPORT_MAP, sizeof(FALCON_REPORT_MAP));
  hid->startServices();
  hid->setBatteryLevel(100);

  // IreOS Agent Remote Mode GATT Service (1 Hz keepalive + direct BLE JSON HID command/reply)
  NimBLEService *kaSvc = server->createService(kKeepaliveSvcUuid);
  keepaliveChr = kaSvc->createCharacteristic(
      kKeepaliveChrUuid,
      NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY);
  keepaliveChr->setCallbacks(&reportCb);
  keepaliveChr->setValue("{\"tick\":0,\"up\":0,\"hid\":0,\"fw\":\"3.4.2\"}");

  static RemoteCmdCallbacks remoteCmdCb;
  remoteCmdChr = kaSvc->createCharacteristic(
      kRemoteCmdChrUuid,
      NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR);
  remoteCmdChr->setCallbacks(&remoteCmdCb);

  remoteRepChr = kaSvc->createCharacteristic(
      kRemoteRepChrUuid,
      NIMBLE_PROPERTY::NOTIFY);
  remoteRepChr->setCallbacks(&reportCb);
  kaSvc->start();

  // Load persisted Remote Wi-Fi TCP bridge settings (Wi-Fi stays OFF unless enabled)
  prefs.begin("ireos", true);
  locked = prefs.getBool("locked", true);
  groupName = prefs.getString("group", "");
  wifiRemoteEnabled = prefs.getBool("wifi_on", false);
  wifiSsid = prefs.getString("wifi_ssid", WIFI_SSID);
  wifiPass = prefs.getString("wifi_pass", WIFI_PASSWORD);
  prefs.end();
  startOrStopWifiRemote();

  NimBLEAdvertising *adv = NimBLEDevice::getAdvertising();
  // Keep Flags (3B) + Appearance (4B) + HID UUID 0x1812 (4B) + Complete Local Name
  // strictly <= 31 bytes in the primary ADV packet (11 + 2 + 13 = 26B for "FarmKB-92fe76").
  // Previously "Farm Keyboard-92fe76" (20 chars -> 33B > 31B) overflowed legacy ADV when
  // scan response was disabled, hiding the peripheral in iOS Settings -> Bluetooth.
  adv->enableScanResponse(true);
  adv->setAppearance(0x03C1);
  adv->addServiceUUID(hid->getHidService()->getUUID());
  {
    String bleAddr = String(NimBLEDevice::getAddress().toString().c_str());  // "aa:bb:cc:dd:ee:ff"
    String tail = bleAddr.substring(9);                      // "cc:dd:ee:ff" -> últimos 3 bytes
    tail.replace(":", "");
    String prefix = String(FARM_BLE_NAME);
    if (prefix.length() + 1 + tail.length() > 18) {
      prefix = "FarmKB";
    }
    gBleName = prefix + "-" + tail;
  }
  NimBLEDevice::setDeviceName(gBleName.c_str());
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
  // Fase 3: avanza los jobs HID de los 3 peers en paralelo (1 paso por peer, sin delay()).
  advanceJobs();
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n') {
      line.trim();
      if (line.length()) {
        activeSink = SINK_SERIAL;
        handle(line);
      }
      line = "";
    } else if (c != '\r') {
      line += c;
      if (line.length() > 1024) line = "";
    }
  }
  // Drain direct BLE GATT commands sent from iPhone IreOS Agent (Remote Mode)
  String bleCmd;
  while (dequeueBleCmd(bleCmd)) {
    activeSink = SINK_BLE;
    handle(bleCmd);
    activeSink = SINK_SERIAL;
  }
  // Optional Remote Wi-Fi TCP JSON-lines bridge (:7300)
  if (wifiRemoteEnabled && !locked) {
    if (WiFi.status() == WL_CONNECTED) {
      if (!tcpClient || !tcpClient.connected()) {
        WiFiClient incoming = tcpServer.available();
        if (incoming) {
          if (tcpClient) tcpClient.stop();
          tcpClient = incoming;
          tcpClient.setNoDelay(true);
          tcpLine = "";
        }
      }
      while (tcpClient && tcpClient.connected() && tcpClient.available()) {
        char c = (char)tcpClient.read();
        if (c == '\n') {
          tcpLine.trim();
          if (tcpLine.length()) {
            activeSink = SINK_TCP;
            handle(tcpLine);
            activeSink = SINK_SERIAL;
          }
          tcpLine = "";
        } else if (c != '\r') {
          tcpLine += c;
          if (tcpLine.length() > 1024) tcpLine = "";
        }
      }
    } else if ((millis() - lastWifiCheckMs) > 10000) {
      lastWifiCheckMs = millis();
      WiFi.reconnect();
    }
  }
  // Vaciar la cola de eventos Core0 -> Core1 (ningun callback toca Serial).
  String evt;
  while (dequeueEvent(evt)) {
    Serial.println(evt);
  }
  if (pairWindowOpen && (int32_t)(millis() - pairWindowUntil) >= 0) pairWindowOpen = false;
  // Watchdogs por peer: auto-release de press_for + recovery de peers colgados + connParams diferidos.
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
      peers[i].connectedAt = millis(); // un intento cada 15 s, no uno por vuelta de loop()
      eventFor(i, "recover-unstick");
      server->disconnect(peers[i].connHandle);
    }
    // ConnParams diferidos (tras SMP/discovery): 15-30 ms, 0 latencia, 4 s supervision.
    if (!peers[i].connParamsSent && (int32_t)(millis() - peers[i].connParamsAt) >= 0) {
      peers[i].connParamsSent = true;
      server->updateConnParams(peers[i].connHandle, 12, 24, 0, 400);
    }
  }
  // 1 Hz BLE Keepalive notify por peer suscrito (supervivencia en background).
  if (keepaliveChr && (millis() - lastHeartbeatMs) >= 1000) {
    lastHeartbeatMs = millis();
    heartbeatTick++;
    char hb[96];
    for (uint8_t i = 0; i < kMaxPeers; i++) {
      if (!peers[i].connected || !peers[i].subKeepalive) continue;
      snprintf(hb, sizeof(hb), "{\"tick\":%lu,\"up\":%lu,\"hid\":%d,\"remote\":1,\"fw\":\"3.4.2\"}",
               (unsigned long)heartbeatTick, (unsigned long)millis(),
               (peers[i].subKeyboard || peers[i].subMouse) ? 1 : 0);
      keepaliveChr->setValue((uint8_t *)hb, strlen(hb));
      keepaliveChr->notify(peers[i].connHandle);
    }
  }
  // Advertising adaptativo cada 2 s (syncAdvertising decide start/stop/intervals).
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
