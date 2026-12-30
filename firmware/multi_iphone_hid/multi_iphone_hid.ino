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
// Arrastre nativo (status: "dragOnce":1): dx/dy con el boton pulsado y pausa antes de soltar.
//   {"op":"drag","dx":0,"dy":-400,"holdMs":60,"dwellMs":120,"step":16,"delayMs":15}
//   Opcional, para llegar antes al punto de partida: "pin", "pinCounts", "settleMs", "fromDx", "fromDy".
// "order" (tap, click, flick, drag): numero unico por toque. Cada numero se ejecuta como mucho
// una vez desde este arranque; repetirlo devuelve el resultado guardado. Con "ask":true
// nunca ejecuta: si el numero no habia llegado, queda anulado.
// Seguridad (solo por USB; el candado viene puesto de fabrica y se guarda en flash):
//   {"op":"lock","enabled":true}      solo ordenes por USB y ningun emparejamiento nuevo
//   {"op":"pair_window","seconds":120} admite UN telefono nuevo durante ese rato (0 = cerrar)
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

// --- Limites NimBLE (build_opt.h) ---
// En ESP32-S3 sdkconfig.h pisa los CONFIG_BT_NIMBLE_*; los MYNEWT_VAL_* de bonds y
// CCCDs si respetan -D (van con #ifndef). Si build_opt.h no se aplico, no compila.
static_assert(MYNEWT_VAL(BLE_STORE_MAX_BONDS) >= 6, "build_opt.h not applied: need 6 bonds (rebuild with --clean)");
static_assert(MYNEWT_VAL(BLE_STORE_MAX_CCCDS) >= 48, "build_opt.h not applied: need 48 CCCDs (rebuild with --clean)");
static_assert(MYNEWT_VAL(BLE_MAX_CONNECTIONS) >= 3, "need 3 BLE connections");
// nimconfig.h (NimBLE-Arduino 2.5.1) redefine MYNEWT_VAL_MSYS_1_BLOCK_COUNT sin #ifndef.
// En ESP32 clasico entra por CONFIG_BT_NIMBLE_MSYS1_BLOCK_COUNT; en S3 el pool se
// amplia en setup() (growMsysPool) hasta FARM_MSYS_1_BLOCK_COUNT.
#ifndef FARM_MSYS_1_BLOCK_COUNT
#error "build_opt.h not applied: FARM_MSYS_1_BLOCK_COUNT missing"
#endif
static_assert(FARM_MSYS_1_BLOCK_COUNT >= 48, "need 48 msys_1 blocks");
static_assert(MYNEWT_VAL(MSYS_1_BLOCK_COUNT) > 0, "msys_1 pool disabled");
#if !defined(CONFIG_BT_NIMBLE_MSYS_1_BLOCK_COUNT)
static_assert(MYNEWT_VAL(MSYS_1_BLOCK_COUNT) >= 48, "build_opt.h not applied: need 48 msys_1 blocks");
#endif

// --- Control remoto (GATT f41c0003/f41c0004 y TCP 7300): fuera del binario por defecto ---
#ifdef FARM_ENABLE_REMOTE_CONTROL
#ifndef FARM_REMOTE_TOKEN
#error "FARM_ENABLE_REMOTE_CONTROL needs FARM_REMOTE_TOKEN in secrets.h"
#endif
static_assert(sizeof(FARM_REMOTE_TOKEN) > 16, "FARM_REMOTE_TOKEN must be at least 16 characters");
#endif

String gBleName = FARM_BLE_NAME;
static const char *kMfr = "IRE Falcon";
static const uint16_t kVid = 0xFFFF;
static const uint16_t kPid = 0x0002;
static const uint16_t kVersion = 0x0302;
#define FARM_FW_VERSION "3.5.0"
static const char *kFirmware = "falcon-hid-dongle/" FARM_FW_VERSION;
// IreOS Agent GATT Service (f41c0001-...):
//  - f41c0002 (READ|NOTIFY): 1 Hz keepalive keeps IreOS Agent alive in iOS background (zero Screen Recording)
//  Only with FARM_ENABLE_REMOTE_CONTROL (encrypted link + FARM_REMOTE_TOKEN):
//  - f41c0003 (WRITE|WRITE_ENC): BLE JSON-line command ingress from iPhone
//  - f41c0004 (NOTIFY): BLE JSON-line reply egress to iPhone
static const char *kKeepaliveSvcUuid = "f41c0001-7e52-4b1a-9a40-10e500000000";
static const char *kKeepaliveChrUuid = "f41c0002-7e52-4b1a-9a40-10e500000000";
static WiFiUDP wolUdp;
#ifdef FARM_ENABLE_REMOTE_CONTROL
static const char *kRemoteCmdChrUuid = "f41c0003-7e52-4b1a-9a40-10e500000000";
static const char *kRemoteRepChrUuid = "f41c0004-7e52-4b1a-9a40-10e500000000";
static const uint16_t kTcpBridgePort = 7300;
static WiFiServer tcpServer(kTcpBridgePort);
static WiFiClient tcpClient;
#endif
static Preferences prefs;
#ifdef FARM_ENABLE_REMOTE_CONTROL
static bool wifiRemoteEnabled = false;
static String wifiSsid;
static String wifiPass;
static uint32_t lastWifiCheckMs = 0;
static bool tcpAuthed = false;
static uint32_t tcpSession = 0;       // cambia con cada cliente: un reply viejo no va al siguiente
static uint32_t tcpAcceptedAt = 0;
#endif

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
static ble_store_write_fn *storeWriteBase = nullptr;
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
#ifdef FARM_ENABLE_REMOTE_CONTROL
static NimBLECharacteristic *remoteCmdChr;
static NimBLECharacteristic *remoteRepChr;
#endif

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
  JOB_TAP,      // tap: esquina -> pausa -> pasos DDA -> press -> hold -> release
  JOB_DRAG      // drag: [esquina -> acercamiento] -> press -> hold -> pasos DDA -> pausa -> release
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
  String reqId;                 // id del request en JSON para el reply correlacionado ("" = sin id)
  ReplySink sink = SINK_SERIAL; // sink de origen donde vuelve el reply
  uint32_t sinkSession = 0;     // sesion TCP de origen
  uint8_t slot = 0;             // peer dueno de este job
  uint32_t gen = 0;             // generacion del slot al arrancar: otro telefono en el slot no lo hereda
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
  // drag
  int dragDx = 0;
  int dragDy = 0;
  uint16_t dwellMs = 0;
  // text
  String text;
  size_t idx = 0;
  uint8_t gapMs = 15;
  uint16_t typed = 0;
  String skipped;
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

// Bits de pending_release: canal cuyo informe de "soltar" aun no ha salido.
enum : uint8_t { REL_KEYBOARD = 1, REL_MOUSE = 2, REL_CONSUMER = 4 };
enum ConnParamsState : uint8_t { CP_IDLE = 0, CP_WAITING = 1, CP_DONE = 2 };

struct LinkState {
  uint32_t generation = 0;  // sube en cada alta y baja del slot; sobrevive al borrado
  uint32_t epoch = 0;       // enlace BLE vivo que ocupa el slot (ver liveLinks)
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
  uint8_t pending_release = 0;  // REL_* pendientes: loop() reintenta hasta que salgan
  uint32_t releaseRetryAt = 0;
  bool remoteAuthed = false;
  uint8_t leds = 0;
  uint32_t connectedAt = 0;
  uint32_t pressReleaseAt = 0;   // auto-release de press_for (por peer)
  uint32_t connParamsAt = 0;     // momento diferido para pedir connParams (o limite de espera)
  uint8_t connParamsState = CP_IDLE;
  uint8_t connParamsTries = 0;   // peticiones ya hechas
  uint16_t connIntervalUnits = 0; // en pasos de 1.25 ms
  uint16_t connLatency = 0;
  uint16_t connTimeoutUnits = 0;  // en pasos de 10 ms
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
// `loop()` es el UNICO dueno de peers[]. Los callbacks NimBLE solo encolan eventos POD.
static constexpr uint8_t kMaxPeers = 3;
static LinkState peers[kMaxPeers];
static uint8_t activePeer = 0;                                // slot objetivo de la orden actual
static uint32_t replyEpoch = 0;                               // enlace al que vuelve un reply BLE
static uint32_t replySession = 0;                             // sesion TCP a la que vuelve un reply

// Contador de desbordes del store NVS. Con build_opt.h (6 bonds, 48 CCCDs) deberia
// quedar en 0; si crece, se rechazo un registro nuevo en vez de expulsar un bond.
static volatile uint32_t storeOverflows = 0;

// --- Eventos BLE Core0 -> Core1 ---
enum BleEvtType : uint8_t {
  EVT_CONNECT, EVT_DISCONNECT, EVT_AUTH, EVT_IDENTITY, EVT_CONN_PARAMS, EVT_MTU,
  EVT_SUBSCRIBE, EVT_LEDS, EVT_PAIRED
};
enum ChrId : uint8_t { CHR_OTHER, CHR_KEYBOARD, CHR_MOUSE, CHR_CONSUMER, CHR_KEEPALIVE, CHR_REMOTE_REP };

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
  uint16_t value;   // subValue, leds+1 (0 = sin dato)
  int32_t reason;
  uint32_t epoch;
  uint32_t at;
  ble_addr_t id;
  ble_addr_t ota;
};
static constexpr UBaseType_t kBleEvtCap = 64;
static constexpr UBaseType_t kBleEvtReserve = 16;  // hueco reservado a altas, bajas y cifrado
static QueueHandle_t bleEvtQueue = nullptr;
static volatile uint32_t bleEvtDropped = 0;
static volatile bool bleEvtLost = false;

// Enlaces vivos segun NimBLE, en el instante del callback. NimBLE reutiliza handles:
// la epoca evita que loop() escriba al telefono siguiente antes de procesar la baja.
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
static void postBleEvt(const BleEvt &ev, bool critical) {
  if (!bleEvtQueue) return;
  if (!critical && uxQueueSpacesAvailable(bleEvtQueue) <= kBleEvtReserve) { bleEvtDropped++; return; }
  if (xQueueSend(bleEvtQueue, &ev, 0) != pdTRUE) {
    bleEvtDropped++;
    if (critical) bleEvtLost = true;
  }
}

// Un bond nuevo (o renovado) solo se escribe al terminar un emparejamiento; reconectar
// no escribe. Se cierra la ventana aqui mismo para que no entre un segundo telefono.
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
static void onHostSync() { hostUp = true; if (hostSyncBase) hostSyncBase(); }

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
static LinkState *peerByEpoch(uint32_t e) {
  if (!e) return nullptr;
  for (uint8_t i = 0; i < kMaxPeers; i++)
    if (peers[i].connected && peers[i].epoch == e) return &peers[i];
  return nullptr;
}
static const char *peerName(const LinkState &p) { return p.idAddr[0] ? p.idAddr : p.otaAddr; }
static bool readyFor(uint8_t slot) {
  LinkState &p = peers[slot];
  return p.connected && (p.subKeyboard || p.subMouse);
}

static ReplySink activeSink = SINK_SERIAL;
static String line;

#ifdef FARM_ENABLE_REMOTE_CONTROL
// Ordenes GATT: cada una viaja con el enlace que la escribio. Solo la tarea host
// escribe en la cola y solo loop() la lee, asi que el String no necesita cerrojo.
struct BleCmd { uint32_t epoch; String cmd; };
static constexpr size_t kBleQueueCap = 12;
static BleCmd bleCmdQueue[kBleQueueCap];
static volatile size_t bleQHead = 0;
static volatile size_t bleQTail = 0;
static String tcpLine;

static bool enqueueBleCmd(uint32_t epoch, const String &cmd) {
  size_t next = (bleQHead + 1) % kBleQueueCap;
  if (next == bleQTail) return false;
  bleCmdQueue[bleQHead].epoch = epoch;
  bleCmdQueue[bleQHead].cmd = cmd;
  __sync_synchronize();
  bleQHead = next;
  return true;
}

static bool dequeueBleCmd(uint32_t &epoch, String &out) {
  if (bleQTail == bleQHead) return false;
  __sync_synchronize();
  epoch = bleCmdQueue[bleQTail].epoch;
  out = bleCmdQueue[bleQTail].cmd;
  bleCmdQueue[bleQTail].cmd = "";
  __sync_synchronize();
  bleQTail = (bleQTail + 1) % kBleQueueCap;
  return true;
}
#endif

static void emit(JsonDocument &doc) {
  String out;
  serializeJson(doc, out);
#ifdef FARM_ENABLE_REMOTE_CONTROL
  if (activeSink == SINK_BLE) {
    LinkState *w = peerByEpoch(replyEpoch);
    if (w && w->subRemoteRep && w->encrypted && remoteRepChr && linkAlive(w->connHandle, w->epoch)) {
      remoteRepChr->notify((const uint8_t *)out.c_str(), out.length(), w->connHandle);
    }
    // Mirror compact reply to USB Serial when attached for diagnostics.
    Serial.println(out);
    return;
  }
  if (activeSink == SINK_TCP) {
    if (replySession == tcpSession && tcpClient && tcpClient.connected()) {
      tcpClient.println(out);
    }
    return;
  }
#endif
  Serial.println(out);
}

// Solo desde loop(): ningun callback toca Serial.
static void emitEvent(JsonDocument &doc) {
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
  doc["subscribed"] = p.subKeyboard || p.subMouse || p.subConsumer;
  emitEvent(doc);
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

// ble_gap_unpair devuelve EBUSY si el bond tiene IRK y se esta anunciando.
static void stopAdv() {
  NimBLEAdvertising *adv = NimBLEDevice::getAdvertising();
  if (adv) adv->stop();
}
static int unpairBond(const NimBLEAddress &addr) {
  stopAdv();
  int rc = ble_gap_unpair(addr.getBase());
  if (rc == BLE_HS_EBUSY) {  // NimBLE pudo reanudar el anuncio tras una conexion fallida
    stopAdv();
    rc = ble_gap_unpair(addr.getBase());
  }
  return rc;
}

// --- Callbacks NimBLE (tarea host): copian el estado a un evento POD y vuelven ---
static void postLinkEvt(uint8_t type, NimBLEConnInfo &info, bool create, bool critical,
                        uint8_t chr = CHR_OTHER, uint16_t value = 0, int32_t reason = 0) {
  BleEvt ev = {};
  ev.type = type;
  ev.handle = info.getConnHandle();
  ev.epoch = type == EVT_DISCONNECT ? liveDrop(ev.handle) : liveEpoch(ev.handle, create);
  if (!ev.epoch && type != EVT_DISCONNECT) {
    if (create) { bleEvtDropped++; server->disconnect(ev.handle); }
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
  if (chr == inKeyboard) return CHR_KEYBOARD;
  if (chr == inMouse) return CHR_MOUSE;
  if (chr == inConsumer) return CHR_CONSUMER;
  if (chr == keepaliveChr) return CHR_KEEPALIVE;
#ifdef FARM_ENABLE_REMOTE_CONTROL
  if (chr == remoteRepChr) return CHR_REMOTE_REP;
#endif
  return CHR_OTHER;
}

class ReportCallbacks : public NimBLECharacteristicCallbacks {
  void onSubscribe(NimBLECharacteristic *chr, NimBLEConnInfo &info, uint16_t subValue) override {
    // Una baja llega tambien al desconectar: no debe crear un slot fantasma.
    postLinkEvt(EVT_SUBSCRIBE, info, subValue != 0, true, chrIdOf(chr), subValue);
  }
};

class LedCallbacks : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic *chr, NimBLEConnInfo &info) override {
    NimBLEAttValue v = chr->getValue();
    postLinkEvt(EVT_LEDS, info, false, false, CHR_OTHER, v.size() ? (uint16_t)(v[0] + 1) : 0);
  }
};

// Store lleno: se rechaza el registro nuevo. El manejador por defecto expulsaba el
// bond mas antiguo (el 1er iPhone que "se caia"). Se registra ANTES de init (ver setup).
class DeviceCallbacks : public NimBLEDeviceCallbacks {
public:
  int onStoreStatus(struct ble_store_status_event *event, void *arg) override {
    (void)arg;
    if (event->event_code == BLE_STORE_EVENT_OVERFLOW || event->event_code == BLE_STORE_EVENT_FULL) {
      storeOverflows++;
    }
    return BLE_HS_ENOMEM;
  }
};

// Amplia el pool msys_1 (informes HID pequenos) hasta FARM_MSYS_1_BLOCK_COUNT cuando
// nimconfig.h ignoro el -D. Se llama tras init y antes de anunciar.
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

// Envio HID directo por peer con validacion REAL de notify(): payload propio en
// os_mbuf (sin buffer compartido), espera a que la cola se vacie (los 3 peers
// comparten mbufs; un release perdido deja la tecla o el dedo pulsados), y
// contador notifyOk/notifyFail por peer (cero falsos "ok: true").
static const uint32_t kNotifyWaitMs = 90;  // 3 intervalos de conexion de 30 ms

static bool isSubscribed(const LinkState &p, NimBLECharacteristic *chr) {
  return (chr == inKeyboard) ? p.subKeyboard : (chr == inMouse) ? p.subMouse : p.subConsumer;
}
static uint8_t releaseBit(NimBLECharacteristic *chr) {
  return (chr == inKeyboard) ? REL_KEYBOARD : (chr == inMouse) ? REL_MOUSE : REL_CONSUMER;
}

static bool sendHidNotify(uint8_t slot, NimBLECharacteristic *chr, const uint8_t *data, size_t len, bool requireSub, uint32_t waitMs = kNotifyWaitMs) {
  LinkState &p = peers[slot];
  if (!p.connected || p.connHandle == BLE_HS_CONN_HANDLE_NONE) return false;
  if (requireSub && !isSubscribed(p, chr)) { p.lastNotifyRc = -1; return false; }
  bool ok = linkAlive(p.connHandle, p.epoch) && chr->notify(data, len, p.connHandle);
  for (uint32_t t0 = millis(); !ok && millis() - t0 < waitMs && linkAlive(p.connHandle, p.epoch);) {
    delay(3);
    ok = linkAlive(p.connHandle, p.epoch) && chr->notify(data, len, p.connHandle);
  }
  if (ok) {
    p.notifyOk++;
    p.lastNotifyRc = 0;
    p.pending_release &= (uint8_t)~releaseBit(chr);  // cada informe lleva el estado completo del canal
  } else { p.notifyFail++; p.lastNotifyRc = -2; }
  return ok;
}

// Si "soltar" no sale, queda pendiente y loop() lo reintenta: la tecla no se queda pulsada.
static bool sendRelease(uint8_t slot, NimBLECharacteristic *chr, const uint8_t *data, size_t len, uint32_t waitMs) {
  if (sendHidNotify(slot, chr, data, len, true, waitMs)) return true;
  LinkState &p = peers[slot];
  if (p.connected && isSubscribed(p, chr)) {
    p.pending_release |= releaseBit(chr);
    p.releaseRetryAt = millis() + 15;
  }
  return false;
}

static bool keyboardPress(uint8_t slot, uint8_t mods, const uint8_t *usages, size_t n) {
  LinkState &p = peers[slot];
  memset(p.kbReport, 0, sizeof(p.kbReport));
  p.kbReport[0] = mods;
  for (size_t i = 0; i < n && i < 6; i++) p.kbReport[2 + i] = usages[i];
  return sendHidNotify(slot, inKeyboard, p.kbReport, sizeof(p.kbReport), true);
}

static bool keyboardRelease(uint8_t slot, uint32_t waitMs = kNotifyWaitMs) {
  LinkState &p = peers[slot];
  memset(p.kbReport, 0, sizeof(p.kbReport));
  return sendRelease(slot, inKeyboard, p.kbReport, sizeof(p.kbReport), waitMs);
}

static bool mouseReport(uint8_t slot, int16_t dx, int16_t dy, int8_t wheel, uint32_t waitMs = kNotifyWaitMs) {
  LinkState &p = peers[slot];
  uint8_t r[6] = {p.mouseButtons, (uint8_t)(dx & 0xFF), (uint8_t)((dx >> 8) & 0xFF),
                  (uint8_t)(dy & 0xFF), (uint8_t)((dy >> 8) & 0xFF), (uint8_t)wheel};
  return sendHidNotify(slot, inMouse, r, sizeof(r), true, waitMs);
}

static bool mouseRelease(uint8_t slot, uint32_t waitMs = kNotifyWaitMs) {
  peers[slot].mouseButtons = 0;
  static const uint8_t r[6] = {0};
  return sendRelease(slot, inMouse, r, sizeof(r), waitMs);
}

static bool consumerReport(uint8_t slot, uint16_t usage) {
  uint8_t r[2] = {(uint8_t)(usage & 0xFF), (uint8_t)(usage >> 8)};
  return sendHidNotify(slot, inConsumer, r, sizeof(r), true);
}

static bool consumerRelease(uint8_t slot, uint32_t waitMs = kNotifyWaitMs) {
  static const uint8_t r[2] = {0};
  return sendRelease(slot, inConsumer, r, sizeof(r), waitMs);
}

// Pendientes que se pueden enviar ya (un canal dado de baja espera a que vuelva).
static uint8_t releasable(const LinkState &p) {
  uint8_t m = 0;
  if (p.subKeyboard) m |= REL_KEYBOARD;
  if (p.subMouse) m |= REL_MOUSE;
  if (p.subConsumer) m |= REL_CONSUMER;
  return p.pending_release & m;
}

static void retryReleases(uint8_t slot) {
  const uint8_t m = releasable(peers[slot]);
  if (m & REL_KEYBOARD) keyboardRelease(slot, 0);
  if (m & REL_MOUSE) mouseRelease(slot, 0);
  if (m & REL_CONSUMER) consumerRelease(slot, 0);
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
  doc["dragOnce"] = 1;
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
    pe["gen"] = peers[i].generation;
    pe["connected"] = peers[i].connected;
    pe["bonded"] = peers[i].bonded;
    pe["encrypted"] = peers[i].encrypted;
    pe["subscribed"] = peers[i].subKeyboard || peers[i].subMouse || peers[i].subConsumer;
    pe["subscribedKeyboard"] = peers[i].subKeyboard;
    pe["subscribedMouse"] = peers[i].subMouse;
    pe["subscribedConsumer"] = peers[i].subConsumer;
    pe["connIntervalMs"] = peers[i].connIntervalUnits * 1.25f;
    pe["connTimeoutMs"] = peers[i].connTimeoutUnits * 10;
    pe["busy"] = peers[i].job.type != JOB_NONE;
    pe["pendingRelease"] = peers[i].pending_release;
    pe["mtu"] = peers[i].mtu;
    pe["notifyOk"] = peers[i].notifyOk;
    pe["notifyFail"] = peers[i].notifyFail;
    pe["lastNotifyRc"] = peers[i].lastNotifyRc;
    pe["active"] = (i == activePeer);
  }
  doc["voiceover"] = "off";
#ifdef FARM_ENABLE_REMOTE_CONTROL
  doc["remoteBleCmd"] = !locked;
#else
  doc["remoteBleCmd"] = false;
#endif
  doc["group"] = groupName;
  doc["locked"] = locked;
  doc["pairWindow"] = pairWindowOpen;
  doc["rejectedPairings"] = rejectedPairings;
  doc["rejectedCommands"] = rejectedCommands;
  doc["rejectedStrangers"] = rejectedStrangers;
  doc["subKeepalive"] = a.subKeepalive;
  doc["subRemoteRep"] = a.subRemoteRep;
#ifdef FARM_ENABLE_REMOTE_CONTROL
  doc["wifiEnabled"] = wifiRemoteEnabled;
  doc["wifiConnected"] = wifiRemoteEnabled && WiFi.status() == WL_CONNECTED;
  if (wifiRemoteEnabled && WiFi.status() == WL_CONNECTED) {
    doc["wifiIp"] = WiFi.localIP().toString();
    doc["wifiRssi"] = WiFi.RSSI();
    doc["tcpPort"] = kTcpBridgePort;
  }
#else
  doc["wifiEnabled"] = false;
  doc["wifiConnected"] = false;
#endif
  doc["recoveries"] = recoveries;
  doc["advFails"] = advFails;
  // Diagnostico de compile-time NimBLE (verifica que build_opt.h se aplico de verdad).
  doc["maxConns"] = MYNEWT_VAL(BLE_MAX_CONNECTIONS);
  doc["maxBonds"] = MYNEWT_VAL(BLE_STORE_MAX_BONDS);
  doc["maxCccds"] = MYNEWT_VAL(BLE_STORE_MAX_CCCDS);
  doc["msysBlocks"] = msysBlocks;
  doc["storeOverflows"] = storeOverflows;
  doc["bleEvtDropped"] = bleEvtDropped;
  doc["freeHeap"] = ESP.getFreeHeap();
  doc["uptimeMs"] = millis();
}

#ifdef FARM_ENABLE_REMOTE_CONTROL
static void closeTcpClient() {
  if (tcpClient) tcpClient.stop();
  tcpAuthed = false;
  tcpLine = "";
  tcpSession++;
}

static void startOrStopWifiRemote() {
  if (locked || !wifiRemoteEnabled || wifiSsid.length() == 0) {
    closeTcpClient();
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
    // Con candado, ordenes solo por USB. Sin cifrar no se acepta nada.
    if (locked || !info.isEncrypted() || !info.isBonded()) { rejectedCommands++; return; }
    uint32_t epoch = liveEpoch(info.getConnHandle(), false);
    if (!epoch) return;
    std::string val = chr->getValue();
    chr->setValue("");  // el token no se queda en el atributo
    if (val.empty() || val.size() > 1024) return;
    String s(val.c_str(), val.size());
    s.trim();
    if (s.length()) enqueueBleCmd(epoch, s);
  }
};

// Comparacion en tiempo constante respecto al contenido.
static bool tokenMatches(const char *given) {
  static const char want[] = FARM_REMOTE_TOKEN;
  const size_t n = sizeof(want) - 1;
  if (!given) return false;
  const size_t m = strlen(given);
  uint8_t diff = m == n ? 0 : 1;
  for (size_t i = 0; i < n; i++) diff |= (uint8_t)(want[i] ^ (i < m ? given[i] : 0));
  return diff == 0;
}
#endif

static void fail(JsonDocument &reply, const char *msg) {
  reply["ok"] = false;
  reply["error"] = msg;
}

// iOS acepta y descarta informes HID en los primeros segundos tras reconectar
// (medido el 25-12: hasta ~6 s tras un corte real). Rechazar es mejor que un "ok" falso.
static const uint32_t kPeerSettleMs = 7000;

static bool sendsInput(const String &op) {
  static const char *const ops[] = {"key", "name", "keys", "press", "text", "press_for", "flick",
                                    "mouse", "glide", "tap", "drag", "click", "down", "consumer", "eject"};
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
  static const char *const fields[] = {"peer", "pin", "dx", "dy", "holdMs", "button", "fromDx", "fromDy"};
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
  if (op != "tap" && op != "click" && op != "flick" && op != "drag") {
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
  } else if (activeSink != SINK_BLE && String(req["peer"] | "").length() == 0 && countConnected() > 1) {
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

// id de la orden en curso, serializado: conserva 0, negativos y cadenas.
static String currentReqId;

static void putReqId(JsonDocument &doc, const String &id) {
  if (id.length()) doc["id"] = serialized(id);
}

// Arranca un job si el slot esta libre; false si el peer ya tiene uno en curso.
static bool startJob(uint8_t slot, PeerJobType type, ReplySink sink) {
  LinkState &p = peers[slot];
  if (p.job.type != JOB_NONE) return false;  // peer ocupado
  p.job = PeerJob();
  p.job.type = type;
  p.job.reqId = currentReqId;
  p.job.sink = sink;
  p.job.sinkSession = replySession;
  p.job.slot = slot;
  p.job.gen = p.generation;
  return true;
}

static void busy(JsonDocument &reply) {
  reply["ok"] = false;
  reply["error"] = "peer busy";
}

// Emite el reply de un job en su sink de origen. Por BLE el job es siempre del que lo pidio.
static void emitOn(const PeerJob &j, JsonDocument &doc) {
  ReplySink prevSink = activeSink;
  uint32_t prevEpoch = replyEpoch, prevSession = replySession;
  activeSink = j.sink;
  replyEpoch = peers[j.slot].epoch;
  replySession = j.sinkSession;
  emit(doc);
  activeSink = prevSink;
  replyEpoch = prevEpoch;
  replySession = prevSession;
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

static void planGlide(PeerJob &j, int dx, int dy) {
  j.dx = dx; j.dy = dy;
  const float dist = sqrtf((float)dx * (float)dx + (float)dy * (float)dy);
  j.totalSteps = (uint16_t)ceilf(dist / (float)j.step);
  j.stepsDone = 0;
  j.ax = 0; j.ay = 0;
  j.stalled = false;
}

// Un intervalo de conexion en ms, redondeado hacia arriba (15 ms si aun no se conoce).
static uint32_t intervalMs(const LinkState &p) {
  return p.connIntervalUnits ? ((uint32_t)p.connIntervalUnits * 5 + 3) / 4 : 15;
}

// Finaliza el job emitiendo el reply correlacionado (mismos campos que el handler sincrono).
static void finishJob(PeerJob &j, bool ok, const char *error) {
  LinkState &p = peers[j.slot];
  if (!ok && p.connected && !linkAlive(p.connHandle, p.epoch)) error = "peer dropped";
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
        if (!error) doc["error"] = "non-ASCII chars skipped; map on host";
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
    case JOB_DRAG:
      doc["dx"] = j.dragDx; doc["dy"] = j.dragDy;
      doc["steps"] = (int)j.totalSteps;
      doc["dwellMs"] = j.dwellMs;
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
  putReqId(doc, j.reqId);
  emitOn(j, doc);
  j.type = JOB_NONE;
  j.phase = 0;
  j.order = 0;
  j.reqId = "";
  j.text = "";
  j.skipped = "";
}

static constexpr uint32_t kTextBudgetMs = 4000;
static constexpr int kTextHoldMs = 15;
static constexpr int kTextGapMs = 15;

// Avanza los jobs de los 3 peers en paralelo (1 paso por peer por iteracion, sin delay()).
static void advanceJobs() {
  uint32_t now = millis();
  for (uint8_t slot = 0; slot < kMaxPeers; slot++) {
    LinkState &p = peers[slot];
    PeerJob &j = p.job;
    if (j.type == JOB_NONE) continue;
    // Peer caido u otro telefono en el slot: se contesta siempre y el job muere aqui.
    if (!p.connected || j.gen != p.generation || !linkAlive(p.connHandle, p.epoch)) {
      finishJob(j, false, "peer dropped");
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
        bool ok = mouseRelease(slot);
        j.okAcc = j.okAcc && ok;
        finishJob(j, j.okAcc, j.okAcc ? nullptr : "notify failed");
        break;
      }
      case JOB_CONSUMER:
      case JOB_EJECT: {
        bool ok = consumerRelease(slot);
        j.okAcc = j.okAcc && ok;
        finishJob(j, j.okAcc, j.okAcc ? nullptr : "notify failed");
        break;
      }
      case JOB_TEXT: {
        if (j.phase == 1) {  // tecla pulsada: se suelta siempre, el presupuesto espera
          if (!keyboardRelease(slot)) { finishJob(j, false, "notify failed"); break; }
          j.idx++;
          j.typed++;
          j.phase = 0;
          j.nextAt = millis() + j.gapMs;
          break;
        }
        // Fase 0, entre caracteres.
        uint8_t usage = 0, mods = 0;
        while (j.idx < j.text.length() && !asciiToUsage(j.text[j.idx], usage, mods)) {
          j.skipped += j.text[j.idx];
          j.idx++;
        }
        if (j.idx >= j.text.length()) {
          bool ok = (j.skipped.length() == 0);
          finishJob(j, ok, nullptr);  // JOB_TEXT anade skipped/error si hubo chars no-ASCII
          break;
        }
        if ((now - j.startAt) > kTextBudgetMs) { finishJob(j, false, "text budget exceeded"); break; }
        if (!keyboardPress(slot, mods, &usage, 1)) { finishJob(j, false, "notify failed"); break; }
        j.phase = 1;
        j.nextAt = millis() + j.holdMs;
        break;
      }
      case JOB_GLIDE: {
        if (!glideStep(slot, j)) {
          if (!j.okAcc && p.mouseButtons == 0 && p.subMouse) {  // un "buttons":0 pudo no salir
            p.pending_release |= REL_MOUSE;
            p.releaseRetryAt = now;
          }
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
          p.pressReleaseAt = 0;
          bool ok = mouseRelease(slot);
          j.okAcc = j.okAcc && ok;
          finishJob(j, j.okAcc, j.okAcc ? nullptr : "notify failed");
        }
        break;
      }
      case JOB_TAP:
      case JOB_DRAG: {
        const bool drag = j.type == JOB_DRAG;
        if (j.phase == 0) {  // esquina: un informe grande por intervalo de conexion
          if (j.pinLeft) {
            const int16_t c = -(int16_t)j.pinCounts;
            if (!mouseReport(slot, c, c, 0, 0)) {  // cola llena: se repite
              if (!j.stalled) { j.stalled = true; j.stalledSince = now; }
              if (now - j.stalledSince >= kGlideStallMs) finishJob(j, false, "notify failed");
              else j.nextAt = now + intervalMs(p);
              break;
            }
            j.stalled = false;
            if (--j.pinLeft == 0) { j.phase = 1; j.nextAt = now + j.settleMs; }
            else j.nextAt = now + intervalMs(p);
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
            j.nextAt = now + ((drag && !j.totalSteps) ? 0 : 15);
          }
        } else if (j.phase == 2) {  // press
          p.mouseButtons = (uint8_t)(j.button & 0x07);
          if (!mouseReport(slot, 0, 0, 0)) {
            p.mouseButtons = 0;
            finishJob(j, false, "notify failed");
            break;
          }
          j.touched = true;
          j.nextAt = now + j.holdMs;
          if (drag) {
            planGlide(j, j.dragDx, j.dragDy);
            j.phase = 4;
          } else {
            j.phase = 3;
          }
        } else if (j.phase == 4) {  // arrastre con el boton pulsado
          if (j.totalSteps && glideStep(slot, j)) {
            j.nextAt = now + j.gapMs;
          } else {
            j.phase = 3;  // pausa quieto antes de soltar: sin inercia
            j.nextAt = now + (j.okAcc ? j.dwellMs : 0);
          }
        } else {  // release
          bool ok = mouseRelease(slot) && j.okAcc;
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

// --- Consumidor de eventos BLE: solo en loop() ---

// ConnParams (Apple R32 57.6): 15 ms fijos, 0 latencia, 6 s de supervision. Si el
// telefono no lo acepta, hasta 3 reintentos con 15-30 ms.
static constexpr uint16_t kConnItvl = 12;          // 15 ms
static constexpr uint16_t kConnItvlFallback = 24;  // 30 ms
static constexpr uint16_t kConnTimeout = 600;      // 6 s
static constexpr uint8_t kConnParamsMaxTries = 1 + 3;
static constexpr uint32_t kConnParamsWaitMs = 3000;
static constexpr uint32_t kConnParamsRetryMs = 1000;

static bool connParamsAccepted(const LinkState &p) {
  const uint16_t maxItvl = p.connParamsTries <= 1 ? kConnItvl : kConnItvlFallback;
  return p.connIntervalUnits >= kConnItvl && p.connIntervalUnits <= maxItvl &&
         p.connLatency == 0 && p.connTimeoutUnits >= kConnTimeout;
}

static void connParamsSettle(LinkState &p, uint32_t now) {
  if (connParamsAccepted(p) || p.connParamsTries >= kConnParamsMaxTries) {
    p.connParamsState = CP_DONE;
  } else {
    p.connParamsState = CP_IDLE;
    p.connParamsAt = now + kConnParamsRetryMs;
  }
}

static void serviceConnParams(LinkState &p, uint32_t now) {
  if (p.connParamsState == CP_DONE || (int32_t)(now - p.connParamsAt) < 0) return;
  if (p.connParamsState == CP_WAITING) {  // sin evento: se mira lo que hay de verdad
    struct ble_gap_conn_desc d;
    if (ble_gap_conn_find(p.connHandle, &d) == 0) {
      p.connIntervalUnits = d.conn_itvl;
      p.connLatency = d.conn_latency;
      p.connTimeoutUnits = d.supervision_timeout;
    }
    connParamsSettle(p, now);
    return;
  }
  if (connParamsAccepted(p)) { p.connParamsState = CP_DONE; return; }
  struct ble_gap_upd_params cp = {};
  cp.itvl_min = kConnItvl;
  cp.itvl_max = p.connParamsTries == 0 ? kConnItvl : kConnItvlFallback;
  cp.latency = 0;
  cp.supervision_timeout = kConnTimeout;
  cp.min_ce_len = BLE_GAP_INITIAL_CONN_MIN_CE_LEN;
  cp.max_ce_len = BLE_GAP_INITIAL_CONN_MAX_CE_LEN;
  p.connParamsTries++;
  // Directo a NimBLE: NimBLEServer::updateConnParams oculta el error.
  if (ble_gap_update_params(p.connHandle, &cp) == 0) {
    p.connParamsState = CP_WAITING;
    p.connParamsAt = now + kConnParamsWaitMs;
  } else {
    connParamsSettle(p, now);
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
  p.idResolved = p.idAddr[0] != 0;
  p.encrypted = ev.encrypted;
  p.bonded = ev.bonded;
  p.connIntervalUnits = ev.interval;
  p.connLatency = ev.latency;
  p.connTimeoutUnits = ev.timeout;
  if (ev.mtu) p.mtu = ev.mtu;
}

// Slot de esta conexion; lo crea si aun no existe. Un iPhone con bond puede cifrar y
// restaurar sus suscripciones ANTES de que NimBLE entregue onConnect: el primer evento
// que llegue crea el slot y los siguientes lo reutilizan sin borrarlo.
static LinkState *adoptPeer(const BleEvt &ev) {
  if (LinkState *known = peerByEpoch(ev.epoch)) return known;
  if (LinkState *stale = peerByHandle(ev.handle)) dropPeer((uint8_t)(stale - peers));
  uint8_t slot = kMaxPeers;
  for (uint8_t i = 0; i < kMaxPeers; i++) if (!peers[i].connected) { slot = i; break; }
  if (slot == kMaxPeers) return nullptr; // lleno: NUNCA pisa a otro peer
  clearSlot(slot);
  LinkState &p = peers[slot];
  p.epoch = ev.epoch;
  p.connHandle = ev.handle;
  copyLink(p, ev);
  p.connectedAt = ev.at;
  p.connParamsAt = ev.at + 1500; // connParams diferidos (tras SMP/discovery)
  p.connected = true;
  return &p;
}

static void emitDisconnected(int reason, const char *addr) {
  JsonDocument doc;
  doc["event"] = "disconnected";
  doc["reason"] = reason;
  if (addr && addr[0]) doc["peer"] = addr;
  emitEvent(doc);
}

static void applyBleEvt(const BleEvt &ev) {
  LinkState *p = peerByEpoch(ev.epoch);
  switch (ev.type) {
    case EVT_CONNECT: {
      p = adoptPeer(ev);
      if (!p) { if (linkAlive(ev.handle, ev.epoch)) server->disconnect(ev.handle); return; }
      uint8_t slot = (uint8_t)(p - peers);
      // No secuestrar la sesion activa: solo cambiar el objetivo si el peer activo
      // no esta conectado/suscrito (evita desviar teclas del 1er iPhone al conectar el 2o).
      if (!readyFor(activePeer)) activePeer = slot;
      advFails = 0;
      eventFor(slot, "connected");
      syncAdvertising(); // reanudar anuncio si quedan slots libres (multi-bond)
      return;
    }
    case EVT_DISCONNECT: {
      char addr[18] = {0};
      if (p) {
        strcpy(addr, peerName(*p));
        dropPeer((uint8_t)(p - peers));
      }
      emitDisconnected(ev.reason, addr);
      lastAdvCheck = millis();
      syncAdvertising();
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
      p->idResolved = p->idAddr[0] != 0;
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
      uint16_t rid = 0;
      switch (ev.chr) {
        case CHR_KEYBOARD: p->subKeyboard = on; chrName = "keyboard"; rid = RID_KEYBOARD; break;
        case CHR_MOUSE: p->subMouse = on; chrName = "mouse"; rid = RID_MOUSE; break;
        case CHR_CONSUMER: p->subConsumer = on; chrName = "consumer"; rid = RID_CONSUMER; break;
        case CHR_KEEPALIVE: p->subKeepalive = on; chrName = "keepalive"; break;
        case CHR_REMOTE_REP: p->subRemoteRep = on; chrName = "remote_rep"; break;
      }
      JsonDocument doc;
      doc["event"] = on ? "subscribed" : "unsubscribed";
      doc["peer"] = peerName(*p);
      doc["handle"] = ev.handle;
      doc["chr"] = chrName;
      doc["rid"] = rid;
      doc["subValue"] = ev.value;
      emitEvent(doc);
      return;
    }
    case EVT_LEDS: {
      if (!p) return;
      if (ev.value) p->leds = (uint8_t)(ev.value - 1);
      JsonDocument doc;
      doc["event"] = "leds";
      doc["peer"] = peerName(*p);
      doc["value"] = p->leds;
      emitEvent(doc);
      return;
    }
    case EVT_PAIRED: {
      char addr[18];
      fmtAddrLower(NimBLEAddress(ev.id), addr);
      JsonDocument doc;
      doc["event"] = "pair-window-closed";
      doc["peer"] = addr;
      emitEvent(doc);
      return;
    }
  }
}

// Se perdio un evento critico: se tiran los slots muertos y se cortan los enlaces
// vivos (su estado ya no es fiable) para que reconecten limpios.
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
  syncAdvertising();
}

static void drainBleEvents() {
  BleEvt ev;
  for (UBaseType_t n = 0; n < kBleEvtCap && xQueueReceive(bleEvtQueue, &ev, 0) == pdTRUE; n++) applyBleEvt(ev);
  if (bleEvtLost) { bleEvtLost = false; reconcileLinks(); }
}

// Rescata el "id" de primer nivel de una linea JSON rota, para que el host sepa que fallo.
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
      // Un numero cortado al final de la linea puede estar incompleto.
      if (e == k || e >= n) return;
    }
    JsonDocument v;
    if (deserializeJson(v, s + k, e - k) || v.isNull()) return;
    reply["id"] = v.as<JsonVariantConst>();
    return;
  }
}

#ifdef FARM_ENABLE_REMOTE_CONTROL
// true = la orden remota puede seguir. Vale "token" en cada orden o una vez con {"op":"auth"}.
static bool remoteGate(JsonDocument &req, JsonDocument &reply, bool parsed) {
  bool *authed = &tcpAuthed;
  if (activeSink == SINK_BLE) {
    LinkState *w = peerByEpoch(replyEpoch);
    if (!w) return false;
    authed = &w->remoteAuthed;
  }
  const bool hasToken = parsed && !req["token"].isNull();
  const bool good = hasToken && tokenMatches(req["token"].as<const char *>());
  if (locked || (hasToken && !good) || (!*authed && !good)) {
    rejectedCommands++;
    *authed = false;
    fail(reply, "unauthorized");
    emit(reply);
    if (activeSink == SINK_TCP) closeTcpClient();
    return false;
  }
  req.remove("token");
  if (parsed && strcmp(req["op"] | "", "auth") == 0) {
    *authed = true;
    reply["ok"] = true;
    emit(reply);
    return false;
  }
  return true;
}
#endif

static void handle(const String &raw) {
  JsonDocument req;
  JsonDocument reply;
  DeserializationError err = deserializeJson(req, raw);
  if (err) salvageId(raw, reply);
  else if (!req["id"].isNull()) reply["id"] = req["id"];
#ifdef FARM_ENABLE_REMOTE_CONTROL
  if (activeSink != SINK_SERIAL && !remoteGate(req, reply, !err)) return;
#endif
  if (err) {
    if (raw == "status") { fillStatus(reply); emit(reply); return; }
    fail(reply, "bad json");
    reply["detail"] = err.c_str();
    emit(reply);
    return;
  }
  // id del request para correlacionar el reply async del job.
  currentReqId = "";
  if (!req["id"].isNull()) serializeJson(req["id"], currentReqId);
  String op = req["op"] | "";
  if (op.length() == 0 && !req["name"].isNull()) op = "name";
  if (op.length() == 0 && !req["text"].isNull()) op = "text";
  if (op.length() == 0 && !req["usage"].isNull()) op = "key";

  const uint64_t order = req["order"] | (uint64_t)0;
  if (order != 0 && answerOrder(req, reply, op, order)) { emit(reply); return; }

  // Enrutado por peer: "peer":"aa:bb:..." fija el objetivo de esta orden (y lo deja selected).
  String peerArg = req["peer"] | "";
  peerArg.trim();
  // forget y allow nombran un telefono que puede no estar conectado.
  const bool routed = op != "forget" && op != "allow";
#ifdef FARM_ENABLE_REMOTE_CONTROL
  if (activeSink == SINK_BLE) {  // por BLE cada telefono solo se maneja a si mismo
    LinkState *w = peerByEpoch(replyEpoch);
    if (!w) return;
    if (routed && peerArg.length() && peerByAddress(peerArg) != w) {
      fail(reply, "own peer only"); emit(reply); return;
    }
    activePeer = (uint8_t)(w - peers);
  } else
#endif
  if (routed && peerArg.length()) {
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
#ifdef FARM_ENABLE_REMOTE_CONTROL
      for (uint8_t i = 0; i < kMaxPeers; i++) peers[i].remoteAuthed = false;
      startOrStopWifiRemote();
#endif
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
      String who = peerArg;
      who.toLowerCase();
      if (LinkState *c = who.length() ? peerByAddress(who) : nullptr) who = c->idAddr;
      bool found = false;
      int rc = 0;
      for (int i = NimBLEDevice::getNumBonds() - 1; i >= 0 && !found; i--) {
        NimBLEAddress addr = NimBLEDevice::getBondedAddress(i);
        char text[18];
        fmtAddrLower(addr, text);
        if (who != text) continue;
        found = true;
        rc = unpairBond(addr);
        drainBleEvents();
        syncAdvertising();
      }
      if (!found) { fail(reply, "bond not found"); emit(reply); return; }
      if (rc != 0) { fail(reply, "unpair failed"); reply["rc"] = rc; emit(reply); return; }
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
    stopAdv();
    for (uint8_t i = 0; i < kMaxPeers; i++) {
      if (peers[i].connected) server->disconnect(peers[i].connHandle);
    }
    bool ok = true;
    for (int i = NimBLEDevice::getNumBonds() - 1; i >= 0; i--) {
      if (unpairBond(NimBLEDevice::getBondedAddress(i)) != 0) ok = false;
    }
    drainBleEvents();
    syncAdvertising();
    reply["ok"] = ok;
    reply["bonds"] = NimBLEDevice::getNumBonds();
    reply["next"] = "Forget 'Farm Keyboard' on the iPhone too, then pair again";
    emit(reply);
    return;
  }
  if (op == "reboot") { reply["ok"] = true; emit(reply); delay(50); ESP.restart(); return; }
#ifndef FARM_ENABLE_REMOTE_CONTROL
  if (op == "wifi_status") {
    reply["ok"] = true;
    reply["enabled"] = false;
    reply["connected"] = false;
    emit(reply);
    return;
  }
  if (op == "wifi_set") { fail(reply, "remote control disabled"); emit(reply); return; }
#else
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
#endif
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
    String peer = peerArg;
    peer.toLowerCase();
    uint8_t mac[6];
    if (peer.length() && !parseMacStr(peer.c_str(), mac)) { fail(reply, "bad peer address"); emit(reply); return; }
    // La lista blanca y el filtro solo se aplican con el anuncio parado.
    stopAdv();
    if (peer.length() == 0) {
      NimBLEDevice::getAdvertising()->setScanFilter(false, false);
      reply["ok"] = true;
      reply["allow"] = "any";
    } else {
      NimBLEAddress addr(peer.c_str(), BLE_ADDR_PUBLIC);
      for (int i = NimBLEDevice::getNumBonds() - 1; i >= 0; i--) {  // conserva el tipo de direccion
        NimBLEAddress b = NimBLEDevice::getBondedAddress(i);
        char text[18];
        fmtAddrLower(b, text);
        if (peer == text) { addr = b; break; }
      }
      if (NimBLEDevice::whiteListAdd(addr)) {
        NimBLEDevice::getAdvertising()->setScanFilter(true, true);
        reply["ok"] = true;
        reply["allow"] = peer;
      } else {
        fail(reply, "allow failed");
      }
    }
    syncAdvertising();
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

  // Ninguna entrada nueva se mezcla con un job en curso ni pisa un "soltar" pendiente.
  if (sendsInput(op)) {
    if (peers[tgt].job.type == JOB_NONE && releasable(peers[tgt])) retryReleases(tgt);
    if (peers[tgt].job.type != JOB_NONE || releasable(peers[tgt])) { busy(reply); emit(reply); return; }
  }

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
    if (!startJob(tgt, JOB_KEY, activeSink)) { busy(reply); emit(reply); return; }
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
    if (!startJob(tgt, JOB_KEY, activeSink)) { busy(reply); emit(reply); return; }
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
    int gap = req["gapMs"] | kTextGapMs;
    if (!startJob(tgt, JOB_TEXT, activeSink)) { busy(reply); emit(reply); return; }
    PeerJob &j = peers[tgt].job;
    j.text = text;
    j.gapMs = (uint8_t)constrain(gap, 0, 250);
    j.holdMs = (uint16_t)constrain(req["holdMs"] | kTextHoldMs, 8, 40);
    j.startAt = millis();
    j.nextAt = millis();  // fase 0: empieza a teclear ya
    return;
  }
  if (op == "reset") {
    PeerJob &j = peers[tgt].job;
    const bool aborted = j.type != JOB_NONE;
    if (aborted) finishJob(j, false, "aborted");
    peers[tgt].pressReleaseAt = 0;
    keyboardRelease(tgt);
    mouseRelease(tgt);
    consumerRelease(tgt);
    reply["ok"] = true;
    if (aborted) reply["aborted"] = true;
    if (peers[tgt].pending_release) reply["pendingRelease"] = peers[tgt].pending_release;
    emit(reply);
    return;
  }
  if (op == "eject") {
    // Consumer Control Eject (0x00B8): cleanly toggles iOS virtual keyboard.
    // Fase 3: job no bloqueante (0xB8 -> 40 ms -> 0).
    if (!startJob(tgt, JOB_EJECT, activeSink)) { busy(reply); emit(reply); return; }
    PeerJob &j = peers[tgt].job;
    bool ok = consumerReport(tgt, 0x00B8);
    j.okAcc = ok;
    j.nextAt = millis() + 40;  // fase 0: 0xB8 emitido; advanceJobs suelta (0) tras 40 ms
    return;
  }
  if (op == "press_for") {
    int button = req["button"] | 1;
    uint32_t ms = (uint32_t)constrain(req["ms"] | 1000, 1, 60000);
    const uint8_t prev = peers[tgt].mouseButtons;
    peers[tgt].mouseButtons = (uint8_t)(button & 0x07);
    bool ok = mouseReport(tgt, 0, 0, 0);
    if (!ok) peers[tgt].mouseButtons = prev;
    if (ok || prev) peers[tgt].pressReleaseAt = millis() + ms;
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
    if (!startJob(tgt, JOB_FLICK, activeSink)) { busy(reply); emit(reply); return; }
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
    const uint8_t prev = peers[tgt].mouseButtons;
    if (!req["buttons"].isNull()) peers[tgt].mouseButtons = (uint8_t)(req["buttons"].as<int>() & 0x07);
    dx = constrain(dx, -32767, 32767);
    dy = constrain(dy, -32767, 32767);
    wheel = constrain(wheel, -127, 127);
    bool ok = mouseReport(tgt, (int16_t)dx, (int16_t)dy, (int8_t)wheel);
    if (!ok && prev && peers[tgt].mouseButtons == 0 && peers[tgt].subMouse) {
      peers[tgt].pending_release |= REL_MOUSE;
      peers[tgt].releaseRetryAt = millis() + 15;
    }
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
    if (!startJob(tgt, JOB_GLIDE, activeSink)) { busy(reply); emit(reply); return; }
    if (!req["buttons"].isNull()) {
      const uint8_t prev = peers[tgt].mouseButtons;
      peers[tgt].mouseButtons = (uint8_t)(req["buttons"].as<int>() & 0x07);
      // Sin recorrido no sale ningun informe: el cambio de botones se envia aqui.
      if (dx == 0 && dy == 0 && prev != peers[tgt].mouseButtons) {
        if (peers[tgt].mouseButtons) mouseReport(tgt, 0, 0, 0);
        else mouseRelease(tgt);
      }
    }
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
  if (op == "tap" || op == "drag") {
    // Toque o arrastre completo en una orden. holdMs admite pulsacion larga (hasta 5 s).
    const bool drag = op == "drag";
    const int dx = constrain(req["dx"] | 0, -32767, 32767);
    const int dy = constrain(req["dy"] | 0, -32767, 32767);
    const int step = constrain(req["step"] | 16, 4, 24);
    if (!startJob(tgt, drag ? JOB_DRAG : JOB_TAP, activeSink)) { busy(reply); emit(reply); return; }
    PeerJob &j = peers[tgt].job;
    claimOrder(j, req, op);
    j.button = 1;
    j.step = (uint8_t)step;
    j.holdMs = (uint16_t)constrain(req["holdMs"] | 60, 60, 5000);
    j.pinCounts = (uint16_t)constrain(req["pinCounts"] | 4000, 1, 32767);
    j.settleMs = (uint16_t)constrain(req["settleMs"] | 45, 0, 500);
    if (drag) {  // por defecto arranca donde esta el puntero
      j.gapMs = (uint8_t)constrain(req["delayMs"] | 15, 8, 100);
      j.pinLeft = (uint8_t)constrain(req["pin"] | 0, 0, 16);
      j.dwellMs = (uint16_t)constrain(req["dwellMs"] | 120, 100, 150);
      j.dragDx = dx; j.dragDy = dy;
      planGlide(j, constrain(req["fromDx"] | 0, -32767, 32767), constrain(req["fromDy"] | 0, -32767, 32767));
      if (!j.pinLeft && !j.totalSteps) j.phase = 2;
    } else {
      j.gapMs = (uint8_t)constrain(req["delayMs"] | 9, 4, 25);
      j.pinLeft = (uint8_t)constrain(req["pin"] | 4, 0, 16);
      planGlide(j, dx, dy);
    }
    peers[tgt].pressReleaseAt = 0;  // un press_for anterior no suelta a mitad
    if (peers[tgt].mouseButtons) mouseRelease(tgt);  // se llega sin arrastrar
    j.nextAt = millis();
    return;
  }
  if (op == "click") {
    // Fase 3: job no bloqueante (press -> hold min 60 -> release).
    int button = req["button"] | 1;
    if (!startJob(tgt, JOB_CLICK, activeSink)) { busy(reply); emit(reply); return; }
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
    const uint8_t prev = peers[tgt].mouseButtons;
    peers[tgt].mouseButtons = (uint8_t)(button & 0x07);
    bool ok = mouseReport(tgt, 0, 0, 0);
    if (!ok) peers[tgt].mouseButtons = prev;
    reply["ok"] = ok;
    if (!ok) reply["error"] = "notify failed";
    emit(reply);
    return;
  }
  if (op == "up") { peers[tgt].pressReleaseAt = 0; bool ok = mouseRelease(tgt); reply["ok"] = ok; if (!ok) reply["error"] = "notify failed"; emit(reply); return; }
  if (op == "consumer") {
    // Fase 3: job no bloqueante (usage -> hold -> 0).
    uint16_t usage = req["usage"] | 0;
    if (!startJob(tgt, JOB_CONSUMER, activeSink)) { busy(reply); emit(reply); return; }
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
  Serial.setTxBufferSize(4096); // antes de begin: un status largo no bloquea loop()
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

  bleEvtQueue = xQueueCreate(kBleEvtCap, sizeof(BleEvt));
  if (!bleEvtQueue) { delay(100); ESP.restart(); }

  NimBLEDevice::init(gBleName.c_str());
  growMsysPool();
  NimBLEDevice::setPower(9);  // dBm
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
  storeWriteBase = ble_hs_cfg.store_write_cb;
  ble_hs_cfg.store_write_cb = pairStoreWrite;

  server = NimBLEDevice::createServer();
  server->setCallbacks(new ServerCallbacks(), false);
  server->advertiseOnDisconnect(false);  // lo reanuda loop(): no choca con forget/unpair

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

  // IreOS Agent GATT Service (1 Hz keepalive; command/reply only with FARM_ENABLE_REMOTE_CONTROL)
  NimBLEService *kaSvc = server->createService(kKeepaliveSvcUuid);
  keepaliveChr = kaSvc->createCharacteristic(
      kKeepaliveChrUuid,
      NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY);
  keepaliveChr->setCallbacks(&reportCb);
  keepaliveChr->setValue("{\"tick\":0,\"up\":0,\"hid\":0,\"fw\":\"" FARM_FW_VERSION "\"}");

#ifdef FARM_ENABLE_REMOTE_CONTROL
  static RemoteCmdCallbacks remoteCmdCb;
  remoteCmdChr = kaSvc->createCharacteristic(
      kRemoteCmdChrUuid,
      NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_ENC);
  remoteCmdChr->setCallbacks(&remoteCmdCb);

  remoteRepChr = kaSvc->createCharacteristic(
      kRemoteRepChrUuid,
      NIMBLE_PROPERTY::NOTIFY | NIMBLE_PROPERTY::READ_ENC);
  remoteRepChr->setCallbacks(&reportCb);
#endif
  kaSvc->start();

  // Load persisted settings (Wi-Fi stays OFF unless remote control is built in and enabled)
  prefs.begin("ireos", true);
  locked = prefs.getBool("locked", true);
  groupName = prefs.getString("group", "");
#ifdef FARM_ENABLE_REMOTE_CONTROL
  wifiRemoteEnabled = prefs.getBool("wifi_on", false);
  wifiSsid = prefs.getString("wifi_ssid", WIFI_SSID);
  wifiPass = prefs.getString("wifi_pass", WIFI_PASSWORD);
#endif
  prefs.end();
#ifdef FARM_ENABLE_REMOTE_CONTROL
  startOrStopWifiRemote();
#endif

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

// Tope por vuelta: una rafaga de ordenes no retrasa los jobs ni los eventos BLE.
static constexpr uint8_t kMaxCmdsPerTick = 4;

void loop() {
#if defined(ESP32)
  feedLoopWDT();
#endif
  drainBleEvents();
  // Fase 3: avanza los jobs HID de los 3 peers en paralelo (1 paso por peer, sin delay()).
  advanceJobs();
  uint8_t handled = 0;
  while (handled < kMaxCmdsPerTick && Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n') {
      line.trim();
      if (line.length()) {
        activeSink = SINK_SERIAL;
        drainBleEvents();
        handle(line);
        handled++;
      }
      line = "";
    } else if (c != '\r') {
      line += c;
      if (line.length() > 1024) line = "";
    }
  }
#ifdef FARM_ENABLE_REMOTE_CONTROL
  // Drain direct BLE GATT commands sent from iPhone IreOS Agent (Remote Mode)
  String bleCmd;
  uint32_t epoch;
  for (uint8_t n = 0; n < kMaxCmdsPerTick && dequeueBleCmd(epoch, bleCmd); n++) {
    drainBleEvents();
    if (!peerByEpoch(epoch)) continue;  // quien la envio ya no esta
    const uint8_t usbPeer = activePeer;
    activeSink = SINK_BLE;
    replyEpoch = epoch;
    handle(bleCmd);
    activeSink = SINK_SERIAL;
    replyEpoch = 0;
    activePeer = usbPeer;
  }
  // Optional Remote Wi-Fi TCP JSON-lines bridge (:7300)
  if (wifiRemoteEnabled && !locked) {
    if (WiFi.status() == WL_CONNECTED) {
      if (tcpClient && !tcpAuthed && millis() - tcpAcceptedAt > 10000) closeTcpClient();
      if (!tcpClient || !tcpClient.connected()) {
        WiFiClient incoming = tcpServer.available();
        if (incoming) {
          closeTcpClient();
          tcpClient = incoming;
          tcpClient.setNoDelay(true);
          tcpAcceptedAt = millis();
        }
      }
      uint8_t n = 0;
      while (n < kMaxCmdsPerTick && tcpClient && tcpClient.connected() && tcpClient.available()) {
        char c = (char)tcpClient.read();
        if (c == '\n') {
          tcpLine.trim();
          if (tcpLine.length()) {
            String cmd = tcpLine;
            tcpLine = "";
            activeSink = SINK_TCP;
            replySession = tcpSession;
            drainBleEvents();
            handle(cmd);
            activeSink = SINK_SERIAL;
            n++;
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
#endif
  drainBleEvents();
  if (pairWindowOpen && (int32_t)(millis() - pairWindowUntil) >= 0) pairWindowOpen = false;
  // Watchdogs por peer: auto-release de press_for + recovery de peers colgados + connParams diferidos.
  for (uint8_t i = 0; i < kMaxPeers; i++) {
    if (!peers[i].connected) continue;
    if (peers[i].pressReleaseAt != 0 && (int32_t)(millis() - peers[i].pressReleaseAt) >= 0) {
      peers[i].pressReleaseAt = 0;
      mouseRelease(i, 0);
    }
    if (peers[i].pending_release && peers[i].job.type == JOB_NONE &&
        (int32_t)(millis() - peers[i].releaseRetryAt) >= 0) {
      peers[i].releaseRetryAt = millis() + intervalMs(peers[i]);
      retryReleases(i);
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
    // ConnParams diferidos (tras SMP/discovery).
    serviceConnParams(peers[i], millis());
  }
  // 1 Hz BLE Keepalive notify por peer suscrito (supervivencia en background).
  if (keepaliveChr && (millis() - lastHeartbeatMs) >= 1000) {
    lastHeartbeatMs = millis();
    heartbeatTick++;
    char hb[96];
#ifdef FARM_ENABLE_REMOTE_CONTROL
    const int remote = locked ? 0 : 1;
#else
    const int remote = 0;
#endif
    for (uint8_t i = 0; i < kMaxPeers; i++) {
      if (!peers[i].connected || !peers[i].subKeepalive) continue;
      snprintf(hb, sizeof(hb), "{\"tick\":%lu,\"up\":%lu,\"hid\":%d,\"remote\":%d,\"fw\":\"" FARM_FW_VERSION "\"}",
               (unsigned long)heartbeatTick, (unsigned long)millis(),
               (peers[i].subKeyboard || peers[i].subMouse) ? 1 : 0, remote);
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
