/*
 * WaveScanH2 v2.0: ESP32-H2 ile sürekli çalışan 2.4 GHz enerji kaydedici
 *
 * H2'nin 802.15.4 radyosu "energy detect" ile paket çözmeden, o frekanstaki ham sinyal gücünü ölçer:
 * Wi-Fi, Bluetooth, mikrodalga, mouse/kulaklık alıcıları... hepsi görünür.
 * 16 nokta: kanal 11..26 = 2405..2480 MHz (5 MHz arayla).
 *
 * Kart duvara/powerbanke takılı durur ve sürekli ölçer:
 *   - İnce kayıt (/log): her 2 sn'de 16 kanalın en güçlüsü + doluluğu. Halka; ~30 saat tutar.
 *   - Olaylar (/ev): kopma bildirimi ve garip olaylarda 0.1 sn çözünürlükte öncesi/sonrası.
 *   - Dakikalık özet (/min).
 * Telefon Bluetooth (Nordic UART benzeri servis, ad "WaveScan") ile, bilgisayar USB ile aynı komutlarla
 * kayıtları çeker. Protokol: proje kökündeki PROTOKOL.md.
 *
 * BOOT tuşu: bir basış = "kopma oldu" işareti (LED 3 kez beyaz yanıp söner).
 * LED (loş): yeşil/sarı/kırmızı = bant doluluğu, mor = mikrodalga, beyaz hızlı = bütün bant bastırıldı,
 *   mavi nabız = telefon bağlı, camgöbeği = cihaz tanıtılıyor, BUL modunda sıcak/soğuk renkleri.
 *
 * Arduino: "ESP32H2 Dev Module", "USB CDC On Boot: Enabled", bölüm tablosu bu klasördeki partitions.csv
 */
#include <Arduino.h>
#include <LittleFS.h>
#include <Preferences.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
extern "C" {
#include "esp_ieee802154.h"
}

#define FW_VER "2.2"

// ---------------- Pinler (ESP32-H2 Super Mini) ----------------
#define PIN_BTN 9    // BOOT tuşu
#define PIN_RGB 8    // kart üstü WS2812 (varsa)

#define NCH 16
#define FIRST_CH 11
#define ED_SYMBOLS 8           // 8 x 16 us = 128 us ölçüm penceresi
#define REPORT_MS 100

// ---------------- Radyo ----------------
static volatile int8_t edVal = -127;
static volatile bool edDone = false;

extern "C" void IRAM_ATTR esp_ieee802154_energy_detect_done(int8_t power) {
  edVal = power;
  edDone = true;
}

static int edErrors = 0;

static int8_t measure(uint8_t ch) {
  esp_ieee802154_set_channel(ch);
  edDone = false;
  esp_err_t e = esp_ieee802154_energy_detect(ED_SYMBOLS);
  if (e != ESP_OK) { edErrors++; return -127; }
  uint32_t t = micros();
  while (!edDone) {
    if (micros() - t > 5000) { edErrors++; return -127; }
  }
  return edVal;
}

// ---------------- İstatistik ----------------
static int busyDbm = -80;             // bu seviyenin üstü "dolu" sayılır (T-80 ile değişir)
static int8_t rMax[NCH];
static int32_t rSum[NCH];
static uint16_t rCnt[NCH], rBusy[NCH];
static uint32_t sweeps = 0;
static uint8_t lastBusy[NCH];
static int8_t lastAvg[NCH];

static bool mwFlag = false;
static int mwStreak = 0;
static uint8_t overallBusy = 0;
// bütün bant bastırılması (her yeri kaplayan gürültü)
static float flo[NCH];                // her noktanın "sessiz" seviyesi: hızlı iner, çok yavaş çıkar
static bool floInit = false;
static bool wideFlag = false;
static int wideStreak = 0;
static int8_t wideRise = 0;           // bastırma sırasında tabanın ortalama yükselişi (dB)
static int8_t bandFloor = -127;       // bu 0.1 sn'de 16 noktanın ortalamalarının medyanı

// Hiç susmayan cihaz: son 60 sn 2 sn'lik dilimlere bölünür; bir frekansın ortalaması dilimlerin %80'inde
// tabanın 3 dB üstündeyse orada kesintisiz yayın yapan bir cihaz var.
static int32_t slSum[NCH];
static uint8_t slN = 0, slices = 0;
static uint32_t contBits[NCH];
static uint16_t contMask = 0;

static void resetReport() {
  for (int i = 0; i < NCH; i++) { rMax[i] = -127; rSum[i] = 0; rCnt[i] = 0; rBusy[i] = 0; }
  sweeps = 0;
}

// ---------------- BUL modu (sayfadan seçilir, LED sıcak/soğuk gösterir) ----------------
//  gürültü modu: her şeyi bastıran sürekli gürültüyü arar
//  cihaz modu:   seçili frekanslardaki en güçlü vericiyi arar
//  mikrodalga:   cihaz modu, ama sadece mikrodalganın izi (mwFlag) varken
//  tanıtılmış cihaz: 20 cm'deki gücü bilindiği için uzaklık gerçek metreye çevrilir
enum { HT_FLOOR = 0, HT_MASK, HT_MW, HT_DEV };
#define GAPMASK 0xC210                // 2425, 2450, 2475, 2480 MHz: Wi-Fi kanallarının arası (Bluetooth)
#define MWMASK  0x1F00                // 2445..2465 MHz
#define GEN_REF -22                   // tanıtılmamış hedef: küçük (1 mW) verici varsayımı
#define MW_REF  -12
static bool huntOn = false;
static uint8_t huntType = HT_FLOOR;
static uint16_t huntMask = 0xFFFF;
static int8_t huntRef = GEN_REF;
static int8_t huntSlot = -1;
static char huntName[24] = "";
static float huntLvl = -110;
static float huntT = 0;               // 0 = soğuk, 1 = dibinde; LED bunu gösterir
static float huntDist = 99;
static float huntBase = 0;
static bool huntBaseSet = false;
static uint32_t huntIntroAt = 0;
#define HWIN 25                       // son 2.5 sn
static int8_t hwin[HWIN];
static uint8_t hwN = 0, hwPos = 0;
static void huntStart(uint8_t type, uint16_t mask, int8_t ref, int8_t slot, const char *name) {
  huntOn = true; huntType = type; huntMask = mask; huntRef = ref; huntSlot = slot;
  strncpy(huntName, name, sizeof huntName - 1); huntName[sizeof huntName - 1] = 0;
  hwN = 0; hwPos = 0; huntT = 0; huntDist = 99;
  huntBaseSet = false; huntIntroAt = millis();
}
static float estDist(float lvl, float ref) { return 0.2f * powf(10.0f, (ref - lvl) / 25.0f); }
static float distT(float d) { float t = 1.0f - log10f(d / 0.2f) / log10f(75.0f); return t < 0 ? 0 : t > 1 ? 1 : t; }

// Tanıtılmış cihazlar (flash'ta saklanır)
struct Dev { char name[20]; uint16_t mask; int8_t ref; uint8_t used; };
#define NDEV 6
static Dev devs[NDEV];
// Cihaz tanıtma (sayfadan): 2 ölçüm (6 sn), 3 sonuç
static uint8_t learnPhase = 0;
static uint32_t learnAt = 0;
#define LFR 60
static int8_t lbuf[LFR][NCH];
static uint8_t lN = 0;
static int learnSlot = 0;
static char learnName[20] = "";
static bool learnOk = false;
static int8_t learnTop = -127;

// ---------------- Çıkış: USB ve Bluetooth ----------------
// Her satır hem USB'ye hem telefona gidebilir. USB'yi okuyan yoksa Serial.write ~2 sn bekler, bu yüzden
// yalnızca tamponda yer varsa yazılır. Bluetooth'a giden satırlar bir halka tampona girer, loop'ta parça parça
// bildirim olarak gönderilir; telefonun tamponu doluysa beklenir.
enum { SK_USB = 1, SK_BLE = 2 };
#define BTX 8192
static uint8_t btx[BTX];
static uint32_t btxHead = 0, btxTail = 0;           // head - tail = dolu bayt
static volatile bool bleConn = false;
static volatile bool bleSubOk = false;              // telefon bildirimleri açtı mı (ilk yazımda varsayılır)
static volatile uint16_t bleMtu = 23;
static bool liveOn = false;                         // V1: D satırları telefona da gitsin
static BLECharacteristic *txChar = nullptr;
static volatile bool notifyFail = false;

static uint32_t bleFree() { return BTX - (btxHead - btxTail); }
static uint32_t usbFree() { return Serial ? (uint32_t)Serial.availableForWrite() : 0; }
static uint32_t sinkFree(uint8_t sk) { return sk == SK_BLE ? (bleConn ? bleFree() : 0) : usbFree(); }

static void emit(uint8_t sinks, const char *s, int n) {
  if (n <= 0) return;
  if ((sinks & SK_USB) && Serial && Serial.availableForWrite() >= n) Serial.write((const uint8_t *)s, n);
  if ((sinks & SK_BLE) && bleConn && bleFree() >= (uint32_t)n) {
    for (int i = 0; i < n; i++) btx[(btxHead + i) % BTX] = s[i];
    btxHead += n;
  }
}
static void vout(uint8_t sinks, const char *fmt, va_list a) {
  char b[320];
  int n = vsnprintf(b, sizeof b, fmt, a);
  if (n >= (int)sizeof b) n = sizeof b - 1;
  emit(sinks, b, n);
}
static void say(const char *fmt, ...) { va_list a; va_start(a, fmt); vout(SK_USB | SK_BLE, fmt, a); va_end(a); }
static void reply(uint8_t sk, const char *fmt, ...) { va_list a; va_start(a, fmt); vout(sk, fmt, a); va_end(a); }

class TxCb : public BLECharacteristicCallbacks {
  void onStatus(BLECharacteristic *c, Status s, uint32_t code) override {
    if (s != SUCCESS_NOTIFY) notifyFail = true;
  }
};

// Bluetooth halka tamponunu bildirimlerle boşalt (her loop turunda birkaç parça)
static void bleDrain() {
  if (!bleConn) { btxTail = btxHead; return; }
  for (int k = 0; k < 4 && btxHead != btxTail; k++) {
    uint32_t len = btxHead - btxTail, lim = bleMtu > 23 ? bleMtu - 3 : 20;
    if (len > lim) len = lim;
    uint8_t chunk[256];
    for (uint32_t i = 0; i < len; i++) chunk[i] = btx[(btxTail + i) % BTX];
    notifyFail = false;
    txChar->setValue(chunk, len);
    txChar->notify();
    if (notifyFail) return;                          // telefonun/yığının tamponu dolu: sonra tekrar dene
    btxTail += len;
  }
}

// ---------------- Komut alma ----------------
// Bluetooth'tan gelen baytlar NimBLE görevinde gelir; küçük bir kuyruğa konur, loop'ta işlenir.
#define BRX 512
static uint8_t brx[BRX];
static volatile uint32_t brxHead = 0, brxTail = 0;
static portMUX_TYPE brxMux = portMUX_INITIALIZER_UNLOCKED;

class RxCb : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *c) override {
    String v = c->getValue();
    portENTER_CRITICAL(&brxMux);
    for (size_t i = 0; i < v.length(); i++) if (brxHead - brxTail < BRX) brx[brxHead++ % BRX] = v[i];
    portEXIT_CRITICAL(&brxMux);
  }
};

static uint32_t bleConnAt = 0, bleDiscAt = 0;
// Ölçüm döngüsü radyoyu hiç boş bırakmıyor; Bluetooth reklamları çıkamıyor, telefon bağlanırken ilk
// paketler kaçıyor (Android'de hata 133). Bu yüzden 4 sn'de bir 0.8 sn ölçüme ara verip sık reklam yapılır,
// bağlantının ilk 3 sn'sinde de ölçülmez. Bu anların 0.1 sn'lik kareleri işaretlenir (FL_BLE|FL_ADV).
static const uint32_t ADV_PERIOD = 4000, ADV_ON = 800, CONN_QUIET = 3000;
static volatile bool advOn = false;
static uint32_t advAt = 0;
static bool radioQuiet() { return advOn || (bleConn && millis() - bleConnAt < CONN_QUIET); }
class SrvCb : public BLEServerCallbacks {
  void onConnect(BLEServer *s, ble_gap_conn_desc *d) override {
    bleMtu = 23; btxHead = btxTail = 0; bleConnAt = millis(); bleConn = true; advOn = false;
  }
  void onDisconnect(BLEServer *s, ble_gap_conn_desc *d) override {
    bleConn = false; liveOn = false; bleDiscAt = millis();
  }
  void onMtuChanged(BLEServer *s, ble_gap_conn_desc *d, uint16_t mtu) override { bleMtu = mtu; }
};

static void bleInit() {
  BLEDevice::init("WaveScan");
  BLEDevice::setMTU(247);
  BLEServer *srv = BLEDevice::createServer();
  srv->setCallbacks(new SrvCb());
  BLEService *svc = srv->createService("6E400001-B5A3-F393-E0A9-E50E24DCCA9E");
  txChar = svc->createCharacteristic("6E400003-B5A3-F393-E0A9-E50E24DCCA9E", BLECharacteristic::PROPERTY_NOTIFY);
  txChar->addDescriptor(new BLE2902());
  txChar->setCallbacks(new TxCb());
  BLECharacteristic *rx = svc->createCharacteristic("6E400002-B5A3-F393-E0A9-E50E24DCCA9E",
                                                    BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  rx->setCallbacks(new RxCb());
  svc->start();
  BLEAdvertising *adv = BLEDevice::getAdvertising();
  adv->addServiceUUID("6E400001-B5A3-F393-E0A9-E50E24DCCA9E");
  adv->setScanResponse(true);
  adv->setMinInterval(48);                             // pencere içinde 30-40 ms'de bir: telefon hemen bulur
  adv->setMaxInterval(64);
}

static void bleTick() {
  uint32_t now = millis();
  if (bleConn) advOn = false;                          // bağlanınca reklam kendiliğinden durur
  else if (!advOn && now - bleDiscAt > 300 && (advAt == 0 || now - advAt >= ADV_PERIOD)) { advOn = true; advAt = now; BLEDevice::startAdvertising(); }
  else if (advOn && now - advAt >= ADV_ON) { BLEDevice::stopAdvertising(); advOn = false; }
  bleDrain();
}

// ---------------- RGB LED ----------------
static void ledSet(uint8_t r, uint8_t g, uint8_t b) {
#ifdef RGB_BUILTIN
  static uint32_t last = 0xFFFFFFFF;
  uint32_t v = ((uint32_t)r << 16) | ((uint32_t)g << 8) | b;
  if (v == last) return;                  // sadece değişince yaz
  last = v;
  rgbLedWrite(PIN_RGB, r, g, b);
#endif
}

static uint32_t markFlashAt = 0;          // tuşla kopma bildirildi: 3 beyaz flaş

static void ledTick() {
  uint32_t now = millis();
  if (markFlashAt && now - markFlashAt < 1500) {
    if (((now - markFlashAt) / 250) % 2 == 0) ledSet(60, 60, 60); else ledSet(0, 0, 0);
    return;
  }
  if (learnPhase) { if ((now / 150) % 2) ledSet(0, 45, 45); else ledSet(0, 6, 6); return; }   // tanıtılıyor: camgöbeği
  if (huntOn) {
    if (now - huntIntroAt < 1200) {         // moda girerken: gürültü modu 1, cihaz modu 2 beyaz flaş
      uint32_t ph = (now - huntIntroAt) / 200;
      if (ph % 2 == 0 && ph / 2 < (huntType == HT_FLOOR ? 1u : 2u)) ledSet(50, 50, 50); else ledSet(0, 0, 0);
      return;
    }
    float t = huntT;
    static const uint8_t P[5][3] = {{0, 0, 70}, {0, 50, 50}, {0, 70, 0}, {60, 45, 0}, {80, 0, 0}};
    float x = t * 4; int k = (int)x; if (k > 3) k = 3; float f = x - k;
    uint8_t c[3];
    for (int j = 0; j < 3; j++) c[j] = P[k][j] + (P[k + 1][j] - P[k][j]) * f;
    uint32_t period = 1000 - (uint32_t)(t * 880);   // 1 sn -> 0.12 sn
    bool on = t > 0.95f || (now % period) < 45;
    if (on) ledSet(c[0], c[1], c[2]); else ledSet(0, 0, 0);
    return;
  }
  if (wideFlag) { if ((now / 80) % 2) ledSet(30, 30, 30); else ledSet(0, 0, 0); return; }
  if (mwFlag) { if ((now / 200) % 2) ledSet(16, 0, 16); else ledSet(0, 0, 0); return; }
  if (bleConn && (now % 2000) < 120) { ledSet(0, 0, 25); return; }   // telefon bağlı: 2 sn'de bir mavi
  if (overallBusy < 15) ledSet(0, 5, 0);                              // loş: geceleri rahatsız etmesin
  else if (overallBusy < 40) ledSet(6, 4, 0);
  else ledSet(8, 0, 0);
}

// ---------------- Kayıt: RAM halka tamponu + olaylar ----------------
enum { FL_WIDE = 1, FL_MW = 2, FL_BLE = 4, FL_MARK = 8, FL_LOW = 16, FL_ADV = 32 };  // 32: Bluetooth için ölçüme ara verildi (4 ile birlikte)
struct Frame { int8_t mx[NCH]; int8_t av[NCH]; uint8_t bz[NCH]; uint8_t fl; };
#define RING 1200                     // 120 sn @ 10 Hz (~59 KB RAM)
#define PRE_AUTO 100                  // garip olay: 10 sn öncesi
#define PRE_MANUAL 300                // kopma bildirimi: 30 sn öncesi (insan geç fark eder)
#define POST 100                      // 10 sn sonrası
#define MAX_EVENTS 30
struct EvHeader { uint32_t magic; uint8_t type; int8_t info; uint16_t n; uint32_t boot; uint32_t trigMs; uint16_t trigger; uint16_t pad; };   // 20 bayt
enum { EV_MW = 1, EV_SPIKE = 2, EV_CROWD = 3, EV_MANUAL = 4, EV_WIDE = 5 };  // 4: kopma bildirimi, info = cihaz no (-1 = tuş)

static Frame ring[RING];
static uint32_t ringCount = 0;
static uint32_t bootNo = 0, evFirst = 0, evNext = 0;
static bool fsOk = false;
static Preferences prefs;
static float base[NCH];
static bool baseInit = false;
static int crowdStreak = 0;
static bool crowdArmed = true;
static bool prevMw = false, prevWide = false;
static uint32_t lastEvMs[6] = {0, 0, 0, 0, 0, 0};
static struct { bool active; uint8_t type; int8_t info; uint32_t trigFrame; uint32_t trigMs; } pend = {false, 0, 0, 0, 0};
static uint8_t frameFlags = 0;        // bu 0.1 sn'nin bayrakları
static bool advFrame = false;          // bu 0.1 sn'nin bir kısmında Bluetooth için ölçülmedi
static bool markThisWindow = false;   // ince kayıt penceresinde kopma işareti oldu

static String evPath(uint32_t seq) { return String("/ev/") + seq + ".bin"; }

// ---------------- İnce kayıt (/log): 2 sn'lik kayıtlar, 64 KB'lık segmentler halinde halka ----------------
#define SEG_MAGIC 0x31475357
#define SEG_HDR 24
#define REC_SIZE 38
#define SEG_MAX_BYTES 65536
#define RECS_PER_SEG ((SEG_MAX_BYTES - SEG_HDR) / REC_SIZE)
#define LOGBUF_RECS 32                // RAM'de biriktir, ~1 dk'da bir yaz (flash yıpranmasın)
struct __attribute__((packed)) SegHeader { uint32_t magic, seg, boot, startUptime, epochAtBoot; uint16_t recSize, version; };
struct __attribute__((packed)) LogRec { uint32_t sec; uint8_t flags; int8_t floor; int8_t mx[NCH]; uint8_t bz[NCH]; };

static uint32_t segFirst = 0, segNext = 0, segBootFirst = 0, maxSeg = 20;
static uint32_t segRecs = 0;          // açık segmentteki kayıt sayısı (yazılmamışlar dahil)
static LogRec logBuf[LOGBUF_RECS];
static uint8_t logBufN = 0;
static uint32_t epochAtBoot = 0;      // telefon saati verdiyse: millis()=0 anının unix saniyesi
// 2 sn biriktirici
static int8_t accMax[NCH];
static uint16_t accBusy[NCH];
static int32_t accFloor = 0;
static uint8_t accN = 0, accFlags = 0, accLow = 0;
static uint32_t accSec = 0;

static String segPath(uint32_t s) { return String("/log/") + s + ".bin"; }
static uint32_t segOpen() { return segNext - 1; }

static void segRemoveOldest() {
  if (segFirst + 1 >= segNext) return;              // açık olanı silme
  LittleFS.remove(segPath(segFirst));
  segFirst++;
}

// Olay silme: kopma bildirimleri (elle/tuşla) korunur. Otomatik olaylar (ortamdaki ani sinyal vb.) sık olur;
// en eskisini silmek kopma kayıtlarını 1 saatte hafızadan iterdi. Önce bozuk/otomatik olanların en eskisi silinir.
static uint32_t evPresent() {
  uint32_t n = 0;
  for (uint32_t s = evFirst; s < evNext; s++) if (LittleFS.exists(evPath(s))) n++;
  return n;
}

static void evEvict() {
  const uint32_t NONE = 0xFFFFFFFF;
  uint32_t oldAny = NONE, oldAuto = NONE, oldBad = NONE, nMan = 0;
  for (uint32_t s = evFirst; s < evNext; s++) {
    File f = LittleFS.open(evPath(s), "r");
    if (!f) continue;
    EvHeader h;
    bool ok = f.read((uint8_t *)&h, sizeof h) == sizeof h && h.magic == 0x57415645;
    f.close();
    if (oldAny == NONE) oldAny = s;
    if (!ok) { if (oldBad == NONE) oldBad = s; }
    else if (h.type == EV_MANUAL) nMan++;
    else if (oldAuto == NONE) oldAuto = s;
  }
  // kopma bildirimleri en çok MAX_EVENTS-10 tane korunur; geri kalan yer otomatik olaylarındır
  uint32_t v = oldBad != NONE ? oldBad : (oldAuto != NONE && nMan < MAX_EVENTS - 10) ? oldAuto : oldAny;
  if (v != NONE) LittleFS.remove(evPath(v));
  while (evFirst < evNext && !LittleFS.exists(evPath(evFirst))) evFirst++;
  prefs.putUInt("evFirst", evFirst);
}

static void ensureSpace() {
  while (LittleFS.totalBytes() - LittleFS.usedBytes() < 96 * 1024) {
    if (evPresent() > 5) evEvict();
    else if (segNext - segFirst > 2) segRemoveOldest();
    else if (evPresent() > 0) evEvict();
    else break;
  }
}

static void segStart() {
  uint32_t s = segNext++;
  prefs.putUInt("segNext", segNext);
  while (segNext - segFirst > maxSeg) segRemoveOldest();
  ensureSpace();
  File f = LittleFS.open(segPath(s), "w");
  if (f) {
    SegHeader h = {SEG_MAGIC, s, bootNo, millis() / 1000, epochAtBoot, REC_SIZE, 1};
    f.write((uint8_t *)&h, sizeof h);
    f.close();
  }
  segRecs = 0;
}

static void logFlush() {
  if (!fsOk || !logBufN) return;
  File f = LittleFS.open(segPath(segOpen()), "a");
  if (f) { f.write((uint8_t *)logBuf, logBufN * sizeof(LogRec)); f.close(); }
  logBufN = 0;
}

static void logInit() {
  if (!fsOk) return;
  if (!LittleFS.exists("/log")) LittleFS.mkdir("/log");
  segNext = prefs.getUInt("segNext", 0);
  uint32_t lo = 0xFFFFFFFF, hi = 0; bool any = false;
  File d = LittleFS.open("/log");
  for (File f = d.openNextFile(); f; f = d.openNextFile()) {
    uint32_t n = strtoul(f.name(), nullptr, 10);
    if (n < lo) lo = n;
    if (n > hi) hi = n;
    any = true;
    f.close();
  }
  d.close();
  if (any && hi + 1 > segNext) segNext = hi + 1;
  segFirst = any ? lo : segNext;
  // olaylara ve dakikalara ~700 KB bırak, gerisi ince kayıt
  int64_t avail = (int64_t)LittleFS.totalBytes() - 720 * 1024;
  maxSeg = avail > 0 ? (uint32_t)(avail / SEG_MAX_BYTES) : 4;
  if (maxSeg < 4) maxSeg = 4;
  if (maxSeg > 60) maxSeg = 60;
  segStart();                                        // her açılış yeni segmentle başlar
  segBootFirst = segOpen();
}

static float capHours() { return maxSeg * (float)RECS_PER_SEG * 2.0f / 3600.0f; }

// telefon saati verince bu açılışın segment başlıklarına yaz
static void setEpoch(uint32_t epoch) {
  epochAtBoot = epoch - millis() / 1000;
  logFlush();
  for (uint32_t s = max(segBootFirst, segFirst); s < segNext; s++) {
    File f = LittleFS.open(segPath(s), "r+");
    if (!f) continue;
    f.seek(16);
    f.write((uint8_t *)&epochAtBoot, 4);
    f.close();
  }
}

static void logAccum() {
  if (accN == 0) {
    accSec = millis() / 1000;
    for (int i = 0; i < NCH; i++) { accMax[i] = -127; accBusy[i] = 0; }
    accFloor = 0; accFlags = 0; accLow = 0;
  }
  for (int i = 0; i < NCH; i++) { if (rMax[i] > accMax[i]) accMax[i] = rMax[i]; accBusy[i] += lastBusy[i]; }
  accFloor += bandFloor;
  accFlags |= (frameFlags & (FL_WIDE | FL_MW)) | (bleConn ? FL_BLE : 0);   // ara kareleri tutulan değer: kaydı "bağlı" yapmaz
  if (sweeps < 10 && !advFrame) accLow++;
  if (++accN < 20) return;
  LogRec &r = logBuf[logBufN++];
  r.sec = accSec;
  r.flags = accFlags | (markThisWindow ? FL_MARK : 0) | (accLow > accN / 2 ? FL_LOW : 0);
  r.floor = (int8_t)(accFloor / accN);
  for (int i = 0; i < NCH; i++) { r.mx[i] = accMax[i]; r.bz[i] = (uint8_t)(accBusy[i] / accN); }
  markThisWindow = false;
  accN = 0;
  segRecs++;
  if (logBufN >= LOGBUF_RECS) logFlush();
  if (segRecs >= RECS_PER_SEG) { logFlush(); segStart(); }
}

// ---------------- Olaylar ----------------
static void recorderInit() {
  prefs.begin("wavescan", false);
  bootNo = prefs.getUInt("boot", 0) + 1;
  prefs.putUInt("boot", bootNo);
  evFirst = prefs.getUInt("evFirst", 0);
  evNext = prefs.getUInt("evNext", 0);
  fsOk = LittleFS.begin(true);
  if (fsOk && !LittleFS.exists("/ev")) LittleFS.mkdir("/ev");
  if (fsOk && !LittleFS.exists("/min")) LittleFS.mkdir("/min");
  // olay numaraları: flash'ta gerçekten duran dosyalara göre düzelt (bölüm tablosu değişince dosyalar gider)
  if (fsOk) {
    uint32_t lo = 0xFFFFFFFF, hi = 0; bool any = false;
    File d = LittleFS.open("/ev");
    for (File f = d.openNextFile(); f; f = d.openNextFile()) { uint32_t n = strtoul(f.name(), nullptr, 10); if (n < lo) lo = n; if (n > hi) hi = n; any = true; f.close(); }
    d.close();
    if (any) { evFirst = lo; if (hi + 1 > evNext) evNext = hi + 1; } else evFirst = evNext;
  }
  // dakikalık özet: son 8 açılışın dosyaları tutulur
  if (fsOk) {
    String old[16]; int n = 0;
    File d = LittleFS.open("/min");
    for (File f = d.openNextFile(); f && n < 16; f = d.openNextFile()) {
      uint32_t b = strtoul(f.name(), nullptr, 10);
      if (b + 8 <= bootNo) old[n++] = String("/min/") + f.name();
      f.close();
    }
    d.close();
    for (int i = 0; i < n; i++) LittleFS.remove(old[i]);
  }
}

static void trigger(uint8_t type, int8_t info) {
  uint32_t now = millis();
  if (!fsOk) return;
  if (type == EV_MANUAL) {                                       // kullanıcı bildirimi her zaman öncelikli
    markThisWindow = true;
    if (pend.active) { pend.type = EV_MANUAL; pend.info = info; return; }
    pend = {true, type, info, ringCount, now};
    return;
  }
  if (pend.active) return;
  uint32_t gap = type == EV_SPIKE ? 120000 : 30000;             // ani sinyal 2 dk'da, diğerleri 30 sn'de bir
  if (lastEvMs[type] && now - lastEvMs[type] < gap) return;
  lastEvMs[type] = now;
  pend = {true, type, info, ringCount, now};
}

static void saveEvent() {
  uint32_t end = ringCount;
  uint32_t oldest = ringCount > RING ? ringCount - RING : 0;
  uint32_t pre = pend.type == EV_MANUAL ? PRE_MANUAL : PRE_AUTO;
  uint32_t start = pend.trigFrame > pre ? pend.trigFrame - pre : 0;
  if (start < oldest) start = oldest;
  while (evPresent() >= MAX_EVENTS) evEvict();
  ensureSpace();
  File f = LittleFS.open(evPath(evNext), "w");
  if (f) {
    EvHeader h = {0x57415645, pend.type, pend.info, (uint16_t)(end - start), bootNo, pend.trigMs, (uint16_t)(pend.trigFrame - start), 0};
    f.write((uint8_t *)&h, sizeof h);
    for (uint32_t k = start; k < end; k++) f.write((uint8_t *)&ring[k % RING], sizeof(Frame));
    f.close();
    say("V,%lu,%d\n", (unsigned long)evNext, pend.type);
    evNext++;
    prefs.putUInt("evFirst", evFirst);
    prefs.putUInt("evNext", evNext);
  }
  pend.active = false;
}

static void recordFrame() {
  Frame &fr = ring[ringCount % RING];
  for (int i = 0; i < NCH; i++) { fr.mx[i] = rMax[i]; fr.av[i] = lastAvg[i]; fr.bz[i] = lastBusy[i]; }
  fr.fl = frameFlags | (sweeps < 10 && !advFrame ? FL_LOW : 0);
  ringCount++;

  if (!baseInit) { for (int i = 0; i < NCH; i++) base[i] = rMax[i]; baseInit = true; }
  if (mwFlag && !prevMw) trigger(EV_MW, 0);
  prevMw = mwFlag;
  if (wideFlag && !prevWide) trigger(EV_WIDE, wideRise);
  prevWide = wideFlag;
  if (ringCount > 300 && !bleConn && !advFrame) {                  // ilk 30 sn taban otursun; telefon bağlıyken onun sinyali sayılmasın
    for (int i = 0; i < NCH; i++)
      if (rMax[i] >= -50 && rMax[i] > base[i] + 35) { trigger(EV_SPIKE, (int8_t)i); break; }
  }
  for (int i = 0; i < NCH; i++) base[i] = base[i] * 0.995f + rMax[i] * 0.005f;
  if (overallBusy >= 50) { if (++crowdStreak >= 50 && crowdArmed) { trigger(EV_CROWD, 0); crowdArmed = false; } }
  else { crowdStreak = 0; if (overallBusy < 30) crowdArmed = true; }

  if (pend.active && ringCount - pend.trigFrame >= POST) saveEvent();
}

// ---------------- Dakikalık özet ----------------
struct MinRec { uint32_t ms; int8_t floorAvg, floorMax, peak; uint8_t busyAvg, busyMax, pad; uint16_t wide, mw; };
static int32_t mFloorSum = 0;
static int8_t mFloorMax = -127, mPeak = -127;
static uint32_t mBusySum = 0, mStart = 0;
static uint8_t mBusyMax = 0;
static uint16_t mWide = 0, mMw = 0, mN = 0;

static void minuteTick() {
  mFloorSum += bandFloor;
  if (bandFloor > mFloorMax) mFloorMax = bandFloor;
  for (int i = 0; i < NCH; i++) if (rMax[i] > mPeak) mPeak = rMax[i];
  mBusySum += overallBusy;
  if (overallBusy > mBusyMax) mBusyMax = overallBusy;
  if (wideFlag) mWide++;
  if (mwFlag) mMw++;
  mN++;
  uint32_t now = millis();
  if (now - mStart < 60000) return;
  MinRec r = {now, (int8_t)(mFloorSum / mN), mFloorMax, mPeak, (uint8_t)(mBusySum / mN), mBusyMax, 0, mWide, mMw};
  if (fsOk) {
    ensureSpace();
    File f = LittleFS.open(String("/min/") + bootNo + ".bin", "a");
    if (f) { if (f.size() < 7UL * 1440 * sizeof(MinRec)) f.write((uint8_t *)&r, sizeof r); f.close(); }
  }
  mFloorSum = 0; mFloorMax = -127; mPeak = -127; mBusySum = 0; mBusyMax = 0; mWide = 0; mMw = 0; mN = 0;
  mStart = now;
}

// ---------------- Uzun dökümler (iş kuyruğu) ----------------
// Bir segment ~95 KB metin eder; hepsi birden tampona sığmaz. Her loop turunda, isteyen tarafın
// tamponunda yer oldukça birkaç satır üretilir. Ölçüm hiç durmaz.
enum { J_NONE = 0, J_LIST, J_EVENT, J_SEG, J_MIN };
struct Job { uint8_t type, sink; uint32_t arg; };
#define JQ 8
static Job jq[JQ];
static uint8_t jqN = 0;
static struct { bool on; Job j; File f; uint32_t pos, k, n, lastProgress; uint32_t boots[16]; uint8_t nb, bi; } cur;

static void jobAdd(uint8_t type, uint32_t arg, uint8_t sink) {
  if (jqN < JQ) jq[jqN++] = {type, sink, arg};
}

static const char B64[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
static int b64(const uint8_t *in, int n, char *out) {
  int o = 0;
  for (int i = 0; i < n; i += 3) {
    uint32_t v = in[i] << 16 | (i + 1 < n ? in[i + 1] << 8 : 0) | (i + 2 < n ? in[i + 2] : 0);
    out[o++] = B64[(v >> 18) & 63];
    out[o++] = B64[(v >> 12) & 63];
    out[o++] = i + 1 < n ? B64[(v >> 6) & 63] : '=';
    out[o++] = i + 2 < n ? B64[v & 63] : '=';
  }
  out[o] = 0;
  return o;
}

static void jobBegin() {
  cur.j = jq[0];
  for (int i = 1; i < jqN; i++) jq[i - 1] = jq[i];
  jqN--;
  cur.on = true; cur.pos = 0; cur.k = 0; cur.n = 0; cur.lastProgress = millis();
  uint8_t sk = cur.j.sink;
  switch (cur.j.type) {
    case J_LIST:
      reply(sk, "U,%lu,%lu,%lu\n", (unsigned long)millis(), (unsigned long)bootNo, (unsigned long)evPresent());
      cur.k = evFirst;
      break;
    case J_EVENT: {
      cur.f = LittleFS.open(evPath(cur.j.arg), "r");
      EvHeader h;
      if (!cur.f || cur.f.read((uint8_t *)&h, sizeof h) != sizeof h) { reply(sk, "G,missing,%lu\n", (unsigned long)cur.j.arg); if (cur.f) cur.f.close(); cur.on = false; return; }
      cur.n = h.n;
      break;
    }
    case J_SEG:
      if (cur.j.arg == segOpen()) logFlush();
      cur.f = LittleFS.open(segPath(cur.j.arg), "r");
      if (!cur.f) { reply(sk, "S,%lu,missing\n", (unsigned long)cur.j.arg); cur.on = false; return; }
      cur.n = cur.f.size();
      break;
    case J_MIN: {
      cur.nb = 0; cur.bi = 0;
      File d = LittleFS.open("/min");
      for (File f = d.openNextFile(); f && cur.nb < 16; f = d.openNextFile()) { cur.boots[cur.nb++] = strtoul(f.name(), nullptr, 10); f.close(); }
      d.close();
      for (int i = 1; i < cur.nb; i++) { uint32_t v = cur.boots[i]; int j = i - 1; while (j >= 0 && cur.boots[j] > v) { cur.boots[j + 1] = cur.boots[j]; j--; } cur.boots[j + 1] = v; }
      break;
    }
  }
}

// bir satır üretir; iş bittiyse false döner
static bool jobStep() {
  uint8_t sk = cur.j.sink;
  char b[320];
  switch (cur.j.type) {
    case J_LIST: {
      while (cur.k < evNext) {
        uint32_t s = cur.k++;
        File f = LittleFS.open(evPath(s), "r");
        if (!f) continue;
        EvHeader h;
        bool ok = f.read((uint8_t *)&h, sizeof h) == sizeof h && h.magic == 0x57415645;
        f.close();
        if (ok) { reply(sk, "L,%lu,%d,%lu,%lu,%d,%d,%d\n", (unsigned long)s, h.type, (unsigned long)h.boot, (unsigned long)h.trigMs, h.n, h.trigger, h.info); return true; }
      }
      reply(sk, "L,end\n");
      return false;
    }
    case J_EVENT: {
      Frame fr;
      if (cur.k < cur.n && cur.f.read((uint8_t *)&fr, sizeof fr) == sizeof fr) {
        int n = snprintf(b, sizeof b, "G,%lu,%lu", (unsigned long)cur.j.arg, (unsigned long)cur.k);
        for (int i = 0; i < NCH; i++) n += snprintf(b + n, sizeof b - n, ",%d", fr.mx[i]);
        for (int i = 0; i < NCH; i++) n += snprintf(b + n, sizeof b - n, ",%d", fr.av[i]);
        for (int i = 0; i < NCH; i++) n += snprintf(b + n, sizeof b - n, ",%d", fr.bz[i]);
        n += snprintf(b + n, sizeof b - n, ",%d\n", fr.fl);
        emit(sk, b, n);
        cur.k++;
        return true;
      }
      cur.f.close();
      reply(sk, "G,end,%lu\n", (unsigned long)cur.j.arg);
      return false;
    }
    case J_SEG: {
      uint8_t raw[180];
      int got = cur.pos < cur.n ? cur.f.read(raw, min((uint32_t)sizeof raw, cur.n - cur.pos)) : 0;
      if (got > 0) {
        int n = snprintf(b, sizeof b, "S,%lu,%lu,", (unsigned long)cur.j.arg, (unsigned long)cur.pos);
        n += b64(raw, got, b + n);
        b[n++] = '\n';
        emit(sk, b, n);
        cur.pos += got;
        return true;
      }
      cur.f.close();
      reply(sk, "S,%lu,end,%lu\n", (unsigned long)cur.j.arg, (unsigned long)cur.pos);
      return false;
    }
    case J_MIN: {
      while (cur.bi < cur.nb) {
        if (!cur.f) { cur.f = LittleFS.open(String("/min/") + cur.boots[cur.bi] + ".bin", "r"); if (!cur.f) { cur.bi++; continue; } }
        MinRec r;
        if (cur.f.read((uint8_t *)&r, sizeof r) == sizeof r) {
          reply(sk, "H,%lu,%lu,%d,%d,%d,%d,%d,%d,%d\n", (unsigned long)cur.boots[cur.bi], (unsigned long)r.ms, r.floorAvg, r.floorMax, r.peak, r.busyAvg, r.busyMax, r.wide, r.mw);
          return true;
        }
        cur.f.close(); cur.f = File(); cur.bi++;
      }
      reply(sk, "H,end,%lu,%lu\n", (unsigned long)millis(), (unsigned long)bootNo);
      return false;
    }
  }
  return false;
}

static void jobTick() {
  if (!cur.on) { if (!jqN) return; jobBegin(); if (!cur.on) return; }
  for (int k = 0; k < 4; k++) {
    if (sinkFree(cur.j.sink) < 330) {
      if (millis() - cur.lastProgress > 8000) {      // okuyan yok: işi bırak
        if (cur.f) cur.f.close();
        cur.f = File(); cur.on = false;
      }
      return;
    }
    cur.lastProgress = millis();
    if (!jobStep()) { if (cur.f) cur.f.close(); cur.f = File(); cur.on = false; return; }
  }
}

static void clearEvents(uint8_t sk) {
  for (uint32_t s = evFirst; s < evNext; s++) LittleFS.remove(evPath(s));
  evFirst = evNext;
  prefs.putUInt("evFirst", evFirst);
  reply(sk, "I,kayitlar_silindi\n");
  jobAdd(J_LIST, 0, sk);
}

// ---------------- Cihaz tanıtma ----------------
// Kart cihaza 20 cm yaklaştırılır, 6 sn ölçülür. Cihazın en güçlü frekansına 10 dB yakın olan frekanslar
// cihazın "imzası" olur; 20 cm'deki gücü (2.5 sn'lik en yüksek değerlerin ortancası) uzaklık hesabının referansıdır.
static void sort8(int8_t *v, int n) { for (int i = 1; i < n; i++) { int8_t x = v[i]; int j = i - 1; while (j >= 0 && v[j] > x) { v[j + 1] = v[j]; j--; } v[j + 1] = x; } }

static void devLoad() {
  if (prefs.getBytes("devs", devs, sizeof devs) != sizeof devs) memset(devs, 0, sizeof devs);
  for (int s = 0; s < NDEV; s++) devs[s].name[sizeof devs[s].name - 1] = 0;
}
static void devSave() { prefs.putBytes("devs", devs, sizeof devs); }
static void devList() {
  for (int s = 0; s < NDEV; s++) if (devs[s].used) say("K,%d,%x,%d,%s\n", s, devs[s].mask, devs[s].ref, devs[s].name);
  say("K,end\n");
}
static void sayHunt() { say("I,hunt,%d,%d,%s\n", huntOn ? huntType + 1 : 0, huntSlot, huntOn ? huntName : "-"); }

static void learnFinish() {
  int8_t lv[NCH], col[LFR];
  learnTop = -127;
  for (int i = 0; i < NCH; i++) {
    for (int k = 0; k < lN; k++) col[k] = lbuf[k][i];
    sort8(col, lN);
    lv[i] = col[min(lN - 1, lN * 9 / 10)];                // %90'lık değer: tek bir rastgele fırlama sayılmaz
    if (lv[i] > learnTop) learnTop = lv[i];
  }
  learnOk = learnTop >= -70;
  if (!learnOk) return;
  uint16_t mask = 0;
  for (int i = 0; i < NCH; i++) if (lv[i] >= learnTop - 10 && lv[i] >= -75) mask |= 1 << i;
  int8_t mm[LFR], wm[LFR]; int nw = 0;
  for (int k = 0; k < lN; k++) { int8_t m = -127; for (int i = 0; i < NCH; i++) if ((mask >> i) & 1 && lbuf[k][i] > m) m = lbuf[k][i]; mm[k] = m; }
  for (int k = HWIN - 1; k < lN; k++) { int8_t m = -127; for (int j = k - HWIN + 1; j <= k; j++) if (mm[j] > m) m = mm[j]; wm[nw++] = m; }
  sort8(wm, nw);
  Dev &d = devs[learnSlot];
  memset(&d, 0, sizeof d);
  strncpy(d.name, learnName, sizeof d.name - 1);
  d.mask = mask; d.ref = wm[nw / 2]; d.used = 1;
  devSave();
}

static void learnStart(int slot, const char *name) {
  learnSlot = slot;
  strncpy(learnName, name, sizeof learnName - 1); learnName[sizeof learnName - 1] = 0;
  learnPhase = 2;                                         // sayfa kendi geri sayımını yapar
  learnAt = millis(); lN = 0; learnOk = false; learnTop = -127;
}

static void learnTick() {
  uint32_t now = millis();
  if (learnPhase == 2) {
    for (int i = 0; i < NCH; i++) lbuf[lN][i] = rMax[i];
    if (++lN >= LFR) {
      learnFinish();
      learnPhase = 3; learnAt = now;
      say("I,learn,%s,%d,%d\n", learnOk ? "ok" : "fail", learnSlot, learnTop);
      if (learnOk) { devList(); huntStart(HT_DEV, devs[learnSlot].mask, devs[learnSlot].ref, learnSlot, devs[learnSlot].name); sayHunt(); }
    }
  } else if (learnPhase == 3 && now - learnAt >= 3500) learnPhase = 0;
}

// ---------------- Komutlar (USB ve Bluetooth aynı) ----------------
static void handleCmd(char *c, uint8_t sk) {
  int len = strlen(c);
  if (!len) return;
  if (c[0] == 'Z') {                                      // durum
    char cap[12]; snprintf(cap, sizeof cap, "%.1f", capHours());
    reply(sk, "Z,%lu,%lu,%lu,%lu,%lu,%lu,%s,%lu,%lu,%s\n", (unsigned long)bootNo, (unsigned long)millis(), (unsigned long)epochAtBoot,
          (unsigned long)segFirst, (unsigned long)segNext, (unsigned long)(SEG_HDR + segRecs * REC_SIZE), cap,
          (unsigned long)evFirst, (unsigned long)evNext, FW_VER);
  } else if (c[0] == 'U' && len > 1) {                    // U<epoch> -> saat
    uint32_t e = strtoul(c + 1, nullptr, 10);
    if (e > 1600000000UL) { setEpoch(e); reply(sk, "I,time,%lu\n", (unsigned long)e); }
  } else if (c[0] == 'V' && len > 1) {                    // V1/V0 -> telefona canlı akış
    if (sk == SK_BLE) liveOn = c[1] == '1';
    reply(sk, "I,live,%d\n", liveOn ? 1 : 0);
  } else if (c[0] == 'S' && c[1] == 'g' && len > 2) {     // Sg<n> -> ince kayıt segmenti
    jobAdd(J_SEG, strtoul(c + 2, nullptr, 10), sk);
  } else if (c[0] == 'T' && len > 1) {                    // T-80 -> doluluk eşiği
    int v = atoi(c + 1);
    if (v <= -40 && v >= -110) busyDbm = v;
    reply(sk, "I,threshold,%d\n", busyDbm);
  } else if (c[0] == 'L') {
    jobAdd(J_LIST, 0, sk);
  } else if (c[0] == 'G' && len > 1) {
    jobAdd(J_EVENT, strtoul(c + 1, nullptr, 10), sk);
  } else if (c[0] == 'M' && len > 1) {                    // M2 -> 2 numaralı cihaz koptu
    int v = atoi(c + 1);
    trigger(EV_MANUAL, (int8_t)v);
    say("I,mark,%d\n", v);
  } else if (c[0] == 'B' && len > 1) {                    // Bffff -> frekans maskesiyle arama; B0 -> kapat
    uint16_t m = (uint16_t)strtoul(c + 1, nullptr, 16);
    if (m) huntStart(HT_MASK, m, GEN_REF, -1, m == 0xFFFF ? "EN GÜÇLÜ VERİCİ" : m == GAPMASK ? "BLUETOOTH" : m == contMask ? "HİÇ SUSMAYAN" : "SEÇİLİ FREKANS");
    else huntOn = false;
    sayHunt();
  } else if (c[0] == 'F') {
    huntStart(HT_FLOOR, 0xFFFF, 0, -1, "GECE GÜRÜLTÜSÜ");
    sayHunt();
  } else if (c[0] == 'W') {
    huntStart(HT_MW, MWMASK, MW_REF, -1, "MİKRODALGA");
    sayHunt();
  } else if (c[0] == 'C' && len > 1) {
    int s = atoi(c + 1);
    if (s >= 0 && s < NDEV && devs[s].used) huntStart(HT_DEV, devs[s].mask, devs[s].ref, s, devs[s].name);
    sayHunt();
  } else if (c[0] == 'Q') {
    devList();
  } else if ((c[0] == 'Y' || c[0] == 'P') && len > 2) {   // Y2,Kulaklık -> tanıt; P2,Kulaklık -> adını değiştir
    int s = atoi(c + 1);
    const char *nm = strchr(c, ',');
    if (s >= 0 && s < NDEV && nm && nm[1]) {
      if (c[0] == 'Y') learnStart(s, nm + 1);
      else if (devs[s].used) { strncpy(devs[s].name, nm + 1, sizeof devs[s].name - 1); devs[s].name[sizeof devs[s].name - 1] = 0; devSave(); devList(); }
    }
  } else if (c[0] == 'R' && len > 1) {
    int s = atoi(c + 1);
    if (s >= 0 && s < NDEV) { devs[s].used = 0; devSave(); if (huntType == HT_DEV && huntSlot == s) huntOn = false; devList(); }
  } else if (c[0] == 'H') {
    jobAdd(J_MIN, 0, sk);
  } else if (strcmp(c, "XALL") == 0) {
    clearEvents(sk);
  }
}

static char usbBuf[96], bleBuf[192];
static int usbLen = 0, bleLen = 0;

static void handleInput() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') { usbBuf[usbLen] = 0; handleCmd(usbBuf, SK_USB); usbLen = 0; }
    else if (usbLen < (int)sizeof usbBuf - 1) usbBuf[usbLen++] = ch;
  }
  while (brxTail != brxHead) {
    char ch;
    portENTER_CRITICAL(&brxMux);
    ch = brx[brxTail++ % BRX];
    portEXIT_CRITICAL(&brxMux);
    if (ch == '\n' || ch == '\r') { bleBuf[bleLen] = 0; handleCmd(bleBuf, SK_BLE); bleLen = 0; }
    else if (bleLen < (int)sizeof bleBuf - 1) bleBuf[bleLen++] = ch;
  }
}

// ---------------- Tuş: bir basış = kopma oldu ----------------
static void handleButton() {
  static bool prev = false;
  static uint32_t downAt = 0, lastMark = 0;
  bool down = digitalRead(PIN_BTN) == LOW;
  uint32_t now = millis();
  if (down && !prev) downAt = now;
  if (!down && prev && now - downAt > 40 && now - lastMark > 2000) {   // titreşim ve çift basış süzülür
    lastMark = now;
    trigger(EV_MANUAL, -1);
    say("I,mark,-1,btn\n");
    markFlashAt = now;
  }
  prev = down;
}

// ---------------- Ölçüm sonrası hesaplar ----------------
static int busyAvg(int a, int b) { int s = 0; for (int i = a; i <= b; i++) s += lastBusy[i]; return s / (b - a + 1); }
static int mwScore() { int d = busyAvg(8, 12) - busyAvg(0, 3); return d < 0 ? 0 : d; }   // 2445..2465 eksi bandın altı

// Bütün bant aynı anda yükseldi mi? (16 noktanın en az 13'ü, Wi-Fi aralarındaki boşluklar dahil, sessiz seviyenin 10 dB üstünde)
static void updateWide() {
  int8_t s[NCH];
  for (int i = 0; i < NCH; i++) s[i] = lastAvg[i];
  for (int i = 1; i < NCH; i++) { int8_t v = s[i]; int j = i - 1; while (j >= 0 && s[j] > v) { s[j + 1] = s[j]; j--; } s[j + 1] = v; }
  bandFloor = (s[7] + s[8]) / 2;
  if (!floInit) { for (int i = 0; i < NCH; i++) flo[i] = lastAvg[i] > -127 ? lastAvg[i] : -105; floInit = true; }
  int up = 0, gapUp = 0; float rise = 0;
  for (int i = 0; i < NCH; i++) {
    if (lastAvg[i] <= -127) continue;
    float d = lastAvg[i] - flo[i];
    if (d >= 10) { up++; rise += d; if (i == 4 || i == 9 || i == 14 || i == 15) gapUp++; }
    flo[i] += (d < 0 ? 0.1f : 0.0005f) * d;
  }
  bool cand = up >= 13 && gapUp >= 3;
  wideStreak = cand ? min(wideStreak + 1, 20) : max(wideStreak - 1, 0);
  if (!wideFlag && wideStreak >= 5) wideFlag = true;
  if (wideFlag && wideStreak == 0) wideFlag = false;
  if (cand) wideRise = (int8_t)min(rise / up, 100.0f);
}

static float floMedian() {
  float q[NCH];
  for (int i = 0; i < NCH; i++) q[i] = flo[i];
  for (int i = 1; i < NCH; i++) { float v = q[i]; int j = i - 1; while (j >= 0 && q[j] > v) { q[j + 1] = q[j]; j--; } q[j + 1] = v; }
  return (q[7] + q[8]) / 2;
}

// BUL seviyesi: cihaz modunda son 2.5 sn'nin en yükseği, gürültü modunda son 1.5 sn'nin ortalaması
static void huntUpdate() {
  bool fl = huntType == HT_FLOOR;
  int8_t hv = -127;
  if (fl) hv = bandFloor;
  else for (int i = 0; i < NCH; i++) if ((huntMask >> i) & 1 && rMax[i] > hv) hv = rMax[i];
  hwin[hwPos] = hv; hwPos = (hwPos + 1) % HWIN; if (hwN < HWIN) hwN++;
  float t;
  if (fl) {
    int s = 0, c = 0;
    for (int k = 0; k < 15 && k < hwN; k++) { s += hwin[(hwPos + HWIN - 1 - k) % HWIN]; c++; }
    huntLvl = (float)s / c;
    float b = floMedian();
    if (!huntBaseSet || b < huntBase) { huntBase = b; huntBaseSet = true; }
    t = (huntLvl - huntBase - 3) / 27;
  } else {
    int8_t m = -127;
    for (int k = 0; k < hwN; k++) if (hwin[k] > m) m = hwin[k];
    huntLvl = m;
    huntDist = estDist(huntLvl, huntRef);
    t = distT(huntDist);
    if (huntType == HT_MW && !mwFlag) { t = 0; huntDist = 99; }
  }
  huntT = t < 0 ? 0 : t > 1 ? 1 : t;
}

// hiç susmayan cihaz: 2 sn'lik dilimler
static void contUpdate() {
  for (int i = 0; i < NCH; i++) slSum[i] += lastAvg[i] > -127 ? lastAvg[i] : -110;
  if (++slN < 20) return;
  float b = floMedian();
  if (slices < 30) slices++;
  uint16_t nm = 0;
  for (int i = 0; i < NCH; i++) {
    bool on = (float)slSum[i] / slN - b >= 3;
    contBits[i] = ((contBits[i] << 1) | (on ? 1 : 0)) & 0x3FFFFFFF;
    float share = (float)__builtin_popcount(contBits[i]) / slices;
    if (slices >= 10 && (share >= 0.8f || (((contMask >> i) & 1) && share >= 0.6f))) nm |= 1 << i;
    slSum[i] = 0;
  }
  contMask = nm;
  slN = 0;
}

static void finishReport() {
  int total = 0;
  for (int i = 0; i < NCH; i++) {
    lastAvg[i] = rCnt[i] ? rSum[i] / rCnt[i] : -127;
    lastBusy[i] = rCnt[i] ? (uint8_t)(rBusy[i] * 100 / rCnt[i]) : 0;
  }
  // Bluetooth arasına denk gelen karede ölçüm yok/eksik: son tam karenin değerleri tutulur
  static bool qPrev = false;
  static int8_t hMax[NCH], hAvg[NCH];
  static uint8_t hBusy[NCH];
  static bool hOk = false;
  bool q = radioQuiet();
  advFrame = q || qPrev;
  qPrev = q;
  if (advFrame && hOk) {
    for (int i = 0; i < NCH; i++) { rMax[i] = hMax[i]; lastAvg[i] = hAvg[i]; lastBusy[i] = hBusy[i]; }
  } else if (!advFrame) {
    for (int i = 0; i < NCH; i++) { hMax[i] = rMax[i]; hAvg[i] = lastAvg[i]; hBusy[i] = lastBusy[i]; }
    hOk = true;
  }
  for (int i = 0; i < NCH; i++) total += lastBusy[i];
  overallBusy = total / NCH;

  // Mikrodalga benzeri: 2445-2465 bölgesi sürekli ve diğerlerinden belirgin dolu
  bool cand = busyAvg(8, 12) >= 35 && mwScore() >= 25;
  mwStreak = cand ? min(mwStreak + 1, 40) : max(mwStreak - 2, 0);
  if (!mwFlag && mwStreak >= 15) mwFlag = true;
  if (mwFlag && mwStreak == 0) mwFlag = false;

  updateWide();
  contUpdate();
  if (huntOn) huntUpdate();
  learnTick();
  frameFlags = (wideFlag ? FL_WIDE : 0) | (mwFlag ? FL_MW : 0) | (bleConn ? FL_BLE : 0) | (advFrame ? FL_BLE | FL_ADV : 0);

  minuteTick();
  recordFrame();
  if (fsOk) logAccum();

  // Canlı satır: D,ms,taramaSayisi,mw,max x16,ort x16,dolu% x16,bastirma,bul,ble
  uint8_t sinks = (Serial ? SK_USB : 0) | (bleConn && liveOn ? SK_BLE : 0);
  if (sinks) {
    char b[320]; int n = snprintf(b, sizeof b, "D,%lu,%lu,%d", (unsigned long)millis(), (unsigned long)sweeps, mwFlag ? 1 : 0);
    for (int i = 0; i < NCH; i++) n += snprintf(b + n, sizeof b - n, ",%d", rMax[i]);
    for (int i = 0; i < NCH; i++) n += snprintf(b + n, sizeof b - n, ",%d", lastAvg[i]);
    for (int i = 0; i < NCH; i++) n += snprintf(b + n, sizeof b - n, ",%d", lastBusy[i]);
    n += snprintf(b + n, sizeof b - n, ",%d,%d,%d\n", wideFlag ? 1 : 0, huntOn ? (huntType == HT_FLOOR ? 2 : 1) : 0, bleConn ? 1 : advFrame ? 2 : 0);
    // döküm sürerken canlı satırlar telefona gitmez (tampon dökümün)
    if (n < (int)sizeof b) emit(cur.on && cur.j.sink == SK_BLE ? (sinks & SK_USB) : sinks, b, n);
    if (edErrors > 20) say("E,ed_errors,%d\n", edErrors);
  }
  edErrors = 0;
  resetReport();
}

// ---------------- Kurulum / döngü ----------------
void setup() {
  Serial.setTxBufferSize(4096);                           // varsayılan 256 bayt bir D satırından küçük
  Serial.begin(921600);
  pinMode(PIN_BTN, INPUT_PULLUP);
  ledSet(0, 0, 20);

  mStart = millis();
  recorderInit();
  devLoad();
  logInit();
  bleInit();
  esp_err_t e = esp_ieee802154_enable();
  esp_ieee802154_set_rx_when_idle(false);
  say("I,WaveScanH2,%s,enable=%d,fs=%d,boot=%lu,seg=%lu,cap=%.1f\n", FW_VER, (int)e, fsOk ? 1 : 0, (unsigned long)bootNo,
      (unsigned long)segOpen(), capHours());
  resetReport();
}

void loop() {
  static uint32_t lastReport = 0;
  if (radioQuiet()) delay(2);                          // Bluetooth'a radyo bırak
  else {
    for (int i = 0; i < NCH; i++) {
      int8_t v = measure(FIRST_CH + i);
      if (v == -127) continue;
      if (v > rMax[i]) rMax[i] = v;
      rSum[i] += v;
      rCnt[i]++;
      if (v >= busyDbm) rBusy[i]++;
    }
    sweeps++;
  }
  handleButton();
  handleInput();
  uint32_t now = millis();
  if (now - lastReport >= REPORT_MS) {
    lastReport = now;
    finishReport();
  }
  jobTick();
  bleTick();
  ledTick();
}
