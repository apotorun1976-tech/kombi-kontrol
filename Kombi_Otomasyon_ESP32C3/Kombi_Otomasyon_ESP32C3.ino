#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <DNSServer.h>
#include <Preferences.h>
#include <HardwareSerial.h>
#include <ArduinoOTA.h>
#include <Update.h>
#include "driver/uart.h"
#include <esp_wifi.h>
#include <esp_now.h>
#include <time.h>

// ============== ESP-NOW KABLOSUZ ODA TERMOSTATI PAKETİ ==============
// 2. ESP32-C3 (Oda Termostatı) bu yapıyı doğrudan kombi C3'ün MAC adresine gönderir!
typedef struct __attribute__((packed)) {
  uint32_t magic;      // 0x54524D31 ("TRM1") - Güvenlik imzası
  float    temp;       // Ölçülen oda sıcaklığı (°C)
  float    hum;        // Ölçülen oda nemi (%)
  float    targetSet;  // Termostat ekranından değiştirilen hedef (>10 ise uygular, 0 ise mevcut hedefi korur)
  int8_t   batPct;     // Pil yüzdesi (0..100, USB/adaptör ise -1)
} RoomThermostatPacket;
#define ROOM_PACKET_MAGIC 0x54524D31UL

// ==================== SABİT WIFI VE ADRES BİLGİLERİ ====================
String wifiSsid = "TURKSAT-KABLONET-2.4G-9gFX";
String wifiPass = "GGudHGCmO1WF";
const char* AP_SSID       = "TORUN_AKILLI_KONTROL";
const char* AP_PASS       = "12345678";
const char* MDNS_HOSTNAME = "kombikontrol";
const uint8_t FIXED_LAST_OCTET = 220; // Sabit IP: 192.168.0.220

// ============== ESP32-C3 SUPERMINI PİNLERİ =============
#define GSM_RX_PIN    0
#define GSM_TX_PIN    1
#define GSM_RST_PIN   3
#define EBUS_RX_PIN   4
#define EBUS_TX_PIN   5
#define STATUS_LED    8

// ============== DEMİRDÖKÜM NİTROMİX eBUS ADRESLERİ ===============
#define MIGO_MASTER_ADDR  0x10
#define MIGO_SLAVE_ADDR   0x15
#define BOILER_SLAVE_ADDR 0x08

// ============== NİTROMİX P24 (BAI00 HW=3302 / SW=0505) GERÇEK ANAKART ADRESLERİ =========
#define REG_FLOW_TEMP_DESIRED 0x0039  // d.05 Kalorifer Hedef Sıcaklığı (D2C)
#define REG_HWC_TEMP_DESIRED  0x03EA  // d.06 Kullanım Suyu (Musluk) Hedefi (D2C)
#define REG_HWC_SET_POTMETER  0x03F1  // Kullanım Suyu Yazılabilir Potansiyometre Kaydı (D2C, r;w)
#define REG_PARTLOAD_HC_KW    0x006C  // d.00 Kalorifer Kısmi Yük Gücü (UCH, kW) - HW=3302 GERÇEK ADRES
#define REG_WP_POSTRUN_TIME   0x0064  // d.01 Kalorifer Pompa Art Çalışma Süresi (UCH, dk) - HW=3302 GERÇEK ADRES
#define REG_BLOCK_TIME_MAX    0x0021  // d.02 Maksimum Brülör Bekleme Süresi (UCH, dk) - HW=3302 GERÇEK ADRES
#define REG_HC_PUMP_MODE      0x00B7  // d.18 Kalorifer Pompa Modu (0=Aralıklı/Eko, 1=Sürekli, 2=Kış) - HW=3302 GERÇEK ADRES
#define REG_MAX_FLOW_SETPOINT 0x00A5  // d.71 FlowsetHcMax (D2C) - HW=3302 GERÇEK ADRES
#define REG_EXT_FLOW_DESIRED  0x046E  // d.09 Harici Kalorifer Hedef Sıcaklığı

HardwareSerial gsmSerial(0);
HardwareSerial ebusSerial(1);
WebServer webServer(80);
DNSServer dnsServer;
Preferences prefs;

// ==================== SIM800L GSM TESPİT, IMEI VE GPRS MQTT BULUT YEDEKLEME ====================
String gsmImei     = "";
String gsmOperator = "";
String gsmIp       = "";
String gsmApn      = "internet";
int    gsmCsq      = 0;
int    gsmBattMv   = 0;
volatile bool gsmModemReady    = false;
volatile bool gsmNetRegistered = false;
volatile bool gsmGprsActive    = false;
volatile bool gsmMqttConnected = false;
volatile bool gsmBusy          = false;
volatile bool otaInProgress    = false;

String sendGsmAtCmd(const String &cmd, uint32_t timeoutMs = 600, const char* waitToken = "OK\r\n") {
  while (gsmSerial.available()) gsmSerial.read();
  if (cmd.length() > 0) {
    gsmSerial.print(cmd);
    gsmSerial.print("\r\n");
    gsmSerial.flush();
  }
  String resp = "";
  unsigned long t0 = millis();
  while (millis() - t0 < timeoutMs) {
    while (gsmSerial.available()) {
      char c = (char)gsmSerial.read();
      resp += c;
    }
    if ((waitToken && resp.indexOf(waitToken) != -1) || resp.indexOf("ERROR") != -1 || resp.indexOf("CLOSED") != -1) break;
    vTaskDelay(pdMS_TO_TICKS(5));
  }
  resp.trim();
  return resp;
}

void updateGsmBasicStatus() {
  if (gsmMqttConnected || gsmBusy) return;
  gsmBusy = true;
  String r = sendGsmAtCmd("AT", 350);
  if (r.indexOf("OK") == -1 && r.indexOf("AT") == -1) {
    // Modemin CIPMODE=1 şeffaf modunda takılı kalma ihtimaline karşı çıkış dene
    gsmSerial.print("+++");
    vTaskDelay(pdMS_TO_TICKS(1100));
    sendGsmAtCmd("AT+CIPSHUT", 1200, "SHUT OK");
    r = sendGsmAtCmd("AT", 400);
  }
  if (r.indexOf("OK") != -1 || r.indexOf("AT") != -1) {
    gsmModemReady = true;
    sendGsmAtCmd("ATE0", 250);
    if (gsmImei.length() < 14) {
      String rImei = sendGsmAtCmd("AT+GSN", 400);
      for (size_t i = 0; i < rImei.length(); i++) {
        if (isDigit(rImei[i])) {
          String d = "";
          while (i < rImei.length() && isDigit(rImei[i])) { d += rImei[i++]; }
          if (d.length() >= 14 && d.length() <= 16) { gsmImei = d; break; }
        }
      }
    }
    String rCsq = sendGsmAtCmd("AT+CSQ", 300);
    int cIdx = rCsq.indexOf("+CSQ:");
    if (cIdx != -1) {
      int comma = rCsq.indexOf(',', cIdx);
      if (comma != -1) {
        String sVal = rCsq.substring(cIdx + 5, comma);
        sVal.trim();
        gsmCsq = sVal.toInt();
      }
    }
    String rCreg = sendGsmAtCmd("AT+CREG?", 300);
    gsmNetRegistered = (rCreg.indexOf(",1") != -1 || rCreg.indexOf(",5") != -1);
    if (gsmNetRegistered && gsmOperator.length() == 0) {
      String rCop = sendGsmAtCmd("AT+COPS?", 400);
      int q1 = rCop.indexOf('\"');
      int q2 = rCop.indexOf('\"', q1 + 1);
      if (q1 != -1 && q2 != -1) gsmOperator = rCop.substring(q1 + 1, q2);
    }
    String rCbc = sendGsmAtCmd("AT+CBC", 300);
    int lastComma = rCbc.lastIndexOf(',');
    if (lastComma != -1) {
      gsmBattMv = rCbc.substring(lastComma + 1).toInt();
    }
  } else {
    gsmModemReady = false;
  }
  gsmBusy = false;
}

String probeSim800Json(bool doPulseReset = false) {
  if (gsmMqttConnected && !doPulseReset) {
    String j = "{";
    j += "\"connected\":true,\"gprsMqtt\":true,\"baud\":9600,\"rxPin\":0,\"txPin\":1,";
    j += "\"imei\":\"" + gsmImei + "\",\"op\":\"" + gsmOperator + "\",\"ip\":\"" + gsmIp + "\",";
    j += "\"csqVal\":" + String(gsmCsq) + ",\"battMv\":" + String(gsmBattMv);
    j += "}";
    return j;
  }
  gsmBusy = true;
  if (doPulseReset) {
    gsmMqttConnected = false;
    gsmGprsActive = false;
    pinMode(GSM_RST_PIN, OUTPUT);
    digitalWrite(GSM_RST_PIN, HIGH); // Q2 NPN transistör ile SIM800L RST pinini GND'ye çeker
    delay(180);
    digitalWrite(GSM_RST_PIN, LOW);
    pinMode(GSM_RST_PIN, INPUT);
    delay(2500);
  } else {
    pinMode(GSM_RST_PIN, INPUT);
  }

  const uint32_t bauds[] = {9600, 115200, 57600, 38400, 19200};
  bool connected = false;
  uint32_t activeBaud = 9600;
  int activeRx = GSM_RX_PIN;
  int activeTx = GSM_TX_PIN;
  String atReply = "";

  for (size_t i = 0; i < 5 && !connected; i++) {
    gsmSerial.end();
    delay(20);
    gsmSerial.begin(bauds[i], SERIAL_8N1, GSM_RX_PIN, GSM_TX_PIN);
    delay(40);
    for (int trie = 0; trie < 3; trie++) {
      String r = sendGsmAtCmd("AT", 350);
      if (r.indexOf("OK") != -1 || r.indexOf("AT") != -1) {
        connected = true;
        activeBaud = bauds[i];
        activeRx = GSM_RX_PIN;
        activeTx = GSM_TX_PIN;
        atReply = r;
        break;
      }
    }
  }

  String imei = "";
  String model = "";
  String csq = "";
  String cpin = "";
  String cbc = "";
  String creg = "";
  String cops = "";

  if (connected) {
    gsmModemReady = true;
    sendGsmAtCmd("ATE0", 300);
    String rImei = sendGsmAtCmd("AT+GSN", 500);
    if (rImei.indexOf("OK") == -1 || rImei.length() < 10) {
      rImei = sendGsmAtCmd("AT+CGSN", 500);
    }
    String digits = "";
    for (size_t i = 0; i < rImei.length(); i++) {
      char c = rImei[i];
      if (c >= '0' && c <= '9') {
        digits += c;
        if (digits.length() == 15) { imei = digits; break; }
      } else {
        if (digits.length() >= 14 && digits.length() <= 16) { imei = digits; break; }
        digits = "";
      }
    }
    if (imei.length() == 0) imei = rImei;
    if (imei.length() >= 14) gsmImei = imei;

    model = sendGsmAtCmd("ATI", 400);
    csq   = sendGsmAtCmd("AT+CSQ", 400);
    cpin  = sendGsmAtCmd("AT+CPIN?", 400);
    creg  = sendGsmAtCmd("AT+CREG?", 400);
    cops  = sendGsmAtCmd("AT+COPS?", 400);
    cbc   = sendGsmAtCmd("AT+CBC", 400);

    int cIdx = csq.indexOf("+CSQ:");
    if (cIdx != -1) {
      int comma = csq.indexOf(',', cIdx);
      if (comma != -1) gsmCsq = csq.substring(cIdx + 5, comma).toInt();
    }
    gsmNetRegistered = (creg.indexOf(",1") != -1 || creg.indexOf(",5") != -1);
    int q1 = cops.indexOf('\"');
    int q2 = cops.indexOf('\"', q1 + 1);
    if (q1 != -1 && q2 != -1) gsmOperator = cops.substring(q1 + 1, q2);
    int lastComma = cbc.lastIndexOf(',');
    if (lastComma != -1) gsmBattMv = cbc.substring(lastComma + 1).toInt();
  }
  gsmBusy = false;

  auto cleanJsonStr = [](String s) {
    s.replace("\\", "/");
    s.replace("\"", "'");
    s.replace("\r", " ");
    s.replace("\n", " ");
    s.trim();
    return s;
  };

  String j = "{";
  j += "\"connected\":" + String(connected ? "true" : "false") + ",";
  j += "\"gprsActive\":" + String(gsmGprsActive ? "true" : "false") + ",";
  j += "\"gprsMqtt\":" + String(gsmMqttConnected ? "true" : "false") + ",";
  j += "\"netReg\":" + String(gsmNetRegistered ? "true" : "false") + ",";
  j += "\"baud\":" + String(activeBaud) + ",";
  j += "\"rxPin\":" + String(activeRx) + ",";
  j += "\"txPin\":" + String(activeTx) + ",";
  j += "\"imei\":\"" + cleanJsonStr(imei) + "\",";
  j += "\"op\":\"" + cleanJsonStr(gsmOperator) + "\",";
  j += "\"apn\":\"" + cleanJsonStr(gsmApn) + "\",";
  j += "\"ip\":\"" + cleanJsonStr(gsmIp) + "\",";
  j += "\"csqVal\":" + String(gsmCsq) + ",";
  j += "\"battMv\":" + String(gsmBattMv) + ",";
  j += "\"model\":\"" + cleanJsonStr(model) + "\",";
  j += "\"csq\":\"" + cleanJsonStr(csq) + "\",";
  j += "\"cpin\":\"" + cleanJsonStr(cpin) + "\",";
  j += "\"creg\":\"" + cleanJsonStr(creg) + "\",";
  j += "\"cbc\":\"" + cleanJsonStr(cbc) + "\",";
  j += "\"rawAt\":\"" + cleanJsonStr(atReply) + "\"";
  j += "}";
  return j;
}

enum WorkMode { MODE_AP, MODE_STA, MODE_CONNECTING };
WorkMode currentMode = MODE_CONNECTING;
unsigned long connectStartTime = 0;
unsigned long lastWifiRetry = 0;

bool rxInverted = true;
bool txInverted = false;
bool autoLocked = false;
bool bootAnnounced = false;
bool mdnsStarted = false;

// Canlı Kombi Verileri
float flowTemp          = 0.0;
float returnTemp        = 0.0;
float dhwTemp           = 0.0;
bool  hasRealDhwSensor  = false;
bool  dhwActive         = false;
float boilerFlowDesired = 0.0;
float boilerDhwDesired  = 0.0;
float waterPressure     = 1.25;
int   modulationPct     = 0;
uint8_t boilerStateCode = 0;
uint8_t boilerPartloadKw = 20;   // Kombiden okunan gerçek d.00 (Nitromix P24: 20 kW normal, 9 kW Eco)
uint8_t origPartloadKw   = 20;   // Eco açılmadan önceki orijinal d.00 değeri
uint8_t origPostrunMin   = 5;    // Eco açılmadan önceki orijinal d.01 (pompa art çalışma dk)
uint8_t origPumpMode     = 1;    // Eco açılmadan önceki orijinal d.18 (0=Aralıklı, 1=Sürekli)
uint8_t boilerProfile    = 1;    // 1: Yeni Nesil BAI00 (HW=3302), 2: Klasik BAI00 (bai.308523), 0: Standart B5 10/11
uint16_t regPartloadHcKw = REG_PARTLOAD_HC_KW;
uint16_t regWpPostrun    = REG_WP_POSTRUN_TIME;
uint16_t regBlockTimeMax = REG_BLOCK_TIME_MAX;
uint16_t regHcPumpMode   = REG_HC_PUMP_MODE;
bool  ecoPumpRest        = false; // Tasarruf modunda akıllı pompa dinlendirme aktif mi?
unsigned long ecoCycleStartMs = 0;
bool  prevEcoFlame       = false;
bool  flameOn           = false;
bool  pumpOn            = false;
int   errorCode         = 0;

// DemirDöküm Nitromix P24 Doğalgaz (m³) Tüketim Hesabı
// P24 Fabrika Verileri: P_min = 6.2 kW, P_max_kalorifer = 20.0 kW (veya d.00), P_max_sicaksu = 24.0 kW
// Doğalgaz alt/net ısıl değer (yoğuşmalı verim dahil): ~10.1 kWh / m³
float currentPowerKw    = 0.0;   // Anlık yanma gücü (kW)
float currentGasM3h     = 0.0;   // Anlık gaz akışı (m³/saat)
double dailyGasM3       = 0.0;   // Bugün harcanan doğalgaz (m³)
double totalGasM3       = 0.0;   // Toplam kümülatif doğalgaz (m³)
float  gasUnitPrice     = 10.0f; // Kullanıcının girdiği 1 m³ doğalgaz birim fiyatı (TL)
unsigned long lastGasSaveMs = 0;

// Doğalgaz Takvim Hafızası (Günlük 31 + Önceki Ay 31 + Aylık 12 + Önceki Yıl 12)
float gasDayHist[31]     = {0};
float gasPrevDayHist[31] = {0};
float gasMonHist[12]     = {0};
float gasPrevMonHist[12] = {0};
int   calYear            = 2026;
int   calMonth           = 11;
int   calDay             = 21;
int   calPrevYM          = 202610;
int   calPrevYear        = 2025;
bool  ntpStarted         = false;
volatile bool pendingGcalPush = false;
volatile bool pendingSrvAuthReply = false;
String srvAuthReplyJson = "";

// Bulut tüneli (Arka Plan FreeRTOS Görevi - Web Arayüzünü ASLA Bloklamaz!)
String cloudRoomKey = "torun_kombi_06";
String servicePin   = "2026";
String lastCmdId    = "";
bool   alarmSent    = false;
volatile bool cloudOnline = false;
volatile bool pendingCloudPush = false;
volatile bool pendingEbusSync  = false;
volatile bool pendingResetCmd  = false;
volatile bool pendingEcoHw     = false;
volatile bool pendingEcoVal    = false;
volatile bool pendingBoostHw   = false;
volatile bool pendingBoostVal  = false;
volatile bool pendingManRel    = false;

float netOutdoorTemp  = 0.0;
String locationCity   = "Ankara";
String locationLat    = "39.92";
String locationLon    = "32.85";
bool  locationResolved = false;
int   geoRetryCount   = 0;
bool  weatherValid    = false;

uint32_t dailyBurnerSeconds = 0;
unsigned long lastSecondTick = 0;

int   boilerMode    = 2;    // 0: Kapalı, 1: Yaz, 2: Kış
int   lastActiveMode = 2;   // Aç/Kapa anahtarı için önceki çalışma modu
bool  smartHeating  = false;// Harici ESP32-C3 Oda Termostatı Modu (Varsayılan KAPALI)
float roomTemp      = 21.5; // Termostattan gelen canlı oda sıcaklığı (°C)
float roomHum       = 0.0;  // Termostattan gelen nem (%)
int   roomBat       = -1;   // Termostat pil yüzdesi (-1: USB/adaptör)
unsigned long lastRoomRxMs = 0; // Son termostat verisi geliş zamanı
bool  thermostatCutout = false; // Histerezis (±0.3°C) kesme durumu
float targetRoomSet = 22.5;
float targetFlowSet = 40.0;
float targetDhwSet  = 45.0;
bool  ecoMode       = false;
bool  boostMode     = false; // Hızlı Isıtma (Turbo): 45 dk 60°C tam güç + hızlı pompa
unsigned long boostStartMs = 0;
#define BOOST_DURATION_MS 2700000UL
int   savedModeBeforeBoost = 2;
float savedFlowBeforeBoost = 40.0;
bool  savedEcoBeforeBoost  = false;
bool  manualMode    = false; // true: B5 10 gonderilmez, kombi kendi on paneline (manuel) doner!
bool  autoGuardEn   = true;  // Kombi Donma Korumasi: Oda < 5C (10C'ye kadar) veya Tesisat <= 8C ise 37C yak (Varsayilan ACIK)
bool  failsafeActive = false; // Iptal edildi (Sadece Kombi Donma Korumasi aktif)
bool  frostActive    = false; // Kombi Donma Korumasi aktif mi?
bool  frostRoomHold  = false; // Oda < 5C ile tetiklendi, 10C olana kadar aktif
bool  frostPipeHold  = false; // Tesisat <= 8C ile tetiklendi, tesisat isinana kadar aktif
unsigned long lastCloudOkMs = 0;
int   savedModeBeforeGuard = 2;
float savedFlowBeforeGuard = 40.0;
float savedFlowBeforeEco = 40.0;
float savedDhwBeforeEco  = 45.0;
float savedFlowBeforeSmart = 40.0;

uint32_t syncCount     = 0;
uint32_t slaveHitCount = 0;
String lastTransactionLog = "Sistem hazır, eBUS dinleniyor...";
String rawBusHex = "";

uint8_t inFrame[32];
int inFrameLen = 0;

unsigned long lastPollTime = 0;
unsigned long lastPolaritySwitch = 0;
unsigned long lastIdentitySent = 0;
uint8_t pollStep = 0;

bool sendMigoSetpoints();
bool sendBoilerReset();
void applyEcoModeHardware(bool enableEco);
void evaluateAutoSafetyGuard();

// ESP-NOW Alıcı Geri Çağrısı (ESP32 Arduino Core 3.x uyumlu)
void onEspNowRecv(const esp_now_recv_info_t *info, const uint8_t *incomingData, int len) {
  if (len != (int)sizeof(RoomThermostatPacket)) return;
  RoomThermostatPacket pkt;
  memcpy(&pkt, incomingData, sizeof(pkt));
  if (pkt.magic != ROOM_PACKET_MAGIC) return;
  if (isnan(pkt.temp) || pkt.temp < -10.0f || pkt.temp > 50.0f) return;

  roomTemp = pkt.temp;
  if (!isnan(pkt.hum) && pkt.hum >= 0.0f && pkt.hum <= 100.0f) roomHum = pkt.hum;
  roomBat = pkt.batPct;
  if (!isnan(pkt.targetSet) && pkt.targetSet >= 14.0f && pkt.targetSet <= 30.0f) {
    targetRoomSet = pkt.targetSet;
  }
  lastRoomRxMs = millis();
  evaluateAutoSafetyGuard();
  if (smartHeating || frostActive) {
    pendingEbusSync = true;
  }
  pendingCloudPush = true;
}

void initEspNowReceiver() {
  if (esp_now_init() == ESP_OK) {
    esp_now_register_recv_cb(onEspNowRecv);
  }
}

String extractJsonVal(const String &json, const String &key) {
  int idx = json.indexOf(key);
  if (idx == -1) return "";
  idx += key.length();
  while (idx < (int)json.length() && (json[idx] == ':' || json[idx] == ' ' || json[idx] == '\"')) idx++;
  int endIdx = idx;
  while (endIdx < (int)json.length() && json[endIdx] != ',' && json[endIdx] != '}' && json[endIdx] != '\"') endIdx++;
  return json.substring(idx, endIdx);
}

void setupFixedIpAndMdns() {
  if (WiFi.status() == WL_CONNECTED) {
    IPAddress gw = WiFi.gatewayIP();
    IPAddress sub = WiFi.subnetMask();
    IPAddress cur = WiFi.localIP();

    if (cur[3] != FIXED_LAST_OCTET && gw[0] != 0) {
      IPAddress fixedIP(gw[0], gw[1], gw[2], FIXED_LAST_OCTET);
      IPAddress dns1(8, 8, 8, 8);
      IPAddress dns2(1, 1, 1, 1);
      WiFi.config(fixedIP, gw, sub, dns1, dns2);
      delay(200);
    }

    if (!mdnsStarted) {
      if (MDNS.begin(MDNS_HOSTNAME)) {
        MDNS.addService("http", "tcp", 80);
      }
      ArduinoOTA.setHostname(MDNS_HOSTNAME);
      ArduinoOTA.begin();
      mdnsStarted = true;
    }
  }
}

void fetchInternetWeather() {
  if (WiFi.status() != WL_CONNECTED) return;

  // 1) Otomatik Şehir & Koordinat Tespiti (IP tabanlı - başka şehre taşınınca otomatik günceller!)
  if (!locationResolved && geoRetryCount < 5) {
    geoRetryCount++;
    WiFiClient gc;
    gc.setTimeout(3);
    if (gc.connect("ip-api.com", 80)) {
      gc.print("GET /json/?fields=status,city,lat,lon HTTP/1.0\r\nHost: ip-api.com\r\nConnection: close\r\n\r\n");
      unsigned long t0 = millis();
      while (!gc.available() && millis() - t0 < 2500) vTaskDelay(pdMS_TO_TICKS(20));
      String gPayload = gc.readString();
      gc.stop();
      int bodyStart = gPayload.indexOf('{');
      if (bodyStart != -1) {
        String gBody = gPayload.substring(bodyStart);
        if (gBody.indexOf("\"success\"") != -1) {
          String cStr  = extractJsonVal(gBody, "\"city\"");
          String laStr = extractJsonVal(gBody, "\"lat\"");
          String loStr = extractJsonVal(gBody, "\"lon\"");
          cStr.replace("\"", ""); cStr.replace("\\", ""); cStr.trim();
          laStr.trim(); loStr.trim();
          if (laStr.length() > 1 && loStr.length() > 1) {
            if (cStr.length() > 0) locationCity = cStr;
            locationLat = laStr;
            locationLon = loStr;
            locationResolved = true;
            prefs.putString("city", locationCity);
            prefs.putString("lat", locationLat);
            prefs.putString("lon", locationLon);
          }
        }
      }
    }
  }

  // 2) Tespit edilen konuma göre güncel dış hava sıcaklığı (Open-Meteo)
  WiFiClient wc;
  wc.setTimeout(3);
  if (wc.connect("api.open-meteo.com", 80)) {
    String req = "GET /v1/forecast?latitude=" + locationLat + "&longitude=" + locationLon +
                 "&current_weather=true HTTP/1.0\r\nHost: api.open-meteo.com\r\nConnection: close\r\n\r\n";
    wc.print(req);
    unsigned long t0 = millis();
    while (!wc.available() && millis() - t0 < 2500) vTaskDelay(pdMS_TO_TICKS(20));
    String wPayload = wc.readString();
    wc.stop();
    int cwIdx = wPayload.indexOf("\"current_weather\"");
    if (cwIdx != -1) {
      String tempStr = extractJsonVal(wPayload.substring(cwIdx), "\"temperature\"");
      if (tempStr.length() > 0) {
        netOutdoorTemp = tempStr.toFloat();
        weatherValid = true;
        pendingCloudPush = true;
      }
    }
  }
}

uint8_t ebusCRCByte(uint8_t data, uint8_t crc) {
  for (int i = 0; i < 8; i++) {
    uint8_t msb = (crc & 0x80) ? 1 : 0;
    crc <<= 1;
    if (data & 0x80) crc |= 1;
    data <<= 1;
    if (msb) crc ^= 0x9B;
  }
  return crc;
}

uint8_t calcEscapedEbusCRC(const uint8_t *buf, size_t len) {
  uint8_t crc = 0;
  for (size_t i = 0; i < len; i++) {
    if (buf[i] == 0xAA) {
      crc = ebusCRCByte(0xA9, crc);
      crc = ebusCRCByte(0x01, crc);
    } else if (buf[i] == 0xA9) {
      crc = ebusCRCByte(0xA9, crc);
      crc = ebusCRCByte(0x00, crc);
    } else {
      crc = ebusCRCByte(buf[i], crc);
    }
  }
  return crc;
}

void setUartInversion(bool invRx, bool invTx) {
  rxInverted = invRx;
  txInverted = invTx;
  uint32_t mask = UART_SIGNAL_INV_DISABLE;
  if (rxInverted) mask |= UART_SIGNAL_RXD_INV;
  if (txInverted) mask |= UART_SIGNAL_TXD_INV;
  uart_set_line_inverse(UART_NUM_1, mask);
}

bool isHardwareOrWaterFault() {
  return (errorCode > 0) || (waterPressure > 0.05f && waterPressure < 0.60f);
}

String getErrorCodeShort() {
  if (errorCode > 0) return "F." + String(errorCode);
  if (waterPressure > 0.05f && waterPressure < 0.60f) return "F.22";
  return "YOK";
}

String getErrorDescription() {
  if (waterPressure > 0.05f && waterPressure < 0.60f && errorCode == 0) {
    return "Su Basıncı Düşük (" + String(waterPressure, 2) + " bar)";
  }
  switch (errorCode) {
    case 0:  return "Sistem Normal";
    case 20: return "Aşırı Isınma Termostatı";
    case 22: return "Su Bitti / Düşük Basınç";
    case 27: return "Sahte Alev Algılandı";
    case 28: return "Ateşleme Başarısız";
    case 29: return "Alev Söndü";
    case 49: return "eBUS Voltaj Düşük";
    case 61: return "Gaz Valfi Arızası";
    case 75: return "Basınç Sensör Hatası";
    default: return "Kombi Arızası";
  }
}

float getCurrentMonthGasM3() {
  float sum = 0.0f;
  for (int i = 0; i < 31; i++) sum += gasDayHist[i];
  return sum;
}

float getCurrentYearGasM3() {
  float sum = 0.0f;
  float curMon = getCurrentMonthGasM3();
  for (int i = 0; i < 12; i++) {
    sum += (i == calMonth - 1) ? curMon : gasMonHist[i];
  }
  return sum;
}

void saveGasCalendar() {
  if (calMonth >= 1 && calMonth <= 12) gasMonHist[calMonth - 1] = getCurrentMonthGasM3();
  prefs.putInt("gYr", calYear);
  prefs.putInt("gMo", calMonth);
  prefs.putInt("gDy", calDay);
  prefs.putInt("gPYM", calPrevYM);
  prefs.putInt("gPYr", calPrevYear);
  prefs.putBytes("gDays", gasDayHist, sizeof(gasDayHist));
  prefs.putBytes("gPDays", gasPrevDayHist, sizeof(gasPrevDayHist));
  prefs.putBytes("gMons", gasMonHist, sizeof(gasMonHist));
  prefs.putBytes("gPMons", gasPrevMonHist, sizeof(gasPrevMonHist));
  prefs.putUInt("runSec", dailyBurnerSeconds);
  prefs.putDouble("gasDay", dailyGasM3);
  prefs.putDouble("gasTot", totalGasM3);
}

void loadGasCalendar() {
  calYear     = prefs.getInt("gYr", 2026);
  calMonth    = constrain(prefs.getInt("gMo", 11), 1, 12);
  calDay      = constrain(prefs.getInt("gDy", 21), 1, 31);
  calPrevYM   = prefs.getInt("gPYM", calYear * 100 + (calMonth > 1 ? calMonth - 1 : 12));
  calPrevYear = prefs.getInt("gPYr", calYear - 1);
  prefs.getBytes("gDays", gasDayHist, sizeof(gasDayHist));
  prefs.getBytes("gPDays", gasPrevDayHist, sizeof(gasPrevDayHist));
  prefs.getBytes("gMons", gasMonHist, sizeof(gasMonHist));
  prefs.getBytes("gPMons", gasPrevMonHist, sizeof(gasPrevMonHist));
  if (calDay >= 1 && calDay <= 31 && (float)dailyGasM3 > gasDayHist[calDay - 1]) {
    gasDayHist[calDay - 1] = (float)dailyGasM3;
  }
  if (calMonth >= 1 && calMonth <= 12) {
    float curM = getCurrentMonthGasM3();
    if (curM > gasMonHist[calMonth - 1]) gasMonHist[calMonth - 1] = curM;
  }
}

void syncGasCalendarDate() {
  if (WiFi.status() == WL_CONNECTED && !ntpStarted) {
    configTime(3 * 3600, 0, "pool.ntp.org", "time.google.com");
    ntpStarted = true;
  }
  struct tm ti;
  if (!getLocalTime(&ti, 0)) return;
  int ny = ti.tm_year + 1900;
  int nm = ti.tm_mon + 1;
  int nd = ti.tm_mday;
  if (ny < 2024 || ny > 2099 || nm < 1 || nm > 12 || nd < 1 || nd > 31) return;

  bool changed = false;
  if (ny > calYear) {
    if (calDay >= 1 && calDay <= 31) gasDayHist[calDay - 1] = (float)dailyGasM3;
    if (calMonth >= 1 && calMonth <= 12) gasMonHist[calMonth - 1] = getCurrentMonthGasM3();
    memcpy(gasPrevMonHist, gasMonHist, sizeof(gasMonHist));
    memset(gasMonHist, 0, sizeof(gasMonHist));
    calPrevYear = calYear;
    memcpy(gasPrevDayHist, gasDayHist, sizeof(gasDayHist));
    memset(gasDayHist, 0, sizeof(gasDayHist));
    calPrevYM = calYear * 100 + calMonth;
    calYear = ny; calMonth = nm; calDay = nd;
    dailyGasM3 = 0.0; dailyBurnerSeconds = 0;
    changed = true;
  } else if (ny == calYear && nm != calMonth) {
    if (calDay >= 1 && calDay <= 31) gasDayHist[calDay - 1] = (float)dailyGasM3;
    if (calMonth >= 1 && calMonth <= 12) gasMonHist[calMonth - 1] = getCurrentMonthGasM3();
    memcpy(gasPrevDayHist, gasDayHist, sizeof(gasDayHist));
    memset(gasDayHist, 0, sizeof(gasDayHist));
    calPrevYM = calYear * 100 + calMonth;
    calMonth = nm; calDay = nd;
    dailyGasM3 = 0.0; dailyBurnerSeconds = 0;
    changed = true;
  } else if (ny == calYear && nm == calMonth && nd != calDay) {
    if (calDay >= 1 && calDay <= 31) gasDayHist[calDay - 1] = (float)dailyGasM3;
    calDay = nd;
    dailyGasM3 = (double)gasDayHist[calDay - 1];
    dailyBurnerSeconds = 0;
    changed = true;
  }
  if (changed) {
    saveGasCalendar();
    pendingGcalPush = true;
    pendingCloudPush = true;
  }
}

String buildGasCalJson() {
  float curMon = getCurrentMonthGasM3();
  float curYr  = getCurrentYearGasM3();
  String j;
  j.reserve(900);
  j = "{\"y\":" + String(calYear) + ",\"m\":" + String(calMonth) + ",\"d\":" + String(calDay);
  j += ",\"curYM\":" + String(calYear * 100 + calMonth) + ",\"prevYM\":" + String(calPrevYM);
  j += ",\"pYear\":" + String(calPrevYear);
  j += ",\"day\":" + String((float)dailyGasM3, 3) + ",\"mon\":" + String(curMon, 2);
  j += ",\"yr\":" + String(curYr, 2) + ",\"tot\":" + String((float)totalGasM3, 2);
  j += ",\"days\":[";
  for (int i = 0; i < 31; i++) {
    if (i) j += ",";
    j += String(gasDayHist[i], 2);
  }
  j += "],\"pDays\":[";
  for (int i = 0; i < 31; i++) {
    if (i) j += ",";
    j += String(gasPrevDayHist[i], 2);
  }
  j += "],\"mons\":[";
  for (int i = 0; i < 12; i++) {
    if (i) j += ",";
    float v = (i == calMonth - 1) ? curMon : gasMonHist[i];
    j += String(v, 2);
  }
  j += "],\"pMons\":[";
  for (int i = 0; i < 12; i++) {
    if (i) j += ",";
    j += String(gasPrevMonHist[i], 2);
  }
  j += "]}";
  return j;
}

String buildStateJson() {
  String ipStr = (WiFi.status() == WL_CONNECTED) ? WiFi.localIP().toString() : WiFi.softAPIP().toString();
  String json;
  json.reserve(640);
  json = "{";
  json += "\"sync\":" + String(syncCount) + ",";
  json += "\"slaveHits\":" + String(slaveHitCount) + ",";
  json += "\"flow\":" + String(flowTemp, 1) + ",";
  json += "\"ret\":" + String(returnTemp, 1) + ",";
  json += "\"dhw\":" + String(dhwTemp, 1) + ",";
  json += "\"dhwAct\":" + String(dhwActive ? "true" : "false") + ",";
  json += "\"bFlowDes\":" + String(boilerFlowDesired, 1) + ",";
  json += "\"bDhwDes\":" + String(boilerDhwDesired, 1) + ",";
  json += "\"sCode\":" + String(boilerStateCode) + ",";
  json += "\"d00Kw\":" + String(boilerPartloadKw) + ",";
  json += "\"curKw\":" + String(currentPowerKw, 1) + ",";
  json += "\"gasRate\":" + String(currentGasM3h, 2) + ",";
  json += "\"gasDay\":" + String((float)dailyGasM3, 3) + ",";
  json += "\"gasMon\":" + String(getCurrentMonthGasM3(), 2) + ",";
  json += "\"gasYr\":" + String(getCurrentYearGasM3(), 2) + ",";
  json += "\"gasTot\":" + String((float)totalGasM3, 2) + ",";
  json += "\"gPrice\":" + String(gasUnitPrice, 2) + ",";
  json += "\"calM\":" + String(calMonth) + ",\"calD\":" + String(calDay) + ",";
  json += "\"press\":" + String(waterPressure, 2) + ",";
  json += "\"mod\":" + String(flameOn ? modulationPct : 0) + ",";
  json += "\"out\":" + String(netOutdoorTemp, 1) + ",";
  json += "\"wValid\":" + String(weatherValid ? "true" : "false") + ",";
  json += "\"city\":\"" + locationCity + "\",";
  json += "\"runSec\":" + String(dailyBurnerSeconds) + ",";
  json += "\"flame\":" + String(flameOn ? "true" : "false") + ",";
  json += "\"pump\":" + String(pumpOn ? "true" : "false") + ",";
  json += "\"fault\":" + String(isHardwareOrWaterFault() ? "true" : "false") + ",";
  json += "\"errCode\":\"" + getErrorCodeShort() + "\",";
  json += "\"errTxt\":\"" + getErrorDescription() + "\",";
  json += "\"mode\":" + String(boilerMode) + ",";
  json += "\"flowSet\":" + String(targetFlowSet, 0) + ",";
  json += "\"dhwSet\":" + String(targetDhwSet, 0) + ",";
  bool roomOnline = (lastRoomRxMs > 0 && (millis() - lastRoomRxMs < 600000UL));
  unsigned long roomAgeSec = (lastRoomRxMs > 0) ? ((millis() - lastRoomRxMs) / 1000UL) : 9999;
  json += "\"roomSet\":" + String(targetRoomSet, 1) + ",";
  json += "\"roomCur\":" + String(roomTemp, 1) + ",";
  json += "\"roomHum\":" + String(roomHum, 0) + ",";
  json += "\"roomBat\":" + String(roomBat) + ",";
  json += "\"roomOn\":" + String(roomOnline ? "true" : "false") + ",";
  json += "\"roomAge\":" + String(roomAgeSec) + ",";
  json += "\"mac\":\"" + WiFi.macAddress() + "\",";
  json += "\"ch\":" + String(WiFi.channel()) + ",";
  json += "\"smart\":" + String(smartHeating ? "true" : "false") + ",";
  json += "\"sFlowSm\":" + String(savedFlowBeforeSmart, 0) + ",";
  json += "\"eco\":" + String(ecoMode ? "true" : "false") + ",";
  json += "\"ecoRest\":" + String(ecoPumpRest ? "true" : "false") + ",";
  int boostRemMin = (boostMode && (millis() - boostStartMs < BOOST_DURATION_MS))
                    ? (int)((BOOST_DURATION_MS - (millis() - boostStartMs) + 59999UL) / 60000UL) : 0;
  json += "\"boost\":" + String(boostMode ? "true" : "false") + ",";
  json += "\"boostRem\":" + String(boostRemMin) + ",";
  json += "\"manual\":" + String(manualMode ? "true" : "false") + ",";
  json += "\"guardEn\":" + String(autoGuardEn ? "true" : "false") + ",";
  json += "\"guardAct\":" + String((failsafeActive || frostActive) ? "true" : "false") + ",";
  json += "\"frostAct\":" + String(frostActive ? "true" : "false") + ",";
  json += "\"rxInv\":" + String(rxInverted ? "true" : "false") + ",";
  json += "\"txInv\":" + String(txInverted ? "true" : "false") + ",";
  json += "\"cloudOk\":" + String((cloudOnline || gsmMqttConnected) ? "true" : "false") + ",";
  json += "\"netVia\":\"" + String(gsmMqttConnected ? "GSM" : (cloudOnline ? "WIFI" : "OFF")) + "\",";
  json += "\"gsmOk\":" + String(gsmModemReady ? "true" : "false") + ",";
  json += "\"gsmNet\":" + String(gsmNetRegistered ? "true" : "false") + ",";
  json += "\"gsmGprs\":" + String(gsmMqttConnected ? "true" : "false") + ",";
  json += "\"gsmCsq\":" + String(gsmCsq) + ",";
  json += "\"gsmMv\":" + String(gsmBattMv) + ",";
  json += "\"gsmImei\":\"" + gsmImei + "\",";
  json += "\"gsmOp\":\"" + gsmOperator + "\",";
  json += "\"rssi\":" + String(WiFi.RSSI()) + ",";
  json += "\"ckey\":\"" + cloudRoomKey + "\",";
  json += "\"ip\":\"" + ipStr + "\",";
  json += "\"log\":\"" + lastTransactionLog + "\",";
  json += "\"hex\":\"" + (rawBusHex.length() ? rawBusHex : "Dinleniyor...") + "\"";
  json += "}";
  return json;
}

// ==================== ULTRA HAFİF GERÇEK MQTT 3.1.1 BULUT KÖPRÜSÜ (broker.emqx.io:1883) ====================
WiFiClient mqttTcp;
unsigned long lastMqttPingMs = 0;
unsigned long lastWifiBrokerRxMs = 0;
unsigned long lastWifiPingSentMs = 0;
bool wifiPingPending = false;

void mqttEncodeLen(uint8_t *buf, size_t &pos, size_t len) {
  do {
    uint8_t b = len % 128;
    len /= 128;
    if (len > 0) b |= 0x80;
    buf[pos++] = b;
  } while (len > 0);
}

bool mqttConnectBroker() {
  if (WiFi.status() != WL_CONNECTED || cloudRoomKey.length() < 4) return false;
  mqttTcp.stop();
  mqttTcp.setTimeout(2);
  if (!mqttTcp.connect("broker.emqx.io", 1883)) {
    cloudOnline = false;
    return false;
  }
  mqttTcp.setNoDelay(true);
  String cid = "nitromix_" + String((uint32_t)ESP.getEfuseMac(), HEX);
  uint8_t pkt[96]; size_t p = 0;
  size_t rem = 10 + 2 + cid.length();
  pkt[p++] = 0x10; // CONNECT
  mqttEncodeLen(pkt, p, rem);
  pkt[p++] = 0x00; pkt[p++] = 0x04; pkt[p++] = 'M'; pkt[p++] = 'Q'; pkt[p++] = 'T'; pkt[p++] = 'T';
  pkt[p++] = 0x04; // Protocol Level 3.1.1
  pkt[p++] = 0x02; // Clean Session
  pkt[p++] = 0x00; pkt[p++] = 45; // KeepAlive 45s
  pkt[p++] = (cid.length() >> 8) & 0xFF; pkt[p++] = cid.length() & 0xFF;
  memcpy(pkt + p, cid.c_str(), cid.length()); p += cid.length();
  mqttTcp.write(pkt, p);

  unsigned long t0 = millis();
  while (mqttTcp.available() < 4 && millis() - t0 < 2000) vTaskDelay(pdMS_TO_TICKS(20));
  if (mqttTcp.available() < 4) { mqttTcp.stop(); cloudOnline = false; return false; }
  uint8_t ack[4]; mqttTcp.readBytes(ack, 4);
  if (ack[0] != 0x20 || ack[3] != 0x00) { mqttTcp.stop(); cloudOnline = false; return false; }

  // SUBSCRIBE: torun/<cloudRoomKey>/cmd
  String subTopic = "torun/" + cloudRoomKey + "/cmd";
  p = 0;
  rem = 2 + 2 + subTopic.length() + 1;
  pkt[p++] = 0x82; // SUBSCRIBE QoS 1
  mqttEncodeLen(pkt, p, rem);
  pkt[p++] = 0x00; pkt[p++] = 0x01; // Packet ID
  pkt[p++] = (subTopic.length() >> 8) & 0xFF; pkt[p++] = subTopic.length() & 0xFF;
  memcpy(pkt + p, subTopic.c_str(), subTopic.length()); p += subTopic.length();
  pkt[p++] = 0x00; // QoS 0
  mqttTcp.write(pkt, p);

  cloudOnline = true;
  lastMqttPingMs = millis();
  lastWifiBrokerRxMs = millis();
  wifiPingPending = false;
  return true;
}

void pushStatusToCloud() {
  if (!mqttTcp.connected()) {
    if (!mqttConnectBroker()) return;
  }
  String topic = "torun/" + cloudRoomKey + "/state";
  String body  = buildStateJson();
  size_t tLen  = topic.length();
  size_t bLen  = body.length();
  uint8_t hdr[12]; size_t h = 0;
  hdr[h++] = 0x31; // PUBLISH + RETAIN (iPhone/Android açılır açılmaz son veriyi anında görür!)
  mqttEncodeLen(hdr, h, 2 + tLen + bLen);
  size_t total = h + 2 + tLen + bLen;
  uint8_t *pkt = (uint8_t*)malloc(total);
  if (pkt) {
    size_t pos = 0;
    memcpy(pkt + pos, hdr, h); pos += h;
    pkt[pos++] = (uint8_t)(tLen >> 8);
    pkt[pos++] = (uint8_t)(tLen & 0xFF);
    memcpy(pkt + pos, topic.c_str(), tLen); pos += tLen;
    memcpy(pkt + pos, body.c_str(), bLen); pos += bLen;
    mqttTcp.write(pkt, total);
    free(pkt);
  } else {
    uint8_t tLenB[2] = { (uint8_t)(tLen >> 8), (uint8_t)(tLen & 0xFF) };
    mqttTcp.write(hdr, h);
    mqttTcp.write(tLenB, 2);
    mqttTcp.write((const uint8_t*)topic.c_str(), tLen);
    mqttTcp.write((const uint8_t*)body.c_str(), bLen);
  }
  cloudOnline = mqttTcp.connected();
}

void pushGasCalToCloud() {
  if (!mqttTcp.connected()) {
    if (!mqttConnectBroker()) return;
  }
  String topic = "torun/" + cloudRoomKey + "/gcal";
  String body  = buildGasCalJson();
  size_t tLen  = topic.length();
  size_t bLen  = body.length();
  uint8_t hdr[12]; size_t h = 0;
  hdr[h++] = 0x31; // PUBLISH + RETAIN
  mqttEncodeLen(hdr, h, 2 + tLen + bLen);
  size_t total = h + 2 + tLen + bLen;
  uint8_t *pkt = (uint8_t*)malloc(total);
  if (pkt) {
    size_t pos = 0;
    memcpy(pkt + pos, hdr, h); pos += h;
    pkt[pos++] = (uint8_t)(tLen >> 8);
    pkt[pos++] = (uint8_t)(tLen & 0xFF);
    memcpy(pkt + pos, topic.c_str(), tLen); pos += tLen;
    memcpy(pkt + pos, body.c_str(), bLen); pos += bLen;
    mqttTcp.write(pkt, total);
    free(pkt);
  }
}

void pushSrvAuthToCloud() {
  if (!mqttTcp.connected()) {
    if (!mqttConnectBroker()) return;
  }
  String topic = "torun/" + cloudRoomKey + "/sauth";
  String body  = srvAuthReplyJson;
  size_t tLen  = topic.length();
  size_t bLen  = body.length();
  uint8_t hdr[12]; size_t h = 0;
  hdr[h++] = 0x30; // PUBLISH (non-retain)
  mqttEncodeLen(hdr, h, 2 + tLen + bLen);
  size_t total = h + 2 + tLen + bLen;
  uint8_t *pkt = (uint8_t*)malloc(total);
  if (pkt) {
    size_t pos = 0;
    memcpy(pkt + pos, hdr, h); pos += h;
    pkt[pos++] = (uint8_t)(tLen >> 8);
    pkt[pos++] = (uint8_t)(tLen & 0xFF);
    memcpy(pkt + pos, topic.c_str(), tLen); pos += tLen;
    memcpy(pkt + pos, body.c_str(), bLen); pos += bLen;
    mqttTcp.write(pkt, total);
    free(pkt);
  }
}

void handleCloudCommand(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;
  if (cmd == "RESET") {
    pendingResetCmd = true;
    pendingCloudPush = true;
  } else if (cmd == "POLL") {
    pendingCloudPush = true;
  } else if (cmd == "INV_RX") {
    autoLocked = true;
    setUartInversion(!rxInverted, txInverted);
    pendingCloudPush = true;
  } else if (cmd == "INV_TX") {
    setUartInversion(rxInverted, !txInverted);
    pendingCloudPush = true;
  } else if (cmd == "GCAL") {
    pendingGcalPush = true;
  } else if (cmd.startsWith("SRV_AUTH:")) {
    int sep = cmd.indexOf(':', 9);
    String reqId = (sep != -1) ? cmd.substring(9, sep) : "";
    String pin   = (sep != -1) ? cmd.substring(sep + 1) : cmd.substring(9);
    pin.trim();
    bool ok = (pin == servicePin);
    srvAuthReplyJson = "{\"id\":\"" + reqId + "\",\"ok\":" + String(ok ? "true" : "false") + "}";
    pendingSrvAuthReply = true;
  } else if (cmd.startsWith("SRV_PIN:")) {
    int sep = cmd.indexOf(':', 8);
    if (sep != -1) {
      String curPin = cmd.substring(8, sep);
      String newPin = cmd.substring(sep + 1);
      curPin.trim(); newPin.trim();
      if (curPin == servicePin && newPin.length() >= 4 && newPin.length() <= 16) {
        servicePin = newPin;
        prefs.putString("spin", servicePin);
        srvAuthReplyJson = "{\"pinChanged\":true,\"ok\":true}";
      } else {
        srvAuthReplyJson = "{\"pinChanged\":false,\"ok\":false}";
      }
      pendingSrvAuthReply = true;
    }
  } else if (cmd.startsWith("PRC:")) {
    float p = cmd.substring(4).toFloat();
    if (p >= 0.1f && p <= 500.0f) {
      gasUnitPrice = p;
      prefs.putFloat("gPrice", gasUnitPrice);
      pendingCloudPush = true;
    }
  } else if (cmd == "RST_RUN") {
    dailyBurnerSeconds = 0; dailyGasM3 = 0.0;
    saveGasCalendar();
    pendingCloudPush = true;
    pendingGcalPush = true;
  } else if (cmd == "RST_TOT") {
    totalGasM3 = 0.0; dailyGasM3 = 0.0; dailyBurnerSeconds = 0;
    memset(gasDayHist, 0, sizeof(gasDayHist));
    memset(gasPrevDayHist, 0, sizeof(gasPrevDayHist));
    memset(gasMonHist, 0, sizeof(gasMonHist));
    memset(gasPrevMonHist, 0, sizeof(gasPrevMonHist));
    saveGasCalendar();
    pendingCloudPush = true;
    pendingGcalPush = true;
  } else if (cmd.startsWith("GRD:")) {
    autoGuardEn = (cmd.substring(4).toInt() == 1);
    prefs.putBool("guard", autoGuardEn);
    if (!autoGuardEn) { failsafeActive = false; frostActive = false; }
    pendingCloudPush = true;
  } else if (cmd.startsWith("MAN:")) {
    manualMode = (cmd.substring(4).toInt() == 1);
    prefs.putBool("manual", manualMode);
    if (!manualMode) pendingEbusSync = true;
    else pendingManRel = true;
    pendingCloudPush = true;
  } else if (cmd.startsWith("BST:")) {
    pendingBoostVal = (cmd.substring(4).toInt() == 1);
    pendingBoostHw = true;
    pendingCloudPush = true;
  } else if (cmd.startsWith("ECO:")) {
    bool newEco = (cmd.substring(4).toInt() == 1);
    if (newEco != ecoMode) {
      if (newEco) { savedFlowBeforeEco = targetFlowSet; savedDhwBeforeEco = targetDhwSet; }
      ecoMode = newEco; pendingEcoVal = ecoMode; pendingEcoHw = true;
      pendingEbusSync = true; pendingCloudPush = true;
    }
  } else if (cmd.startsWith("SET:")) {
    int p1 = cmd.indexOf(':', 4);
    int p2 = cmd.indexOf(':', p1 + 1);
    int p3 = cmd.indexOf(':', p2 + 1);
    int p4 = cmd.indexOf(':', p3 + 1);
    int p5 = cmd.indexOf(':', p4 + 1);
    int p6 = cmd.indexOf(':', p5 + 1);
    if (p1 != -1 && p2 != -1) {
      float prevFlow = targetFlowSet;
      boilerMode = constrain(cmd.substring(4, p1).toInt(), 0, 2);
      if (boilerMode > 0) lastActiveMode = boilerMode;
      targetFlowSet = constrain(cmd.substring(p1 + 1, p2).toFloat(), 30.0f, 72.0f);
      if (p3 != -1 && p4 != -1 && p5 != -1 && p6 != -1) {
        targetDhwSet  = constrain(cmd.substring(p2 + 1, p3).toFloat(), 35.0f, 60.0f);
        targetRoomSet = constrain(cmd.substring(p3 + 1, p4).toFloat(), 15.0f, 30.0f);
        prefs.putFloat("rSet", targetRoomSet);
        bool prevSmart = smartHeating;
        bool newSmart  = (cmd.substring(p5 + 1, p6).toInt() == 1);
        smartHeating = newSmart;
        if (newSmart && !prevSmart) {
          savedFlowBeforeSmart = constrain(prevFlow, 30.0f, 72.0f);
          prefs.putFloat("sFlowSm", savedFlowBeforeSmart);
          if (targetFlowSet < 45.0f) {
            targetFlowSet = 45.0f;
          }
        } else if (!newSmart && prevSmart) {
          targetFlowSet = constrain(savedFlowBeforeSmart, 30.0f, 72.0f);
          thermostatCutout = false;
        }
        prefs.putBool("smart", smartHeating);
        bool newEco   = (cmd.substring(p6 + 1).toInt() == 1);
        if (newEco != ecoMode) {
          if (newEco) { savedFlowBeforeEco = targetFlowSet; savedDhwBeforeEco = targetDhwSet; }
          ecoMode = newEco; pendingEcoVal = ecoMode; pendingEcoHw = true;
        }
      } else {
        targetDhwSet = constrain(cmd.substring(p2 + 1).toFloat(), 35.0f, 60.0f);
      }
      prefs.putInt("bMode", boilerMode);
      prefs.putFloat("tFlow", targetFlowSet);
      prefs.putFloat("tDhw", targetDhwSet);
      ecoPumpRest = false;
      ecoCycleStartMs = millis();
      pendingEbusSync = true;
      pendingCloudPush = true;
      lastTransactionLog = "BULUT (MQTT) KOMUTU UYGULANDI [OK]";
    }
  }
}

void pollMqttIncoming() {
  if (!mqttTcp.connected()) { cloudOnline = false; return; }
  while (mqttTcp.available() >= 2) {
    uint8_t hdr = mqttTcp.read();
    size_t mult = 1, remLen = 0;
    uint8_t b = 0;
    bool lenOk = true;
    do {
      unsigned long tw = millis();
      while (!mqttTcp.available() && millis() - tw < 300) vTaskDelay(pdMS_TO_TICKS(5));
      if (!mqttTcp.available()) { lenOk = false; break; }
      b = mqttTcp.read();
      remLen += (b & 0x7F) * mult;
      mult *= 128;
      if (mult > 2097152UL) { lenOk = false; break; }
    } while (b & 0x80);

    if (!lenOk || remLen >= 512) {
      mqttTcp.stop();
      cloudOnline = false;
      return;
    }

    lastWifiBrokerRxMs = millis();
    wifiPingPending = false;

    if ((hdr & 0xF0) == 0x30 && remLen >= 2 && remLen < 256) {
      uint8_t buf[256];
      size_t got = 0;
      unsigned long tw = millis();
      while (got < remLen && millis() - tw < 500) {
        if (mqttTcp.available()) buf[got++] = mqttTcp.read();
        else vTaskDelay(pdMS_TO_TICKS(5));
      }
      if (got < remLen) {
        mqttTcp.stop();
        cloudOnline = false;
        return;
      }
      size_t tLen = ((size_t)buf[0] << 8) | buf[1];
      if (2 + tLen < got) {
        String payload;
        for (size_t i = 2 + tLen; i < got; i++) payload += (char)buf[i];
        handleCloudCommand(payload);
      }
    } else {
      // SUBACK / PINGRESP vb. baytlarını tüket
      for (size_t i = 0; i < remLen; i++) {
        unsigned long tw = millis();
        while (!mqttTcp.available() && millis() - tw < 200) vTaskDelay(pdMS_TO_TICKS(5));
        if (!mqttTcp.available()) { mqttTcp.stop(); cloudOnline = false; return; }
        mqttTcp.read();
      }
    }
  }
  unsigned long now = millis();
  if ((wifiPingPending && (now - lastWifiPingSentMs > 15000UL)) || (now - lastWifiBrokerRxMs > 50000UL)) {
    mqttTcp.stop();
    cloudOnline = false;
    wifiPingPending = false;
    return;
  }
  if (now - lastMqttPingMs > 20000UL) {
    lastMqttPingMs = now;
    lastWifiPingSentMs = now;
    wifiPingPending = true;
    uint8_t ping[2] = { 0xC0, 0x00 }; // PINGREQ
    mqttTcp.write(ping, 2);
  }
}

// ==================== SIM800L GPRS ÜZERİNDEN YEDEK MQTT 3.1.1 KÖPRÜSÜ ====================

void resetSim800Hardware() {
  gsmBusy = true;
  gsmMqttConnected = false;
  gsmGprsActive = false;
  pinMode(GSM_RST_PIN, OUTPUT);
  digitalWrite(GSM_RST_PIN, HIGH); // Q2 NPN transistör üzerinden SIM800L RST'yi aktif et
  vTaskDelay(pdMS_TO_TICKS(200));
  digitalWrite(GSM_RST_PIN, LOW);
  pinMode(GSM_RST_PIN, INPUT);
  vTaskDelay(pdMS_TO_TICKS(2800));
  while (gsmSerial.available()) gsmSerial.read();
  sendGsmAtCmd("AT", 500);
  sendGsmAtCmd("ATE0", 400);
  gsmBusy = false;
}
// ==================== SIM800L GPRS ÜZERİNDEN YEDEK MQTT 3.1.1 KÖPRÜSÜ ====================
unsigned long lastGsmPingMs = 0;
unsigned long lastGsmBrokerRxMs = 0;
unsigned long lastGsmPingSentMs = 0;
bool gsmPingPending = false;
uint8_t gsmFailStreak = 0;
volatile bool forceGsmTest  = false; // Kullanıcı Ayarlar'dan "GSM Test" yaparsa veya Wi-Fi yoksa

void gsmDisconnectGprs() {
  if (!gsmGprsActive && !gsmMqttConnected) return;
  gsmBusy = true;
  gsmSerial.print("+++");
  vTaskDelay(pdMS_TO_TICKS(1100));
  sendGsmAtCmd("AT+CIPCLOSE", 1000);
  sendGsmAtCmd("AT+CIPSHUT", 1500, "SHUT OK");
  gsmMqttConnected = false;
  gsmGprsActive = false;
  gsmPingPending = false;
  gsmBusy = false;
}

bool gsmMqttConnectBroker() {
  if (cloudRoomKey.length() < 4 || gsmBusy) return false;
  updateGsmBasicStatus();
  if (!gsmModemReady) {
    resetSim800Hardware();
    updateGsmBasicStatus();
  }
  if (!gsmModemReady || !gsmNetRegistered) {
    gsmFailStreak++;
    return false;
  }

  gsmBusy = true;
  sendGsmAtCmd("AT+CIPSHUT", 2000, "SHUT OK");
  String rCgatt = sendGsmAtCmd("AT+CGATT?", 600);
  if (rCgatt.indexOf("+CGATT: 1") == -1) {
    sendGsmAtCmd("AT+CGATT=1", 4000);
  }
  sendGsmAtCmd("AT+CIPMODE=1", 1000); // Transparent TCP Stream (WiFiClient ile birebir aynı çalışır!)
  sendGsmAtCmd("AT+CSTT=\"" + gsmApn + "\",\"\",\"\"", 2000);

  String rCiicr = sendGsmAtCmd("AT+CIICR", 14000);
  if (rCiicr.indexOf("OK") == -1) {
    sendGsmAtCmd("AT+CIPSHUT", 1500, "SHUT OK");
    gsmGprsActive = false;
    gsmMqttConnected = false;
    gsmBusy = false;
    gsmFailStreak++;
    return false;
  }

  String rIp = sendGsmAtCmd("AT+CIFSR", 2500, ".");
  if (rIp.indexOf(".") != -1 && rIp.indexOf("ERROR") == -1) {
    gsmIp = rIp;
    gsmIp.replace("\r", ""); gsmIp.replace("\n", ""); gsmIp.trim();
    gsmGprsActive = true;
  } else {
    sendGsmAtCmd("AT+CIPSHUT", 1500, "SHUT OK");
    gsmGprsActive = false;
    gsmMqttConnected = false;
    gsmBusy = false;
    gsmFailStreak++;
    return false;
  }

  // Transparent TCP ile broker.emqx.io:1883'e bağlan
  String rCip = sendGsmAtCmd("AT+CIPSTART=\"TCP\",\"broker.emqx.io\",\"1883\"", 14000, "CONNECT");
  if (rCip.indexOf("CONNECT") == -1 || rCip.indexOf("FAIL") != -1) {
    sendGsmAtCmd("AT+CIPSHUT", 1500, "SHUT OK");
    gsmGprsActive = false;
    gsmMqttConnected = false;
    gsmBusy = false;
    gsmFailStreak++;
    return false;
  }
  vTaskDelay(pdMS_TO_TICKS(180));
  while (gsmSerial.available()) gsmSerial.read();

  // MQTT CONNECT paketi gönder
  String cid = "gsm_c3_" + String((uint32_t)ESP.getEfuseMac(), HEX);
  uint8_t pkt[96]; size_t p = 0;
  size_t rem = 10 + 2 + cid.length();
  pkt[p++] = 0x10;
  mqttEncodeLen(pkt, p, rem);
  pkt[p++] = 0x00; pkt[p++] = 0x04; pkt[p++] = 'M'; pkt[p++] = 'Q'; pkt[p++] = 'T'; pkt[p++] = 'T';
  pkt[p++] = 0x04;
  pkt[p++] = 0x02;
  pkt[p++] = 0x00; pkt[p++] = 50; // KeepAlive 50s
  pkt[p++] = (cid.length() >> 8) & 0xFF; pkt[p++] = cid.length() & 0xFF;
  memcpy(pkt + p, cid.c_str(), cid.length()); p += cid.length();
  gsmSerial.write(pkt, p);
  gsmSerial.flush();

  unsigned long t0 = millis();
  while (gsmSerial.available() < 4 && millis() - t0 < 6000) vTaskDelay(pdMS_TO_TICKS(30));
  if (gsmSerial.available() < 4) {
    gsmBusy = false;
    gsmDisconnectGprs();
    gsmFailStreak++;
    return false;
  }
  uint8_t ack[4];
  gsmSerial.readBytes(ack, 4);
  if (ack[0] != 0x20 || ack[3] != 0x00) {
    gsmBusy = false;
    gsmDisconnectGprs();
    gsmFailStreak++;
    return false;
  }

  // SUBSCRIBE: torun/<cloudRoomKey>/cmd
  String subTopic = "torun/" + cloudRoomKey + "/cmd";
  p = 0;
  rem = 2 + 2 + subTopic.length() + 1;
  pkt[p++] = 0x82;
  mqttEncodeLen(pkt, p, rem);
  pkt[p++] = 0x00; pkt[p++] = 0x01;
  pkt[p++] = (subTopic.length() >> 8) & 0xFF; pkt[p++] = subTopic.length() & 0xFF;
  memcpy(pkt + p, subTopic.c_str(), subTopic.length()); p += subTopic.length();
  pkt[p++] = 0x00;
  gsmSerial.write(pkt, p);
  gsmSerial.flush();

  gsmMqttConnected = true;
  cloudOnline = true;
  lastGsmPingMs = millis();
  lastGsmBrokerRxMs = millis();
  gsmPingPending = false;
  gsmFailStreak = 0;
  lastCloudOkMs = millis();
  lastTransactionLog = "GSM (SIM800L GPRS) BULUT AKTİF [OK]";
  gsmBusy = false;
  return true;
}

void gsmPublishPacket(uint8_t hdrFlags, const String &topic, const String &body) {
  if (!gsmMqttConnected || gsmBusy) return;
  gsmBusy = true;
  size_t tLen = topic.length();
  size_t bLen = body.length();
  uint8_t hdr[12]; size_t h = 0;
  hdr[h++] = hdrFlags;
  mqttEncodeLen(hdr, h, 2 + tLen + bLen);
  size_t total = h + 2 + tLen + bLen;
  uint8_t *pkt = (uint8_t*)malloc(total);
  if (pkt) {
    size_t pos = 0;
    memcpy(pkt + pos, hdr, h); pos += h;
    pkt[pos++] = (uint8_t)(tLen >> 8);
    pkt[pos++] = (uint8_t)(tLen & 0xFF);
    memcpy(pkt + pos, topic.c_str(), tLen); pos += tLen;
    memcpy(pkt + pos, body.c_str(), bLen); pos += bLen;
    gsmSerial.write(pkt, total);
    free(pkt);
  } else {
    uint8_t tLenB[2] = { (uint8_t)(tLen >> 8), (uint8_t)(tLen & 0xFF) };
    gsmSerial.write(hdr, h);
    gsmSerial.write(tLenB, 2);
    gsmSerial.write((const uint8_t*)topic.c_str(), tLen);
    gsmSerial.write((const uint8_t*)body.c_str(), bLen);
  }
  gsmSerial.flush();
  gsmBusy = false;
}

void pushStatusViaGsm() {
  gsmPublishPacket(0x31, "torun/" + cloudRoomKey + "/state", buildStateJson());
}

void pushGasCalViaGsm() {
  gsmPublishPacket(0x31, "torun/" + cloudRoomKey + "/gcal", buildGasCalJson());
}

void pushSrvAuthViaGsm() {
  gsmPublishPacket(0x30, "torun/" + cloudRoomKey + "/sauth", srvAuthReplyJson);
}

void pollGsmMqttIncoming() {
  if (!gsmMqttConnected || gsmBusy) return;
  while (gsmSerial.available() >= 2) {
    int pk = gsmSerial.peek();
    // Bağlantı koptuysa SIM800L "CLOSED", "NO CARRIER", "+PDP: DEACT" veya "ERROR" gönderir
    if (pk == 'C' || pk == 'N' || pk == '+' || pk == 'E' || pk == '\r' || pk == '\n') {
      String line = gsmSerial.readStringUntil('\n');
      if (line.indexOf("CLOSED") != -1 || line.indexOf("CARRIER") != -1 || line.indexOf("DEACT") != -1 || line.indexOf("ERROR") != -1) {
        gsmMqttConnected = false;
        gsmGprsActive = false;
        gsmPingPending = false;
        return;
      }
      continue;
    }
    uint8_t hdr = gsmSerial.read();
    size_t mult = 1, remLen = 0;
    uint8_t b = 0;
    bool lenOk = true;
    do {
      unsigned long tw = millis();
      while (!gsmSerial.available() && millis() - tw < 600) vTaskDelay(pdMS_TO_TICKS(10));
      if (!gsmSerial.available()) { lenOk = false; break; }
      b = gsmSerial.read();
      remLen += (b & 0x7F) * mult;
      mult *= 128;
      if (mult > 2097152UL) { lenOk = false; break; }
    } while (b & 0x80);

    if (!lenOk || remLen >= 2048) {
      gsmDisconnectGprs();
      return;
    }

    lastGsmBrokerRxMs = millis();
    lastCloudOkMs = millis();
    gsmPingPending = false;

    if ((hdr & 0xF0) == 0x30 && remLen >= 2 && remLen < 256) {
      uint8_t buf[256];
      size_t got = 0;
      unsigned long tw = millis();
      while (got < remLen && millis() - tw < 800) {
        if (gsmSerial.available()) buf[got++] = gsmSerial.read();
        else vTaskDelay(pdMS_TO_TICKS(5));
      }
      if (got < remLen) {
        gsmDisconnectGprs();
        return;
      }
      size_t tLen = ((size_t)buf[0] << 8) | buf[1];
      if (2 + tLen < got) {
        String payload;
        for (size_t i = 2 + tLen; i < got; i++) payload += (char)buf[i];
        handleCloudCommand(payload);
      }
    } else {
      for (size_t i = 0; i < remLen; i++) {
        unsigned long tw = millis();
        while (!gsmSerial.available() && millis() - tw < 400) vTaskDelay(pdMS_TO_TICKS(5));
        if (!gsmSerial.available()) {
          gsmDisconnectGprs();
          return;
        }
        gsmSerial.read();
      }
    }
  }

  unsigned long now = millis();
  // Yarı-açık (half-open) TCP soket / sessiz kopma tespiti!
  if ((gsmPingPending && (now - lastGsmPingSentMs > 15000UL)) || (now - lastGsmBrokerRxMs > 45000UL)) {
    lastTransactionLog = "GSM (SIM800L) BAĞLANTI ZAMAN AŞIMI - YENİLENİYOR";
    gsmDisconnectGprs();
    return;
  }
  if (now - lastGsmPingMs > 20000UL) {
    lastGsmPingMs = now;
    lastGsmPingSentMs = now;
    gsmPingPending = true;
    uint8_t ping[2] = { 0xC0, 0x00 };
    gsmSerial.write(ping, 2);
    gsmSerial.flush();
  }
}

// ==================== ARKA PLAN BULUT (WIFI + SIM800L GPRS YEDEKLİ) & HAVA DURUMU GÖREVİ ====================
void cloudBackgroundTask(void *pvParameters) {
  unsigned long lastPushMs = 0;
  unsigned long lastWeatMs = 0;
  unsigned long lastReconnMs = 0;
  unsigned long lastGsmCheckMs = 0;
  vTaskDelay(pdMS_TO_TICKS(2000));
  updateGsmBasicStatus();

  for (;;) {
    if (otaInProgress) {
      vTaskDelay(pdMS_TO_TICKS(100));
      continue;
    }
    unsigned long now = millis();

    // Wi-Fi bağlıyken ve GSM Test zorlanmamışken her 25 sn'de bir SIM800L sinyal/voltaj güncelle
    if (!gsmMqttConnected && (now - lastGsmCheckMs > 25000UL)) {
      lastGsmCheckMs = now;
      updateGsmBasicStatus();
    }

    if (WiFi.status() == WL_CONNECTED && !forceGsmTest) {
      if (gsmMqttConnected) {
        gsmDisconnectGprs();
      }
      if (lastWeatMs == 0 || now - lastWeatMs > 900000UL || ((!weatherValid || (!locationResolved && geoRetryCount < 5)) && now - lastWeatMs > 45000UL)) {
        lastWeatMs = now;
        fetchInternetWeather();
      }
      if (!mqttTcp.connected()) {
        cloudOnline = false;
        if (now - lastReconnMs > 5000UL) {
          lastReconnMs = now;
          if (mqttConnectBroker()) {
            pushStatusToCloud();
            pushGasCalToCloud();
            lastPushMs = now;
          }
        }
      } else {
        pollMqttIncoming();
        if (pendingSrvAuthReply) {
          pendingSrvAuthReply = false;
          pushSrvAuthToCloud();
        }
        if (pendingGcalPush) {
          pendingGcalPush = false;
          pushGasCalToCloud();
        }
        if (pendingCloudPush || (now - lastPushMs > 4000UL)) {
          pendingCloudPush = false;
          lastPushMs = now;
          pushStatusToCloud();
        }
      }
    } else {
      // Wi-Fi KESİLDİĞİNDE veya GSM TEST seçildiğinde SIM800L SIM Kart İnterneti (GPRS) Devreye Girer!
      if (mqttTcp.connected()) mqttTcp.stop();
      if (!gsmMqttConnected) {
        cloudOnline = false;
        if (gsmFailStreak >= 3) {
          gsmFailStreak = 0;
          resetSim800Hardware();
        }
        if (now - lastReconnMs > 4000UL) {
          lastReconnMs = now;
          if (gsmMqttConnectBroker()) {
            pushStatusViaGsm();
            pushGasCalViaGsm();
            lastPushMs = now;
          }
        }
      } else {
        cloudOnline = true;
        pollGsmMqttIncoming();
        if (pendingSrvAuthReply) {
          pendingSrvAuthReply = false;
          pushSrvAuthViaGsm();
        }
        if (pendingGcalPush) {
          pendingGcalPush = false;
          pushGasCalViaGsm();
        }
        if (pendingCloudPush || (now - lastPushMs > 8000UL)) {
          pendingCloudPush = false;
          lastPushMs = now;
          pushStatusViaGsm();
        }
      }
    }
    vTaskDelay(pdMS_TO_TICKS(100)); // Dengeli & kararlı bulut tepkisi
  }
}

void handleSlaveQueryFromBoiler(const uint8_t *frame, int len) {
  if (manualMode) return; // Manuel modda kombi sorgularina cevap verme -> d.90 kilidi acilsin!
  if (len < 6) return;
  if (frame[1] != MIGO_SLAVE_ADDR && frame[1] != BOILER_SLAVE_ADDR) return;

  uint8_t dataLen = frame[4];
  if (len != (5 + dataLen + 1)) return;
  if (frame[5 + dataLen] != calcEscapedEbusCRC(frame, 5 + dataLen)) return;

  slaveHitCount++;
  uint8_t pb = frame[2];
  uint8_t sb = frame[3];

  if (pb == 0x07 && sb == 0x04) {
    const uint8_t idReply[] = {0x0A, 0xB5, 'S', 'C', 'C', '0', '0', 0x02, 0x14, 0x19, 0x03};
    uint8_t replyCrc = calcEscapedEbusCRC(idReply, sizeof(idReply));
    ebusSerial.write((uint8_t)0x00);
    ebusSerial.write(idReply, sizeof(idReply));
    ebusSerial.write(replyCrc);
    ebusSerial.flush();
    lastTransactionLog = "KOMBİ KİMLİK -> SCC00 [OK]";
  } else if (pb == 0xB5) {
    const uint8_t okReply[] = {0x01, 0x00};
    uint8_t replyCrc = calcEscapedEbusCRC(okReply, sizeof(okReply));
    ebusSerial.write((uint8_t)0x00);
    ebusSerial.write(okReply, sizeof(okReply));
    ebusSerial.write(replyCrc);
    ebusSerial.flush();
    lastTransactionLog = "KOMBİ DURUM -> ONAYLANDI [OK]";
  }
}

void sendMigoBootAnnounce() {
  uint8_t msg[] = {MIGO_MASTER_ADDR, 0xFE, 0x07, 0x04, 0x0A, 0xB5, 'S', 'C', 'C', '0', '0', 0x02, 0x14, 0x19, 0x03};
  uint8_t crc = calcEscapedEbusCRC(msg, sizeof(msg));
  unsigned long t0 = millis();
  while (millis() - t0 < 80) {
    if (ebusSerial.available() && ebusSerial.read() == 0xAA) break;
  }
  ebusSerial.write(msg, sizeof(msg));
  ebusSerial.write(crc);
  ebusSerial.write((uint8_t)0xAA);
  ebusSerial.flush();
  bootAnnounced = true;
}

size_t writeStuffed(const uint8_t *data, size_t len) {
  size_t written = 0;
  for (size_t i = 0; i < len; i++) {
    if (data[i] == 0xAA) {
      ebusSerial.write((uint8_t)0xA9);
      ebusSerial.write((uint8_t)0x01);
      written += 2;
    } else if (data[i] == 0xA9) {
      ebusSerial.write((uint8_t)0xA9);
      ebusSerial.write((uint8_t)0x00);
      written += 2;
    } else {
      ebusSerial.write(data[i]);
      written++;
    }
  }
  return written;
}

int migoTransfer(const uint8_t *txPayload, size_t txLen, uint8_t *rxData, size_t maxRxLen) {
  // 1. Hattın boş olmasını (0xAA SYN) bekle
  unsigned long tSync = millis();
  bool gotSync = false;
  while (millis() - tSync < 140) {
    if (ebusSerial.available()) {
      uint8_t b = ebusSerial.read();
      if (b == 0xAA) {
        syncCount++;
        autoLocked = true;
        gotSync = true;
        if (ebusSerial.available() == 0) break;
      }
    }
  }
  if (!gotSync) return -1; // 0xAA sync yoksa hatti boşa kilitleme, temizce çık!
  while (ebusSerial.available()) ebusSerial.read();

  // 2. Escaped CRC hesapla ve gönder
  uint8_t fullTx[32];
  memcpy(fullTx, txPayload, txLen);
  fullTx[txLen] = calcEscapedEbusCRC(txPayload, txLen);
  size_t totalTx = txLen + 1;

  size_t writtenBytes = writeStuffed(fullTx, totalTx);
  ebusSerial.flush();

  // 3. YANKI (ECHO) TEMİZLİĞİ: 2400 baud'da 1 byte = 4.6 ms sürer!
  // Kendi gönderdiğimiz byte'ların yankısını tam olarak temizle, kombinin cevabına dokunma!
  size_t echoCount = 0;
  unsigned long tEcho = millis();
  unsigned long maxEchoWait = writtenBytes * 6 + 20;
  while (echoCount < writtenBytes && (millis() - tEcho < maxEchoWait)) {
    if (ebusSerial.available()) {
      ebusSerial.read();
      echoCount++;
    }
  }

  // 4. Slave (Kombi) Yanıtını Bekle (180 ms yeterli: 2400 baud'da ~35 byte kapasitesi)
  bool slaveAck = false;
  int slaveLen = -1;
  int dataIdx = 0;
  bool escPending = false;
  unsigned long tReply = millis();

  while (millis() - tReply < 180) {
    if (ebusSerial.available()) {
      uint8_t rb = ebusSerial.read();

      if (!slaveAck) {
        if (rb == 0x00) {
          slaveAck = true;
          tReply = millis(); // ACK geldi, veri okuma zamanlayıcısını tazele
        } else if (rb == 0xAA) {
          break;
        }
        continue;
      }

      if (rb == 0xAA) break;

      if (escPending) {
        escPending = false;
        rb = (rb == 0x01) ? 0xAA : 0xA9;
      } else if (rb == 0xA9) {
        escPending = true;
        continue;
      }

      if (slaveLen == -1) {
        slaveLen = rb;
        if (slaveLen > (int)maxRxLen) slaveLen = maxRxLen;
      } else if (dataIdx < slaveLen) {
        rxData[dataIdx++] = rb;
      } else {
        // Slave CRC alındı -> Master ACK (0x00) + SYN (0xAA) gönder
        ebusSerial.write((uint8_t)0x00);
        ebusSerial.write((uint8_t)0xAA);
        ebusSerial.flush();
        delay(10);
        while (ebusSerial.available()) ebusSerial.read();
        return dataIdx;
      }
    }
  }
  return -1;
}

bool readNitromixParam(uint8_t paramLow, uint8_t paramHigh, uint8_t *outBytes, int expectedLen) {
  uint8_t cmd[] = {MIGO_MASTER_ADDR, BOILER_SLAVE_ADDR, 0xB5, 0x09, 0x03, 0x0D, paramLow, paramHigh};
  uint8_t rxBuf[16];
  int got = migoTransfer(cmd, sizeof(cmd), rxBuf, sizeof(rxBuf));
  if (got >= expectedLen) {
    memcpy(outBytes, rxBuf, expectedLen);
    return true;
  }
  return false;
}

bool readNitromixReg(uint16_t regAddr, uint8_t *outBytes, int expectedLen) {
  return readNitromixParam((uint8_t)(regAddr & 0xFF), (uint8_t)((regAddr >> 8) & 0xFF), outBytes, expectedLen);
}

void applyBoilerProfile(uint8_t prof) {
  boilerProfile = prof;
  if (prof == 2) {
    // Klasik BAI00 (bai.308523: Eski Nitron Condense / Vaillant ecoTEC Pro-Plus)
    regPartloadHcKw = 0x0407;
    regWpPostrun    = 0x03F7;
    regBlockTimeMax = 0x0409;
    regHcPumpMode   = 0x0449;
  } else {
    // Yeni Nesil BAI00 (HW=3302 / bai.0010021901: Nitromix / Atromix / Ademix / Vintomix)
    regPartloadHcKw = REG_PARTLOAD_HC_KW;
    regWpPostrun    = REG_WP_POSTRUN_TIME;
    regBlockTimeMax = REG_BLOCK_TIME_MAX;
    regHcPumpMode   = REG_HC_PUMP_MODE;
  }
}

bool writeNitromixParam(uint16_t regAddr, const uint8_t *inBytes, uint8_t valLen) {
  uint8_t cmd[16];
  cmd[0] = MIGO_MASTER_ADDR;
  cmd[1] = BOILER_SLAVE_ADDR;
  cmd[2] = 0xB5;
  cmd[3] = 0x09;
  cmd[4] = 3 + valLen;
  cmd[5] = 0x0E;
  cmd[6] = (uint8_t)(regAddr & 0xFF);
  cmd[7] = (uint8_t)((regAddr >> 8) & 0xFF);
  for (uint8_t i = 0; i < valLen; i++) {
    cmd[8 + i] = inBytes[i];
  }
  uint8_t rxBuf[8];
  return (migoTransfer(cmd, 8 + valLen, rxBuf, sizeof(rxBuf)) >= 0);
}

void updateVirtualDhwTemp() {
  if (hasRealDhwSensor) return;
  float prevDhw = dhwTemp;
  if (dhwActive) {
    if (flowTemp > 5.0f && returnTemp > 5.0f) {
      dhwTemp = (flowTemp + returnTemp) * 0.5f;
    } else if (flowTemp > 5.0f) {
      dhwTemp = flowTemp;
    }
  } else {
    dhwTemp = 0.0f;
  }
  if (fabsf(dhwTemp - prevDhw) >= 1.0f) pendingCloudPush = true;
}

// Kombiden Gidiş, Dönüş, Sıcak Su ve Pompa verilerini TEK PAKETTE (B5 11 01) anında okur!
bool pollBoilerStatus01() {
  uint8_t cmd[] = {MIGO_MASTER_ADDR, BOILER_SLAVE_ADDR, 0xB5, 0x11, 0x01, 0x01};
  uint8_t rxBuf[12];
  int got = migoTransfer(cmd, sizeof(cmd), rxBuf, sizeof(rxBuf));
  if (got >= 6) {
    if (rxBuf[0] != 0xFF) { float ft = rxBuf[0] / 2.0f; if (ft > 0.0f && ft < 110.0f) flowTemp = ft; }
    if (rxBuf[1] != 0xFF) { float rt = rxBuf[1] / 2.0f; if (rt > 0.0f && rt < 110.0f) returnTemp = rt; }
    if (rxBuf[4] != 0xFF) {
      float ht = rxBuf[4] / 2.0f;
      if (ht > 5.0f && ht < 95.0f) { hasRealDhwSensor = true; dhwTemp = ht; }
    } else {
      updateVirtualDhwTemp();
    }
    if (got >= 7) pumpOn = (rxBuf[6] != 0);
    return true;
  }
  return false;
}

bool pollBoilerStatus02() {
  uint8_t cmd[] = {MIGO_MASTER_ADDR, BOILER_SLAVE_ADDR, 0xB5, 0x11, 0x01, 0x02};
  uint8_t rxBuf[12];
  int got = migoTransfer(cmd, sizeof(cmd), rxBuf, sizeof(rxBuf));
  if (got >= 5) {
    if (rxBuf[2] != 0xFF) boilerFlowDesired = rxBuf[2] / 2.0f;
    if (rxBuf[4] != 0xFF) boilerDhwDesired  = rxBuf[4] / 2.0f;
    return true;
  }
  return false;
}

void applyEcoModeHardware(bool enableEco) {
  uint8_t val[4];
  if (enableEco) {
    if (targetFlowSet > 50.0f) targetFlowSet = 45.0f;
    // Sıcak suyu (DHW) kısıtlama -> kullanıcı kaç derece seçtiyse tam güçle ısıtsın!
    if (boilerProfile > 0) {
      // Mevcut d.00, d.01 ve d.18 değerlerini aktif anakart profilinden okuyup yedekle
      if (readNitromixReg(regPartloadHcKw, val, 1) && val[0] >= 10 && val[0] <= 38) origPartloadKw = val[0];
      if (readNitromixReg(regWpPostrun, val, 1) && val[0] >= 1 && val[0] <= 60)     origPostrunMin = val[0];
      if (readNitromixReg(regHcPumpMode, val, 1) && val[0] <= 2)                    origPumpMode   = val[0];

      uint8_t ecoKw = 9;          // d.00 = 9 kW (Düşük alev tam yoğuşma gücü)
      uint8_t ecoPostrunMin = 2;  // d.01 = 2 dk (Güvenli eşanjör soğutma sonrası pompayı durdur)
      uint8_t ecoBlockMin = 2;    // d.02 = 2 dk (Sıcak su sonrası peteklere en hızlı geçiş!)
      uint8_t ecoPumpMode = 0;    // d.18 = 0 (Aralıklı / Eko pompa modu -> beklemede pompa durur!)
      writeNitromixParam(regPartloadHcKw, &ecoKw, 1);
      writeNitromixParam(regWpPostrun, &ecoPostrunMin, 1);
      writeNitromixParam(regBlockTimeMax, &ecoBlockMin, 1);
      writeNitromixParam(regHcPumpMode, &ecoPumpMode, 1);
      if (readNitromixReg(regPartloadHcKw, val, 1)) boilerPartloadKw = val[0];
      else boilerPartloadKw = ecoKw;
    }
    ecoPumpRest = false;
    ecoCycleStartMs = millis();
    prevEcoFlame = flameOn;
  } else {
    targetFlowSet = constrain(savedFlowBeforeEco, 35.0f, 72.0f);
    // Sıcak su (DHW) ayarı Eco aç/kapa sırasında kesinlikle değiştirilmez!

    if (boilerProfile > 0) {
      uint8_t normKw = (origPartloadKw >= 12 && origPartloadKw <= 38) ? origPartloadKw : 20;
      uint8_t normPostrunMin = (origPostrunMin >= 2 && origPostrunMin <= 60) ? origPostrunMin : 5;
      uint8_t normBlockMin = 2; // d.02 = 2 dk Minimum (Sıcak sudan peteklere en hızlı geçiş!)
      uint8_t normPumpMode = (origPumpMode <= 2) ? origPumpMode : 1;
      writeNitromixParam(regPartloadHcKw, &normKw, 1);
      writeNitromixParam(regWpPostrun, &normPostrunMin, 1);
      writeNitromixParam(regBlockTimeMax, &normBlockMin, 1);
      writeNitromixParam(regHcPumpMode, &normPumpMode, 1);
      if (readNitromixReg(regPartloadHcKw, val, 1)) boilerPartloadKw = val[0];
      else boilerPartloadKw = normKw;
    }
    ecoPumpRest = false;
    ecoCycleStartMs = millis();
  }
  prefs.putBool("eco", enableEco);
  prefs.putFloat("sFlow", savedFlowBeforeEco);
  prefs.putFloat("sDhw", savedDhwBeforeEco);
  prefs.putUChar("oKw", origPartloadKw);
  prefs.putUChar("oPrun", origPostrunMin);
  prefs.putUChar("oPmod", origPumpMode);
}

void applyBoostModeHardware(bool enableBoost) {
  if (enableBoost) {
    if (!boostMode) {
      savedModeBeforeBoost = boilerMode;
      savedFlowBeforeBoost = targetFlowSet;
      savedEcoBeforeBoost  = ecoMode;
    }
    boostMode = true;
    boostStartMs = millis();
    manualMode = false;
    prefs.putBool("manual", false);
    if (ecoMode) {
      ecoMode = false;
      prefs.putBool("eco", false);
    }
    ecoPumpRest = false;
    boilerMode = 2;
    lastActiveMode = 2;
    if (targetFlowSet < 60.0f) targetFlowSet = 60.0f;

    if (boilerProfile > 0) {
      uint8_t fullKw = (origPartloadKw >= 16 && origPartloadKw <= 38) ? origPartloadKw : 20;
      uint8_t fastBlock = 2;  // d.02 = 2 dk (En hızlı yeniden ateşleme / peteğe geçiş)
      uint8_t fastPump  = 1;  // d.18 = 1 (Sürekli hızlı sirkülasyon)
      uint8_t fastPrun  = 5;  // d.01 = 5 dk
      writeNitromixParam(regPartloadHcKw, &fullKw, 1);
      writeNitromixParam(regBlockTimeMax, &fastBlock, 1);
      writeNitromixParam(regHcPumpMode, &fastPump, 1);
      writeNitromixParam(regWpPostrun, &fastPrun, 1);
      boilerPartloadKw = fullKw;
    }
    sendMigoSetpoints();
    lastTransactionLog = "HIZLI ISITMA (TURBO): 60°C Tam Güç (45 dk) [OK]";
  } else {
    if (boostMode) {
      boostMode = false;
      boilerMode = savedModeBeforeBoost;
      targetFlowSet = savedFlowBeforeBoost;
      if (savedEcoBeforeBoost) {
        ecoMode = true;
        applyEcoModeHardware(true);
      } else if (boilerProfile > 0) {
        uint8_t normKw = (origPartloadKw >= 12 && origPartloadKw <= 38) ? origPartloadKw : 20;
        uint8_t normBlock = 2;  // d.02 = 2 dk Minimum
        uint8_t normPump  = (origPumpMode <= 2) ? origPumpMode : 1;
        uint8_t normPrun  = (origPostrunMin >= 2 && origPostrunMin <= 60) ? origPostrunMin : 5;
        writeNitromixParam(regPartloadHcKw, &normKw, 1);
        writeNitromixParam(regBlockTimeMax, &normBlock, 1);
        writeNitromixParam(regHcPumpMode, &normPump, 1);
        writeNitromixParam(regWpPostrun, &normPrun, 1);
        boilerPartloadKw = normKw;
      }
      sendMigoSetpoints();
      lastTransactionLog = "HIZLI ISITMA BİTTİ: Normal ayara dönüldü [OK]";
    }
  }
  pendingCloudPush = true;
}

void evaluateBoostTimer() {
  if (boostMode && (millis() - boostStartMs >= BOOST_DURATION_MS)) {
    applyBoostModeHardware(false);
  }
}

void evaluateEcoPumpRest() {
  // Sadece Kış + Tasarruf Modunda (manuel, oda termostatı ve donma koruması kapalıyken) çalışır
  if (!ecoMode || boilerMode != 2 || manualMode || smartHeating || frostActive) {
    if (ecoPumpRest) {
      ecoPumpRest = false;
      pendingEbusSync = true;
      pendingCloudPush = true;
    }
    ecoCycleStartMs = millis();
    prevEcoFlame = flameOn;
    return;
  }

  unsigned long now = millis();
  if (ecoCycleStartMs == 0) ecoCycleStartMs = now;
  static bool wasChBurn = false;
  if (boilerStateCode == 14 || boilerStateCode == 17) {
    // Sıcak su kullanıldıysa petekleri asla dinlenmeye sokma -> musluk kapanınca hemen peteğe dön!
    wasChBurn = false;
    ecoCycleStartMs = now;
    if (ecoPumpRest) {
      ecoPumpRest = false;
      pendingEbusSync = true;
      pendingCloudPush = true;
    }
    prevEcoFlame = flameOn;
    return;
  }
  if (flameOn && boilerStateCode == 4) wasChBurn = true;

  if (!ecoPumpRest) {
    // Sadece PETEK (S.04) ısıtması hedefe ulaşıp söndüğünde VEYA 20 dk petek döngüsü dolduğunda dinlendir
    bool burnerFinished = (prevEcoFlame && !flameOn && wasChBurn);
    bool activeTimedOut = (now - ecoCycleStartMs >= 1200000UL);
    if (burnerFinished || activeTimedOut) {
      wasChBurn = false;
      ecoPumpRest = true;
      ecoCycleStartMs = now;
      pendingEbusSync = true;
      pendingCloudPush = true;
      lastTransactionLog = "TASARRUF: Pompa dinlendirme basladi (15 dk)";
    }
  } else {
    // Dinlenme fazı (15 dk): Isıtma talebi kesilir -> kombi d.01=2dk soğutup pompayı tamamen durdurur!
    unsigned long restElapsed = now - ecoCycleStartMs;
    bool pipeTooCold = (restElapsed >= 180000UL && flowTemp > 0.5f && flowTemp <= 28.0f);
    if (restElapsed >= 900000UL || pipeTooCold) {
      ecoPumpRest = false;
      ecoCycleStartMs = now;
      pendingEbusSync = true;
      pendingCloudPush = true;
      lastTransactionLog = pipeTooCold
        ? "TASARRUF: Tesisat <=28C -> Isitma yeniden basladi"
        : "TASARRUF: 15 dk dinlenme bitti -> Isitma basladi";
    }
  }
  prevEcoFlame = flameOn;
}

String runBoilerCompatWizardJson() {
  // 1) eBUS 0xAA Sinyal & Polarite Otomatik Tespiti (Tamamen İnternetsiz!)
  bool busOk = (syncCount > 0);
  if (!busOk) {
    for (int attempt = 0; attempt < 2 && !busOk; attempt++) {
      if (attempt == 1) setUartInversion(!rxInverted, txInverted);
      unsigned long t0 = millis();
      while (millis() - t0 < 900) {
        if (ebusSerial.available()) {
          if (ebusSerial.read() == 0xAA) {
            syncCount++;
            autoLocked = true;
            busOk = true;
            break;
          }
        }
        delay(2);
      }
    }
    if (!busOk) setUartInversion(false, false);
  }

  String polStr = String("RX:") + (rxInverted ? "TERS" : "NORMAL") + " TX:" + (txInverted ? "TERS" : "NORMAL");
  if (!busOk) {
    String j = "{";
    j += "\"level\":\"red\",";
    j += "\"title\":\"🔴 UYUMSUZ / eBUS SİNYALİ YOK\",";
    j += "\"summary\":\"Kombi hattından 0xAA eBUS sinyali alınamadı. BUS (+/-) kablolarını kontrol edin; bu kombi sadece On/Off (24V RT) tip olabilir.\",";
    j += "\"busOk\":false,\"idOk\":false,\"stOk\":false,\"ctrlOk\":false,\"prof\":0,";
    j += "\"pol\":\"" + polStr + "\",\"mfg\":\"--\",\"model\":\"--\",\"sw\":\"--\",\"hw\":\"--\",\"profName\":\"Bulunamadı\",\"vals\":\"--\"";
    j += "}";
    return j;
  }

  // 2) Kombi Kimlik Sorgusu (07 04)
  bool idOk = false;
  String mfgName = "Bilinmeyen";
  String modelId = "--";
  String swStr = "--";
  String hwStr = "--";
  uint8_t idCmd[] = {MIGO_MASTER_ADDR, BOILER_SLAVE_ADDR, 0x07, 0x04, 0x00};
  uint8_t rx[20];
  int got = -1;
  for (int t = 0; t < 2 && got < 10; t++) {
    got = migoTransfer(idCmd, sizeof(idCmd), rx, sizeof(rx));
    if (got < 10) delay(60);
  }
  if (got >= 10) {
    idOk = true;
    if (rx[0] == 0xB5)      mfgName = "DemirDöküm / Vaillant / Protherm";
    else if (rx[0] == 0x15) mfgName = "Wolf";
    else if (rx[0] == 0x06) mfgName = "Dungs";
    else { char b[8]; snprintf(b, sizeof(b), "0x%02X", rx[0]); mfgName = String("Üretici ") + b; }

    modelId = "";
    for (int i = 1; i <= 5; i++) {
      if (rx[i] >= 32 && rx[i] <= 126) modelId += (char)rx[i];
    }
    modelId.trim();
    if (modelId.length() == 0) modelId = "eBUS";

    char swb[8], hwb[8];
    snprintf(swb, sizeof(swb), "%02X%02X", rx[6], rx[7]);
    snprintf(hwb, sizeof(hwb), "%02X%02X", rx[8], rx[9]);
    swStr = swb;
    hwStr = hwb;
  }

  // 3) Canlı Sıcaklık & Pompa Okuma (B5 11 01)
  bool stOk = pollBoilerStatus01();
  if (!stOk) { delay(50); stOk = pollBoilerStatus01(); }

  // 4) Basınç okuma
  uint8_t pVal[4];
  if (readNitromixParam(0x02, 0x00, pVal, 2)) {
    float p = ((uint16_t)((pVal[1] << 8) | pVal[0])) / 1000.0f;
    if (p >= 0.0f && p < 10.0f) waterPressure = p;
  }

  // 5) Sıcaklık Kontrol Komutu Testi (B5 10)
  bool ctrlOk = false;
  if (manualMode) {
    ctrlOk = (idOk && stOk);
  } else {
    ctrlOk = sendMigoSetpoints();
  }

  // 6) Otomatik Anakart Servis Haritası Algılama (Profil 1 vs Profil 2)
  uint8_t detectedProf = 0;
  String profName = "Standart eBUS (Sadece Temel Kontrol)";
  uint8_t v00[2] = {0}, v01[2] = {0}, v02[2] = {0}, v18[2] = {0};

  // Profil 1 Testi: Yeni Nesil BAI00 (HW=3302 — Nitromix / Atromix / Ademix / Vintomix)
  bool p1_00 = readNitromixReg(0x006C, v00, 1) && v00[0] >= 5 && v00[0] <= 45;
  bool p1_01 = readNitromixReg(0x0064, v01, 1) && v01[0] >= 1 && v01[0] <= 60;
  bool p1_02 = readNitromixReg(0x0021, v02, 1) && v02[0] >= 2 && v02[0] <= 60;
  bool p1_18 = readNitromixReg(0x00B7, v18, 1) && v18[0] <= 3;

  if (p1_00 && p1_01 && p1_02 && p1_18) {
    detectedProf = 1;
    profName = "Profil 1: Yeni Nesil BAI00 (Nitromix / Atromix / Ademix / Vintomix)";
  } else {
    // Profil 2 Testi: Klasik BAI00 (bai.308523 — Eski Nitron Condense / Vaillant Pro-Plus)
    bool p2_00 = readNitromixReg(0x0407, v00, 1) && v00[0] >= 5 && v00[0] <= 45;
    bool p2_01 = readNitromixReg(0x03F7, v01, 1) && v01[0] >= 1 && v01[0] <= 60;
    bool p2_02 = readNitromixReg(0x0409, v02, 1) && v02[0] >= 2 && v02[0] <= 60;
    bool p2_18 = readNitromixReg(0x0449, v18, 1) && v18[0] <= 3;
    if (p2_00 && p2_01 && p2_02 && p2_18) {
      detectedProf = 2;
      profName = "Profil 2: Klasik BAI00 (Nitron Condense / Vaillant Pro-Plus)";
    }
  }

  // Tespit edilen profili uygula ve kalıcı hafızaya kaydet!
  applyBoilerProfile(detectedProf);
  prefs.putUChar("bProf", detectedProf);

  String valsStr = "--";
  if (detectedProf > 0) {
    boilerPartloadKw = v00[0];
    if (!ecoMode && v00[0] >= 10 && v00[0] <= 38) {
      origPartloadKw = v00[0];
      origPostrunMin = v01[0];
      origPumpMode   = v18[0];
      prefs.putUChar("oKw", origPartloadKw);
      prefs.putUChar("oPrun", origPostrunMin);
      prefs.putUChar("oPmod", origPumpMode);
    }
    valsStr = "d.00=" + String(v00[0]) + "kW | d.01=" + String(v01[0]) + "dk | d.02=" + String(v02[0]) +
              "dk | d.18=" + String(v18[0]) + " | Basınç=" + String(waterPressure, 2) + " bar";
  } else {
    valsStr = "Gidiş=" + String(flowTemp, 1) + "°C | Basınç=" + String(waterPressure, 2) + " bar";
  }

  String level, title, summary;
  if (ctrlOk && stOk && detectedProf > 0) {
    level = "green";
    title = "🟢 TAM UYUMLU — BU KART BU KOMBİDE ÇALIŞIR";
    summary = "Kombi ve anakart haritası otomatik algılanıp kaydedildi. Sıcaklık kontrolü, Tasarruf Modu, Pompa Dinlendirme ve Gaz Sayacı tam uyumlu çalışır!";
  } else if (stOk || ctrlOk) {
    level = "yellow";
    title = "🟡 KISMİ UYUMLU — TEMEL KONTROL ÇALIŞIR";
    summary = "Aç/Kapa ve sıcaklık ayarı çalışıyor. Bu anakartta servis kayıt haritası farklı olduğu için donanımsal Eco yazımı güvenlik için kapatıldı.";
  } else {
    level = "red";
    title = "🔴 UYUMSUZ — KOMBİ YANIT VERMİYOR";
    summary = "eBUS hattında sinyal var ancak kombi (0x08) komutlara cevap vermiyor. TX polaritesini veya kombinin eBUS uyumluluğunu kontrol edin.";
  }

  lastTransactionLog = "ASİSTAN: " + modelId + " HW=" + hwStr + " (Profil " + String(detectedProf) + ")";

  String j = "{";
  j += "\"level\":\"" + level + "\",";
  j += "\"title\":\"" + title + "\",";
  j += "\"summary\":\"" + summary + "\",";
  j += "\"busOk\":true,";
  j += "\"idOk\":" + String(idOk ? "true" : "false") + ",";
  j += "\"stOk\":" + String(stOk ? "true" : "false") + ",";
  j += "\"ctrlOk\":" + String(ctrlOk ? "true" : "false") + ",";
  j += "\"prof\":" + String(detectedProf) + ",";
  j += "\"pol\":\"" + polStr + "\",";
  j += "\"mfg\":\"" + mfgName + "\",";
  j += "\"model\":\"" + modelId + "\",";
  j += "\"sw\":\"" + swStr + "\",";
  j += "\"hw\":\"" + hwStr + "\",";
  j += "\"profName\":\"" + profName + "\",";
  j += "\"vals\":\"" + valsStr + "\"";
  j += "}";
  return j;
}

void sendEbusReleaseAndSilence() {
  // Tek seferlik "harici talep yok (0xFF/0xFF)" gonder ve sonra eBUS TX'i tamamen sustur!
  uint8_t relCmd[] = {
    MIGO_MASTER_ADDR, BOILER_SLAVE_ADDR,
    0xB5, 0x10, 0x09,
    0x00, 0x00, 0xFF, 0xFF, 0x00, 0xFF, 0x00, 0xFF, 0x00
  };
  uint8_t rxBuf[8];
  migoTransfer(relCmd, sizeof(relCmd), rxBuf, sizeof(rxBuf));
  lastTransactionLog = "MANUEL MOD: eBUS serbest birakildi (Panel aktif)";
}

void evaluateAutoSafetyGuard() {
  failsafeActive = false; // Eski 30 dk kopma ve dis hava korumalari iptal edildi
  if (!autoGuardEn || manualMode) {
    if (frostActive || frostRoomHold || frostPipeHold) {
      frostActive = false;
      frostRoomHold = false;
      frostPipeHold = false;
      pendingEbusSync = true;
      pendingCloudPush = true;
    }
    return;
  }

  // KOMBİ DONMA KORUMASI (Oda < 5°C VEYA Tesisat Suyu <= 8°C):
  // 1) Oda termostatı açık olmasa bile oda sıcaklığı < 5.0°C ise 10.0°C olana kadar 37°C yakar, 10.0°C'de kapatır.
  // 2) Tesisat suyu (flowTemp) <= 8.0°C (geçerli okuma > 0.5°C) ise tesisat suyu 20.0°C'ye ısınana kadar 37°C yakar ve kapatır.
  bool roomOnline = (lastRoomRxMs > 0 && (millis() - lastRoomRxMs < 600000UL));
  if (roomOnline) {
    if (roomTemp < 5.0f) frostRoomHold = true;
    else if (roomTemp >= 10.0f) frostRoomHold = false;
  } else {
    frostRoomHold = false;
  }

  if (flowTemp > 0.5f && flowTemp <= 8.0f) {
    frostPipeHold = true;
  } else if (flowTemp >= 20.0f || flowTemp <= 0.5f) {
    frostPipeHold = false;
  }

  bool shouldFrost = (frostRoomHold || frostPipeHold);

  if (!frostActive) {
    if (shouldFrost) {
      savedModeBeforeGuard = boilerMode;
      savedFlowBeforeGuard = targetFlowSet;
      frostActive = true;
      boilerMode = 2;
      targetFlowSet = 37.0f;
      pendingEbusSync = true;
      pendingCloudPush = true;
      lastTransactionLog = frostRoomHold
        ? "KOMBİ DONMA KORUMASI: Oda <5°C -> 10°C'ye kadar 37°C aktif!"
        : "KOMBİ DONMA KORUMASI: Tesisat <=8°C -> 37°C ısıtma aktif!";
    }
  } else {
    if (!shouldFrost) {
      frostActive = false;
      boilerMode = 0; // Hedefe ulaşıldığında kombiyi kapat
      targetFlowSet = savedFlowBeforeGuard;
      prefs.putInt("bMode", boilerMode);
      pendingEbusSync = true;
      pendingCloudPush = true;
      lastTransactionLog = "KOMBİ DONMA KORUMASI: Güvenli sıcaklığa ulaşıldı -> Kombi kapatıldı [OK]";
    } else {
      // Koruma devam ederken 37°C yakmaya devam et
      if (boilerMode != 2 || fabsf(targetFlowSet - 37.0f) > 0.1f) {
        boilerMode = 2;
        targetFlowSet = 37.0f;
        pendingEbusSync = true;
        pendingCloudPush = true;
      }
    }
  }
}

bool sendMigoSetpoints() {
  if (manualMode) {
    lastTransactionLog = "MANUEL MOD: eBUS TX kapali (Kombi paneli aktif)";
    return true;
  }
  if (ecoMode && !frostActive) {
    if (targetFlowSet > 50.0f) targetFlowSet = 50.0f;
  }

  float effectiveFlow = constrain(targetFlowSet, 30.0f, 72.0f);
  float effectiveDhw  = constrain(targetDhwSet, 35.0f, 60.0f);
  bool heatReq = (boilerMode == 2);

  bool roomOnline = (lastRoomRxMs > 0 && (millis() - lastRoomRxMs < 600000UL));
  if (frostActive) {
    // Kombi Donma Koruması aktifken oda 10°C olana kadar 37°C yak!
    thermostatCutout = false;
    heatReq = true;
    effectiveFlow = 37.0f;
  } else if (smartHeating && boilerMode == 2 && roomOnline) {
    // Gerçek eBUS Modülasyonlu Oda Termostatı (Histerezis: ±0.3°C, 10 dk Watchdog korumalı)
    float diff = targetRoomSet - roomTemp;
    if (roomTemp >= targetRoomSet + 0.3f) {
      thermostatCutout = true;
    } else if (roomTemp <= targetRoomSet - 0.3f) {
      thermostatCutout = false;
    }

    if (thermostatCutout) {
      heatReq = false;
      effectiveFlow = 0.0f;
    } else {
      heatReq = true;
      float maxLimit = ecoMode ? 50.0f : 72.0f;
      // Oda termostadı aktifken en az 45°C eşik ile çalıştır
      if (targetFlowSet < 45.0f) {
        targetFlowSet = 45.0f;
        prefs.putFloat("tFlow", targetFlowSet);
      }
      effectiveFlow = constrain(targetFlowSet, 45.0f, maxLimit);
    }
  } else {
    thermostatCutout = false;
    if (ecoMode && ecoPumpRest && boilerMode == 2 && !frostActive) {
      heatReq = false;
      effectiveFlow = 0.0f;
    }
  }

  uint8_t flowByte = heatReq ? (uint8_t)roundf(effectiveFlow * 2.0f) : 0x00;
  uint8_t dhwByte  = (boilerMode == 0) ? 0x00 : (uint8_t)roundf(effectiveDhw * 2.0f);

  uint8_t disableFlags = 0x00;
  if (!heatReq) disableFlags |= 0x01;
  if (boilerMode == 0) {
    disableFlags |= 0x02;
    disableFlags |= 0x04;
    flameOn = false;
    modulationPct = 0;
  }
  // boilerMode > 0 iken bit 0x04 (disablehwcload) AÇIK bırakılır -> sıcak su tam güçle ve hızlı ısınır!

  uint8_t cmd[] = {
    MIGO_MASTER_ADDR, BOILER_SLAVE_ADDR,
    0xB5, 0x10, 0x09,
    0x00, 0x00,
    flowByte, dhwByte,
    0xFF, 0xFF,
    disableFlags,
    0xFF, 0x00
  };

  uint8_t rxBuf[8];
  int result = migoTransfer(cmd, sizeof(cmd), rxBuf, sizeof(rxBuf));

  // Sadece kullanıcı sıcak su ayarını değiştirdiğinde yazılabilir DHW kaydını (0x03F1) güncelle!
  static float lastWrittenDhw = -1.0f;
  if (fabsf(effectiveDhw - lastWrittenDhw) > 0.1f) {
    int16_t dhwD2C = (int16_t)roundf(effectiveDhw * 16.0f);
    uint8_t dhwD2CBytes[2] = { (uint8_t)(dhwD2C & 0xFF), (uint8_t)((dhwD2C >> 8) & 0xFF) };
    writeNitromixParam(REG_HWC_SET_POTMETER, dhwD2CBytes, 2);
    lastWrittenDhw = effectiveDhw;
  }

  if (result >= 0) {
    lastTransactionLog = (ecoMode && ecoPumpRest)
      ? "[ECO] POMPA DİNLENDİRME (Sıcak Su Hazır) [OK]"
      : (String(ecoMode ? "[ECO] " : "") + "SET -> Kalorifer: " + String(effectiveFlow, 0) + "°C | Su: " + String(effectiveDhw, 0) + "°C [OK]");
    return true;
  } else {
    lastTransactionLog = "AYAR GÖNDERİLDİ (Kombiden Yanıt Bekleniyor)";
    return false;
  }
}

bool sendBoilerReset() {
  uint8_t rstCmd[] = {
    MIGO_MASTER_ADDR, BOILER_SLAVE_ADDR,
    0xB5, 0x10, 0x09,
    0x00, 0x00, 0x00, 0x00, 0xFF, 0xFF, 0x04, 0xFF, 0x01
  };
  uint8_t rxBuf[8];
  int res = -1;
  for (int i = 0; i < 3; i++) {
    res = migoTransfer(rstCmd, sizeof(rstCmd), rxBuf, sizeof(rxBuf));
    if (res >= 0) break;
    delay(60);
  }
  errorCode = 0;
  lastTransactionLog = (res >= 0) ? "KOMBİ RESET KOMUTU GÖNDERİLDİ [OK]" : "KOMBİ RESET KOMUTU İLETİLDİ (eBUS Yanıtsız)";
  pendingCloudPush = true;
  return true;
}

// ADIM BAŞINA KESİNLİKLE SADECE 1 eBUS İŞLEMİ! (Sıfır hat tıkanması, <50ms web yanıtı!)
void pollFlameSingle() {
  uint8_t val[4];
  bool prevFlame = flameOn;
  if (boilerMode == 0) {
    flameOn = false;
    modulationPct = 0;
  } else if (readNitromixParam(0x05, 0x00, val, 1)) {
    if (val[0] == 0x0F || val[0] == 0x01) {
      flameOn = true;
      if (modulationPct == 0) modulationPct = 18;
    } else if (val[0] == 0xF0 || val[0] == 0x00) {
      flameOn = false;
      modulationPct = 0;
    }
  }
  if (flameOn != prevFlame) pendingCloudPush = true;
}

void runMigoCycle() {
  if (manualMode) {
    lastTransactionLog = "MANUEL MOD: eBUS TX kapali (Kombi paneli aktif)";
    return;
  }
  if (!bootAnnounced) {
    if (!manualMode) sendMigoBootAnnounce();
    else bootAnnounced = true;
    return;
  }
  uint8_t val[8];
  static uint8_t slowIdx = 0;
  static bool useFanFallback = false;

  switch (pollStep) {
    case 0:
      // 1 paket: Gidiş + Dönüş + Sıcak Su + Pompa
      pollBoilerStatus01();
      break;
    case 1:
      // 1 paket: Gerçek Donanımsal Alev Sensörü (0x0005)
      pollFlameSingle();
      break;
    case 2:
      // 1 paket: Alev yanıyorsa Modülasyon/Fan %, yanmıyorsa Su Basıncı
      if (flameOn) {
        int prevMod = modulationPct;
        if (!useFanFallback) {
          if (readNitromixParam(0x2E, 0x00, val, 2)) {
            int16_t rawMod = (int16_t)((val[1] << 8) | val[0]);
            if (rawMod > 0) {
              modulationPct = constrain((int)(rawMod / 10), 1, 100);
            } else {
              useFanFallback = true; // Bir sonraki turda fan devrini (0x83) oku
            }
          }
        } else {
          useFanFallback = false;
          if (readNitromixParam(0x83, 0x00, val, 2)) {
            uint16_t rpm = (uint16_t)((val[1] << 8) | val[0]);
            if (rpm >= 1000 && rpm <= 7500) {
              modulationPct = constrain((int)((rpm - 1100) * 85 / 4400) + 15, 15, 100);
            }
          }
        }
        if (abs(modulationPct - prevMod) >= 4) pendingCloudPush = true;
      } else {
        useFanFallback = false;
        if (readNitromixParam(0x02, 0x00, val, 2)) {
          float p = ((uint16_t)((val[1] << 8) | val[0])) / 1000.0f;
          if (p >= 0.0f && p < 10.0f) waterPressure = p;
        }
      }
      break;
    case 3:
      // 1 paket: Hedef sıcaklık ve mod (B5 10)
      sendMigoSetpoints();
      break;
    case 4:
      // 1 paket: Canlı Durum Kodu (S.04 Petek, S.10/S.13/S.14 Sıcak Su Akışı -> 3 sn'de bir hızlı takip!)
      if (readNitromixParam(0xAB, 0x00, val, 1)) {
        boilerStateCode = val[0];
        bool newDhwAct = (boilerStateCode == 10 || boilerStateCode == 11 || boilerStateCode == 13 || boilerStateCode == 14);
        if (newDhwAct != dhwActive) {
          dhwActive = newDhwAct;
          pendingCloudPush = true;
        }
        updateVirtualDhwTemp();
      }
      break;
    case 5:
      // 1 paket: Yavaş değişen kayıtları sırayla (her turda SADECE 1 adet!) oku
      switch (slowIdx % 4) {
        case 0:
          // Gerçek fiziksel DHW NTC sensörü (0x0016, 3 byte: val[2]==0x00 ise sensör bağlı!)
          // Not: Nitromix P24'te ayrı DHW NTC olmadığı için val[2]=0xAA döner -> sahte hedef (0x0001) okunmaz!
          if (readNitromixParam(0x16, 0x00, val, 3) && val[2] == 0x00) {
            float ht = ((int16_t)((val[1] << 8) | val[0])) / 16.0f;
            if (ht > 5.0f && ht < 95.0f) { hasRealDhwSensor = true; dhwTemp = ht; }
          }
          break;
        case 1:
          if (readNitromixParam(0x39, 0x00, val, 2)) {
            float fd = ((int16_t)((val[1] << 8) | val[0])) / 16.0f;
            if (fd >= 0.0f && fd <= 85.0f) boilerFlowDesired = fd;
          }
          break;
        case 2:
          if (readNitromixParam(0x02, 0x00, val, 2)) {
            float p = ((uint16_t)((val[1] << 8) | val[0])) / 1000.0f;
            if (p >= 0.0f && p < 10.0f) waterPressure = p;
          }
          break;
        case 3:
          if (boilerProfile > 0 && readNitromixReg(regPartloadHcKw, val, 1)) {
            if (val[0] >= 5 && val[0] <= 40) boilerPartloadKw = val[0];
          }
          break;
      }
      slowIdx++;
      break;
  }
  pollStep = (pollStep + 1) % 6;
}

// ====== ULTRA HIZLI MODERN "KOMBİ OTOMASYON" WEB ARAYÜZÜ ======
const char PAGE_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="tr">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no,viewport-fit=cover">
<meta name="apple-mobile-web-app-capable" content="yes">
<meta name="apple-mobile-web-app-status-bar-style" content="black-translucent">
<title>Torun Otomasyon</title>
<style>
  :root {
    --bg: #050a14; --bg2: #0a1222;
    --card: linear-gradient(160deg, rgba(19,31,56,0.92), rgba(9,16,31,0.95));
    --border: rgba(59,130,246,0.22);
    --border-hi: rgba(56,189,248,0.45);
    --blue: #3b82f6; --cyan: #38bdf8; --orange: #f97316;
    --green: #22c55e; --red: #ef4444; --txt: #f8fafc; --sub: #8fa3bf;
  }
  * { box-sizing: border-box; margin: 0; padding: 0; -webkit-tap-highlight-color: transparent; -webkit-user-select: none; user-select: none; -webkit-touch-callout: none; touch-action: manipulation; }
  input[type=text], input[type=password] { -webkit-user-select: text; user-select: text; -webkit-touch-callout: default; }
  html, body { width: 100%; max-width: 100%; overflow-x: hidden; background: var(--bg); touch-action: manipulation; }
  body {
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;
    background: radial-gradient(circle at 50% 0%, #0f1e3d 0%, var(--bg) 65%);
    color: var(--txt); min-height: 100%;
    padding: calc(env(safe-area-inset-top, 0px) + 4px) 10px calc(env(safe-area-inset-bottom, 0px) + 44px) 10px;
    max-width: 430px; margin: 0 auto;
    display: flex; flex-direction: column; justify-content: flex-start;
  }
  /* TOP BAR */
  .topbar {
    display: flex; align-items: center; justify-content: space-between;
    padding: 6px 2px 8px 2px; border-bottom: 1px solid rgba(56,189,248,0.18);
    margin-bottom: 8px; flex-shrink: 0;
  }
  .menu-btn { background: none; border: none; color: #e2e8f0; cursor: pointer; padding: 4px; display: flex; align-items: center; }
  .brand { display: flex; align-items: center; gap: 6px; font-size: 1.12rem; font-weight: 800; letter-spacing: 0.2px; white-space: nowrap; }
  .brand span { color: #3b82f6; }
  .top-icons { display: flex; align-items: center; gap: 8px; }
  .ic-ok { color: #22c55e; filter: drop-shadow(0 0 6px rgba(34,197,94,0.55)); }
  .ic-off { color: #475569; }

  /* HERO STATUS CARD */
  .hero-card {
    display: grid; grid-template-columns: 86px minmax(0, 1fr); gap: 9px;
    background: var(--card); border: 1px solid var(--border);
    border-radius: 15px; padding: 9px; margin-bottom: 8px;
    box-shadow: 0 8px 22px rgba(0,0,0,0.45); flex-shrink: 0;
  }
  .boiler-box {
    background: radial-gradient(circle at 50% 35%, #1d355e, #091326 85%);
    border: 1px solid rgba(56,189,248,0.45); border-radius: 12px;
    display: flex; align-items: center; justify-content: center; padding: 5px;
    box-shadow: inset 0 0 14px rgba(56,189,248,0.2), 0 0 12px rgba(56,189,248,0.2);
  }
  .boiler-svg { width: 64px; height: 88px; filter: drop-shadow(0 6px 8px rgba(0,0,0,0.65)); }
  .hero-right { display: flex; flex-direction: column; justify-content: space-between; min-width: 0; }
  .hero-status { display: flex; align-items: center; gap: 8px; padding-bottom: 7px; border-bottom: 1px solid rgba(148,163,184,0.14); }
  .st-circle {
    width: 32px; height: 32px; border-radius: 50%; flex-shrink: 0;
    display: flex; align-items: center; justify-content: center;
    background: radial-gradient(circle at 30% 30%, #4ade80, #16a34a);
    box-shadow: 0 0 14px rgba(34,197,94,0.6); color: #052e16;
  }
  .st-circle svg { width: 18px; height: 18px; }
  .st-circle.off { background: radial-gradient(circle at 30% 30%, #94a3b8, #475569); box-shadow: none; color: #0f172a; }
  .st-circle.err { background: radial-gradient(circle at 30% 30%, #f87171, #dc2626); box-shadow: 0 0 14px rgba(239,68,68,0.65); color: #fff; }
  .st-title { font-size: 0.96rem; font-weight: 800; line-height: 1.1; white-space: nowrap; overflow: hidden; text-overflow: ellipsis; }
  .st-sub { font-size: 0.7rem; color: var(--sub); margin-top: 2px; white-space: nowrap; overflow: hidden; text-overflow: ellipsis; }
  .hero-metrics { display: grid; grid-template-columns: repeat(4, minmax(0, 1fr)); padding-top: 7px; text-align: center; }
  .hm-item { position: relative; padding: 0 1px; min-width: 0; }
  .hm-item:not(:last-child)::after { content: ""; position: absolute; right: 0; top: 15%; height: 70%; width: 1px; background: rgba(148,163,184,0.16); }
  .hm-ic { height: 17px; display: flex; align-items: center; justify-content: center; margin-bottom: 2px; }
  .hm-ic svg { width: 15px; height: 15px; }
  .hm-lbl { font-size: 0.6rem; color: var(--sub); }
  .hm-val { font-size: 0.74rem; font-weight: 800; margin-top: 1px; white-space: nowrap; }
  .c-green { color: #4ade80; } .c-muted { color: #64748b; } .c-cyan { color: #38bdf8; }

  /* DUAL CIRCULAR DIALS */
  .dial-grid { display: grid; grid-template-columns: repeat(2, minmax(0, 1fr)); gap: 8px; margin-bottom: 8px; flex-shrink: 0; }
  .dial-card {
    background: var(--card); border: 1px solid var(--border); border-radius: 15px;
    padding: 8px 4px 7px 4px; text-align: center; min-width: 0;
    box-shadow: 0 6px 16px rgba(0,0,0,0.35);
  }
  .dial-head { display: flex; align-items: center; justify-content: center; gap: 4px; font-size: 0.72rem; font-weight: 700; color: #dbeafe; margin-bottom: 3px; white-space: nowrap; }
  .dial-wrap { position: relative; display: flex; align-items: center; justify-content: center; height: 92px; width: 100%; }
  .dial-svg { width: 96px; height: 86px; overflow: visible; }
  .dial-val-box { position: absolute; top: 53%; left: 50%; transform: translate(-50%, -50%); text-align: center; pointer-events: none; }
  .dial-num { font-size: 1.42rem; font-weight: 900; letter-spacing: -0.5px; color: #fff; }
  .dial-unit { font-size: 0.75rem; font-weight: 700; color: #cbd5e1; margin-left: 1px; }
  .dial-live { font-size: 0.6rem; color: #38bdf8; margin-top: 1px; font-weight: 700; white-space: nowrap; }
  .step-btn {
    position: absolute; top: 52%; transform: translateY(-50%);
    width: 28px; height: 28px; border-radius: 50%;
    border: 1px solid rgba(148,163,184,0.38);
    background: radial-gradient(circle at 30% 30%, #1e293b, #0b1325);
    color: #fff; font-size: 1.15rem; font-weight: 700; line-height: 1;
    display: flex; align-items: center; justify-content: center;
    cursor: pointer; z-index: 5; transition: transform 0.1s, border-color 0.15s;
  }
  .step-btn:active { transform: translateY(-50%) scale(0.88); border-color: #38bdf8; background: #1d4ed8; }
  .step-btn.minus { left: 3px; }
  .step-btn.plus  { right: 3px; }
  .dial-range { font-size: 0.66rem; color: var(--sub); margin-top: 1px; }

  /* POWER CARD */
  .power-card {
    display: flex; align-items: center; justify-content: space-between; gap: 8px;
    background: linear-gradient(135deg, rgba(16,38,56,0.92), rgba(9,17,32,0.95));
    border: 1px solid rgba(56,189,248,0.28); border-radius: 15px;
    padding: 9px 12px; margin-bottom: 8px; cursor: pointer; flex-shrink: 0;
    box-shadow: 0 6px 18px rgba(0,0,0,0.4);
  }
  .power-left { display: flex; align-items: center; gap: 10px; min-width: 0; }
  .pwr-ring {
    width: 38px; height: 38px; border-radius: 50%; flex-shrink: 0;
    border: 2px solid #4ade80; display: flex; align-items: center; justify-content: center;
    color: #4ade80; box-shadow: 0 0 14px rgba(74,222,128,0.5), inset 0 0 8px rgba(74,222,128,0.28);
    transition: 0.25s;
  }
  .pwr-ring svg { width: 20px; height: 20px; }
  .pwr-ring.off { border-color: #64748b; color: #64748b; box-shadow: none; }
  .pwr-title { font-size: 0.92rem; font-weight: 800; }
  .pwr-sub { font-size: 0.67rem; color: var(--sub); margin-top: 1px; white-space: nowrap; overflow: hidden; text-overflow: ellipsis; }

  /* SWITCH */
  .sw { position: relative; width: 46px; height: 25px; flex-shrink: 0; }
  .sw input { opacity: 0; width: 0; height: 0; }
  .sw-track {
    position: absolute; inset: 0; border-radius: 25px; background: #334155;
    transition: 0.22s; cursor: pointer; border: 1px solid rgba(255,255,255,0.1);
  }
  .sw-track::before {
    content: ""; position: absolute; width: 19px; height: 19px; left: 2px; top: 2px;
    border-radius: 50%; background: #fff; transition: 0.22s;
    box-shadow: 0 2px 5px rgba(0,0,0,0.45);
  }
  .sw input:checked + .sw-track { background: linear-gradient(90deg, #16a34a, #22c55e); box-shadow: 0 0 10px rgba(34,197,94,0.45); }
  .sw input:checked + .sw-track::before { transform: translateX(21px); }
  .sw-sm { width: 38px; height: 22px; }
  .sw-sm .sw-track::before { width: 16px; height: 16px; }
  .sw-sm input:checked + .sw-track::before { transform: translateX(16px); }

  /* 2x3 MENU GRID */
  .menu-grid { display: grid; grid-template-columns: repeat(2, minmax(0, 1fr)); gap: 8px; margin-bottom: 6px; flex-shrink: 0; }
  .m-card {
    display: flex; align-items: center; justify-content: space-between; gap: 5px;
    background: var(--card); border: 1px solid var(--border); border-radius: 13px;
    padding: 9px 9px; cursor: pointer; transition: 0.15s; min-width: 0;
    box-shadow: 0 5px 14px rgba(0,0,0,0.3);
  }
  .m-card:active { transform: scale(0.97); border-color: var(--border-hi); }
  .m-card.fault-active { border-color: rgba(239,68,68,0.65); background: linear-gradient(150deg, rgba(69,14,22,0.85), rgba(14,18,32,0.95)); }
  .m-card.winter-act { border-color: #38bdf8; background: linear-gradient(150deg, rgba(14,58,110,0.88), rgba(10,19,36,0.95)); box-shadow: 0 0 12px rgba(56,189,248,0.28); }
  .m-card.manual-act { border-color: #f59e0b; background: linear-gradient(150deg, rgba(120,62,12,0.85), rgba(10,19,36,0.95)); box-shadow: 0 0 12px rgba(245,158,11,0.28); }
  .m-card.boost-act { border-color: #ef4444; background: linear-gradient(150deg, rgba(153,27,27,0.88), rgba(10,19,36,0.95)); box-shadow: 0 0 14px rgba(239,68,68,0.35); }
  .m-card.summer-act { border-color: #fb923c; background: linear-gradient(150deg, rgba(110,48,14,0.85), rgba(10,19,36,0.95)); box-shadow: 0 0 12px rgba(249,115,22,0.28); }
  .m-left { display: flex; align-items: center; gap: 7px; min-width: 0; flex: 1; }
  .m-icon { width: 24px; height: 24px; display: flex; align-items: center; justify-content: center; flex-shrink: 0; }
  .m-icon svg { width: 22px; height: 22px; }
  .m-title { font-size: 0.76rem; font-weight: 800; color: #f1f5f9; white-space: nowrap; overflow: hidden; text-overflow: ellipsis; }
  .m-sub { font-size: 0.63rem; color: var(--sub); margin-top: 1px; white-space: nowrap; overflow: hidden; text-overflow: ellipsis; }
  .m-code { font-size: 0.9rem; font-weight: 900; color: #ef4444; line-height: 1.05; }
  .m-code.ok { color: #22c55e; font-size: 0.78rem; }
  .chev { color: #64748b; font-size: 1rem; font-weight: 700; flex-shrink: 0; }
  .dot-live { display: inline-block; width: 6px; height: 6px; border-radius: 50%; background: #22c55e; box-shadow: 0 0 6px #22c55e; margin-right: 4px; }
  .dot-live.off { background: #ef4444; box-shadow: none; }

  /* FOOTER BAR */
  .footer-bar {
    position: fixed; bottom: 0; left: 50%; transform: translateX(-50%);
    width: 100%; max-width: 430px;
    background: rgba(6,12,24,0.96); backdrop-filter: blur(10px);
    border-top: 1px solid rgba(56,189,248,0.18);
    padding: 7px 12px calc(env(safe-area-inset-bottom, 0px) + 6px) 12px;
    display: flex; align-items: center; justify-content: space-between;
    font-size: 0.66rem; color: #94a3b8; z-index: 40;
  }
  .f-online { display: flex; align-items: center; color: #4ade80; font-weight: 700; white-space: nowrap; }

  /* MODAL DRAWERS */
  .modal-bg {
    display: none; position: fixed; top: 0; left: 0; right: 0; bottom: 0;
    background: rgba(2,6,14,0.88); z-index: 100;
    overflow-y: auto; -webkit-overflow-scrolling: touch;
    padding: 18px 10px 36px 10px;
  }
  .modal-bg.open { display: block; }
  .modal-box {
    width: 100%; max-width: 460px; margin: 0 auto; height: auto;
    background: #0c1528; border: 1px solid rgba(56,189,248,0.35);
    border-radius: 18px; padding: 16px 15px 22px 15px;
    box-shadow: 0 12px 40px rgba(0,0,0,0.75);
  }
  @media (min-width: 520px) {
    body {
      max-width: 100%;
      padding: calc(env(safe-area-inset-top, 0px) + 8px) 22px calc(env(safe-area-inset-bottom, 0px) + 46px) 22px;
    }
    .footer-bar { max-width: 100%; padding-left: 22px; padding-right: 22px; }
    .modal-box { max-width: 720px; }
  }
  @media (min-width: 560px) and (orientation: landscape) {
    body {
      min-height: 100vh;
      display: grid;
      grid-template-columns: 1.08fr 1fr;
      grid-template-rows: auto 1fr auto 1.2fr;
      gap: 10px 14px;
      align-items: stretch;
    }
    .topbar { grid-column: 1 / -1; margin-bottom: 0; }
    .hero-card { grid-column: 1; margin-bottom: 0; }
    .dial-grid { grid-column: 2; grid-row: 2 / span 2; margin-bottom: 0; align-self: stretch; }
    .power-card { grid-column: 1; margin-bottom: 0; }
    .menu-grid { grid-column: 1 / -1; grid-template-columns: repeat(3, minmax(0, 1fr)); gap: 10px; align-content: stretch; }
  }
  .modal-hd { display: flex; justify-content: space-between; align-items: center; margin-bottom: 14px; padding-bottom: 10px; border-bottom: 1px solid rgba(148,163,184,0.15); }
  .modal-hd h3 { font-size: 1.02rem; font-weight: 800; color: #f8fafc; }
  .close-btn { background: #1e293b; border: none; color: #cbd5e1; width: 32px; height: 32px; border-radius: 50%; font-size: 1.1rem; cursor: pointer; }
  .row-item { display: flex; justify-content: space-between; align-items: center; padding: 11px 0; border-bottom: 1px solid rgba(148,163,184,0.1); font-size: 0.86rem; }
  .btn { padding: 10px 14px; border-radius: 10px; border: none; font-weight: 800; cursor: pointer; color: #fff; background: #2563eb; font-size: 0.84rem; }
  .btn-ok { background: #16a34a; } .btn-red { background: #dc2626; } .btn-warn { background: #d97706; }
  .mode-pills { display: grid; grid-template-columns: 1fr 1fr 1fr; gap: 8px; margin-bottom: 12px; }
  .mpill { padding: 10px 4px; border-radius: 10px; border: 1px solid #334155; background: #0f172a; color: #cbd5e1; font-weight: 800; font-size: 0.8rem; cursor: pointer; text-align: center; }
  .mpill.act { background: #2563eb; border-color: #60a5fa; color: #fff; }
  input[type=text], input[type=password], input[type=file] {
    width: 100%; padding: 10px; border-radius: 10px; border: 1px solid #334155;
    background: #050a14; color: #fff; margin: 6px 0 12px 0; font-size: 0.88rem;
  }
  code { display: block; background: #040811; color: #4ade80; padding: 9px; border-radius: 8px; font-family: monospace; font-size: 0.74rem; word-break: break-all; margin-top: 6px; }
  .wifi-item { display: flex; justify-content: space-between; padding: 9px 11px; background: #0f172a; border: 1px solid #1e293b; border-radius: 8px; margin-bottom: 6px; cursor: pointer; font-size: 0.84rem; }

  /* iPHONE TAKVIM STILI DOGALGAZ KARTI & MODAL */
  .cal-entry {
    display: flex; align-items: center; justify-content: space-between; gap: 10px;
    background: linear-gradient(145deg, rgba(24,38,68,0.95), rgba(11,19,36,0.96));
    border: 1px solid rgba(251,191,36,0.38); border-radius: 14px;
    padding: 10px 12px; margin: 10px 0 12px 0; cursor: pointer;
    box-shadow: 0 6px 16px rgba(0,0,0,0.35); transition: transform 0.12s;
  }
  .cal-entry:active { transform: scale(0.98); }
  .cost-card {
    background: linear-gradient(145deg, rgba(16,42,46,0.92), rgba(9,17,32,0.96));
    border: 1px solid rgba(34,197,94,0.38); border-radius: 14px;
    padding: 11px 12px; margin-bottom: 10px; box-shadow: 0 6px 16px rgba(0,0,0,0.35);
  }
  .cost-grid { display: grid; grid-template-columns: repeat(3, 1fr); gap: 6px; margin-bottom: 10px; }
  .cost-box {
    background: rgba(6,13,28,0.75); border: 1px solid rgba(148,163,184,0.14);
    border-radius: 10px; padding: 7px 4px; text-align: center;
  }
  .cost-lbl { font-size: 0.64rem; color: #94a3b8; font-weight: 700; }
  .cost-val { font-size: 0.96rem; font-weight: 900; color: #4ade80; margin-top: 2px; white-space: nowrap; }
  .cost-val.mon { color: #38bdf8; } .cost-val.yr { color: #fbbf24; }
  .price-row { display: flex; align-items: center; gap: 6px; }
  .price-row input { margin: 0; padding: 7px 9px; font-size: 0.84rem; text-align: center; font-weight: 800; width: 92px; flex-shrink: 0; }
  .ios-icon {
    width: 42px; height: 42px; border-radius: 10px; overflow: hidden; flex-shrink: 0;
    background: #f8fafc; box-shadow: 0 4px 10px rgba(0,0,0,0.4);
    display: flex; flex-direction: column; text-align: center;
  }
  .ios-icon-top { background: #ef4444; color: #fff; font-size: 0.54rem; font-weight: 900; padding: 2px 0; letter-spacing: 0.5px; text-transform: uppercase; }
  .ios-icon-day { color: #0f172a; font-size: 1.2rem; font-weight: 900; line-height: 1.25; }
  .ios-seg {
    display: grid; grid-template-columns: repeat(3, 1fr); gap: 4px;
    background: #060d1c; border: 1px solid rgba(148,163,184,0.18);
    border-radius: 11px; padding: 3px; margin-bottom: 12px;
  }
  .ios-seg button {
    border: none; background: transparent; color: #94a3b8; font-weight: 800;
    font-size: 0.8rem; padding: 7px 4px; border-radius: 8px; cursor: pointer; transition: 0.18s;
  }
  .ios-seg button.act { background: #ef4444; color: #fff; box-shadow: 0 2px 8px rgba(239,68,68,0.45); }
  .cal-nav { display: flex; align-items: center; justify-content: space-between; margin-bottom: 10px; }
  .cal-nav-btn {
    width: 32px; height: 32px; border-radius: 50%; border: 1px solid #334155;
    background: #111c33; color: #f8fafc; font-size: 1rem; font-weight: 800; cursor: pointer;
  }
  .cal-nav-title { font-size: 0.98rem; font-weight: 900; color: #f8fafc; letter-spacing: 0.2px; }
  .cal-wd { display: grid; grid-template-columns: repeat(7, 1fr); text-align: center; font-size: 0.65rem; font-weight: 700; color: #64748b; margin-bottom: 5px; }
  .cal-grid { display: grid; grid-template-columns: repeat(7, 1fr); gap: 4px; }
  .cal-cell {
    border-radius: 10px; padding: 5px 2px 4px 2px; text-align: center; cursor: pointer;
    background: rgba(15,23,42,0.55); border: 1px solid rgba(148,163,184,0.08); min-height: 46px;
    display: flex; flex-direction: column; align-items: center; justify-content: space-between;
  }
  .cal-cell.empty { background: transparent; border: none; cursor: default; }
  .cal-cell.sel { border-color: #38bdf8; background: rgba(56,189,248,0.16); box-shadow: 0 0 8px rgba(56,189,248,0.28); }
  .cal-num {
    width: 22px; height: 22px; border-radius: 50%; font-size: 0.76rem; font-weight: 800;
    display: flex; align-items: center; justify-content: center; color: #e2e8f0;
  }
  .cal-cell.today .cal-num { background: #ef4444; color: #fff; box-shadow: 0 0 8px rgba(239,68,68,0.6); }
  .cal-m3 { font-size: 0.56rem; font-weight: 800; color: #fbbf24; line-height: 1.1; margin-top: 2px; }
  .cal-m3.zero { color: #475569; font-weight: 600; }
  .cal-dot { width: 16px; height: 3px; border-radius: 2px; margin-top: 2px; background: #1e293b; }
  .cal-detail {
    margin-top: 12px; padding: 11px 12px; border-radius: 13px;
    background: linear-gradient(135deg, rgba(16,32,60,0.95), rgba(8,15,29,0.98));
    border: 1px solid rgba(56,189,248,0.28);
    display: flex; align-items: center; justify-content: space-between; gap: 8px;
  }
  .mon-grid { display: grid; grid-template-columns: repeat(3, 1fr); gap: 7px; }
  .mon-cell {
    background: rgba(15,23,42,0.75); border: 1px solid rgba(148,163,184,0.14);
    border-radius: 12px; padding: 9px 7px; text-align: center; cursor: pointer;
  }
  .mon-cell.cur { border-color: #ef4444; background: rgba(239,68,68,0.12); }
  .mon-name { font-size: 0.72rem; font-weight: 800; color: #94a3b8; }
  .mon-cell.cur .mon-name { color: #f87171; }
  .mon-val { font-size: 0.88rem; font-weight: 900; color: #fbbf24; margin: 4px 0 5px 0; }
  .mon-val.zero { color: #475569; }
  .mon-bar-bg { height: 4px; background: #1e293b; border-radius: 4px; overflow: hidden; }
  .mon-bar-fg { height: 100%; background: linear-gradient(90deg, #38bdf8, #fbbf24); border-radius: 4px; }
  .yr-bars {
    display: grid; grid-template-columns: repeat(12, 1fr); gap: 4px; align-items: end;
    height: 128px; padding: 14px 6px 6px 6px; margin-top: 10px;
    background: #060d1c; border: 1px solid rgba(148,163,184,0.14); border-radius: 13px;
  }
  .yr-col { display: flex; flex-direction: column; align-items: center; justify-content: flex-end; height: 100%; }
  .yr-bar { width: 100%; max-width: 16px; border-radius: 4px 4px 2px 2px; background: linear-gradient(180deg, #fbbf24, #f97316); min-height: 3px; }
  .yr-bar.zero { background: #1e293b; }
  .yr-lbl { font-size: 0.56rem; color: #94a3b8; margin-top: 4px; font-weight: 700; }
  .yr-val { font-size: 0.5rem; color: #fde68a; margin-bottom: 2px; font-weight: 800; }

  /* SESLİ KOMUT BUTONU VE PANELİ */
  .mic-btn {
    display: flex; align-items: center; gap: 4px;
    background: linear-gradient(135deg, #1e3a8a, #0284c7);
    border: 1px solid rgba(56,189,248,0.55); color: #f8fafc;
    border-radius: 20px; padding: 4px 9px; font-size: 0.7rem; font-weight: 800;
    cursor: pointer; box-shadow: 0 0 10px rgba(56,189,248,0.3); transition: 0.2s;
  }
  .mic-btn:active { transform: scale(0.94); }
  .mic-btn.listening {
    background: linear-gradient(135deg, #dc2626, #ea580c);
    border-color: #fca5a5; animation: micPulse 1.1s infinite;
  }
  .mic-btn.hey-on {
    background: linear-gradient(135deg, #15803d, #16a34a);
    border-color: #86efac; box-shadow: 0 0 10px rgba(34,197,94,0.45);
  }
  @keyframes micPulse {
    0%, 100% { box-shadow: 0 0 0 0 rgba(239,68,68,0.65); }
    50% { box-shadow: 0 0 0 8px rgba(239,68,68,0); }
  }
  .voice-banner {
    display: none; background: linear-gradient(145deg, rgba(15,32,62,0.97), rgba(8,15,30,0.98));
    border: 1px solid rgba(56,189,248,0.45); border-radius: 13px;
    padding: 9px 11px; margin-bottom: 8px; box-shadow: 0 8px 20px rgba(0,0,0,0.5);
    grid-column: 1 / -1;
  }
  .voice-banner.open { display: block; }
  .vb-top { display: flex; align-items: center; justify-content: space-between; gap: 8px; font-size: 0.74rem; font-weight: 700; color: #38bdf8; }
  .vb-close { background: none; border: none; color: #94a3b8; font-size: 0.95rem; cursor: pointer; padding: 0 3px; }
  .vb-row { display: flex; align-items: center; gap: 6px; margin-top: 6px; }
  .vb-row input { margin: 0; padding: 7px 10px; font-size: 0.8rem; flex: 1; }
</style>
</head>
<body>

<!-- ÜST BAR -->
<div class="topbar">
  <button class="menu-btn" onclick="tapServiceGate()" title="Menü">
    <svg width="24" height="24" fill="none" stroke="currentColor" stroke-width="2.2" stroke-linecap="round"><path d="M3 6h18M3 12h18M3 18h18"/></svg>
  </button>
  <div class="brand">
    <svg width="26" height="26" viewBox="0 0 24 24">
      <defs><linearGradient id="fg" x1="0" y1="0" x2="1" y2="1"><stop offset="0%" stop-color="#38bdf8"/><stop offset="55%" stop-color="#3b82f6"/><stop offset="100%" stop-color="#f97316"/></linearGradient></defs>
      <path fill="url(#fg)" d="M12 2C9.5 6 6 8.5 6 13.5A6 6 0 0 0 12 19.5a6 6 0 0 0 6-6c0-3.2-1.8-5.7-3.5-7.8-.2 1.8-1 2.9-2 3.3C13.2 6.8 13 4.2 12 2z"/>
      <path fill="#fb923c" d="M12.6 10.5c1.6 1.5 2.4 2.9 2.4 4.5a3 3 0 0 1-6 0c0-1.1.5-2.1 1.4-3 .1.9.6 1.5 1.3 1.7-.1-1.3.2-2.4.9-3.2z"/>
    </svg>
    Torun <span>Otomasyon</span>
  </div>
  <div class="top-icons">
    <svg id="icWifi" class="ic-ok" width="21" height="21" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2" stroke-linecap="round"><path d="M5 12.55a11 11 0 0 1 14.08 0M8.53 16.11a6 6 0 0 1 6.95 0M12 20h.01"/></svg>
    <svg id="icCloud" class="ic-ok" width="22" height="22" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round"><path d="M18 10h-1.26A8 8 0 1 0 9 20h9a5 5 0 0 0 0-10z"/><path d="M9 14l2 2 4-4"/></svg>
  </div>
</div>

<!-- SESLİ KOMUT PANELİ -->
<div class="voice-banner" id="voiceBanner">
  <div class="vb-top">
    <span id="vbStatus">🎙️ "Hey Kombi" diyerek veya butona basarak komut verin</span>
    <button type="button" class="vb-close" onclick="closeVoiceBanner()">✕</button>
  </div>
  <div style="display:flex;align-items:center;justify-content:space-between;margin-top:6px;padding:5px 8px;background:rgba(6,13,28,0.7);border-radius:9px;border:1px solid rgba(56,189,248,0.2);">
    <span style="font-size:0.72rem;font-weight:800;color:#4ade80;">🗣️ "Hey Kombi" ile Otomatik Dinle</span>
    <label class="sw sw-sm">
      <input type="checkbox" id="swHeyKombi" checked onchange="onHeyKombiToggle()">
      <span class="sw-track"></span>
    </label>
  </div>
  <div class="vb-row">
    <input type="text" id="vbInput" placeholder="Konuşun veya klavye mikrofonuna 🎤 basın..." onkeydown="if(event.key==='Enter')runVoiceInput()">
    <button type="button" class="btn btn-ok" style="padding:7px 11px;font-size:0.76rem;white-space:nowrap;" onclick="runVoiceInput()">Uygula</button>
  </div>
</div>

<!-- HERO KOMBİ KARTI -->
<div class="hero-card">
  <div class="boiler-box">
    <svg class="boiler-svg" viewBox="0 0 100 138">
      <defs>
        <linearGradient id="bBody" x1="0" y1="0" x2="1" y2="0"><stop offset="0%" stop-color="#cbd5e1"/><stop offset="22%" stop-color="#f8fafc"/><stop offset="85%" stop-color="#e2e8f0"/><stop offset="100%" stop-color="#94a3b8"/></linearGradient>
        <linearGradient id="bSide" x1="0" y1="0" x2="1" y2="0"><stop offset="0%" stop-color="#64748b"/><stop offset="100%" stop-color="#cbd5e1"/></linearGradient>
        <linearGradient id="tBadge" x1="0" y1="0" x2="1" y2="1"><stop offset="0%" stop-color="#0f172a"/><stop offset="100%" stop-color="#1e293b"/></linearGradient>
        <linearGradient id="tFlame" x1="0" y1="0" x2="0" y2="1"><stop offset="0%" stop-color="#38bdf8"/><stop offset="100%" stop-color="#0284c7"/></linearGradient>
      </defs>
      <polygon points="8,10 18,4 18,132 8,126" fill="url(#bSide)"/>
      <rect x="18" y="4" width="74" height="128" rx="6" fill="url(#bBody)"/>
      <g>
        <rect x="29" y="21" width="52" height="24" rx="5" fill="url(#tBadge)" stroke="#334155" stroke-width="0.9"/>
        <polygon points="37,26 42,29 42,35 37,38 32,35 32,29" fill="none" stroke="url(#tFlame)" stroke-width="1.2"/>
        <path d="M37 28.2c-1.2 1.8-2.6 3.1-2.6 4.7a2.6 2.6 0 0 0 5.2 0c0-1.3-.8-2.4-1.6-3.3-.2.7-.5 1.1-.9 1.3.2-.9.1-1.8-.1-2.7z" fill="#f97316"/>
        <text x="61" y="33.5" text-anchor="middle" font-family="sans-serif" font-weight="900" font-size="7.6" fill="#f8fafc" letter-spacing="1.0">TORUN</text>
        <line x1="46" y1="36.2" x2="76" y2="36.2" stroke="#0284c7" stroke-width="0.7" stroke-linecap="round"/>
        <text x="61" y="41.2" text-anchor="middle" font-family="sans-serif" font-weight="700" font-size="3.4" fill="#38bdf8" letter-spacing="1.4">AKILLI KOMBİ</text>
      </g>
      <rect x="29" y="88" width="52" height="30" rx="5" fill="#0f172a" stroke="#334155" stroke-width="1.2"/>
      <rect x="42" y="94" width="26" height="12" rx="2" fill="#0c2647"/>
      <text id="svgLcd" x="55" y="103" text-anchor="middle" font-family="monospace" font-weight="800" font-size="8.5" fill="#38bdf8">42°</text>
      <circle cx="36" cy="100" r="2.2" fill="#475569"/>
      <circle cx="74" cy="100" r="2.2" fill="#475569"/>
      <circle cx="48" cy="112" r="1.8" fill="#64748b"/>
      <circle cx="55" cy="112" r="1.8" fill="#64748b"/>
      <circle cx="62" cy="112" r="1.8" fill="#64748b"/>
    </svg>
  </div>
  <div class="hero-right">
    <div class="hero-status" onclick="openModal('mFault')" style="cursor:pointer;">
      <div class="st-circle" id="stCircle">
        <svg width="22" height="22" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="3.2" stroke-linecap="round" stroke-linejoin="round"><polyline points="20 6 9 17 4 12"/></svg>
      </div>
      <div>
        <div class="st-title" id="stTitle">Kombi Hazır</div>
        <div class="st-sub" id="stSub">Normal Çalışma</div>
      </div>
    </div>
    <div class="hero-metrics">
      <div class="hm-item">
        <div class="hm-ic">
          <svg id="svgFlame" width="20" height="20" viewBox="0 0 24 24" fill="#f97316"><path d="M12 2c-2 3.5-6 6.2-6 11a6 6 0 0 0 12 0c0-3-1.6-5.2-3.2-7.1-.2 1.6-.9 2.6-1.8 3 .5-2.1.3-4.6-1-6.9z"/></svg>
        </div>
        <div class="hm-lbl">Alev</div>
        <div class="hm-val c-muted" id="vFlame">Yok</div>
      </div>
      <div class="hm-item">
        <div class="hm-ic">
          <svg id="svgMod" width="20" height="18" viewBox="0 0 24 20">
            <rect id="mb1" x="2" y="13" width="3.5" height="6" rx="1" fill="#334155" style="transition:fill .25s"/>
            <rect id="mb2" x="7.5" y="9" width="3.5" height="10" rx="1" fill="#334155" style="transition:fill .25s"/>
            <rect id="mb3" x="13" y="5" width="3.5" height="14" rx="1" fill="#334155" style="transition:fill .25s"/>
            <rect id="mb4" x="18.5" y="1" width="3.5" height="18" rx="1" fill="#334155" style="transition:fill .25s"/>
          </svg>
        </div>
        <div class="hm-lbl">Brülör</div>
        <div class="hm-val c-muted" id="vMod">%0</div>
      </div>
      <div class="hm-item">
        <div class="hm-ic">
          <svg width="20" height="20" viewBox="0 0 24 24" fill="none" stroke="#60a5fa" stroke-width="2" stroke-linecap="round">
            <circle cx="12" cy="12" r="9"/><path d="M12 12l4-3"/><circle cx="12" cy="12" r="1.2" fill="#60a5fa"/>
          </svg>
        </div>
        <div class="hm-lbl">Basınç</div>
        <div class="hm-val" id="vPress">1.2 bar</div>
      </div>
      <div class="hm-item" onclick="openModal('mSettings')" style="cursor:pointer;">
        <div class="hm-ic">
          <svg width="18" height="18" viewBox="0 0 24 24" fill="none" stroke="#fbbf24" stroke-width="2" stroke-linecap="round" stroke-linejoin="round">
            <path d="M12 2c-2.5 3.5-6 6.8-6 11a6 6 0 0 0 12 0c0-4.2-3.5-7.5-6-11z"/><path d="M12 16v-4"/>
          </svg>
        </div>
        <div class="hm-lbl">Gaz (Gün)</div>
        <div class="hm-val" id="vGasDay" style="color:#fbbf24;">0.00m³</div>
      </div>
    </div>
  </div>
</div>

<!-- ÇİFT DAİRESEL SICAKLIK KADRANI -->
<div class="dial-grid">
  <!-- KALORİFER -->
  <div class="dial-card">
    <div class="dial-head">
      <svg width="16" height="16" viewBox="0 0 24 24" fill="none" stroke="#93c5fd" stroke-width="2" stroke-linecap="round"><path d="M4 5v14M8 5v14M12 5v14M16 5v14M20 5v14M2 8h20M2 16h20"/></svg>
      Kalorifer Sıcaklığı
    </div>
    <div class="dial-wrap">
      <button type="button" class="step-btn minus" ontouchend="tapStep(event,'flow',-1)" onclick="stepTemp('flow',-1)">−</button>
      <svg class="dial-svg" viewBox="0 0 120 105">
        <defs><linearGradient id="gFlow" x1="0%" y1="100%" x2="100%" y2="0%"><stop offset="0%" stop-color="#2563eb"/><stop offset="48%" stop-color="#38bdf8"/><stop offset="72%" stop-color="#fbbf24"/><stop offset="100%" stop-color="#f97316"/></linearGradient></defs>
        <path d="M 22 86 A 46 46 0 1 1 98 86" fill="none" stroke="#1e293b" stroke-width="11" stroke-linecap="round"/>
        <path id="arcFlow" d="M 22 86 A 46 46 0 1 1 98 86" fill="none" stroke="url(#gFlow)" stroke-width="11" stroke-linecap="round" stroke-dasharray="208" stroke-dashoffset="90"/>
      </svg>
      <div class="dial-val-box">
        <div><span class="dial-num" id="vFlowSet">40</span><span class="dial-unit">°C</span></div>
        <div class="dial-live" id="vFlowLive">Anlık --°C</div>
      </div>
      <button type="button" class="step-btn plus" ontouchend="tapStep(event,'flow',1)" onclick="stepTemp('flow',1)">+</button>
    </div>
    <div class="dial-range">30 – 72 °C</div>
  </div>

  <!-- SICAK SU -->
  <div class="dial-card">
    <div class="dial-head">
      <svg width="16" height="16" viewBox="0 0 24 24" fill="none" stroke="#93c5fd" stroke-width="2" stroke-linecap="round" stroke-linejoin="round"><path d="M9 4h6M12 4v4M6 12h10a2 2 0 0 1 2 2v2h-3v-1a1 1 0 0 0-1-1H6v-2z"/><path d="M16.5 19.5c0 1.2 1.5 2 1.5 2s1.5-.8 1.5-2a1.5 1.5 0 0 0-3 0z" fill="#38bdf8" stroke="none"/></svg>
      Sıcak Su Sıcaklığı
    </div>
    <div class="dial-wrap">
      <button type="button" class="step-btn minus" ontouchend="tapStep(event,'dhw',-1)" onclick="stepTemp('dhw',-1)">−</button>
      <svg class="dial-svg" viewBox="0 0 120 105">
        <defs><linearGradient id="gDhw" x1="0%" y1="100%" x2="100%" y2="0%"><stop offset="0%" stop-color="#2563eb"/><stop offset="50%" stop-color="#38bdf8"/><stop offset="100%" stop-color="#f97316"/></linearGradient></defs>
        <path d="M 22 86 A 46 46 0 1 1 98 86" fill="none" stroke="#1e293b" stroke-width="11" stroke-linecap="round"/>
        <path id="arcDhw" d="M 22 86 A 46 46 0 1 1 98 86" fill="none" stroke="url(#gDhw)" stroke-width="11" stroke-linecap="round" stroke-dasharray="208" stroke-dashoffset="110"/>
      </svg>
      <div class="dial-val-box">
        <div><span class="dial-num" id="vDhwSet">45</span><span class="dial-unit">°C</span></div>
        <div class="dial-live" id="vDhwLive">Anlık --°C</div>
      </div>
      <button type="button" class="step-btn plus" ontouchend="tapStep(event,'dhw',1)" onclick="stepTemp('dhw',1)">+</button>
    </div>
    <div class="dial-range">35 – 60 °C</div>
  </div>
</div>

<!-- KOMBİ AÇ / KAPA KARTI -->
<div class="power-card" onclick="togglePower()">
  <div class="power-left">
    <div class="pwr-ring" id="pwrRing">
      <svg width="24" height="24" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.5" stroke-linecap="round"><path d="M12 2v10"/><path d="M18.36 6.64a9 9 0 1 1-12.73 0"/></svg>
    </div>
    <div>
      <div class="pwr-title">Kombi Aç / Kapa</div>
      <div class="pwr-sub" id="pwrSub">Kombiyi açmak veya kapatmak için dokunun</div>
    </div>
  </div>
  <label class="sw" onclick="event.stopPropagation()">
    <input type="checkbox" id="swPower" checked onchange="onPowerSwitch()">
    <span class="sw-track"></span>
  </label>
</div>

<!-- 2x3 ALT KART IZGARASI -->
<div class="menu-grid">
  <!-- 3. KIŞ MODU -->
  <div class="m-card" id="cardWinter" onclick="setMode(2)">
    <div class="m-left">
      <div class="m-icon">
        <svg width="24" height="24" viewBox="0 0 24 24" fill="none" stroke="#38bdf8" stroke-width="2.1" stroke-linecap="round"><path d="M12 2v20M2 12h20M4.93 4.93l14.14 14.14M19.07 4.93L4.93 19.07"/></svg>
      </div>
      <div style="min-width:0">
        <div class="m-title">Kış Modu</div>
        <div class="m-sub" id="vWinterSub">Kalorifer + Su</div>
      </div>
    </div>
    <span class="chev" id="chWinter">›</span>
  </div>

  <!-- 4. YAZ MODU -->
  <div class="m-card" id="cardSummer" onclick="setMode(1)">
    <div class="m-left">
      <div class="m-icon">
        <svg width="24" height="24" viewBox="0 0 24 24" fill="none" stroke="#fb923c" stroke-width="2.1" stroke-linecap="round"><circle cx="12" cy="12" r="5"/><path d="M12 1v2M12 21v2M4.22 4.22l1.42 1.42M18.36 18.36l1.42 1.42M1 12h2M21 12h2M4.22 19.78l1.42-1.42M18.36 5.64l1.42-1.42"/></svg>
      </div>
      <div style="min-width:0">
        <div class="m-title">Yaz Modu</div>
        <div class="m-sub" id="vSummerSub">Sadece Sıcak Su</div>
      </div>
    </div>
    <span class="chev" id="chSummer">›</span>
  </div>

  <!-- 3. MANUEL MOD (eBUS KAPAT) -->
  <div class="m-card" id="cardManual" onclick="toggleManual()">
    <div class="m-left">
      <div class="m-icon">
        <svg width="24" height="24" viewBox="0 0 24 24" fill="none" stroke="#fbbf24" stroke-width="2.1" stroke-linecap="round" stroke-linejoin="round"><path d="M18 11V6a2 2 0 0 0-4 0v5"/><path d="M14 10V4a2 2 0 0 0-4 0v6"/><path d="M10 10.5V6a2 2 0 0 0-4 0v8"/><path d="M18 8a2 2 0 1 1 4 0v6a8 8 0 0 1-8 8h-2c-2.8 0-4.5-.86-5.99-2.34l-3.6-3.6a2 2 0 0 1 2.83-2.82L7 15"/></svg>
      </div>
      <div style="min-width:0">
        <div class="m-title">Manuel Mod</div>
        <div class="m-sub" id="vManTxt">eBUS Aktif</div>
      </div>
    </div>
    <label class="sw sw-sm" onclick="event.stopPropagation()">
      <input type="checkbox" id="swManual" onchange="onManualSwitch()">
      <span class="sw-track"></span>
    </label>
  </div>

  <!-- 2. TASARRUF MODU -->
  <div class="m-card" onclick="toggleEco()">
    <div class="m-left">
      <div class="m-icon">
        <svg width="26" height="26" viewBox="0 0 24 24" fill="none" stroke="#4ade80" stroke-width="2.2" stroke-linecap="round" stroke-linejoin="round"><path d="M11 20A7 7 0 0 1 9.8 6.1C15.5 5 17 4.48 19 2c1 2 2 4.18 2 8 0 5.5-4.78 10-10 10z"/><path d="M2 21c0-3 1.85-5.36 5.08-6C9.5 14.52 12 13 13 12"/></svg>
      </div>
      <div style="min-width:0">
        <div class="m-title">Tasarruf Modu</div>
        <div class="m-sub" id="vEcoTxt" style="color:#4ade80;font-weight:700;">Kapalı</div>
      </div>
    </div>
    <label class="sw sw-sm" onclick="event.stopPropagation()">
      <input type="checkbox" id="swEco" onchange="onEcoSwitch()">
      <span class="sw-track"></span>
    </label>
  </div>

  <!-- 5. HIZLI ISITMA (TURBO) -->
  <div class="m-card" id="cardBoost" onclick="toggleBoost()">
    <div class="m-left">
      <div class="m-icon">
        <svg width="24" height="24" viewBox="0 0 24 24" fill="none" stroke="#f97316" stroke-width="2.2" stroke-linecap="round" stroke-linejoin="round"><path d="M13 2L3 14h9l-1 8 10-12h-9l1-8z"/></svg>
      </div>
      <div style="min-width:0">
        <div class="m-title">Hızlı Isıtma</div>
        <div class="m-sub" id="vBoostTxt">60°C • 45 dk</div>
      </div>
    </div>
    <label class="sw sw-sm" onclick="event.stopPropagation()">
      <input type="checkbox" id="swBoost" onchange="onBoostSwitch()">
      <span class="sw-track"></span>
    </label>
  </div>

  <!-- 6. AYARLAR -->
  <div class="m-card" onclick="openModal('mSettings')">
    <div class="m-left">
      <div class="m-icon">
        <svg width="26" height="26" viewBox="0 0 24 24" fill="#3b82f6"><path d="M19.14 12.94a7.43 7.43 0 0 0 .05-.94 7.43 7.43 0 0 0-.05-.94l2.03-1.58a.5.5 0 0 0 .12-.64l-1.92-3.32a.5.5 0 0 0-.61-.22l-2.39.96a7.28 7.28 0 0 0-1.63-.94l-.36-2.54a.48.48 0 0 0-.48-.41h-3.84a.48.48 0 0 0-.48.41l-.36 2.54a7.28 7.28 0 0 0-1.63.94l-2.39-.96a.5.5 0 0 0-.61.22L2.71 8.84a.5.5 0 0 0 .12.64l2.03 1.58a7.43 7.43 0 0 0-.05.94 7.43 7.43 0 0 0 .05.94l-2.03 1.58a.5.5 0 0 0-.12.64l1.92 3.32a.5.5 0 0 0 .61.22l2.39-.96c.5.39 1.05.71 1.63.94l.36 2.54a.48.48 0 0 0 .48.41h3.84a.48.48 0 0 0 .48-.41l.36-2.54a7.28 7.28 0 0 0 1.63-.94l2.39.96a.5.5 0 0 0 .61-.22l1.92-3.32a.5.5 0 0 0-.12-.64l-2.03-1.58zM12 15.6A3.6 3.6 0 1 1 15.6 12 3.6 3.6 0 0 1 12 15.6z"/></svg>
      </div>
      <div style="min-width:0">
        <div class="m-title">Ayarlar</div>
        <div class="m-sub" id="vModeSub">Detay & Bulut</div>
      </div>
    </div>
    <span class="chev">›</span>
  </div>
</div>

<!-- ALT DURUM ÇUBUĞU -->
<div class="footer-bar">
  <div class="f-online"><span class="dot-live" id="dotConn"></span><span id="vConnTxt">Çevrimiçi</span></div>
  <div id="vLastUpd">Son Güncelleme: --:--:--</div>
  <div style="font-weight:700;color:#cbd5e1;">v2.0.0</div>
</div>

<div class="modal-bg" id="mFault" onclick="closeModals(event)">
  <div class="modal-box" onclick="event.stopPropagation()">
    <div class="modal-hd"><h3>🚨 Hata & Kombi Reset</h3><button class="close-btn" onclick="closeAll()">✕</button></div>
    <div class="row-item"><span>Aktif Kod:</span><b id="mErrCode">YOK</b></div>
    <div class="row-item"><span>Açıklama:</span><b id="mErrDesc">Sistem Normal</b></div>
    <div class="row-item"><span>Durum Kodu:</span><b id="mStateCode">S.00</b></div>
    <button class="btn btn-red" style="width:100%;margin-top:14px;padding:12px;" onclick="resetBoiler()">🔄 Kombiye RESET Gönder</button>
  </div>
</div>
<div class="modal-bg" id="mSettings" onclick="closeModals(event)">
  <div class="modal-box" onclick="event.stopPropagation()">
    <div class="modal-hd"><h3>⚙️ Kullanıcı Ayarları</h3><button class="close-btn" onclick="closeAll()">✕</button></div>
    <div class="cost-card">
      <div style="display:flex;justify-content:space-between;align-items:center;margin-bottom:8px;">
        <b style="font-size:0.84rem;color:#4ade80;">₺ Doğalgaz Harcama Tutarı</b>
        <span id="priceMsg" style="font-size:0.68rem;color:#38bdf8;font-weight:700;"></span>
      </div>
      <div class="cost-grid">
        <div class="cost-box"><div class="cost-lbl">Günlük</div><div class="cost-val" id="mCostDay">0.00 ₺</div></div>
        <div class="cost-box"><div class="cost-lbl">Aylık</div><div class="cost-val mon" id="mCostMon">0.00 ₺</div></div>
        <div class="cost-box"><div class="cost-lbl">Yıllık</div><div class="cost-val yr" id="mCostYr">0.00 ₺</div></div>
      </div>
      <div class="price-row">
        <span style="font-size:0.74rem;color:#cbd5e1;flex:1;">1 m³ Birim Fiyatı (₺):</span>
        <input type="text" inputmode="decimal" id="inGasPrice" value="10.00" placeholder="10.00">
        <button type="button" class="btn btn-ok" style="padding:7px 11px;font-size:0.76rem;" onclick="saveGasPrice()">💾 Kaydet</button>
      </div>
    </div>
    <div class="cal-entry" onclick="openGasCal()">
      <div style="display:flex;align-items:center;gap:10px;min-width:0;">
        <div class="ios-icon">
          <div class="ios-icon-top" id="calBadgeM">KAS</div>
          <div class="ios-icon-day" id="calBadgeD">21</div>
        </div>
        <div style="min-width:0;">
          <div style="font-size:0.86rem;font-weight:900;color:#f8fafc;">📅 Doğalgaz Tüketim Takvimi</div>
          <div id="mCalCardSub" style="font-size:0.7rem;color:#fbbf24;font-weight:700;margin-top:2px;">Gün: 0.00 • Ay: 0.00 • Yıl: 0.00 m³</div>
        </div>
      </div>
      <span class="chev" style="font-size:1.3rem;color:#fbbf24;">›</span>
    </div>
    <div class="row-item"><span>🌍 Dış Hava (<span id="mCity">Ankara</span>):</span><b id="mOut">-- °C</b></div>
    <div class="row-item"><span>🔥 Kalorifer Gidiş / Dönüş:</span><b id="mFlowRet">-- / -- °C</b></div>
    <div class="row-item"><span>⛽ Bugün Harcanan Gaz:</span><b id="mGasDay" style="color:#fbbf24;">0.000 m³</b></div>
    <div class="row-item"><span>📊 Toplam Gaz Sayacı:</span><b id="mGasTot">0.00 m³</b></div>
    <div class="row-item"><span>💧 Sirkülasyon Pompası:</span><b id="mPump">DURUYOR</b></div>
    <div class="row-item"><span>⏱️ Bugün Toplam Yanma:</span><b id="mRun">0 dk</b></div>
    <div style="border-top:1px solid rgba(56,189,248,0.25);padding-top:12px;margin-top:8px;">
      <div style="display:flex;justify-content:space-between;align-items:center;margin-bottom:10px;padding-bottom:10px;border-bottom:1px solid rgba(148,163,184,0.14);">
        <div>
          <b style="font-size:0.86rem;color:#4ade80;">🛡️ Kombi Donma Koruması</b>
          <div id="mGuardSub" style="font-size:0.68rem;color:#94a3b8;margin-top:2px;">Oda &lt;5°C (10°C'ye kadar) veya Tesisat ≤8°C ise 37°C yakar ve kapatır</div>
        </div>
        <label class="sw sw-sm">
          <input type="checkbox" id="swGuard" checked onchange="onGuardToggle()">
          <span class="sw-track"></span>
        </label>
      </div>
      <div style="display:flex;justify-content:space-between;align-items:center;margin-bottom:8px;">
        <b style="font-size:0.9rem;color:#38bdf8;">🌡️ Oda Termostatı</b>
        <label class="sw sw-sm">
          <input type="checkbox" id="swRoom" onchange="onRoomToggle()">
          <span class="sw-track"></span>
        </label>
      </div>
      <div class="row-item"><span>Durum:</span><b id="mRoomSt" style="color:#94a3b8;">Bekleniyor (Bağlı Değil)</b></div>
      <div class="row-item"><span>Oda Sıcaklığı / Nem:</span><b id="mRoomVal">-- °C / --%</b></div>
      <div class="row-item" style="border-bottom:none;">
        <span>Hedef Oda Sıcaklığı:</span>
        <div style="display:flex;align-items:center;gap:8px;">
          <button type="button" class="btn" style="padding:4px 11px;border-radius:8px;" ontouchend="tapRoom(event,-0.5)" onclick="stepRoom(-0.5)">−</button>
          <b id="mRoomSet" style="min-width:52px;text-align:center;color:#4ade80;">22.5 °C</b>
          <button type="button" class="btn" style="padding:4px 11px;border-radius:8px;" ontouchend="tapRoom(event,0.5)" onclick="stepRoom(0.5)">+</button>
        </div>
      </div>
      <!-- SIM800L GSM / SIM KART İNTERNETİ BİLGİ KARTI -->
      <div style="margin-top:10px;padding:10px 11px;border-radius:12px;background:linear-gradient(145deg,rgba(15,23,42,0.92),rgba(12,38,71,0.65));border:1px solid rgba(56,189,248,0.28);">
        <div style="display:flex;justify-content:space-between;align-items:center;margin-bottom:6px;">
          <b style="font-size:0.86rem;color:#38bdf8;">📶 SIM800L GSM &amp; SIM İnternet</b>
          <span id="mGsmBadge" style="font-size:0.68rem;font-weight:800;padding:2px 8px;border-radius:99px;background:rgba(74,222,128,0.16);color:#4ade80;">Kontrol Ediliyor</span>
        </div>
        <div class="row-item" style="padding:4px 0;font-size:0.75rem;"><span>Operatör &amp; Çekim:</span><b id="mGsmOpSig" style="color:#f8fafc;">--</b></div>
        <div class="row-item" style="padding:4px 0;font-size:0.75rem;"><span>IMEI Numarası:</span><b id="mGsmImei" style="font-family:monospace;color:#fbbf24;">--</b></div>
        <div class="row-item" style="padding:4px 0;font-size:0.75rem;border-bottom:none;"><span>Modül Voltajı &amp; Bağlantı:</span><b id="mGsmVoltNet" style="color:#93c5fd;">--</b></div>
        <div style="display:flex;gap:6px;margin-top:6px;">
          <input type="text" id="inGsmApn" value="internet" placeholder="APN (internet)" style="margin:0;padding:5px 8px;font-size:0.74rem;flex:1;">
          <button type="button" class="btn btn-ok" style="padding:5px 9px;font-size:0.72rem;" onclick="saveGsmApn()">APN Kaydet</button>
          <button type="button" class="btn" id="btnGsmTest" style="padding:5px 9px;font-size:0.72rem;background:#0284c7;" onclick="toggleGsmTest()">GPRS Test</button>
        </div>
      </div>
      <div style="display:grid;grid-template-columns:1fr 1fr;gap:8px;margin-top:10px;padding-top:10px;border-top:1px solid rgba(148,163,184,0.14);">
        <button class="btn" style="background:#0e4a6f;padding:10px 6px;font-size:0.78rem;" onclick="closeAll();openModal('mCloud')">🌐 Uzak Bağlantı (<span class="dot-live" id="dotCloud"></span><span id="vCloudTxt">Aktif</span>)</button>
        <button class="btn" style="background:#0284c7;padding:10px 6px;font-size:0.78rem;" onclick="closeAll();openModal('mOta')">📶 Wi-Fi Ayarları</button>
        <button class="btn btn-red" style="padding:10px 6px;font-size:0.78rem;" onclick="closeAll();openModal('mFault')">🚨 Hata (<span id="vErrCode">YOK</span>)</button>
        <button class="btn" style="background:#1e293b;padding:10px 6px;font-size:0.78rem;" onclick="tapServiceGate()">🔐 Servis</button>
      </div>
    </div>
  </div>
</div>
<div class="modal-bg" id="mGasCal" onclick="closeModals(event)">
  <div class="modal-box" onclick="event.stopPropagation()">
    <div class="modal-hd"><h3>📅 Doğalgaz Tüketim Takvimi</h3><button class="close-btn" onclick="closeAll()">✕</button></div>
    <div class="ios-seg">
      <button type="button" id="segD" class="act" onclick="setCalTab('D')">Günlük</button>
      <button type="button" id="segM" onclick="setCalTab('M')">Aylık</button>
      <button type="button" id="segY" onclick="setCalTab('Y')">Yıllık</button>
    </div>
    <div id="calBody">Yükleniyor...</div>
  </div>
</div>
<div class="modal-bg" id="mSrvAuth" onclick="closeModals(event)">
  <div class="modal-box" onclick="event.stopPropagation()">
    <div class="modal-hd"><h3>🔐 Yetkili Servis Girişi</h3><button class="close-btn" onclick="closeAll()">✕</button></div>
    <p style="font-size:0.8rem;color:#94a3b8;margin-bottom:8px;">Teknik kurulum, kombi uyumluluk testi ve OTA ayarları için servis şifresini girin:</p>
    <input type="password" inputmode="numeric" id="inSrvPin" placeholder="Servis Şifresi" onkeydown="if(event.key==='Enter')checkServicePin()">
    <button type="button" class="btn btn-ok" style="width:100%;padding:11px;" onclick="checkServicePin()">🔓 Servis Menüsünü Aç</button>
    <div id="srvAuthMsg" style="margin-top:8px;font-size:0.8rem;color:#ef4444;"></div>
  </div>
</div>
<div class="modal-bg" id="mService" onclick="closeModals(event)">
  <div class="modal-box" onclick="event.stopPropagation()">
    <div class="modal-hd"><h3>🔧 Yetkili Servis & Kurulum</h3><button class="close-btn" onclick="closeAll()">✕</button></div>
    <div style="margin-bottom:12px;padding-bottom:12px;border-bottom:1px solid rgba(56,189,248,0.25);">
      <b style="font-size:0.88rem;color:#38bdf8;">🔍 Kombi Uyumluluk Asistanı</b>
      <div style="font-size:0.68rem;color:#94a3b8;margin:2px 0 8px 0;">İnternetsiz eBUS tarama, anakart tanıma & otomatik kurulum</div>
      <button type="button" class="btn" id="btnDiag" style="width:100%;padding:10px;background:linear-gradient(90deg,#0284c7,#2563eb);" onclick="runCompatWizard()">🔎 Kombiyi Tara & Otomatik Ayarla</button>
      <div id="diagBox" style="display:none;margin-top:9px;padding:10px;border-radius:10px;background:#060e1f;border:1px solid rgba(56,189,248,0.3);font-size:0.76rem;line-height:1.45;"></div>
    </div>
    <div class="row-item"><span>🎯 Kombi Aktif Hedef (d.05):</span><b id="mBDes" style="color:#4ade80;">-- °C</b></div>
    <div class="row-item"><span>⚡ Kısmi Yük Gücü (d.00):</span><b id="mD00" style="color:#38bdf8;">20 kW</b></div>
    <div class="row-item"><span>🔥 Anlık Gaz / Güç:</span><b id="mGasRate" style="color:#fbbf24;">0.00 m³/sa (0.0 kW)</b></div>
    <div class="row-item"><span>📡 ESP-NOW MAC / Kanal:</span><b id="mEspNow" style="font-family:monospace;font-size:0.75rem;color:#fbbf24;">--</b></div>
    <div class="row-item"><span>eBUS 0xAA Sync Sayısı:</span><b id="mSync">0</b></div>
    <div class="row-item"><span>Kombi Sorgu (MiGo):</span><b id="mHits">0</b></div>
    <div class="row-item"><span>Sinyal Polaritesi:</span><b id="mPol">RX: NORMAL | TX: NORMAL</b></div>
    <div class="row-item"><span>Yerel IP / mDNS:</span><b id="mIp">192.168.0.220</b></div>
    <code id="mLog">Yükleniyor...</code>
    <code id="mHex">Dinleniyor...</code>
    <div style="display:flex;gap:8px;margin-top:12px;flex-wrap:wrap;">
      <button class="btn btn-ok" style="flex:1;" onclick="cmdAction('/api/poll')">Sorgula</button>
      <button class="btn btn-warn" style="flex:1;" onclick="cmdAction('/api/inv_rx')">RX Çevir</button>
      <button class="btn btn-warn" style="flex:1;" onclick="cmdAction('/api/inv_tx')">TX Çevir</button>
    </div>
    <div style="display:flex;gap:8px;margin-top:10px;">
      <button class="btn btn-warn" style="flex:1;" onclick="resetRuntime()">🔄 Günlük Sıfırla</button>
      <button class="btn btn-red" style="flex:1;" onclick="resetTotalGas()">🗑️ Yıllık Sıfırla</button>
    </div>
    <hr style="border:none;border-top:1px solid #1e293b;margin:14px 0;">
    <b style="font-size:0.86rem;color:#38bdf8;">🚀 OTA Kablosuz Yazılım Güncelleme</b>
    <p style="font-size:0.75rem;color:#94a3b8;margin:4px 0 6px 0;">Derlenmiş <code>.bin</code> dosyasını seçip kablosuz yükleyin:</p>
    <form id="otaForm" method="POST" action="/update" enctype="multipart/form-data" onsubmit="return uploadOtaBin(event)">
      <input type="file" id="otaFile" name="update" accept=".bin" required>
      <button type="submit" id="btnOta" class="btn btn-ok" style="width:100%;padding:10px;">⬆️ .bin Yazılımını Yükle</button>
    </form>
    <div id="otaProgWrap" style="display:none;margin-top:8px;background:#0f172a;border:1px solid #334155;border-radius:8px;overflow:hidden;height:14px;">
      <div id="otaProgBar" style="width:0%;height:100%;background:linear-gradient(90deg,#0ea5e9,#22c55e);transition:width .2s;"></div>
    </div>
    <div id="otaStatus" style="margin-top:6px;font-size:0.76rem;color:#94a3b8;"></div>
    <hr style="border:none;border-top:1px solid #1e293b;margin:14px 0;">
    <b style="font-size:0.86rem;color:#fbbf24;">🔑 Servis Şifresi Değiştir</b>
    <div style="display:flex;gap:8px;margin-top:6px;">
      <input type="password" inputmode="numeric" id="inNewPin" placeholder="Yeni 4+ hane şifre" style="margin:0;flex:1;">
      <button type="button" class="btn btn-warn" onclick="saveServicePin()">Kaydet</button>
    </div>
    <div id="srvPinMsg" style="margin-top:6px;font-size:0.76rem;color:#4ade80;"></div>
  </div>
</div>
<div class="modal-bg" id="mOta" onclick="closeModals(event)">
  <div class="modal-box" onclick="event.stopPropagation()">
    <div class="modal-hd"><h3>📶 Wi-Fi Bağlantı Ayarları</h3><button class="close-btn" onclick="closeAll()">✕</button></div>
    <button class="btn" id="btnScan" onclick="scanWifi()" style="width:100%;margin-bottom:10px;">🔍 Wi-Fi Ağlarını Tara</button>
    <div id="wifiList"></div>
    <input type="text" id="inSsid" placeholder="Wi-Fi Ağ Adı (SSID)">
    <input type="password" id="inPass" placeholder="Wi-Fi Şifresi">
    <button class="btn btn-ok" onclick="saveWifi()" style="width:100%;">💾 Wi-Fi Kaydet ve Bağlan</button>
    <div id="wifiMsg" style="margin-top:8px;font-size:0.8rem;color:#4ade80;"></div>
  </div>
</div>
<div class="modal-bg" id="mCloud" onclick="closeModals(event)">
  <div class="modal-box" onclick="event.stopPropagation()">
    <div class="modal-hd"><h3>🌐 Uzak Bağlantı (MQTT Bulut)</h3><button class="close-btn" onclick="closeAll()">✕</button></div>
    <p style="font-size:0.78rem;color:#94a3b8;margin-bottom:8px;">4.5G/5G ile dışarıdan bağlanmak için gizli MQTT anahtarınız (<b>broker.emqx.io</b>):</p>
    <input type="text" id="inCloudKey" value="torun_kombi_06">
    <div style="display:flex;gap:8px;flex-wrap:wrap;">
      <button class="btn btn-ok" style="flex:1;" onclick="saveCloudKey()">💾 Kaydet</button>
      <a class="btn" style="flex:1;text-align:center;text-decoration:none;" href="/remote_app" download="Kombi_Otomasyon.html">📲 Uzak Dosyayı İndir</a>
    </div>
    <div id="cloudMsg" style="margin-top:8px;font-size:0.8rem;color:#4ade80;"></div>
  </div>
</div>

<script>
let state = { mode: 2, flowSet: 40, dhwSet: 45, eco: false, manual: false, smart: false, roomSet: 22.5, lastOnMode: 2 };
let pendingTimer = null;
let lockUntil = 0;
let expectedState = null;
let queuedSetCmd = null;
function lockControl(ms) {
  lockUntil = Date.now() + (isCloudMode ? Math.max(ms || 0, 10000) : (ms || 3500));
  expectedState = {
    mode: state.mode,
    flowSet: Math.round(state.flowSet),
    dhwSet: Math.round(state.dhwSet),
    eco: !!state.eco,
    smart: !!state.smart,
    manual: !!state.manual
  };
}
let isCloudMode = false || (window.location.protocol === 'file:' || window.location.hostname === '');

// ===== DAHİLİ SAF JS MQTT-OVER-WEBSOCKET (Anında POLL + Önbellek + Uyanma Koruması) =====
let mqttWs = null, mqttReady = false, mqttPingTm = null, lastCloudRxMs = 0;
function mqStr(s){ const b=new TextEncoder().encode(s); return [b.length>>8, b.length&255, ...b]; }
function mqLen(n){ const r=[]; do{ let b=n%128; n=Math.floor(n/128); if(n>0) b|=128; r.push(b); }while(n>0); return r; }
function mqConnect(force){
  if(!force && mqttWs && (mqttWs.readyState===0 || mqttWs.readyState===1)) return;
  try { if (mqttWs) { mqttWs.onclose = null; mqttWs.close(); } } catch(e){}
  mqttReady = false;
  document.getElementById('vConnTxt').innerText = 'Bulut Bağlanıyor...';
  try {
    mqttWs = new WebSocket('wss://broker.emqx.io:8084/mqtt', 'mqtt');
    mqttWs.binaryType = 'arraybuffer';
    mqttWs.onopen = () => {
      const cid = mqStr('web_' + Math.random().toString(16).slice(2,8));
      const body = [0,4,77,81,84,84, 4, 2, 0,30, ...cid];
      mqttWs.send(new Uint8Array([0x10, ...mqLen(body.length), ...body]));
    };
    mqttWs.onmessage = (ev) => {
      const u = new Uint8Array(ev.data);
      let pos = 0;
      while (pos < u.length) {
        const t = u[pos] & 0xF0;
        let idx = pos + 1, mult = 1, rem = 0, b = 0;
        do { b = u[idx++]; rem += (b & 127) * mult; mult *= 128; } while((b & 128) && idx < u.length);
        const pktEnd = idx + rem;
        if (t === 0x20) { // CONNACK -> Subscribe state + ANINDA POLL iste!
          mqttReady = true;
          lastCloudRxMs = Date.now();
          document.getElementById('vConnTxt').innerText = 'Bulut Bağlandı...';
          const sub = [0,1, ...mqStr(`torun/${getCloudKey()}/state`), 0];
          mqttWs.send(new Uint8Array([0x82, ...mqLen(sub.length), ...sub]));
          const sub2 = [0,2, ...mqStr(`torun/${getCloudKey()}/gcal`), 0];
          mqttWs.send(new Uint8Array([0x82, ...mqLen(sub2.length), ...sub2]));
          // Beklemeden ESP32'den canlı durum iste (<250ms yanıt!)
          if (queuedSetCmd) {
            const q = queuedSetCmd; queuedSetCmd = null;
            mqPubCmd(q);
          } else {
            const tp = mqStr(`torun/${getCloudKey()}/cmd`);
            const pb = [...tp, 80,79,76,76]; // "POLL"
            mqttWs.send(new Uint8Array([0x30, ...mqLen(pb.length), ...pb]));
          }
          clearInterval(mqttPingTm);
          mqttPingTm = setInterval(() => {
            if (!mqttWs || mqttWs.readyState !== 1) return;
            if (Date.now() - lastCloudRxMs > 22000) { mqConnect(true); return; }
            mqttWs.send(new Uint8Array([0xC0,0]));
          }, 15000);
        } else if (t === 0x30) { // PUBLISH
          lastCloudRxMs = Date.now();
          const tl = (u[idx]<<8) | u[idx+1];
          const topStr = new TextDecoder().decode(u.slice(idx + 2, idx + 2 + tl));
          const msg = new TextDecoder().decode(u.slice(idx + 2 + tl, pktEnd));
          try {
            const obj = JSON.parse(msg);
            if (topStr.endsWith('/gcal')) {
              gasCalData = obj;
              localStorage.setItem('torun_gcal', msg);
              renderGasCal();
            } else {
              localStorage.setItem('torun_last_state', msg);
              applyUI(obj, true);
            }
          } catch(e){}
        }
        pos = pktEnd;
      }
    };
    mqttWs.onclose = () => { mqttReady = false; document.getElementById('dotConn').className='dot-live off'; document.getElementById('vConnTxt').innerText='Yeniden Bağlanıyor...'; setTimeout(() => { if(isCloudMode) mqConnect(true); }, 1500); };
    mqttWs.onerror = () => { mqttReady = false; };
  } catch(e){}
}
document.addEventListener('visibilitychange', () => {
  if (!document.hidden && isCloudMode) {
    if (!mqttWs || mqttWs.readyState !== 1 || Date.now() - lastCloudRxMs > 6000) mqConnect(true);
    else mqPubCmd('POLL');
  }
});
window.addEventListener('online', () => { if (isCloudMode) mqConnect(true); });
function mqPubCmd(cmd){
  if(!mqttWs || mqttWs.readyState !== 1){
    if (cmd.startsWith('SET:')) queuedSetCmd = cmd;
    mqConnect();
    if (!cmd.startsWith('SET:')) setTimeout(() => mqPubCmd(cmd), 1200);
    return;
  }
  const tp = mqStr(`torun/${getCloudKey()}/cmd`);
  const pl = Array.from(new TextEncoder().encode(cmd));
  const body = [...tp, ...pl];
  mqttWs.send(new Uint8Array([0x30, ...mqLen(body.length), ...body]));
}

function getCloudKey() {
  const el = document.getElementById('inCloudKey');
  return (el && el.value.trim().length > 3) ? el.value.trim() : 'torun_kombi_06';
}

function openModal(id) {
  const m = document.getElementById(id);
  if (!m) return;
  m.classList.add('open');
  m.scrollTop = 0;
  document.body.style.overflow = 'hidden';
}
function closeAll() {
  document.querySelectorAll('.modal-bg').forEach(m => m.classList.remove('open'));
  document.body.style.overflow = '';
}
function closeModals(e) { if (e.target.classList.contains('modal-bg')) closeAll(); }

function setArc(id, val, min, max) {
  const pct = Math.max(0, Math.min(1, (val - min) / (max - min)));
  const offset = 208 * (1 - pct);
  document.getElementById(id).style.strokeDashoffset = offset.toFixed(1);
}

let lastTouchMs = 0;
function tapStep(e, kind, delta) {
  e.preventDefault();
  e.stopPropagation();
  lastTouchMs = Date.now();
  stepTemp(kind, delta, true);
}

function stepTemp(kind, delta, fromTouch) {
  if (!fromTouch && (Date.now() - lastTouchMs < 450)) return;
  if (kind === 'flow') {
    const maxF = state.eco ? 50 : 72;
    state.flowSet = Math.max(30, Math.min(maxF, Math.round(state.flowSet + delta)));
    document.getElementById('vFlowSet').innerText = state.flowSet;
    setArc('arcFlow', state.flowSet, 30, 72);
  } else {
    state.dhwSet = Math.max(35, Math.min(60, Math.round(state.dhwSet + delta)));
    document.getElementById('vDhwSet').innerText = state.dhwSet;
    setArc('arcDhw', state.dhwSet, 35, 60);
  }
  lockControl(4500);
  clearTimeout(pendingTimer);
  pendingTimer = setTimeout(sendSettings, 180);
}

function togglePower() {
  const sw = document.getElementById('swPower');
  sw.checked = !sw.checked;
  onPowerSwitch();
}
function onPowerSwitch() {
  const on = document.getElementById('swPower').checked;
  state.mode = on ? (state.lastOnMode || 2) : 0;
  lockControl(4000);
  renderPowerUI();
  sendSettings();
}
function setMode(m) {
  state.mode = m;
  if (m > 0) state.lastOnMode = m;
  lockControl(4000);
  renderPowerUI();
  sendSettings();
}
function renderPowerUI() {
  const on = state.mode > 0;
  document.getElementById('swPower').checked = on;
  document.getElementById('pwrRing').className = 'pwr-ring' + (on ? '' : ' off');
  const cw = document.getElementById('cardWinter');
  const cs = document.getElementById('cardSummer');
  if (cw && cs) {
    cw.className = 'm-card' + (state.mode === 2 ? ' winter-act' : '');
    cs.className = 'm-card' + (state.mode === 1 ? ' summer-act' : '');
    document.getElementById('vWinterSub').innerText = state.mode === 2 ? 'Aktif • Kalorifer+Su' : 'Kalorifer + Su';
    document.getElementById('vWinterSub').style.color = state.mode === 2 ? '#38bdf8' : '#8fa3bf';
    document.getElementById('vSummerSub').innerText = state.mode === 1 ? 'Aktif • Sadece Su' : 'Sadece Sıcak Su';
    document.getElementById('vSummerSub').style.color = state.mode === 1 ? '#fb923c' : '#8fa3bf';
    document.getElementById('chWinter').innerText = state.mode === 2 ? '✓' : '›';
    document.getElementById('chWinter').style.color = state.mode === 2 ? '#38bdf8' : '#64748b';
    document.getElementById('chSummer').innerText = state.mode === 1 ? '✓' : '›';
    document.getElementById('chSummer').style.color = state.mode === 1 ? '#fb923c' : '#64748b';
  }
}

function toggleManual() {
  const sw = document.getElementById('swManual');
  sw.checked = !sw.checked;
  onManualSwitch();
}
function onManualSwitch() {
  state.manual = document.getElementById('swManual').checked;
  lockControl(4000);
  renderManualUI();
  if (!isCloudMode) {
    fetch(`/api/set?manual=${state.manual ? 1 : 0}`)
      .then(() => { lockUntil = 0; setTimeout(fetchStatus, 350); })
      .catch(() => { isCloudMode = true; mqPubCmd(`MAN:${state.manual ? 1 : 0}`); });
  } else {
    mqPubCmd(`MAN:${state.manual ? 1 : 0}`);
  }
}
function renderManualUI() {
  const cm = document.getElementById('cardManual');
  const mt = document.getElementById('vManTxt');
  document.getElementById('swManual').checked = state.manual;
  if (cm) cm.className = 'm-card' + (state.manual ? ' manual-act' : '');
  if (mt) {
    mt.innerText = state.manual ? 'eBUS Kapalı (Panel)' : 'eBUS Aktif';
    mt.style.color = state.manual ? '#fbbf24' : '#8fa3bf';
  }
}

function toggleBoost() {
  const sw = document.getElementById('swBoost');
  sw.checked = !sw.checked;
  onBoostSwitch();
}
function onBoostSwitch() {
  lockUntil = Date.now() + 2500;
  state.boost = document.getElementById('swBoost').checked;
  renderBoostUI(state.boost ? 45 : 0);
  if (!isCloudMode) {
    fetch(`/api/set?boost=${state.boost ? 1 : 0}`)
      .then(() => { lockUntil = 0; setTimeout(fetchStatus, 350); })
      .catch(() => { isCloudMode = true; mqPubCmd(`BST:${state.boost ? 1 : 0}`); });
  } else {
    mqPubCmd(`BST:${state.boost ? 1 : 0}`);
  }
}
function renderBoostUI(rem) {
  const cb = document.getElementById('cardBoost');
  const bt = document.getElementById('vBoostTxt');
  const sw = document.getElementById('swBoost');
  if (sw) sw.checked = !!state.boost;
  if (cb) cb.className = 'm-card' + (state.boost ? ' boost-act' : '');
  if (bt) {
    bt.innerText = state.boost ? `Aktif • ${rem || 45} dk` : '60°C • 45 dk';
    bt.style.color = state.boost ? '#fb923c' : '#8fa3bf';
  }
}

function toggleEco() {
  const sw = document.getElementById('swEco');
  sw.checked = !sw.checked;
  onEcoSwitch();
}
function onEcoSwitch() {
  lockUntil = Date.now() + 2500;
  state.eco = document.getElementById('swEco').checked;
  document.getElementById('vEcoTxt').innerText = state.eco ? 'Aktif (9 kW)' : 'Kapalı';
  document.getElementById('vEcoTxt').style.color = state.eco ? '#4ade80' : '#8fa3bf';
  if (!isCloudMode) {
    fetch(`/api/set?eco=${state.eco ? 1 : 0}`)
      .then(() => { lockUntil = 0; setTimeout(fetchStatus, 350); })
      .catch(() => { isCloudMode = true; mqPubCmd(`ECO:${state.eco ? 1 : 0}`); });
  } else {
    mqPubCmd(`ECO:${state.eco ? 1 : 0}`);
  }
}

function onGuardToggle() {
  lockUntil = Date.now() + 2500;
  const g = document.getElementById('swGuard').checked ? 1 : 0;
  if (!isCloudMode) fetch(`/api/set?guard=${g}`);
  else mqPubCmd(`GRD:${g}`);
}
function onRoomToggle() {
  lockUntil = Date.now() + 2500;
  const nextSmart = document.getElementById('swRoom').checked;
  if (nextSmart && !state.smart) {
    state.savedFlowBeforeSmart = state.flowSet;
    if (state.flowSet < 45) {
      state.flowSet = 45;
      document.getElementById('vFlowSet').innerText = state.flowSet;
      setArc('arcFlow', state.flowSet, 30, 72);
    }
  } else if (!nextSmart && state.smart) {
    if (state.savedFlowBeforeSmart !== undefined && state.savedFlowBeforeSmart !== null) {
      state.flowSet = Math.max(30, Math.min(72, Math.round(state.savedFlowBeforeSmart)));
      document.getElementById('vFlowSet').innerText = state.flowSet;
      setArc('arcFlow', state.flowSet, 30, 72);
    }
  }
  state.smart = nextSmart;
  if (!isCloudMode) fetch(`/api/set?smart=${state.smart ? 1 : 0}&rset=${state.roomSet}`);
  else sendSettings();
}
function tapRoom(e, d) { e.preventDefault(); e.stopPropagation(); lastTouchMs = Date.now(); stepRoom(d, true); }
function stepRoom(d, fromTouch) {
  if (!fromTouch && (Date.now() - lastTouchMs < 450)) return;
  lockUntil = Date.now() + 2500;
  state.roomSet = Math.max(16.0, Math.min(28.0, Math.round((state.roomSet + d) * 2) / 2));
  document.getElementById('mRoomSet').innerText = state.roomSet.toFixed(1) + ' °C';
  clearTimeout(pendingTimer);
  pendingTimer = setTimeout(() => {
    if (!isCloudMode) fetch(`/api/set?rset=${state.roomSet}`);
    else sendSettings();
  }, 220);
}

function sendSettings() {
  const eco = state.eco ? 1 : 0;
  const sm = state.smart ? 1 : 0;
  if (!isCloudMode) {
    fetch(`/api/set?mode=${state.mode}&flow=${state.flowSet}&dhw=${state.dhwSet}&eco=${eco}&smart=${sm}&rset=${state.roomSet}`)
      .catch(() => { isCloudMode = true; sendSettings(); });
  } else {
    mqPubCmd(`SET:${state.mode}:${state.flowSet}:${state.dhwSet}:${state.roomSet}:21.5:${sm}:${eco}`);
  }
}

function resetBoiler() {
  if (!confirm('Kombiye RESET komutu gönderilsin mi?')) return;
  if (!isCloudMode) fetch('/api/reset');
  else mqPubCmd('RESET');
  closeAll();
}
function resetRuntime() {
  if (!confirm('Sadece bugünkü GÜNLÜK sayaç sıfırlansın mı? (Geçmiş gün/ay/yıl korunur)')) return;
  if (!isCloudMode) fetch('/api/reset_runtime').then(() => fetchStatus());
  else mqPubCmd('RST_RUN');
}
function resetTotalGas() {
  if (!confirm('YILLIK, aylık ve tüm doğalgaz takvim geçmişi tamamen sıfırlansın mı?')) return;
  if (!isCloudMode) fetch('/api/reset_gas_total').then(() => fetchStatus());
  else mqPubCmd('RST_TOT');
}
function cmdAction(url) {
  if (!isCloudMode) fetch(url);
  else mqPubCmd('POLL');
}
let srvTapCnt = 0, srvTapTimer = null;
function tapServiceGate() {
  srvTapCnt++;
  clearTimeout(srvTapTimer);
  if (srvTapCnt >= 3) {
    srvTapCnt = 0;
    closeAll();
    document.getElementById('inSrvPin').value = '';
    document.getElementById('srvAuthMsg').innerText = '';
    openModal('mSrvAuth');
    setTimeout(() => document.getElementById('inSrvPin').focus(), 150);
  } else {
    srvTapTimer = setTimeout(() => { srvTapCnt = 0; }, 1800);
  }
}
function checkServicePin() {
  const p = document.getElementById('inSrvPin').value.trim();
  const msg = document.getElementById('srvAuthMsg');
  if (!p) { msg.innerText = 'Lütfen şifre girin.'; return; }
  if (isCloudMode) {
    const exp = localStorage.getItem('torun_spin') || '2026';
    if (p === exp) { closeAll(); openModal('mService'); }
    else { msg.innerText = '❌ Hatalı servis şifresi!'; }
    return;
  }
  fetch('/api/srv_auth?pin=' + encodeURIComponent(p))
    .then(r => {
      if (r.ok) { localStorage.setItem('torun_spin', p); closeAll(); openModal('mService'); }
      else { msg.innerText = '❌ Hatalı servis şifresi!'; }
    })
    .catch(() => { msg.innerText = '❌ Doğrulama başarısız.'; });
}
function saveServicePin() {
  const np = document.getElementById('inNewPin').value.trim();
  const msg = document.getElementById('srvPinMsg');
  if (np.length < 4) { msg.style.color = '#ef4444'; msg.innerText = 'En az 4 hane girin.'; return; }
  localStorage.setItem('torun_spin', np);
  if (isCloudMode) { msg.style.color = '#4ade80'; msg.innerText = 'Yerel kaydedildi (Cihaz için yerel ağda değiştirin).'; return; }
  fetch('/api/srv_pin?pin=' + encodeURIComponent(np))
    .then(r => r.text())
    .then(t => { msg.style.color = '#4ade80'; msg.innerText = t; document.getElementById('inNewPin').value = ''; });
}
function runCompatWizard() {
  const btn = document.getElementById('btnDiag');
  const box = document.getElementById('diagBox');
  if (isCloudMode) {
    box.style.display = 'block';
    box.style.borderColor = '#f59e0b';
    box.innerHTML = '<b>⚠️ Yerel Bağlantı Gerekli</b><br>Kombi tarama asistanı cihazın kendi Wi-Fi ağı (<b>TORUN_AKILLI_KONTROL</b> veya <b>192.168.0.220</b>) üzerinden <b>internetsiz</b> çalışır.';
    return;
  }
  btn.disabled = true;
  btn.innerText = '⏳ Kombi taranıyor (3-5 sn)...';
  box.style.display = 'block';
  box.style.borderColor = '#38bdf8';
  box.innerHTML = 'eBUS sinyali, anakart kimliği ve servis haritası test ediliyor...';
  fetch('/api/diagnose')
    .then(r => r.json())
    .then(d => {
      const col = d.level === 'green' ? '#22c55e' : (d.level === 'yellow' ? '#f59e0b' : '#ef4444');
      box.style.borderColor = col;
      box.innerHTML =
        `<div style="font-weight:800;font-size:0.84rem;color:${col};margin-bottom:5px;">${d.title}</div>` +
        `<div style="color:#cbd5e1;margin-bottom:8px;">${d.summary}</div>` +
        `<div style="color:#94a3b8;font-size:0.72rem;border-top:1px solid rgba(148,163,184,0.15);padding-top:6px;">` +
        `${d.busOk ? '✅' : '❌'} eBUS Hattı (${d.pol})<br>` +
        `${d.idOk ? '✅' : '❌'} Kimlik: <b>${d.mfg}</b> • ${d.model} (SW:${d.sw} HW:${d.hw})<br>` +
        `${d.stOk ? '✅' : '❌'} Canlı Okuma (B5 11) &nbsp;|&nbsp; ${d.ctrlOk ? '✅' : '❌'} Kontrol (B5 10)<br>` +
        `${d.prof > 0 ? '✅' : '⚠️'} Harita: <b>${d.profName}</b><br>` +
        `📊 ${d.vals}</div>`;
      fetchStatus();
    })
    .catch(() => {
      box.style.borderColor = '#ef4444';
      box.innerHTML = '❌ Cihaza ulaşılamadı. Bağlantıyı kontrol edip tekrar deneyin.';
    })
    .finally(() => {
      btn.disabled = false;
      btn.innerText = '🔎 Kombiyi Tara & Otomatik Ayarla';
    });
}
function saveCloudKey() {
  const k = document.getElementById('inCloudKey').value.trim();
  localStorage.setItem('torun_ckey', k);
  if (!isCloudMode) {
    fetch(`/api/cloud_save?key=${encodeURIComponent(k)}`).then(r => r.text()).then(t => { document.getElementById('cloudMsg').innerText = t; });
  } else {
    document.getElementById('cloudMsg').innerText = 'Kaydedildi: ' + k;
  }
}
function saveGsmApn() {
  const apn = document.getElementById('inGsmApn').value.trim() || 'internet';
  if (!isCloudMode) {
    fetch(`/api/gsm_cfg?apn=${encodeURIComponent(apn)}`).then(() => fetchStatus());
  }
}
let gsmTestActive = false;
function toggleGsmTest() {
  gsmTestActive = !gsmTestActive;
  if (!isCloudMode) {
    fetch(`/api/gsm_cfg?test=${gsmTestActive ? 1 : 0}`).then(() => setTimeout(fetchStatus, 1000));
  }
}
function uploadOtaBin(ev) {
  ev.preventDefault();
  if (window.location.protocol === 'file:') {
    alert('OTA .bin yüklemesi yalnızca cihazın yerel ağından (192.168.4.1 veya 192.168.0.220) yapılabilir.');
    return false;
  }
  const fi = document.getElementById('otaFile');
  if (!fi || !fi.files || !fi.files[0]) { alert('Lütfen bir .bin dosyası seçin.'); return false; }
  const btn = document.getElementById('btnOta');
  const wrap = document.getElementById('otaProgWrap');
  const bar = document.getElementById('otaProgBar');
  const st = document.getElementById('otaStatus');
  btn.disabled = true; btn.innerText = '⏳ Yükleniyor...';
  wrap.style.display = 'block'; bar.style.width = '0%';
  st.style.color = '#38bdf8'; st.innerText = 'Dosya gönderiliyor...';
  const fd = new FormData();
  fd.append('update', fi.files[0]);
  const xhr = new XMLHttpRequest();
  xhr.open('POST', '/update', true);
  xhr.timeout = 120000;
  xhr.upload.onprogress = (e) => {
    if (e.lengthComputable) {
      const pct = Math.round((e.loaded / e.total) * 100);
      bar.style.width = pct + '%';
      st.innerText = `Yükleniyor: %${pct} (${(e.loaded/1024).toFixed(0)} / ${(e.total/1024).toFixed(0)} KB)`;
    }
  };
  xhr.onload = () => {
    btn.disabled = false; btn.innerText = '⬆️ .bin Yazılımını Yükle';
    if (xhr.status === 200) {
      bar.style.width = '100%';
      st.style.color = '#4ade80';
      st.innerText = '✅ Güncelleme başarılı! Cihaz yeniden başlatılıyor...';
      setTimeout(() => location.reload(), 5000);
    } else {
      st.style.color = '#f87171';
      st.innerText = '❌ Yükleme hatası: ' + (xhr.responseText ? xhr.responseText.replace(/<[^>]+>/g,'') : xhr.status);
    }
  };
  xhr.onerror = xhr.ontimeout = () => {
    btn.disabled = false; btn.innerText = '⬆️ .bin Yazılımını Yükle';
    st.style.color = '#f87171';
    st.innerText = '❌ Bağlantı koptu veya zaman aşımı. Cihazın yerel Wi-Fi ağına bağlı olduğunuzdan emin olun.';
  };
  xhr.send(fd);
  return false;
}

function scanWifi() {
  if (window.location.protocol === 'file:') { alert('Yalnızca yerel ağda (192.168.4.1 veya 192.168.0.220) taranabilir.'); return; }
  const btn = document.getElementById('btnScan'); const list = document.getElementById('wifiList');
  btn.disabled = true; btn.innerText = '⏳ Taranıyor...'; list.innerHTML = '';
  fetch('/api/wifi_scan').then(r => { if (!r.ok) throw new Error('HTTP ' + r.status); return r.json(); }).then(arr => {
    btn.disabled = false; btn.innerText = '🔍 Wi-Fi Ağlarını Tara';
    if (!Array.isArray(arr) || arr.length === 0) {
      list.innerHTML = '<div style="font-size:0.78rem;color:#94a3b8;padding:6px;">Yakında Wi-Fi ağı bulunamadı. Tekrar deneyin.</div>';
      return;
    }
    arr.forEach(net => {
      const div = document.createElement('div'); div.className = 'wifi-item';
      const sSpan = document.createElement('span'); const b = document.createElement('b'); b.textContent = net.ssid; sSpan.appendChild(b);
      const rSpan = document.createElement('span'); rSpan.style.color = '#38bdf8'; rSpan.textContent = net.rssi + ' dBm';
      div.appendChild(sSpan); div.appendChild(rSpan);
      div.onclick = () => { document.getElementById('inSsid').value = net.ssid; };
      list.appendChild(div);
    });
  }).catch(() => {
    btn.disabled = false; btn.innerText = '🔍 Wi-Fi Ağlarını Tara';
    list.innerHTML = '<div style="font-size:0.78rem;color:#f87171;padding:6px;">Tarama başarısız oldu. Yerel bağlantıdan tekrar deneyin.</div>';
  });
}
function saveWifi() {
  const s = encodeURIComponent(document.getElementById('inSsid').value.trim());
  const p = encodeURIComponent(document.getElementById('inPass').value);
  if (!s) return;
  fetch(`/api/wifi_save?ssid=${s}&pass=${p}`).then(r => r.text()).then(t => { document.getElementById('wifiMsg').innerText = t; });
}

function fmtTime() {
  const n = new Date();
  return n.toLocaleDateString('tr-TR') + ' ' + n.toLocaleTimeString('tr-TR', { hour:'2-digit', minute:'2-digit', second:'2-digit' });
}
function fmtRun(sec) {
  const h = Math.floor(sec / 3600), m = Math.floor((sec % 3600) / 60);
  return h > 0 ? `${h} sa ${m} dk` : `${m} dk`;
}

// ===== iPHONE TAKVİM STİLİ DOĞALGAZ TÜKETİM TAKVİMİ (m³) =====
const TR_MONS  = ['Ocak','Şubat','Mart','Nisan','Mayıs','Haziran','Temmuz','Ağustos','Eylül','Ekim','Kasım','Aralık'];
const TR_SHORT = ['OCA','ŞUB','MAR','NİS','MAY','HAZ','TEM','AĞU','EYL','EKİ','KAS','ARA'];
const TR_INI   = ['O','Ş','M','N','M','H','T','A','E','E','K','A'];
let gasCalData = null, calTab = 'D', calViewOffset = 0, calSelDay = 0, gasPrice = 10.0;
function fmtTL(m3) { return (m3 * gasPrice).toFixed(2) + ' ₺'; }
function saveGasPrice() {
  const raw = document.getElementById('inGasPrice').value.replace(',', '.').trim();
  const v = parseFloat(raw);
  const msg = document.getElementById('priceMsg');
  if (isNaN(v) || v < 0.1 || v > 500) { msg.style.color = '#ef4444'; msg.innerText = 'Geçerli fiyat girin!'; return; }
  gasPrice = v;
  localStorage.setItem('torun_gprice', v.toFixed(2));
  document.getElementById('inGasPrice').value = v.toFixed(2);
  msg.style.color = '#4ade80'; msg.innerText = '✓ Kaydedildi';
  setTimeout(() => { msg.innerText = ''; }, 2500);
  if (!isCloudMode) fetch(`/api/set?gprice=${v.toFixed(2)}`).then(() => fetchStatus());
  else mqPubCmd(`PRC:${v.toFixed(2)}`);
  renderGasCal();
}

function openGasCal() {
  closeAll();
  calViewOffset = 0;
  if (!gasCalData) {
    try { const c = localStorage.getItem('torun_gcal'); if (c) gasCalData = JSON.parse(c); } catch(e){}
  }
  openModal('mGasCal');
  renderGasCal();
  if (!isCloudMode) {
    fetch('/api/gas_cal').then(r => r.json()).then(d => {
      gasCalData = d;
      localStorage.setItem('torun_gcal', JSON.stringify(d));
      renderGasCal();
    }).catch(() => {});
  } else {
    mqPubCmd('GCAL');
  }
}
function setCalTab(t) {
  calTab = t; calViewOffset = 0;
  ['D','M','Y'].forEach(k => document.getElementById('seg' + k).className = (k === t ? 'act' : ''));
  renderGasCal();
}
function shiftCal(delta) {
  if (calTab === 'D') calViewOffset = Math.max(-1, Math.min(0, calViewOffset + delta));
  else if (calTab === 'M') calViewOffset = Math.max(-1, Math.min(0, calViewOffset + delta));
  renderGasCal();
}
function selectCalDay(d) { calSelDay = d; renderGasCal(); }
function jumpMonthToDaily(mIdx) {
  if (!gasCalData) return;
  if (calViewOffset === 0 && mIdx + 1 === gasCalData.m) { calTab = 'D'; calViewOffset = 0; setCalTab('D'); }
  else if (calViewOffset === 0 && (gasCalData.y * 100 + mIdx + 1) === gasCalData.prevYM) {
    calTab = 'D';
    ['D','M','Y'].forEach(k => document.getElementById('seg' + k).className = (k === 'D' ? 'act' : ''));
    calViewOffset = -1; calSelDay = 1; renderGasCal();
  }
}
function renderGasCal() {
  const el = document.getElementById('calBody');
  if (!el) return;
  const now = new Date();
  const g = gasCalData || {
    y: now.getFullYear(), m: now.getMonth() + 1, d: now.getDate(),
    curYM: now.getFullYear() * 100 + (now.getMonth() + 1),
    prevYM: now.getFullYear() * 100 + (now.getMonth() || 12),
    pYear: now.getFullYear() - 1,
    day: 0, mon: 0, yr: 0, tot: 0,
    days: new Array(31).fill(0), pDays: new Array(31).fill(0),
    mons: new Array(12).fill(0), pMons: new Array(12).fill(0)
  };

  if (calTab === 'D') {
    const isPrev = (calViewOffset === -1);
    const vYear = isPrev ? Math.floor(g.prevYM / 100) : g.y;
    const vMon  = isPrev ? (g.prevYM % 100) : g.m;
    const arr   = isPrev ? g.pDays : g.days;
    const dim   = new Date(vYear, vMon, 0).getDate();
    let firstWd = new Date(vYear, vMon - 1, 1).getDay();
    firstWd = (firstWd === 0) ? 6 : (firstWd - 1); // Pazartesi = 0
    if (!calSelDay || calSelDay > dim) calSelDay = isPrev ? 1 : g.d;
    const maxV = Math.max(0.5, ...arr.slice(0, dim));
    const monSum = arr.slice(0, dim).reduce((a, b) => a + b, 0);
    const activeDays = arr.slice(0, dim).filter(v => v > 0.005).length || 1;

    let h = `<div class="cal-nav">` +
      `<button type="button" class="cal-nav-btn" onclick="shiftCal(-1)" ${isPrev ? 'style="opacity:0.35"' : ''}>‹</button>` +
      `<div class="cal-nav-title">${TR_MONS[vMon - 1]} ${vYear}</div>` +
      `<button type="button" class="cal-nav-btn" onclick="shiftCal(1)" ${!isPrev ? 'style="opacity:0.35"' : ''}>›</button>` +
      `</div>` +
      `<div class="cal-wd"><span>Pzt</span><span>Sal</span><span>Çar</span><span>Per</span><span>Cum</span><span>Cmt</span><span>Paz</span></div>` +
      `<div class="cal-grid">`;
    for (let e = 0; e < firstWd; e++) h += `<div class="cal-cell empty"></div>`;
    for (let d = 1; d <= dim; d++) {
      const v = arr[d - 1] || 0;
      const isToday = (!isPrev && d === g.d);
      const isSel   = (d === calSelDay);
      const pct = Math.min(1, v / maxV);
      const dotCol = v <= 0.005 ? '#1e293b' : (pct < 0.4 ? '#38bdf8' : (pct < 0.75 ? '#fbbf24' : '#f97316'));
      h += `<div class="cal-cell${isToday ? ' today' : ''}${isSel ? ' sel' : ''}" onclick="selectCalDay(${d})">` +
           `<div class="cal-num">${d}</div>` +
           `<div class="cal-m3${v <= 0.005 ? ' zero' : ''}">${v > 0.005 ? v.toFixed(v < 10 ? 1 : 0) : '–'}</div>` +
           `<div class="cal-dot" style="background:${dotCol}"></div></div>`;
    }
    h += `</div>`;
    const selVal = arr[calSelDay - 1] || 0;
    const share = monSum > 0.005 ? Math.round((selVal / monSum) * 100) : 0;
    h += `<div class="cal-detail">` +
      `<div><div style="font-size:0.72rem;color:#94a3b8;">Seçili Gün</div>` +
      `<div style="font-size:0.95rem;font-weight:900;color:#f8fafc;">${calSelDay} ${TR_MONS[vMon - 1]} ${vYear}</div>` +
      `<div style="font-size:0.68rem;color:#38bdf8;margin-top:2px;">Ay: <b>${monSum.toFixed(2)} m³</b> (${fmtTL(monSum)})</div></div>` +
      `<div style="text-align:right;"><div style="font-size:1.2rem;font-weight:900;color:#fbbf24;">${selVal.toFixed(2)} <span style="font-size:0.7rem;">m³</span></div>` +
      `<div style="font-size:0.82rem;font-weight:900;color:#4ade80;">${fmtTL(selVal)}</div>` +
      `<div style="font-size:0.62rem;color:#94a3b8;">Ayın %${share}'i</div></div></div>`;
    el.innerHTML = h;
  } else if (calTab === 'M') {
    const isPrev = (calViewOffset === -1);
    const vYear  = isPrev ? g.pYear : g.y;
    const arr    = isPrev ? g.pMons : g.mons;
    const maxV   = Math.max(1.0, ...arr);
    const yrSum  = arr.reduce((a, b) => a + b, 0);
    let h = `<div class="cal-nav">` +
      `<button type="button" class="cal-nav-btn" onclick="shiftCal(-1)" ${isPrev ? 'style="opacity:0.35"' : ''}>‹</button>` +
      `<div class="cal-nav-title">${vYear} Aylık Tüketim</div>` +
      `<button type="button" class="cal-nav-btn" onclick="shiftCal(1)" ${!isPrev ? 'style="opacity:0.35"' : ''}>›</button>` +
      `</div><div class="mon-grid">`;
    for (let i = 0; i < 12; i++) {
      const v = arr[i] || 0;
      const isCur = (!isPrev && i + 1 === g.m);
      const w = v > 0.005 ? Math.max(8, Math.round((v / maxV) * 100)) : 0;
      h += `<div class="mon-cell${isCur ? ' cur' : ''}" onclick="jumpMonthToDaily(${i})">` +
           `<div class="mon-name">${TR_MONS[i]}</div>` +
           `<div class="mon-val${v <= 0.005 ? ' zero' : ''}">${v.toFixed(2)} <span style="font-size:0.62rem;">m³</span></div>` +
           `<div style="font-size:0.64rem;font-weight:800;color:${v > 0.005 ? '#4ade80' : '#475569'};margin-bottom:4px;">${fmtTL(v)}</div>` +
           `<div class="mon-bar-bg"><div class="mon-bar-fg" style="width:${w}%"></div></div></div>`;
    }
    h += `</div><div class="cal-detail">` +
      `<div><div style="font-size:0.74rem;color:#94a3b8;">${vYear} Yılı Toplamı</div>` +
      `<div style="font-size:0.68rem;color:#38bdf8;margin-top:2px;">Detay için aya dokunun</div></div>` +
      `<div style="text-align:right;"><div style="font-size:1.15rem;font-weight:900;color:#fbbf24;">${yrSum.toFixed(2)} <span style="font-size:0.72rem;">m³</span></div>` +
      `<div style="font-size:0.86rem;font-weight:900;color:#4ade80;">${fmtTL(yrSum)}</div></div></div>`;
    el.innerHTML = h;
  } else {
    const curSum  = g.mons.reduce((a, b) => a + b, 0);
    const prevSum = g.pMons.reduce((a, b) => a + b, 0);
    const maxV    = Math.max(1.0, ...g.mons);
    let peakIdx = 0;
    for (let i = 1; i < 12; i++) if (g.mons[i] > g.mons[peakIdx]) peakIdx = i;
    const actMons = g.mons.filter(v => v > 0.005).length || 1;
    let h = `<div class="cal-detail" style="margin-top:0;">` +
      `<div><div style="font-size:0.74rem;color:#94a3b8;">${g.y} Yılı Doğalgaz</div>` +
      `<div style="font-size:1.3rem;font-weight:900;color:#fbbf24;margin-top:2px;">${curSum.toFixed(2)} <span style="font-size:0.76rem;">m³</span></div>` +
      `<div style="font-size:0.95rem;font-weight:900;color:#4ade80;">${fmtTL(curSum)}</div>` +
      `<div style="font-size:0.66rem;color:#38bdf8;margin-top:3px;">Ort: <b>${(curSum / actMons).toFixed(2)} m³/ay</b> • Zirve: <b>${TR_MONS[peakIdx]}</b></div></div>` +
      `<div style="text-align:right;"><div style="font-size:0.68rem;color:#94a3b8;">${g.pYear} Yılı</div>` +
      `<div style="font-size:0.95rem;font-weight:800;color:#cbd5e1;">${prevSum.toFixed(2)} m³</div>` +
      `<div style="font-size:0.74rem;font-weight:800;color:#4ade80;">${fmtTL(prevSum)}</div>` +
      `<div style="font-size:0.62rem;color:#64748b;margin-top:4px;">Sayaç: ${g.tot.toFixed(2)} m³</div></div></div>` +
      `<div class="yr-bars">`;
    for (let i = 0; i < 12; i++) {
      const v = g.mons[i] || 0;
      const pct = v > 0.005 ? Math.max(8, Math.round((v / maxV) * 86)) : 0;
      h += `<div class="yr-col"><div class="yr-val">${v > 0.05 ? v.toFixed(v < 10 ? 1 : 0) : ''}</div>` +
           `<div class="yr-bar${v <= 0.005 ? ' zero' : ''}" style="height:${pct}%"></div>` +
           `<div class="yr-lbl" style="${i + 1 === g.m ? 'color:#f87171;' : ''}">${TR_INI[i]}</div></div>`;
    }
    h += `</div>`;
    el.innerHTML = h;
  }
}

function applyUI(d, viaCloud) {
  let nowLocked = Date.now() < lockUntil;
  if (nowLocked && expectedState) {
    const confirmed = (d.mode === expectedState.mode &&
      Math.round(d.flowSet) === expectedState.flowSet &&
      Math.round(d.dhwSet) === expectedState.dhwSet &&
      !!d.eco === expectedState.eco &&
      !!d.smart === expectedState.smart &&
      !!d.manual === expectedState.manual);
    if (confirmed) {
      lockUntil = 0;
      expectedState = null;
      nowLocked = false;
    }
  }
  if (!nowLocked) {
    expectedState = null;
    state.mode = d.mode;
    if (d.mode > 0) state.lastOnMode = d.mode;
    state.flowSet = Math.round(d.flowSet);
    state.dhwSet = Math.round(d.dhwSet);
    state.eco = d.eco;
    state.boost = !!d.boost;
    state.manual = !!d.manual;
    renderManualUI();
    renderBoostUI(d.boostRem || 0);
    document.getElementById('vFlowSet').innerText = state.flowSet;
    document.getElementById('vDhwSet').innerText = state.dhwSet;
    setArc('arcFlow', state.flowSet, 30, 72);
    setArc('arcDhw', state.dhwSet, 35, 60);
    document.getElementById('swEco').checked = state.eco;
    document.getElementById('vEcoTxt').innerText = state.eco ? (d.ecoRest ? 'Pompa Dinleniyor' : `Aktif (${d.d00Kw || 9} kW)`) : 'Kapalı';
    document.getElementById('vEcoTxt').style.color = state.eco ? '#4ade80' : '#8fa3bf';
    state.smart = !!d.smart;
    if (d.sFlowSm !== undefined) state.savedFlowBeforeSmart = Math.round(d.sFlowSm);
    if (d.roomSet) state.roomSet = d.roomSet;
    document.getElementById('swRoom').checked = state.smart;
    if (d.guardEn !== undefined) document.getElementById('swGuard').checked = !!d.guardEn;
    document.getElementById('mRoomSet').innerText = state.roomSet.toFixed(1) + ' °C';
    renderPowerUI();
  }

  // Hero status
  const sc = document.getElementById('stCircle');
  const stT = document.getElementById('stTitle');
  const stS = document.getElementById('stSub');
  if (d.fault) {
    sc.className = 'st-circle err';
    stT.innerText = 'Kombi Arızalı';
    stS.innerText = d.errCode + ' • ' + d.errTxt;
  } else if (d.mode === 0) {
    sc.className = 'st-circle off';
    stT.innerText = 'Kombi Kapalı';
    stS.innerText = 'Kombi Donma Koruması Aktif';
  } else {
    sc.className = 'st-circle';
    const isDhwTap = !!d.dhwAct || [10, 11, 13, 14].includes(d.sCode);
    stT.innerText = d.flame ? 'Kombi Yanıyor' : 'Kombi Hazır';
    stS.innerText = isDhwTap ? '🚿 Sıcak Su Kullanılıyor' : (d.frostAct ? '🛡️ Kombi Donma Koruması (37°C)' : (d.manual ? 'Manuel Mod (Kombi Paneli)' : (d.boost ? `🔥 Hızlı Isıtma (${d.boostRem || 45} dk)` : (d.mode === 1 ? 'Yaz Modu (Sıcak Su)' : (d.ecoRest ? '🌿 Tasarruf • Pompa Dinleniyor' : (d.eco ? 'Eco Tasarruf Çalışması' : 'Normal Çalışma'))))));
  }

  document.getElementById('svgLcd').textContent = (d.flow > 0 ? d.flow.toFixed(0) : state.flowSet) + '°';
  document.getElementById('vFlame').innerText = d.flame ? 'Var' : 'Yok';
  document.getElementById('vFlame').className = 'hm-val ' + (d.flame ? 'c-green' : 'c-muted');
  document.getElementById('svgFlame').style.fill = d.flame ? '#f97316' : '#475569';
  const modVal = d.flame ? (d.mod || 0) : 0;
  const vModEl = document.getElementById('vMod');
  vModEl.innerText = '%' + modVal;
  const bars = modVal <= 0 ? 0 : (modVal <= 25 ? 1 : (modVal <= 50 ? 2 : (modVal <= 75 ? 3 : 4)));
  const bCol = bars === 0 ? '#64748b' : (bars === 1 ? '#38bdf8' : (bars === 2 ? '#4ade80' : (bars === 3 ? '#fbbf24' : '#f97316')));
  vModEl.style.color = bCol;
  for (let i = 1; i <= 4; i++) {
    const el = document.getElementById('mb' + i);
    if (el) el.setAttribute('fill', i <= bars ? bCol : '#334155');
  }
  const svgM = document.getElementById('svgMod');
  if (svgM) svgM.style.filter = bars > 0 ? `drop-shadow(0 0 5px ${bCol})` : 'none';
  document.getElementById('vPress').innerText = d.press.toFixed(1) + ' bar';
  if (d.gasDay !== undefined) {
    document.getElementById('vGasDay').innerText = d.gasDay.toFixed(2) + 'm³';
    document.getElementById('mGasDay').innerText = d.gasDay.toFixed(3) + ' m³';
    document.getElementById('mGasTot').innerText = (d.gasTot || 0).toFixed(2) + ' m³';
    document.getElementById('mGasRate').innerText = `${(d.gasRate || 0).toFixed(2)} m³/sa (${(d.curKw || 0).toFixed(1)} kW)`;
    document.getElementById('mD00').innerText = (d.d00Kw || 20) + ' kW';
    if (d.gPrice && d.gPrice >= 0.1) {
      gasPrice = d.gPrice;
      const gpEl = document.getElementById('inGasPrice');
      if (gpEl && document.activeElement !== gpEl) gpEl.value = gasPrice.toFixed(2);
    }
    const gm = (d.gasMon !== undefined) ? d.gasMon : d.gasDay;
    const gy = (d.gasYr  !== undefined) ? d.gasYr  : (d.gasTot || d.gasDay);
    const cd = document.getElementById('mCostDay'); if (cd) cd.innerText = fmtTL(d.gasDay);
    const cm = document.getElementById('mCostMon'); if (cm) cm.innerText = fmtTL(gm);
    const cy = document.getElementById('mCostYr');  if (cy) cy.innerText = fmtTL(gy);
    const cs = document.getElementById('mCalCardSub');
    if (cs) cs.innerText = `Gün: ${d.gasDay.toFixed(2)} • Ay: ${gm.toFixed(2)} • Yıl: ${gy.toFixed(2)} m³`;
    if (d.calM >= 1 && d.calM <= 12) {
      const bm = document.getElementById('calBadgeM'); if (bm) bm.innerText = TR_SHORT[d.calM - 1];
      const bd = document.getElementById('calBadgeD'); if (bd) bd.innerText = d.calD;
    }
  }

  document.getElementById('vFlowLive').innerText = d.flow > 0 ? ('Anlık ' + d.flow.toFixed(1) + '°C') : 'Beklemede';
  const dhwLiveEl = document.getElementById('vDhwLive');
  const isDhwOn = !!d.dhwAct || [10, 11, 13, 14].includes(d.sCode);
  if (isDhwOn && d.dhw > 0) {
    dhwLiveEl.innerText = '🚿 ' + d.dhw.toFixed(1) + '°C';
    dhwLiveEl.style.color = '#fb923c';
  } else if (d.dhw > 0) {
    dhwLiveEl.innerText = 'Anlık ' + d.dhw.toFixed(1) + '°C';
    dhwLiveEl.style.color = '#38bdf8';
  } else {
    dhwLiveEl.innerText = 'Hazır';
    dhwLiveEl.style.color = '#38bdf8';
  }

  // Fault code in Settings modal
  const ec = document.getElementById('vErrCode');
  if (ec) ec.innerText = d.errCode;
  document.getElementById('mErrCode').innerText = d.errCode;
  document.getElementById('mErrDesc').innerText = d.errTxt;
  document.getElementById('mStateCode').innerText = 'S.' + String(d.sCode || 0).padStart(2, '0');

  // Settings & Service details
  const mTxt = d.mode === 2 ? 'Kış Modu' : (d.mode === 1 ? 'Yaz Modu' : 'Kapalı');
  document.getElementById('vModeSub').innerText = mTxt + (d.wValid ? ` • ${d.out.toFixed(0)}°C` : '');
  document.getElementById('mCity').innerText = d.city;
  document.getElementById('mOut').innerText = d.wValid ? (d.out.toFixed(1) + ' °C') : '-- °C';
  document.getElementById('mFlowRet').innerText = `${d.flow.toFixed(1)} / ${d.ret.toFixed(1)} °C`;
  document.getElementById('mBDes').innerText = d.bFlowDes > 0 ? (d.bFlowDes.toFixed(0) + ' °C') : '-- °C';
  document.getElementById('mPump').innerText = d.pump ? 'AKTİF 💧' : 'DURUYOR';
  document.getElementById('mRun').innerText = fmtRun(d.runSec);
  if (d.roomOn) {
    const batStr = (d.roomBat >= 0) ? ` • 🔋%${d.roomBat}` : '';
    document.getElementById('mRoomSt').innerText = `🟢 Bağlı (${d.roomAge} sn önce)${batStr}`;
    document.getElementById('mRoomSt').style.color = '#4ade80';
    document.getElementById('mRoomVal').innerText = `${d.roomCur.toFixed(1)} °C / %${d.roomHum || 0}`;
  } else {
    document.getElementById('mRoomSt').innerText = 'Bekleniyor (Bağlı Değil)';
    document.getElementById('mRoomSt').style.color = '#94a3b8';
    document.getElementById('mRoomVal').innerText = '-- °C / --%';
  }
  if (d.mac) document.getElementById('mEspNow').innerText = `${d.mac} (CH ${d.ch})`;

  // SIM800L GSM Bilgi Kartı Güncellemesi
  const gBadge = document.getElementById('mGsmBadge');
  if (gBadge) {
    if (d.gsmGprs) {
      gBadge.innerText = '🟢 GPRS Bulut Aktif';
      gBadge.style.background = 'rgba(74,222,128,0.22)';
      gBadge.style.color = '#4ade80';
    } else if (d.gsmOk) {
      gBadge.innerText = d.gsmNet ? '🟢 SIM Hazır (Yedek)' : '🟡 Şebeke Aranıyor';
      gBadge.style.background = d.gsmNet ? 'rgba(56,189,248,0.18)' : 'rgba(251,191,36,0.18)';
      gBadge.style.color = d.gsmNet ? '#38bdf8' : '#fbbf24';
    } else {
      gBadge.innerText = '🔴 Modül Yok';
      gBadge.style.background = 'rgba(239,68,68,0.18)';
      gBadge.style.color = '#f87171';
    }
    const csqPct = d.gsmCsq > 0 && d.gsmCsq <= 31 ? Math.min(100, Math.round((d.gsmCsq / 31) * 100)) : 0;
    const opName = (d.gsmOp && d.gsmOp.length > 0) ? d.gsmOp : (d.gsmNet ? 'Şebeke Bağlı' : 'Operatör Yok');
    document.getElementById('mGsmOpSig').innerText = `${opName} • %${csqPct} (CSQ:${d.gsmCsq || 0})`;
    document.getElementById('mGsmImei').innerText = (d.gsmImei && d.gsmImei.length > 5) ? d.gsmImei : 'Okunuyor...';
    const vVolt = d.gsmMv ? (d.gsmMv / 1000).toFixed(2) + ' V' : '-- V';
    const viaTxt = d.netVia === 'GSM' ? '4.5G/GPRS Aktif' : (d.netVia === 'WIFI' ? 'Wi-Fi (GSM Yedekte)' : 'Beklemede');
    document.getElementById('mGsmVoltNet').innerText = `${vVolt} • ${viaTxt}`;
    const bTest = document.getElementById('btnGsmTest');
    if (bTest) {
      bTest.innerText = (d.netVia === 'GSM') ? 'Wi-Fi Dön' : 'GPRS Test';
      bTest.style.background = (d.netVia === 'GSM') ? '#f97316' : '#0284c7';
    }
  }

  document.getElementById('mSync').innerText = d.sync;
  document.getElementById('mHits').innerText = d.slaveHits;
  document.getElementById('mPol').innerText = `RX: ${d.rxInv ? 'TERS' : 'NORMAL'} | TX: ${d.txInv ? 'TERS' : 'NORMAL'}`;
  document.getElementById('mIp').innerText = d.ip;
  document.getElementById('mLog').innerText = d.log;
  document.getElementById('mHex').innerText = d.hex;

  const cOk = viaCloud || d.cloudOk;
  if (d.ckey && document.activeElement !== document.getElementById('inCloudKey')) {
    document.getElementById('inCloudKey').value = d.ckey;
  }
  document.getElementById('icCloud').setAttribute('class', cOk ? 'ic-ok' : 'ic-off');
  document.getElementById('dotCloud').className = 'dot-live' + (cOk ? '' : ' off');
  document.getElementById('vCloudTxt').innerText = viaCloud ? 'Bulut Tüneli' : (cOk ? 'Aktif' : 'Bekliyor');
  document.getElementById('dotConn').className = 'dot-live';
  document.getElementById('vConnTxt').innerText = viaCloud ? 'Bulut Çevrimiçi' : 'Çevrimiçi';
  document.getElementById('vLastUpd').innerText = 'Son Güncelleme: ' + fmtTime();
}

let inFlight = false;
function fetchStatus() {
  if (isCloudMode) {
    mqConnect();
    return;
  }
  if (inFlight) return;
  inFlight = true;
  const ctrl = new AbortController();
  const tm = setTimeout(() => ctrl.abort(), 1500);
  fetch('/api/status', { signal: ctrl.signal })
    .then(r => r.json())
    .then(d => applyUI(d, false))
    .catch(() => {
      document.getElementById('dotConn').className = 'dot-live off';
      document.getElementById('vConnTxt').innerText = 'Yeniden Bağlanıyor';
    })
    .finally(() => { clearTimeout(tm); inFlight = false; });
}

document.addEventListener('gesturestart', e => e.preventDefault(), { passive: false });
document.addEventListener('dblclick', e => e.preventDefault(), { passive: false });

// ==================== TÜRKÇE SESLİ KOMUT VE "HEY KOMBİ" SİSTEMİ ====================
let voiceRec = null;
let isListening = false;
let voiceAutoTimer = null;
let heyKombiEnabled = true;
let heyKombiAwakeUntil = 0;
let ttsSpeakingUntil = 0;
let manualOnceListening = false;

function speakTR(msg) {
  try {
    ttsSpeakingUntil = Date.now() + Math.min(2500, Math.max(850, msg.length * 55));
    if (window.AndroidVoice && typeof window.AndroidVoice.speak === 'function') {
      window.AndroidVoice.speak(msg);
      return;
    }
    if (!('speechSynthesis' in window)) return;
    window.speechSynthesis.cancel();
    const u = new SpeechSynthesisUtterance(msg);
    u.lang = 'tr-TR';
    u.rate = 1.02;
    const voices = window.speechSynthesis.getVoices ? window.speechSynthesis.getVoices() : [];
    const trVoice = voices.find(v => v.lang && v.lang.toLowerCase().startsWith('tr'));
    if (trVoice) u.voice = trVoice;
    u.onend = () => { ttsSpeakingUntil = Date.now() + 300; };
    window.speechSynthesis.speak(u);
  } catch (e) {}
}

function normalizeTurkishWordsToNumbers(txt) {
  let s = txt.toLocaleLowerCase('tr-TR');
  const tens = { 'yirmi': 20, 'otuz': 30, 'kırk': 40, 'kirk': 40, 'elli': 50, 'altmış': 60, 'altmis': 60, 'yetmiş': 70, 'yetmis': 70 };
  const ones = { 'bir': 1, 'iki': 2, 'üç': 3, 'uc': 3, 'dört': 4, 'dort': 4, 'beş': 5, 'bes': 5, 'altı': 6, 'alti': 6, 'yedi': 7, 'sekiz': 8, 'dokuz': 9 };
  for (const [tk, tv] of Object.entries(tens)) {
    for (const [ok, ov] of Object.entries(ones)) {
      s = s.replace(new RegExp('\\b' + tk + '\\s+' + ok + '\\b', 'g'), String(tv + ov));
    }
    s = s.replace(new RegExp('\\b' + tk + '\\b', 'g'), String(tv));
  }
  s = s.replace(/\bon\s+beş\b/g, '15').replace(/\bon\b/g, '10');
  for (const [ok, ov] of Object.entries(ones)) {
    s = s.replace(new RegExp('\\b' + ok + '\\b', 'g'), String(ov));
  }
  return s;
}

function processVoiceCommand(rawText) {
  if (!rawText || !rawText.trim()) return;
  const norm = normalizeTurkishWordsToNumbers(rawText.trim());
  const stEl = document.getElementById('vbStatus');
  const inEl = document.getElementById('vbInput');
  if (inEl) inEl.value = rawText.trim();

  const numMatch = norm.match(/\d+(?:[.,]\d+)?/);
  const numVal = numMatch ? parseFloat(numMatch[0].replace(',', '.')) : null;

  const isCloseCmd = /(kapat|kapa|söndür|sondur|durdur|iptal)/.test(norm);
  const isOpenCmd  = /(aç|ac|çalıştır|calistir|başlat|baslat|yak|aktif)/.test(norm);
  const isDownCmd  = /(kıs|kis|azalt|düşür|dusur|indir|soğut|sogut|aşağı|asagi)/.test(norm);
  const isUpCmd    = /(artır|arttir|yükselt|yukselt|çoğalt|cogalt|ısıt|isit|yukarı|yukari)/.test(norm) || (/(sıcak|sicak|derece|kalorifer|petek|su)/.test(norm) && /\b(aç|ac)\b/.test(norm) && !numVal);

  let reply = '';

  // 1) TASARRUF / ECO MODU
  if (/(tasarruf|eko|eco)/.test(norm)) {
    const target = isCloseCmd ? false : true;
    document.getElementById('swEco').checked = target;
    onEcoSwitch();
    reply = target ? 'Tasarruf modu açıldı.' : 'Tasarruf modu kapatıldı.';
  }
  // 2) HIZLI ISITMA / TURBO
  else if (/(hızlı|hizli|turbo|boost)/.test(norm)) {
    const target = isCloseCmd ? false : true;
    document.getElementById('swBoost').checked = target;
    onBoostSwitch();
    reply = target ? 'Hızlı ısıtma modu açıldı.' : 'Hızlı ısıtma kapatıldı.';
  }
  // 3) MANUEL MOD
  else if (/manuel/.test(norm)) {
    const target = isCloseCmd ? false : true;
    document.getElementById('swManual').checked = target;
    onManualSwitch();
    reply = target ? 'Manuel mod açıldı.' : 'Manuel mod kapatıldı, eBUS aktif.';
  }
  // 4) KIŞ / YAZ MODU
  else if (/(kış|kis\s+mod)/.test(norm)) {
    setMode(2);
    reply = 'Kış modu açıldı, kalorifer ve sıcak su aktif.';
  }
  else if (/yaz/.test(norm)) {
    setMode(1);
    reply = 'Yaz modu açıldı, sadece sıcak su aktif.';
  }
  // 5) SICAK SU / MUSLUK / DUŞ SICAKLIĞI
  else if (/(sıcak su|sicak su|musluk|banyo|duş|dus)/.test(norm)) {
    if (numVal !== null && numVal >= 30 && numVal <= 65 && !isDownCmd && !isUpCmd) {
      const target = Math.max(35, Math.min(60, Math.round(numVal)));
      stepTemp('dhw', target - state.dhwSet, true);
      reply = `Sıcak su sıcaklığı ${state.dhwSet} dereceye ayarlandı.`;
    } else if (isDownCmd) {
      const delta = (numVal && numVal <= 15) ? Math.round(numVal) : 2;
      stepTemp('dhw', -delta, true);
      reply = `Sıcak su sıcaklığı ${state.dhwSet} dereceye kısıldı.`;
    } else if (isUpCmd || isOpenCmd) {
      const delta = (numVal && numVal <= 15) ? Math.round(numVal) : 2;
      stepTemp('dhw', delta, true);
      reply = `Sıcak su sıcaklığı ${state.dhwSet} dereceye yükseltildi.`;
    }
  }
  // 6) ODA TERMOSTATI HEDEFİ
  else if (/oda/.test(norm)) {
    if (numVal !== null && numVal >= 16 && numVal <= 28 && !isDownCmd && !isUpCmd) {
      stepRoom(numVal - state.roomSet, true);
      reply = `Hedef oda sıcaklığı ${state.roomSet.toFixed(1)} derece yapıldı.`;
    } else if (isDownCmd) {
      const delta = (numVal && numVal <= 5) ? numVal : 0.5;
      stepRoom(-delta, true);
      reply = `Oda sıcaklığı hedefi ${state.roomSet.toFixed(1)} dereceye düşürüldü.`;
    } else if (isUpCmd || isOpenCmd) {
      const delta = (numVal && numVal <= 5) ? numVal : 0.5;
      stepRoom(delta, true);
      reply = `Oda sıcaklığı hedefi ${state.roomSet.toFixed(1)} dereceye yükseltildi.`;
    }
  }
  // 7) KALORİFER / PETEK / GENEL SICAKLIK (Derece söyleme veya kıs/aç)
  else if ((numVal !== null && numVal >= 30 && numVal <= 75 && !isDownCmd && !isUpCmd) || isDownCmd || isUpCmd) {
    if (numVal !== null && numVal >= 30 && numVal <= 75 && !isDownCmd && !isUpCmd) {
      const maxF = state.eco ? 50 : 72;
      const target = Math.max(30, Math.min(maxF, Math.round(numVal)));
      stepTemp('flow', target - state.flowSet, true);
      reply = `Kalorifer sıcaklığı ${state.flowSet} dereceye ayarlandı.`;
    } else if (isDownCmd) {
      const delta = (numVal && numVal <= 15) ? Math.round(numVal) : 2;
      stepTemp('flow', -delta, true);
      reply = `Kalorifer sıcaklığı ${state.flowSet} dereceye kısıldı.`;
    } else if (isUpCmd) {
      const delta = (numVal && numVal <= 15) ? Math.round(numVal) : 2;
      stepTemp('flow', delta, true);
      reply = `Kalorifer sıcaklığı ${state.flowSet} dereceye yükseltildi.`;
    }
  }
  // 8) KOMBİ AÇ / KAPA
  else if (isCloseCmd) {
    document.getElementById('swPower').checked = false;
    onPowerSwitch();
    reply = 'Kombi kapatıldı.';
  }
  else if (isOpenCmd) {
    document.getElementById('swPower').checked = true;
    onPowerSwitch();
    reply = 'Kombi açıldı.';
  }
  // 9) DURUM / KAÇ DERECE / BASINÇ / FATURA SORGULAMA
  else if (/(fatura|doğalgaz|dogalgaz|ne kadar yaktı|ne kadar yakti|harcama|tüketim|tuketim)/.test(norm)) {
    const gDay = document.getElementById('vGasDay') ? document.getElementById('vGasDay').innerText : '0';
    const cDay = document.getElementById('mCostDay') ? document.getElementById('mCostDay').innerText : '0 TL';
    const cMon = document.getElementById('mCostMon') ? document.getElementById('mCostMon').innerText : '0 TL';
    reply = `Bugün ${gDay} doğalgaz harcandı. Günlük tutar ${cDay}, aylık tutar ${cMon}.`;
  }
  else if (/basınç|basinc/.test(norm)) {
    const pr = document.getElementById('vPress') ? document.getElementById('vPress').innerText : '1.2 bar';
    reply = `Kombi su basıncı şu an ${pr}.`;
  }
  else if (/(durum|kaç derece|kac derece|sıcaklık kaç|sicaklik kac|rapor|bilgi|ne durumda)/.test(norm)) {
    const mStr = state.mode === 0 ? 'kapalı' : (state.mode === 1 ? 'yaz modunda' : 'kış modunda açık');
    const flStr = document.getElementById('vFlame') && document.getElementById('vFlame').innerText === 'Var' ? 'Brülör yanıyor.' : 'Brülör beklemede.';
    const pr = document.getElementById('vPress') ? document.getElementById('vPress').innerText : '';
    reply = `Kombi şu an ${mStr}. ${flStr} Kalorifer hedefi ${state.flowSet} derece, sıcak su ${state.dhwSet} derece, basınç ${pr}.`;
  }

  if (reply) {
    stEl.innerHTML = `✅ <b>"${rawText.trim()}"</b> → ${reply}`;
    stEl.style.color = '#4ade80';
    speakTR(reply);
  } else {
    stEl.innerHTML = `⚠️ <b>"${rawText.trim()}"</b> anlaşılamadı. Örn: "Kombiyi aç", "Sıcaklığı 45 yap", "Sıcaklığı kıs"`;
    stEl.style.color = '#fbbf24';
    speakTR('Komut anlaşılamadı, lütfen tekrar söyleyin.');
  }
}

function playWakeBeep() {
  try {
    const AC = window.AudioContext || window.webkitAudioContext;
    if (!AC) return;
    const ctx = new AC();
    const osc = ctx.createOscillator();
    const gain = ctx.createGain();
    osc.type = 'sine';
    osc.frequency.setValueAtTime(880, ctx.currentTime);
    osc.frequency.setValueAtTime(1174.66, ctx.currentTime + 0.07);
    gain.gain.setValueAtTime(0.16, ctx.currentTime);
    gain.gain.exponentialRampToValueAtTime(0.001, ctx.currentTime + 0.18);
    osc.connect(gain);
    gain.connect(ctx.destination);
    osc.start();
    osc.stop(ctx.currentTime + 0.18);
  } catch (e) {}
}

function handleVoiceTranscript(rawText, fromWakeLoop, isPartial) {
  if (!rawText || !rawText.trim()) return;
  if (fromWakeLoop && Date.now() < ttsSpeakingUntil) return;
  const clean = rawText.trim();
  const low = clean.toLocaleLowerCase('tr-TR');
  const stEl = document.getElementById('vbStatus');
  const banner = document.getElementById('voiceBanner');

  // "Hey Kombi" / "Ey Kombi" / "He Kombi" / "Alo Kombi" uyandırma kelimesi kontrolü
  const wakeMatch = low.match(/(?:^|\b)(?:hey|ey|he|hi|hay|alo)\s*kombi(?:m|niz|yi|ye)?\b[\s,.:;-]*(.*)$/i) ||
                    low.match(/^kombi(?:m|niz)?\b[\s,.:;-]*(.*)$/i);

  if (isPartial) {
    if (wakeMatch) {
      if (Date.now() > heyKombiAwakeUntil) playWakeBeep();
      heyKombiAwakeUntil = Date.now() + 15000;
      banner.classList.add('open');
      stEl.innerHTML = `🟢 <b>"Hey Kombi"</b> aktif! Dinleniyor: <i>"${clean}"</i>`;
      stEl.style.color = '#4ade80';
    } else if (Date.now() < heyKombiAwakeUntil) {
      stEl.innerHTML = `🟢 Dinleniyor: <i>"${clean}"</i>`;
      stEl.style.color = '#4ade80';
    }
    return;
  }

  if (wakeMatch) {
    const restCmd = (wakeMatch[1] || '').trim();
    banner.classList.add('open');
    if (!restCmd || /^(efendim|dinle|burada mısın|buradamısın|alo|beni dinle)$/i.test(restCmd)) {
      heyKombiAwakeUntil = Date.now() + 15000;
      stEl.innerHTML = '🟢 <b>"Hey Kombi"</b> aktif! Mikrofon açık, komutunuzu söyleyin...';
      stEl.style.color = '#4ade80';
      speakTR('Efendim?');
      return;
    } else {
      heyKombiAwakeUntil = Date.now() + 8000;
      processVoiceCommand(restCmd);
      setTimeout(() => { if (Date.now() > heyKombiAwakeUntil) closeVoiceBanner(); }, 4500);
      return;
    }
  }

  if (fromWakeLoop && !manualOnceListening) {
    if (Date.now() < heyKombiAwakeUntil) {
      heyKombiAwakeUntil = 0;
      banner.classList.add('open');
      processVoiceCommand(clean);
    } else if (stEl && banner.classList.contains('open')) {
      stEl.innerHTML = `👂 <i>"${clean}"</i> ("Hey Kombi" demeniz bekleniyor...)`;
      stEl.style.color = '#94a3b8';
    }
    return;
  }

  manualOnceListening = false;
  processVoiceCommand(clean);
}

function onHeyKombiToggle() {
  heyKombiEnabled = document.getElementById('swHeyKombi').checked;
  localStorage.setItem('torun_hey_kombi', heyKombiEnabled ? '1' : '0');
  const btn = document.getElementById('btnMic');
  const txt = document.getElementById('btnMicTxt');
  const stEl = document.getElementById('vbStatus');

  if (window.AndroidVoice && typeof window.AndroidVoice.setHeyKombi === 'function') {
    window.AndroidVoice.setHeyKombi(heyKombiEnabled);
    if (heyKombiEnabled) {
      if (btn) btn.classList.add('hey-on');
      if (txt) txt.innerText = 'Hey Kombi';
      stEl.innerText = '🟢 "Hey Kombi" aktif! İstediğiniz zaman "Hey Kombi" diyebilirsiniz.';
      stEl.style.color = '#4ade80';
    } else {
      if (btn) btn.classList.remove('hey-on', 'listening');
      if (txt) txt.innerText = 'Sesli';
      stEl.innerText = '🎙️ Otomatik dinleme kapatıldı.';
      stEl.style.color = '#94a3b8';
    }
    return;
  }

  if (heyKombiEnabled) {
    startWebWakeLoop();
  } else {
    if (voiceRec) { try { voiceRec.stop(); } catch (e) {} }
    isListening = false;
    if (btn) btn.classList.remove('hey-on', 'listening');
    if (txt) txt.innerText = 'Sesli';
    stEl.innerText = '🎙️ Otomatik dinleme kapatıldı.';
    stEl.style.color = '#94a3b8';
  }
}

function startWebWakeLoop() {
  const SR = window.SpeechRecognition || window.webkitSpeechRecognition;
  const btn = document.getElementById('btnMic');
  const txt = document.getElementById('btnMicTxt');
  const stEl = document.getElementById('vbStatus');
  if (!SR) return;
  if (isListening) return;

  try {
    voiceRec = new SR();
    voiceRec.lang = 'tr-TR';
    voiceRec.continuous = true;
    voiceRec.interimResults = true;
    voiceRec.maxAlternatives = 1;

    voiceRec.onstart = () => {
      isListening = true;
      if (btn) btn.classList.add('hey-on');
      if (txt) txt.innerText = 'Hey Kombi';
      if (stEl) {
        stEl.innerText = '🟢 "Hey Kombi" dinlemede... ("Hey Kombi sıcaklığı 37 yap" deyin)';
        stEl.style.color = '#4ade80';
      }
    };

    voiceRec.onresult = (ev) => {
      for (let i = ev.resultIndex; i < ev.results.length; i++) {
        const transcript = ev.results[i][0].transcript;
        if (ev.results[i].isFinal) {
          handleVoiceTranscript(transcript, true, false);
        } else {
          handleVoiceTranscript(transcript, true, true);
        }
      }
    };

    voiceRec.onerror = (ev) => {
      isListening = false;
      if (ev && (ev.error === 'not-allowed' || ev.error === 'service-not-allowed')) {
        heyKombiEnabled = false;
        if (btn) btn.classList.remove('hey-on', 'listening');
        if (txt) txt.innerText = 'Sesli';
      }
    };

    voiceRec.onend = () => {
      isListening = false;
      if (heyKombiEnabled) {
        setTimeout(() => { if (heyKombiEnabled && !isListening) startWebWakeLoop(); }, 250);
      } else {
        if (btn) btn.classList.remove('hey-on', 'listening');
        if (txt) txt.innerText = 'Sesli';
      }
    };

    voiceRec.start();
  } catch (e) {}
}

function runVoiceInput() {
  const el = document.getElementById('vbInput');
  if (!el || !el.value.trim()) return;
  handleVoiceTranscript(el.value, false);
}

function closeVoiceBanner() {
  document.getElementById('voiceBanner').classList.remove('open');
}

function toggleVoiceCmd() {
  const banner = document.getElementById('voiceBanner');
  const btn = document.getElementById('btnMic');
  const txt = document.getElementById('btnMicTxt');
  const stEl = document.getElementById('vbStatus');
  const inEl = document.getElementById('vbInput');

  banner.classList.add('open');
  heyKombiAwakeUntil = Date.now() + 10000;

  if (window.AndroidVoice && typeof window.AndroidVoice.startListening === 'function') {
    btn.classList.add('listening');
    txt.innerText = 'Dinliyor...';
    stEl.innerText = '🔴 Dinleniyor... ("Kombiyi aç", "Sıcaklığı 45 yap", "Kaç derece?")';
    stEl.style.color = '#f87171';
    window.AndroidVoice.startListening();
    return;
  }

  const SR = window.SpeechRecognition || window.webkitSpeechRecognition;
  if (!SR) {
    stEl.innerText = '🎙️ Klavyenizin mikrofon 🎤 tuşuna basıp komutunuzu söyleyin:';
    stEl.style.color = '#38bdf8';
    inEl.value = '';
    inEl.focus();
    return;
  }

  manualOnceListening = true;
  stEl.innerText = '🔴 Dinleniyor... ("Hey Kombi" veya doğrudan "Sıcaklığı 45 yap" deyin)';
  stEl.style.color = '#f87171';
  if (!isListening) {
    startWebWakeLoop();
  }
}

document.addEventListener('input', (e) => {
  if (e.target && e.target.id === 'vbInput') {
    clearTimeout(voiceAutoTimer);
    const val = e.target.value.trim();
    if (val.length >= 4) {
      voiceAutoTimer = setTimeout(() => {
        if ( /(aç|kapat|kapa|kıs|artır|yükselt|düşür|azalt|yap|derece|modu|durum)/i.test(val) ) {
          processVoiceCommand(val);
        }
      }, 950);
    }
  }
});

window.onload = () => {
  const savedK = localStorage.getItem('torun_ckey');
  if (savedK) document.getElementById('inCloudKey').value = savedK;
  setArc('arcFlow', 40, 30, 72);
  setArc('arcDhw', 45, 35, 60);
  if (isCloudMode) {
    try { const cached = localStorage.getItem('torun_last_state'); if (cached) applyUI(JSON.parse(cached), true); } catch(e){}
  }
  fetchStatus();
  setInterval(fetchStatus, 900); // Ultra hızlı 0.9 sn akıcı yenileme!
  heyKombiEnabled = false;
  const swH = document.getElementById('swHeyKombi');
  if (swH) swH.checked = false;
};
</script>
</body>
</html>
)rawliteral";

void handleRemoteAppDownload() {
  webServer.sendHeader("Content-Disposition", "attachment; filename=\"Torun_Otomasyon.html\"");
  webServer.send_P(200, "text/html", PAGE_HTML);
}

// ==================== WiFi Mod Değiştirme (AP+STA Güvenli) ====================
void startAPMode() {
  WiFi.disconnect(false);
  delay(50);
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(AP_SSID, AP_PASS, 1, 0, 4);
  WiFi.setTxPower(WIFI_POWER_15dBm);
  WiFi.setSleep(false);
  esp_wifi_set_ps(WIFI_PS_NONE);
  dnsServer.stop();
  dnsServer.start(53, "*", WiFi.softAPIP());
  currentMode = MODE_AP;
  digitalWrite(STATUS_LED, HIGH);
  lastTransactionLog = "AP Modu Aktif: " + String(AP_SSID);
}

void startSTAMode(String ssid, String pass) {
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(AP_SSID, AP_PASS, 1, 0, 4);
  WiFi.setTxPower(WIFI_POWER_15dBm);
  WiFi.setSleep(false);
  esp_wifi_set_ps(WIFI_PS_NONE);
  WiFi.setAutoReconnect(true);
  WiFi.begin(ssid.c_str(), pass.c_str());
  currentMode = MODE_CONNECTING;
  connectStartTime = millis();
  digitalWrite(STATUS_LED, LOW);
  lastTransactionLog = "Ev Wi-Fi bağlanılıyor: " + ssid;
}

void setup() {
  pinMode(STATUS_LED, OUTPUT);
  digitalWrite(STATUS_LED, LOW);
  pinMode(GSM_RST_PIN, INPUT); // SIM800L RST bacağını basılı tutmamak için High-Z (INPUT) bırak

  Serial.begin(115200);
  delay(400);
  gsmSerial.setRxBufferSize(2048);
  gsmSerial.begin(9600, SERIAL_8N1, GSM_RX_PIN, GSM_TX_PIN);

  prefs.begin("torun_cfg", false);
  String savedSsid = prefs.getString("ssid", "");
  String savedPass = prefs.getString("pass", "");
  String savedKey  = prefs.getString("ckey", "");
  if (!prefs.getBool("v4_fixed", false)) {
    prefs.putUInt("runSec", 0);
    prefs.putBool("v4_fixed", true);
  }
  dailyBurnerSeconds = prefs.getUInt("runSec", 0);
  dailyGasM3         = prefs.getDouble("gasDay", 0.0);
  totalGasM3         = prefs.getDouble("gasTot", 0.0);
  gasUnitPrice       = constrain(prefs.getFloat("gPrice", 10.0f), 0.1f, 500.0f);
  loadGasCalendar();
  ecoMode            = prefs.getBool("eco", false);
  manualMode         = prefs.getBool("manual", false);
  autoGuardEn        = prefs.getBool("guard", true);
  lastCloudOkMs      = millis();
  boilerMode         = constrain(prefs.getInt("bMode", 2), 0, 2);
  if (boilerMode > 0) lastActiveMode = boilerMode;
  targetFlowSet      = constrain(prefs.getFloat("tFlow", 40.0f), 30.0f, 72.0f);
  targetDhwSet       = constrain(prefs.getFloat("tDhw", 45.0f), 35.0f, 60.0f);
  smartHeating       = prefs.getBool("smart", false);
  targetRoomSet      = prefs.getFloat("rSet", 22.5f);
  savedFlowBeforeEco = prefs.getFloat("sFlow", 40.0f);
  savedDhwBeforeEco  = prefs.getFloat("sDhw", 45.0f);
  savedFlowBeforeSmart = constrain(prefs.getFloat("sFlowSm", targetFlowSet), 30.0f, 72.0f);
  origPartloadKw     = prefs.getUChar("oKw", 20);
  origPostrunMin     = prefs.getUChar("oPrun", 5);
  origPumpMode       = prefs.getUChar("oPmod", 1);
  applyBoilerProfile(prefs.getUChar("bProf", 1));
  ecoCycleStartMs    = millis();
  if (savedSsid.length() > 0) { wifiSsid = savedSsid; wifiPass = savedPass; }
  if (savedKey.length() > 3)  { cloudRoomKey = savedKey; }
  String savedPin = prefs.getString("spin", "");
  if (savedPin.length() >= 4) { servicePin = savedPin; }
  String savedCity = prefs.getString("city", "");
  String savedLat  = prefs.getString("lat", "");
  String savedLon  = prefs.getString("lon", "");
  String savedApn  = prefs.getString("apn", "");
  if (savedApn.length() > 1) gsmApn = savedApn;
  if (savedCity.length() > 0) locationCity = savedCity;
  if (savedLat.length() > 1 && savedLon.length() > 1) { locationLat = savedLat; locationLon = savedLon; }

  ebusSerial.setRxBufferSize(512);
  ebusSerial.begin(2400, SERIAL_8N1, EBUS_RX_PIN, EBUS_TX_PIN);
  setUartInversion(false, false); // Adaptör normal polaritede doğrudan 0xAA alıyor!

  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(AP_SSID, AP_PASS, 1, 0, 4);
  WiFi.setTxPower(WIFI_POWER_15dBm); // ESP-NOW + Wi-Fi ev içi menzil ve kararlı AP optimizasyonu
  WiFi.setSleep(false);
  esp_wifi_set_ps(WIFI_PS_NONE);
  WiFi.setAutoReconnect(true);
  if (wifiSsid.length() > 0) {
    WiFi.begin(wifiSsid.c_str(), wifiPass.c_str());
    unsigned long staTimeout = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - staTimeout < 8000) {
      delay(100);
    }
  }

  if (WiFi.status() == WL_CONNECTED) {
    currentMode = MODE_STA;
    digitalWrite(STATUS_LED, HIGH);
    setupFixedIpAndMdns();
    lastWifiRetry = millis();
    lastTransactionLog = "Ev ağına bağlandı: " + WiFi.localIP().toString();
  } else {
    WiFi.disconnect(false);
    startAPMode();
  }

  // ESP-NOW Kablosuz Oda Termostatı Alıcısını Başlat!
  initEspNowReceiver();

  webServer.on("/", []() {
    webServer.sendHeader("Cache-Control", "no-cache");
    webServer.send_P(200, "text/html", PAGE_HTML);
  });

  webServer.on("/remote_app", handleRemoteAppDownload);

  webServer.on("/update", HTTP_POST, []() {
    webServer.sendHeader("Connection", "close");
    bool ok = !Update.hasError();
    if (ok) {
      webServer.send(200, "text/html",
        "<meta charset='utf-8'><h2 style='font-family:sans-serif;color:green;'>✅ OTA Güncelleme Başarılı! Yeniden başlatılıyor...</h2><script>setTimeout(()=>location.href='/',4500);</script>");
      delay(400);
      ESP.restart();
    } else {
      otaInProgress = false;
      String err = Update.errorString();
      webServer.send(500, "text/html",
        "<meta charset='utf-8'><h2 style='font-family:sans-serif;color:red;'>❌ OTA Hatası: " + err + "</h2>");
    }
  }, []() {
    HTTPUpload& upload = webServer.upload();
    if (upload.status == UPLOAD_FILE_START) {
      otaInProgress = true;
      Update.abort();
      if (!Update.begin(UPDATE_SIZE_UNKNOWN)) {
        Update.printError(Serial);
      }
    } else if (upload.status == UPLOAD_FILE_WRITE) {
      if (Update.isRunning()) {
        if (Update.write(upload.buf, upload.currentSize) != upload.currentSize) {
          Update.printError(Serial);
        }
      }
    } else if (upload.status == UPLOAD_FILE_END) {
      if (Update.isRunning()) {
        if (!Update.end(true)) {
          Update.printError(Serial);
        }
      }
    } else if (upload.status == UPLOAD_FILE_ABORTED) {
      Update.abort();
      otaInProgress = false;
    }
  });

  webServer.onNotFound([]() {
    webServer.sendHeader("Cache-Control", "no-cache");
    webServer.send_P(200, "text/html", PAGE_HTML);
  });

  webServer.on("/api/status", []() {
    webServer.sendHeader("Cache-Control", "no-store");
    webServer.send(200, "application/json", buildStateJson());
  });
  webServer.on("/api/gas_cal", []() {
    webServer.sendHeader("Cache-Control", "no-store");
    webServer.send(200, "application/json", buildGasCalJson());
  });

  // ANINDA YANIT (<15ms): Değerleri alıp hemen 200 OK döner, eBUS ve Bulutu bloklamadan arka planda işler!
  webServer.on("/api/set", []() {
    if (webServer.hasArg("gprice")) {
      float p = webServer.arg("gprice").toFloat();
      if (p >= 0.1f && p <= 500.0f) {
        gasUnitPrice = p;
        prefs.putFloat("gPrice", gasUnitPrice);
      }
    }
    if (webServer.hasArg("guard")) {
      autoGuardEn = (webServer.arg("guard").toInt() == 1);
      prefs.putBool("guard", autoGuardEn);
      if (!autoGuardEn) { failsafeActive = false; frostActive = false; }
    }
    if (webServer.hasArg("boost")) {
      pendingBoostVal = (webServer.arg("boost").toInt() == 1);
      pendingBoostHw = true;
    }
    if (webServer.hasArg("manual")) {
      manualMode = (webServer.arg("manual").toInt() == 1);
      prefs.putBool("manual", manualMode);
      if (manualMode) { boostMode = false; pendingManRel = true; }
    }
    if (webServer.hasArg("mode")) {
      boilerMode = constrain(webServer.arg("mode").toInt(), 0, 2);
      if (boilerMode > 0) lastActiveMode = boilerMode;
      if (boilerMode != 2 && boostMode) boostMode = false;
      prefs.putInt("bMode", boilerMode);
    }
    if (webServer.hasArg("eco")) {
      bool newEco = (webServer.arg("eco").toInt() == 1);
      if (newEco != ecoMode) {
        if (newEco) {
          // Eco açılmadan ÖNCE mevcut normal sıcaklıkları kaydet!
          savedFlowBeforeEco = targetFlowSet;
          savedDhwBeforeEco  = targetDhwSet;
        }
        ecoMode = newEco;
        pendingEcoVal = ecoMode;
        pendingEcoHw = true;
      }
    }
    float prevFlowBeforeSet = targetFlowSet;
    if (webServer.hasArg("flow"))  { targetFlowSet = constrain(webServer.arg("flow").toFloat(), 30.0f, 72.0f); prefs.putFloat("tFlow", targetFlowSet); ecoPumpRest = false; ecoCycleStartMs = millis(); }
    if (webServer.hasArg("dhw"))   { targetDhwSet  = constrain(webServer.arg("dhw").toFloat(), 35.0f, 60.0f); prefs.putFloat("tDhw", targetDhwSet); }
    if (webServer.hasArg("rset"))  { targetRoomSet = constrain(webServer.arg("rset").toFloat(), 15.0f, 30.0f); prefs.putFloat("rSet", targetRoomSet); }
    if (webServer.hasArg("rcur"))  { roomTemp = constrain(webServer.arg("rcur").toFloat(), -10.0f, 45.0f); lastRoomRxMs = millis(); evaluateAutoSafetyGuard(); }
    if (webServer.hasArg("smart")) {
      bool prevSmart = smartHeating;
      bool newSmart = (webServer.arg("smart").toInt() == 1);
      smartHeating = newSmart;
      if (newSmart && !prevSmart) {
        savedFlowBeforeSmart = constrain(prevFlowBeforeSet, 30.0f, 72.0f);
        prefs.putFloat("sFlowSm", savedFlowBeforeSmart);
        if (targetFlowSet < 45.0f) {
          targetFlowSet = 45.0f;
        }
        prefs.putFloat("tFlow", targetFlowSet);
      } else if (!newSmart && prevSmart) {
        targetFlowSet = constrain(savedFlowBeforeSmart, 30.0f, 72.0f);
        prefs.putFloat("tFlow", targetFlowSet);
        thermostatCutout = false;
      }
      prefs.putBool("smart", smartHeating);
    }
    if (!manualMode) pendingEbusSync = true;
    pendingCloudPush = true;
    webServer.send(200, "text/plain", "OK");
  });

  webServer.on("/api/cloud_save", []() {
    if (webServer.hasArg("key")) {
      cloudRoomKey = webServer.arg("key");
      prefs.putString("ckey", cloudRoomKey);
      mqttTcp.stop(); // Yeni anahtarla yeniden MQTT bağlan
      pendingCloudPush = true;
      webServer.send(200, "text/plain", "Kaydedildi: " + cloudRoomKey);
    }
  });

  webServer.on("/api/reset", []() { pendingResetCmd = true; pendingCloudPush = true; webServer.send(200, "text/plain", "OK"); });
  webServer.on("/api/reset_runtime", []() {
    dailyBurnerSeconds = 0;
    dailyGasM3 = 0.0;
    saveGasCalendar();
    pendingCloudPush = true;
    pendingGcalPush = true;
    webServer.send(200, "text/plain", "OK");
  });
  webServer.on("/api/reset_gas_total", []() {
    totalGasM3 = 0.0;
    dailyGasM3 = 0.0;
    dailyBurnerSeconds = 0;
    memset(gasDayHist, 0, sizeof(gasDayHist));
    memset(gasPrevDayHist, 0, sizeof(gasPrevDayHist));
    memset(gasMonHist, 0, sizeof(gasMonHist));
    memset(gasPrevMonHist, 0, sizeof(gasPrevMonHist));
    saveGasCalendar();
    pendingCloudPush = true;
    pendingGcalPush = true;
    webServer.send(200, "text/plain", "OK");
  });
  webServer.on("/api/poll", []() { pendingEbusSync = true; webServer.send(200, "text/plain", "OK"); });
  webServer.on("/api/gsm", []() {
    bool rst = webServer.hasArg("rst") && (webServer.arg("rst") == "1");
    webServer.sendHeader("Cache-Control", "no-store");
    webServer.send(200, "application/json", probeSim800Json(rst));
  });
  webServer.on("/api/gsm_cfg", []() {
    if (webServer.hasArg("apn")) {
      gsmApn = webServer.arg("apn");
      gsmApn.trim();
      if (gsmApn.length() == 0) gsmApn = "internet";
      prefs.putString("apn", gsmApn);
    }
    if (webServer.hasArg("test")) {
      forceGsmTest = (webServer.arg("test").toInt() == 1);
    }
    webServer.send(200, "text/plain", "OK");
  });
  webServer.on("/api/diagnose", []() {
    webServer.sendHeader("Cache-Control", "no-store");
    webServer.send(200, "application/json", runBoilerCompatWizardJson());
  });
  webServer.on("/api/srv_auth", []() {
    if (webServer.hasArg("pin") && webServer.arg("pin") == servicePin) {
      webServer.send(200, "text/plain", "OK");
    } else {
      webServer.send(403, "text/plain", "ERR");
    }
  });
  webServer.on("/api/srv_pin", []() {
    if (webServer.hasArg("pin") && webServer.arg("pin").length() >= 4) {
      servicePin = webServer.arg("pin");
      prefs.putString("spin", servicePin);
      webServer.send(200, "text/plain", "✅ Servis şifresi güncellendi!");
    } else {
      webServer.send(400, "text/plain", "En az 4 hane girin!");
    }
  });
  webServer.on("/api/inv_rx", []() { autoLocked = true; setUartInversion(!rxInverted, txInverted); webServer.send(200, "text/plain", "OK"); });
  webServer.on("/api/inv_tx", []() { setUartInversion(rxInverted, !txInverted); webServer.send(200, "text/plain", "OK"); });

  // Canlı eBUS Ham Sorgu & Kimlik Okuma (Örn: /api/raw?pb=07&sb=04 veya /api/raw?reg=040E)
  webServer.on("/api/raw", []() {
    uint8_t rx[24];
    int got = -1;
    if (webServer.hasArg("reg")) {
      uint16_t reg = (uint16_t)strtoul(webServer.arg("reg").c_str(), nullptr, 16);
      uint8_t cmd[] = {MIGO_MASTER_ADDR, BOILER_SLAVE_ADDR, 0xB5, 0x09, 0x03, 0x0D, (uint8_t)(reg & 0xFF), (uint8_t)(reg >> 8)};
      got = migoTransfer(cmd, sizeof(cmd), rx, sizeof(rx));
    } else if (webServer.hasArg("wreg") && webServer.hasArg("val")) {
      uint16_t reg = (uint16_t)strtoul(webServer.arg("wreg").c_str(), nullptr, 16);
      String vHex = webServer.arg("val");
      uint8_t data[8]; uint8_t dLen = 0;
      for (int i = 0; i + 1 < (int)vHex.length() && dLen < 8; i += 2) {
        data[dLen++] = (uint8_t)strtoul(vHex.substring(i, i + 2).c_str(), nullptr, 16);
      }
      bool ok = writeNitromixParam(reg, data, dLen);
      webServer.send(200, "application/json", String("{\"ok\":") + (ok ? "true" : "false") + "}");
      return;
    } else if (webServer.hasArg("id")) {
      uint8_t cmd[] = {MIGO_MASTER_ADDR, BOILER_SLAVE_ADDR, 0x07, 0x04, 0x00};
      got = migoTransfer(cmd, sizeof(cmd), rx, sizeof(rx));
    }
    String hex = "";
    for (int i = 0; i < got; i++) { char b[4]; snprintf(b, sizeof(b), "%02X ", rx[i]); hex += b; }
    hex.trim();
    webServer.send(200, "application/json", "{\"len\":" + String(got) + ",\"hex\":\"" + hex + "\"}");
  });

  webServer.on("/api/wifi_scan", []() {
    if (WiFi.status() != WL_CONNECTED) {
      WiFi.disconnect(false);
      delay(40);
    }
    WiFi.scanDelete();
    int n = WiFi.scanNetworks(false, false);
    if (n < 0) n = 0;
    // Aynı SSID'leri tekilleştir ve RSSI'ye göre sırala
    int idx[32];
    int cnt = 0;
    for (int i = 0; i < n && cnt < 32; i++) {
      String s = WiFi.SSID(i);
      if (s.length() == 0) continue;
      int dup = -1;
      for (int j = 0; j < cnt; j++) {
        if (WiFi.SSID(idx[j]) == s) { dup = j; break; }
      }
      if (dup != -1) {
        if (WiFi.RSSI(i) > WiFi.RSSI(idx[dup])) idx[dup] = i;
      } else {
        idx[cnt++] = i;
      }
    }
    for (int i = 0; i < cnt - 1; i++) {
      for (int j = i + 1; j < cnt; j++) {
        if (WiFi.RSSI(idx[j]) > WiFi.RSSI(idx[i])) {
          int tmp = idx[i]; idx[i] = idx[j]; idx[j] = tmp;
        }
      }
    }
    String json = "[";
    for (int k = 0; k < cnt; k++) {
      String s = WiFi.SSID(idx[k]);
      s.replace("\\", "\\\\");
      s.replace("\"", "\\\"");
      if (k > 0) json += ",";
      json += "{\"ssid\":\"" + s + "\",\"rssi\":" + String(WiFi.RSSI(idx[k])) + "}";
    }
    json += "]";
    WiFi.scanDelete();
    webServer.sendHeader("Cache-Control", "no-store");
    webServer.send(200, "application/json", json);
  });

  webServer.on("/api/wifi_save", []() {
    if (webServer.hasArg("ssid")) {
      wifiSsid = webServer.arg("ssid");
      wifiPass = webServer.arg("pass");
      prefs.putString("ssid", wifiSsid);
      prefs.putString("pass", wifiPass);
      locationResolved = false;
      geoRetryCount = 0;
      webServer.send(200, "text/plain", "Kaydedildi! Baglaniliyor...");
      delay(300);
      dnsServer.stop();
      startSTAMode(wifiSsid, wifiPass);
    } else {
      webServer.send(400, "text/plain", "Eksik bilgi!");
    }
  });

  webServer.begin();

  // Bulut ve hava durumunu ayrı FreeRTOS görevine al (WebServer asla yavaşlamaz!)
  xTaskCreate(cloudBackgroundTask, "CloudTask", 8192, NULL, 1, NULL);

  lastPolaritySwitch = millis();
  lastSecondTick = millis();
  lastIdentitySent = millis();
}

void loop() {
  if (currentMode == MODE_AP) dnsServer.processNextRequest();
  webServer.handleClient();
  if (otaInProgress) { delay(2); return; }
  ArduinoOTA.handle();

  // Anlık kullanıcı komutlarını web yanıtını bekletmeden burada işle
  if (pendingEcoHw) {
    pendingEcoHw = false;
    if (pendingEcoVal && boostMode) boostMode = false;
    applyEcoModeHardware(pendingEcoVal);
  }
  if (pendingBoostHw) {
    pendingBoostHw = false;
    applyBoostModeHardware(pendingBoostVal);
  }
  if (pendingManRel) {
    pendingManRel = false;
    sendEbusReleaseAndSilence();
  }
  if (pendingResetCmd) {
    pendingResetCmd = false;
    sendBoilerReset();
  }
  if (pendingEbusSync) {
    pendingEbusSync = false;
    sendMigoSetpoints();
  }

  if (currentMode == MODE_CONNECTING) {
    if (WiFi.status() == WL_CONNECTED) {
      currentMode = MODE_STA;
      digitalWrite(STATUS_LED, HIGH);
      setupFixedIpAndMdns();
      lastWifiRetry = millis();
      lastTransactionLog = "Ev ağına bağlandı: " + WiFi.localIP().toString();
    } else if (millis() - connectStartTime > 15000) {
      startAPMode();
    }
  } else if (currentMode == MODE_STA || currentMode == MODE_AP) {
    if (WiFi.status() == WL_CONNECTED && currentMode == MODE_AP) {
      currentMode = MODE_STA;
      setupFixedIpAndMdns();
      lastTransactionLog = "Ev ağına bağlandı: " + WiFi.localIP().toString();
    } else if (WiFi.status() != WL_CONNECTED) {
      if (currentMode == MODE_AP) {
        // AP modunda telefona/PC'ye bağlı istemci varken WiFi.begin() taraması YAPMA (AP kopmasını önler!)
        if (WiFi.softAPgetStationNum() == 0 && wifiSsid.length() > 0 && (millis() - lastWifiRetry > 60000UL)) {
          lastWifiRetry = millis();
          WiFi.begin(wifiSsid.c_str(), wifiPass.c_str());
        }
      } else {
        if (millis() - lastWifiRetry > 15000UL) {
          lastWifiRetry = millis();
          if (wifiSsid.length() > 0) WiFi.begin(wifiSsid.c_str(), wifiPass.c_str());
        }
      }
    }
  }

  if (millis() - lastSecondTick >= 1000) {
    lastSecondTick += 1000;
    if (flameOn) {
      dailyBurnerSeconds++;
      // DemirDöküm Nitromix P24 Gerçek Zamanlı Doğalgaz (m³) İntegrali
      // P_min = 6.2 kW; Sıcak su yanıyorsa (S.14) P_max = 24.0 kW; Kaloriferde (S.04) aktif d.00 (Eco: 12 kW, Normal: 20 kW)
      float pMin = 6.2f;
      float pMax = (boilerStateCode == 14) ? 24.0f : constrain((float)boilerPartloadKw, 10.0f, 24.0f);
      if (pMax < pMin) pMax = pMin;
      float modRatio = constrain(((float)modulationPct - 15.0f) / 85.0f, 0.0f, 1.0f);
      currentPowerKw = pMin + modRatio * (pMax - pMin);
      // 1 m³ doğalgaz (yoğuşmalı P24 verim/üst ısıl değer dahil) ≈ 10.1 kWh
      currentGasM3h  = currentPowerKw / 10.1f;
      double dM3     = (double)currentGasM3h / 3600.0;
      dailyGasM3    += dM3;
      totalGasM3    += dM3;
      if (calDay >= 1 && calDay <= 31) gasDayHist[calDay - 1] += (float)dM3;

      // Her 60 saniyede bir flash hafızaya (Preferences) güvenle kaydet
      if (millis() - lastGasSaveMs >= 60000UL) {
        lastGasSaveMs = millis();
        saveGasCalendar();
        pendingGcalPush = true;
      }
    } else {
      currentPowerKw = 0.0f;
      currentGasM3h  = 0.0f;
    }
  }

  if (!manualMode && millis() - lastIdentitySent > 300000UL) {
    lastIdentitySent = millis();
    sendMigoBootAnnounce();
  }

  while (ebusSerial.available()) {
    uint8_t b = ebusSerial.read();
    char h[4]; snprintf(h, sizeof(h), "%02X ", b);
    rawBusHex += h;
    if (rawBusHex.length() > 140) rawBusHex = rawBusHex.substring(rawBusHex.length() - 140);

    if (b == 0xAA) {
      syncCount++;
      autoLocked = true;
      inFrameLen = 0;
      digitalWrite(STATUS_LED, !digitalRead(STATUS_LED));
    } else {
      if (inFrameLen < (int)sizeof(inFrame)) {
        inFrame[inFrameLen++] = b;
        handleSlaveQueryFromBoiler(inFrame, inFrameLen);
      }
    }
  }

  if (!autoLocked && (millis() - lastPolaritySwitch > 3500)) {
    lastPolaritySwitch = millis();
    if (syncCount == 0) setUartInversion(!rxInverted, txInverted);
  }

  static unsigned long lastGuardCheckMs = 0;
  if (millis() - lastGuardCheckMs >= 10000UL) {
    lastGuardCheckMs = millis();
    evaluateAutoSafetyGuard();
    evaluateEcoPumpRest();
    evaluateBoostTimer();
    syncGasCalendarDate();
  }

  if (syncCount > 0 && (millis() - lastPollTime > 480)) {
    runMigoCycle();
    lastPollTime = millis(); // İŞLEM BİTİNCE zamanlayıcıyı sıfırla -> hat her zaman 480 ms nefes alır!
  }
}
