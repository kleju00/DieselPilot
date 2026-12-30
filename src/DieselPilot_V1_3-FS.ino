/*
 * =======================================================================================
 *                            DIESEL PILOT — FIRMWARE V1.10.2
 * =======================================================================================
 * Urządzenie:  Seeed Studio XIAO ESP32S3
 * Moduł RF:    CC1101 (SPI)
 * Wyświetlacz: OLED SSD1306 (I2C)
 *
 * KLUCZOWE FUNKCJE WERSJI PRODUKCYJNEJ:
 * - Sieć Wi-Fi:  Nadzór połączenia (WiFi.onEvent + auto-reconnect + reset radia + AP_STA
 *                fallback), odporność na restart routera i zaniki zasilania.
 * - Watchdog:    Sprzętowy ESP32 Task Watchdog (30 s) + timeouty SPI dla CC1101.
 * - RF V1 / V2:  Odczyt FIFO V1 co 100 ms z ochroną przed CC1101 RXFIFO errata (IDLE +
 *                walidacja ramek), kalibracja temp. otoczenia V1 T = (raw - 15) * 2.
 * - Komunikacja: Dwukierunkowa integracja MQTT z Home Assistant (Auto-Discovery, LWT
 *                availability_topic, obsługa restartu HA przez homeassistant/status).
 * - Termostat:   Natywna encja "Climate" w HA (tryby Off/Auto/Heat, presety H1-H6).
 * - UX/UI:       Nieblokująca kolejka wielokrokowych komend RF, status zadania, Web OTA,
 *                pre-fill ustawień w panelu WWW oraz diagnostyka Wi-Fi/Heap.
 * - NVM:         Zapis poprawnych nastaw Setpoint do pamięci stałej (odrzucanie błędów "0°C").
 * - SMA Filter:  Średnia krocząca wygładzająca wyłącznie świeże odczyty temperatury z pieca.
 * - Auto-Off:    Wbudowany timer wyłączania pieca z aktywnym odliczaniem do zera.
 * - OLED:        Ochrona przed wypalaniem, przyciemnienie po 10 min i pełne uśpienie
 *                po 15 min w trybie OFF (automatyczne wybudzanie przy starcie/komendzie/OTA).
 * - OTA:         Aktualizacja bezprzewodowa przez ArduinoOTA (espota) oraz Web OTA
 *                (/api/ota/upload — firmware.bin oraz littlefs.bin) z postępem na OLED.
 * =======================================================================================
 */

#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <PubSubClient.h>
#include <SPI.h>
#include <Wire.h>
#include <U8g2lib.h>
#include <LittleFS.h>
#include <ArduinoOTA.h>
#include <ESPmDNS.h>
#include <Update.h>
#include <esp_task_wdt.h>
#include <esp_timer.h>

// =======================================================================================
// [1] KONFIGURACJA SPRZĘTOWA (HARDWARE)
// =======================================================================================

// Piny CC1101
#define PIN_SCK   7   // D8 na XIAO
#define PIN_MISO  8   // D9 na XIAO
#define PIN_MOSI  9   // D10 na XIAO
#define PIN_SS    3   // D2 na XIAO
#define PIN_GDO2  4   // D3 na XIAO

// Piny I2C (OLED)
#define PIN_SDA   5   // D4 na XIAO
#define PIN_SCL   6   // D5 na XIAO

// Konfiguracja Wyświetlacza
#define USE_OLED  true
bool displayEnabled = true;
uint8_t displayBrightness = 255;

// Watchdog sprzętowy (sekundy)
#define WDT_TIMEOUT_SEC 30

// =======================================================================================
// [2] DEFINICJE PROTOKOŁU (DIESEL HEATER)
// =======================================================================================

// Komendy wysyłane do pieca
#define CMD_WAKEUP 0x23
#define CMD_MODE   0x24
#define CMD_POWER  0x2B
#define CMD_ON     0x2C
#define CMD_OFF    0x2D
#define CMD_UP     0x3C
#define CMD_DOWN   0x3E

// Stany pracy pieca
#define STATE_OFF            0
#define STATE_STARTUP        1
#define STATE_WARMING        2
#define STATE_WARMING_WAIT   3
#define STATE_PRE_RUN        4
#define STATE_RUNNING        5
#define STATE_SHUTDOWN       6
#define STATE_SHUTTING_DOWN  7
#define STATE_COOLING        8

// Kody błędów
#define ERR_NONE           0x00
#define ERR_ON             0x01
#define ERR_UNDERVOLTAGE   0x02
#define ERR_OVERVOLTAGE    0x03
#define ERR_SPARK_PLUG     0x04
#define ERR_OIL_PUMP       0x05
#define ERR_OVERHEAT       0x06
#define ERR_MOTOR          0x07
#define ERR_DISCONNECT     0x08
#define ERR_EXTINGUISHED   0x09
#define ERR_SENSOR         0x0A
#define ERR_IGNITION       0x0B
#define ERR_STANDBY        0x0C

// =======================================================================================
// [3] OBIEKTY GLOBALNE I ZMIENNE
// =======================================================================================

String version = "1.10.2";

// Główne obiekty
WebServer server(80);
Preferences prefs;
WiFiClient espClient;
PubSubClient mqtt(espClient);
U8G2_SSD1306_128X64_NONAME_F_HW_I2C display(U8G2_R0, U8X8_PIN_NONE);

// Protokół i RF
String heaterVersion = "V2";
uint32_t customFrequency = 0;
bool autoMenuV1 = true;
unsigned long lastMenuChangeV1 = 0;
const unsigned long menuIntervalV1 = 3500;
const unsigned long commandLockTimeV1 = 5000;
unsigned long lastCommandTimeV1 = 0;
byte myAddrV1[3] = {0x19, 0x52, 0x4B};
bool hasFreshAmbientSample = false;
bool smaBufferResetPending = false;
uint8_t v2ConsecutiveMisses = 0;

// Nieblokująca kolejka wielokrokowych komend RF (UP/DOWN)
struct RfStepQueue {
    bool active = false;
    uint8_t cmd = 0;
    int remaining = 0;
    unsigned long lastStepTime = 0;
} rfStepQueue;
const unsigned long rfStepIntervalMs = 600;

// Sieć i nadzór Wi-Fi
String apSSID = "Diesel-Pilot";
String apPassword = "12345678";
String staSSID = "";
String staPassword = "";
bool useAP = true;
bool apFallbackActive = false;

volatile bool wifiConnected = false;
volatile bool wifiJustConnected = false;
volatile bool wifiJustDisconnected = false;
volatile uint8_t wifiLastDisconnectReason = 0;

unsigned long wifiDisconnectStart = 0;
unsigned long lastWiFiRetry = 0;
uint16_t wifiRetryCount = 0;
unsigned long wifiReconnectCount = 0;

const unsigned long WIFI_FIRST_RETRY_MS      = 5000UL;   // Pierwsza interwencja po 5 s (czas dla auto-reconnect)
const unsigned long WIFI_RETRY_INTERVAL_MS   = 15000UL;  // Kolejne próby co 15 s
const unsigned long WIFI_AP_CLIENT_RETRY_MS  = 60000UL;  // Gdy ktoś podpięty do awaryjnego AP
const unsigned long WIFI_AP_FALLBACK_MS      = 180000UL; // Awaryjny AP po 3 min braku Wi-Fi
const unsigned long WIFI_HARD_REBOOT_MS      = 900000UL; // Ostateczny restart po 15 min (gdy bezpiecznie)

// MQTT
String deviceName = "DieselPilot";
String mqttServer = "";
int mqttPort = 1883;
String mqttTopic = "diesel";
String mqttUser = "";
String mqttPassword = "";
bool mqttAuthEnabled = false;
bool mqttEnabled = false;
bool needMqttUpdate = false;
bool needStaticMqttPublish = false;
bool needDiscoveryPublish = false;
unsigned long lastMqttPublish = 0;
unsigned long lastMQTTRetry = 0;
uint8_t mqttRetryCount = 0;
const unsigned long mqttFastRetryInterval = 10000UL;
const unsigned long mqttSlowRetryInterval = 30000UL;
const unsigned long mqttHeartbeatInterval = 30000UL;

// OTA (ArduinoOTA + Web OTA)
bool   otaEnabled     = false;
String otaPassword    = "";
bool   otaRunning     = false;
bool   otaInProgress  = false;
bool   webOtaAuthorized = false;
bool   webOtaFailed     = false;
String webOtaErrorMsg   = "";
int    webOtaLastPct    = -1;

// Pamięć statusu pieca
uint32_t heaterAddress = 0x00000000;
uint8_t packetSeq = 0;
bool heaterPaired = false;

struct {
    uint8_t state = 0;
    uint8_t power = 3;
    uint16_t voltage = 0;
    int8_t rawAmbientTemp = 0; // Odczyt surowy dla filtru
    int8_t ambientTemp = 0;    // Odczyt wygładzony (SMA)
    uint8_t caseTemp = 0;
    int8_t setpoint = 0;
    uint8_t pumpFreq = 0;
    bool autoMode = false;
    int16_t rssi = 0;
    uint8_t errorCode = 0;
    unsigned long lastUpdate = 0;
} heaterStatus;

// Historia błędów
struct ErrorHistoryEntry {
    uint8_t errorCode;
    unsigned long timestamp;
};
ErrorHistoryEntry errorHistory[10];
int errorHistoryIndex = 0;

// Ostatnia ramka V1
byte lastCmdV1 = 0, lastSubV1 = 0, lastB7V1 = 0, lastB8V1 = 0;
volatile bool haveFrameV1 = false;
unsigned long frameCounterV1 = 0;

// Wyświetlacz OLED - usypianie w trybie OFF
unsigned long displayOffStartTime = 0;
bool displayWasOff = false;
bool displayAutoAsleep = false;
bool displayDimmed = false;
const unsigned long OLED_DIM_AFTER_MS   = 10 * 60 * 1000UL; // Przyciemnienie po 10 min w OFF
const unsigned long OLED_SLEEP_AFTER_MS = 15 * 60 * 1000UL; // Całkowite uśpienie po 15 min w OFF

// Bufor wyświetlacza
String displayLine1 = "Diesel Pilot";
String displayLine2 = "Initializing...";
String displayLine3 = "";
String displayLine4 = "";

// Blokady i kolejkowanie komend (Optymistyczny UX)
bool isSwitchPending = false;
bool pendingSwitchState = false;
bool isModePending = false;
bool pendingModeIsAuto = false;
bool isSetpointPending = false;
int8_t pendingSetpointTarget = -1;
bool isAutoSetpointPending = false;
int8_t pendingAutoSetpointTarget = -1;
unsigned long pendingStartTime = 0;
bool isCommandPending = false;

// Status zadania (Task Status)
String currentTaskMessage = "Gotowość";
unsigned long statusMessageTime = 0;
bool revertStatusPending = false;

// Auto-Off Timer
bool timerEnabled = false;
int timerDurationMins = 60;
bool timerActive = false;
unsigned long timerStartTime = 0;
bool lastHeaterOnState = false;

// Deklaracje wyprzedzające
void publishMQTT(bool includeStatic = false);
void publishDiscovery();
void updateDisplay();
void setupOTA();
void restartOTA();

// =======================================================================================
// [4] FUNKCJE POMOCNICZE
// =======================================================================================

inline void feedWatchdog() {
    esp_task_wdt_reset();
}

unsigned long long getUptimeMinutes() {
    return (unsigned long long)(esp_timer_get_time() / 60000000ULL);
}

String jsonEscape(const String& input) {
    String out;
    out.reserve(input.length() + 8);
    for (size_t i = 0; i < input.length(); i++) {
        char c = input.charAt(i);
        switch (c) {
            case '\"': out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\b': out += "\\b";  break;
            case '\f': out += "\\f";  break;
            case '\n': out += "\\n";  break;
            case '\r': out += "\\r";  break;
            case '\t': out += "\\t";  break;
            default:
                if ((uint8_t)c >= 0x20) out += c;
                break;
        }
    }
    return out;
}

String getFormattedPairingAddress() {
    if (!heaterPaired) return "Not paired";
    if (heaterVersion == "V1") {
        char bufA[16];
        sprintf(bufA, "%02X%02X%02X", myAddrV1[0], myAddrV1[1], myAddrV1[2]);
        return String(bufA);
    }
    return "0x" + String(heaterAddress, HEX);
}

int getWifiPercent(int rssi) {
    if (rssi <= -100 || rssi == 0) return 0;
    if (rssi >= -50) return 100;
    return 2 * (rssi + 100);
}

bool isHeaterOffState(uint8_t state) {
    return (state == STATE_OFF || state == STATE_COOLING ||
            state == STATE_SHUTDOWN || state == STATE_SHUTTING_DOWN);
}

void updateTaskStatus(String msg, bool autoRevert = false) {
    currentTaskMessage = msg;
    if (mqttEnabled && mqtt.connected()) {
        mqtt.publish((mqttTopic + "/task_status").c_str(), currentTaskMessage.c_str(), true);
    }
    Serial.println("STATUS ZADANIA: " + msg);

    if (autoRevert) {
        statusMessageTime = millis();
        revertStatusPending = true;
    } else {
        revertStatusPending = false;
    }
}

bool isDisplayPhysicallyOn() {
    return otaInProgress || (displayEnabled && !displayAutoAsleep);
}

const char* getDisplayStateName() {
    if (otaInProgress)     return "OTA";
    if (!displayEnabled)   return "OFF";
    if (displayAutoAsleep) return "SLEEP";
    if (displayDimmed)     return "DIM";
    return "ON";
}

void wakeDisplay() {
    displayOffStartTime = millis();
    displayWasOff = (heaterStatus.state == STATE_OFF);
    displayDimmed = false;
    if (displayAutoAsleep) {
        displayAutoAsleep = false;
        needMqttUpdate = true;
    }
}

int8_t calibrateAmbientTemp(int8_t rawTemp) {
    // Protokół V1 koduje temperaturę krokiem 2°C (jak voltage/caseTemp/setpoint):
    // 4-miesięczna kalibracja względem czujników w garażu (R² = 0.98): T = (raw - 15) * 2
    int16_t corrected = ((int16_t)rawTemp - 15) * 2;
    return (int8_t)corrected;
}

const char* getErrorName(uint8_t code) {
    switch (code) {
        case ERR_NONE:         return "NORMAL";
        case ERR_ON:           return "NORMAL";
        case ERR_UNDERVOLTAGE: return "UNDERVOLTAGE";
        case ERR_OVERVOLTAGE:  return "OVERVOLTAGE";
        case ERR_SPARK_PLUG:   return "SPARK PLUG";
        case ERR_OIL_PUMP:     return "OIL PUMP";
        case ERR_OVERHEAT:     return "OVERHEAT";
        case ERR_MOTOR:        return "MOTOR";
        case ERR_DISCONNECT:   return "DISCONNECT";
        case ERR_EXTINGUISHED: return "EXTINGUISHED";
        case ERR_SENSOR:       return "SENSOR";
        case ERR_IGNITION:     return "IGNITION";
        case ERR_STANDBY:      return "STANDBY";
        default:               return "UNKNOWN";
    }
}

void addErrorToHistory(uint8_t errorCode) {
    if (errorCode == ERR_NONE) return;
    if (errorHistoryIndex > 0 && errorHistory[(errorHistoryIndex - 1) % 10].errorCode == errorCode) return;
    errorHistory[errorHistoryIndex % 10].errorCode = errorCode;
    errorHistory[errorHistoryIndex % 10].timestamp = millis();
    errorHistoryIndex++;
}

// =======================================================================================
// [5] OBSŁUGA CC1101 I PROTOKOŁU SPI (Z TIMEOUTEM MISO)
// =======================================================================================

bool cc1101_waitMiso() {
    unsigned long start = micros();
    while (digitalRead(PIN_MISO)) {
        if (micros() - start > 5000UL) {
            return false;
        }
    }
    return true;
}

void cc1101_writeReg(uint8_t addr, uint8_t val) {
    digitalWrite(PIN_SS, LOW);
    if (cc1101_waitMiso()) {
        SPI.transfer(addr);
        SPI.transfer(val);
    }
    digitalWrite(PIN_SS, HIGH);
}

void cc1101_writeBurst(uint8_t addr, uint8_t len, uint8_t* bytes) {
    digitalWrite(PIN_SS, LOW);
    if (cc1101_waitMiso()) {
        SPI.transfer(addr);
        for (int i = 0; i < len; i++) SPI.transfer(bytes[i]);
    }
    digitalWrite(PIN_SS, HIGH);
}

void cc1101_strobe(uint8_t addr) {
    digitalWrite(PIN_SS, LOW);
    if (cc1101_waitMiso()) {
        SPI.transfer(addr);
    }
    digitalWrite(PIN_SS, HIGH);
}

uint8_t cc1101_readReg(uint8_t addr) {
    uint8_t val = 0;
    digitalWrite(PIN_SS, LOW);
    if (cc1101_waitMiso()) {
        SPI.transfer(addr);
        val = SPI.transfer(0xFF);
    }
    digitalWrite(PIN_SS, HIGH);
    return val;
}

uint16_t crc16_modbus(uint8_t* buf, int len) {
    uint16_t crc = 0xFFFF;
    for (int pos = 0; pos < len; pos++) {
        crc ^= (uint8_t)buf[pos];
        for (int i = 8; i != 0; i--) {
            if ((crc & 0x0001) != 0) { crc >>= 1; crc ^= 0xA001; }
            else { crc >>= 1; }
        }
    }
    return crc;
}

void cc1101_init() {
    cc1101_strobe(0x30); delay(100);
    cc1101_writeReg(0x00, 0x07); cc1101_writeReg(0x02, 0x06);
    cc1101_writeReg(0x03, 0x47); cc1101_writeReg(0x07, 0x04);
    cc1101_writeReg(0x08, 0x05); cc1101_writeReg(0x0A, 0x00);
    cc1101_writeReg(0x0B, 0x06); cc1101_writeReg(0x0C, 0x00);
    cc1101_writeReg(0x0D, 0x10); cc1101_writeReg(0x0E, 0xB0);
    cc1101_writeReg(0x0F, 0x9C); cc1101_writeReg(0x10, 0xF8);
    cc1101_writeReg(0x11, 0x93); cc1101_writeReg(0x12, 0x13);
    cc1101_writeReg(0x13, 0x22); cc1101_writeReg(0x14, 0xF8);
    cc1101_writeReg(0x15, 0x26); cc1101_writeReg(0x17, 0x30);
    cc1101_writeReg(0x18, 0x18); cc1101_writeReg(0x19, 0x16);
    cc1101_writeReg(0x1A, 0x6C); cc1101_writeReg(0x1B, 0x03);
    cc1101_writeReg(0x1C, 0x40); cc1101_writeReg(0x1D, 0x91);
    cc1101_writeReg(0x20, 0xFB); cc1101_writeReg(0x21, 0x56);
    cc1101_writeReg(0x22, 0x17); cc1101_writeReg(0x23, 0xE9);
    cc1101_writeReg(0x24, 0x2A); cc1101_writeReg(0x25, 0x00);
    cc1101_writeReg(0x26, 0x1F); cc1101_writeReg(0x2C, 0x81);
    cc1101_writeReg(0x2D, 0x35); cc1101_writeReg(0x2E, 0x09);
    cc1101_writeReg(0x09, 0x00); cc1101_writeReg(0x04, 0x7E);
    cc1101_writeReg(0x05, 0x3C);
    uint8_t paTable[8] = {0x00, 0x12, 0x0E, 0x34, 0x60, 0xC5, 0xC1, 0xC0};
    cc1101_writeBurst(0x7E, 8, paTable);
    cc1101_strobe(0x31); cc1101_strobe(0x36); cc1101_strobe(0x3B);
    cc1101_strobe(0x36); cc1101_strobe(0x3A); delay(136);
    Serial.println("Hardware: CC1101 initialized @ 433.937 MHz (V2)");
}

void cc1101_init_V1() {
    cc1101_strobe(0x30); delay(100);
    const byte configRegsV1[] = {
        0x0B, 0x06, 0x0D, 0x10, 0x0E, 0xB0, 0x0F, 0xC2,
        0x10, 0x86, 0x11, 0x83, 0x12, 0x12, 0x13, 0x22,
        0x04, 0x09, 0x05, 0x1A, 0x06, 0x0A, 0x08, 0x00,
        0x15, 0x40, 0x18, 0x18, 0x23, 0xFF
    };
    for (size_t i = 0; i < sizeof(configRegsV1); i += 2)
        cc1101_writeReg(configRegsV1[i], configRegsV1[i + 1]);
    cc1101_strobe(0x36); delay(5); cc1101_strobe(0x34);

    Serial.println("Hardware: CC1101 initialized @ 433.952 MHz (V1)");
}

void cc1101_setFrequency(uint32_t freqHz) {
    if (freqHz > 0 && freqHz < 1000) freqHz *= 1000000;
    cc1101_strobe(0x36);
    delay(5);
    uint32_t freq = ((uint64_t)freqHz * 65536) / 26000000;
    cc1101_writeReg(0x0D, (freq >> 16) & 0xFF);
    cc1101_writeReg(0x0E, (freq >> 8) & 0xFF);
    cc1101_writeReg(0x0F, freq & 0xFF);

    Serial.printf("Hardware: Custom frequency set: %lu Hz\n", (unsigned long)freqHz);
    cc1101_strobe(0x33);
    delay(5);
    if (heaterVersion == "V1") {
        cc1101_strobe(0x3A);
        cc1101_strobe(0x34);
    }
}

// =======================================================================================
// [6] DEKODOWANIE I KOMUNIKACJA (V1 / V2)
// =======================================================================================

void rxFlushV1() { cc1101_strobe(0x36); cc1101_strobe(0x3A); delay(5); }
void rxEnableV1() { cc1101_strobe(0x36); delay(5); cc1101_strobe(0x34); }

void sendFrame_V1(byte cmd, byte sub, byte d1, byte d2) {
    byte frame[10] = {0x2B, 0x01, myAddrV1[0], myAddrV1[1], myAddrV1[2], cmd, sub, d1, d2, 0x00};
    cc1101_strobe(0x36); cc1101_strobe(0x3B);
    for (int i = 0; i < 10; i++) cc1101_writeReg(0x3F, frame[i]);
    cc1101_strobe(0x35); delay(100);
    rxFlushV1(); rxEnableV1();
}

void decodePacket_V1(byte* data) {
    if (data[2] != myAddrV1[0] || data[3] != myAddrV1[1] || data[4] != myAddrV1[2]) return;

    uint8_t cmd = data[5], sub = data[6], b7 = data[7], b8 = data[8];

    // Walidacja ramki V1 — odrzuca przesunięte/uszkodzone ramki (np. 38 31 00 06, 31 00 00 06)
    if (cmd != 0x31 && cmd != 0x32) return;
    uint8_t frameType = sub & 0xF0;
    if (frameType != 0x00 && frameType != 0x20 && frameType != 0x60 && frameType != 0xA0) return;
    if (cmd == 0x31 && frameType == 0x00) {
        bool validVolt = (b7 >= 0x04 && b7 <= 0x10); // 8V..32V
        bool validErr  = (b7 >= 0x61 && b7 <= 0x64); // kody błędów V1
        if (!validVolt && !validErr) return;
        // Odrzuć duplikację bajtu b7->b8 (np. 31 00 06 06 bez bitu 7)
        if (validVolt && b8 == b7 && (b8 & 0x80) == 0) return;
    }

    Serial.printf("RF V1: CMD=%02X SUB=%02X B7=%02X B8=%02X\n", cmd, sub, b7, b8);

    lastCmdV1 = cmd; lastSubV1 = sub; lastB7V1 = b7; lastB8V1 = b8;
    frameCounterV1++;
    haveFrameV1 = true;

    bool fanOn  = sub & 0x08;
    bool pumpOn = sub & 0x04;
    bool glowOn = sub & 0x02;

    if (cmd == 0x31 || cmd == 0x32) {
        heaterStatus.errorCode = ERR_NONE;
    }

    if (frameType == 0x00) {
        heaterStatus.state = STATE_OFF;
        heaterStatus.autoMode = false;
        heaterStatus.power = 3;
        heaterStatus.pumpFreq = 30;

        if (b7 == 0x61)      heaterStatus.errorCode = ERR_OIL_PUMP;
        else if (b7 == 0x62) heaterStatus.errorCode = ERR_SPARK_PLUG;
        else if (b7 == 0x63) heaterStatus.errorCode = ERR_SENSOR;

    } else if (frameType == 0x60) {
        heaterStatus.state = STATE_COOLING;
        if (b7 == 0x64) heaterStatus.errorCode = ERR_EXTINGUISHED;

    } else if (frameType == 0x20 || frameType == 0xA0) {
        if (glowOn && !pumpOn)      heaterStatus.state = STATE_WARMING;
        else if (glowOn && pumpOn)  heaterStatus.state = STATE_PRE_RUN;
        else if (!glowOn && pumpOn) heaterStatus.state = STATE_RUNNING;
        else if (fanOn)             heaterStatus.state = STATE_STARTUP;
        else                        heaterStatus.state = STATE_RUNNING;
    }

    if ((cmd == 0x32 && frameType == 0x20) || (cmd == 0x31 && frameType == 0x00 && b7 <= 0x60)) {
        heaterStatus.voltage = (b7 * 2 + (b8 & 0x01)) * 10;

        if (cmd == 0x31 && frameType == 0x00) {
            int8_t rawTemp = b8 & 0x7F;
            if (rawTemp & 0x40) rawTemp -= 128;
            heaterStatus.rawAmbientTemp = calibrateAmbientTemp(rawTemp);
            hasFreshAmbientSample = true;
        }
    }

    if (cmd == 0x31) {
        if (frameType == 0x20) {
            if (b7 <= 0x06) {
                heaterStatus.autoMode = false;
                heaterStatus.power = (b7 * 2) + (b8 >> 7);
                heaterStatus.pumpFreq = heaterStatus.power * 10;

                int8_t rawTemp = b8 & 0x7F;
                if (rawTemp & 0x40) rawTemp -= 128;
                heaterStatus.rawAmbientTemp = calibrateAmbientTemp(rawTemp);
                hasFreshAmbientSample = true;

            } else if (b7 >= 32 && b7 <= 60) {
                heaterStatus.autoMode = true;

                int8_t newSetpoint = (b7 - 32) * 2 + (b8 >> 7);
                if (newSetpoint != 0) {
                    if (heaterStatus.setpoint != newSetpoint) {
                        heaterStatus.setpoint = newSetpoint;
                        prefs.putInt("lastSet", (int)heaterStatus.setpoint);
                    }
                }

                heaterStatus.power = 0;

                int8_t rawTemp = b8 & 0x7F;
                if (rawTemp & 0x40) rawTemp -= 128;
                heaterStatus.rawAmbientTemp = calibrateAmbientTemp(rawTemp);
                hasFreshAmbientSample = true;
            }
        } else if (frameType == 0xA0) {
            heaterStatus.caseTemp = b7 * 2;
        }
    }

    addErrorToHistory(heaterStatus.errorCode);
    heaterStatus.lastUpdate = millis();
    if (heaterStatus.lastUpdate == 0) heaterStatus.lastUpdate = 1; // unikaj 0 przy przepełnieniu millis()
    needMqttUpdate = true;
}

void updateHeaterStatus_V1() {
    if (!heaterPaired) return;
    unsigned long now = millis();
    static unsigned long lastPoll = 0;

    if (now - lastPoll >= 100) {
        lastPoll = now;
        uint8_t rxBytes = cc1101_readReg(0xBB) & 0x7F;
        if (rxBytes >= 10) {
            // CC1101 Errata SWRZ020: odczekaj na koniec ramki i przejdź w IDLE przed odczytem RXFIFO
            delay(20);
            cc1101_strobe(0x36);
            byte buf[10];
            for (int i = 0; i < 10; i++) buf[i] = cc1101_readReg(0xBF);
            decodePacket_V1(buf);
            rxFlushV1(); rxEnableV1();
        }
    }

    if (autoMenuV1 && heaterPaired && !rfStepQueue.active) {
        if (now - lastCommandTimeV1 > commandLockTimeV1) {
            if (now - lastMenuChangeV1 >= menuIntervalV1) {
                lastMenuChangeV1 = now;
                sendFrame_V1(0x29, 0x00, 0x00, 0x00);
                delay(150);
                sendFrame_V1(0x2B, 0xAA, 0x80, 0x00);
            }
        }
    }
}

void txFlush() { cc1101_strobe(0x36); cc1101_strobe(0x3B); delay(16); }

void txBurst(uint8_t len, uint8_t* bytes) {
    txFlush();
    cc1101_writeBurst(0x7F, len, bytes);
    cc1101_strobe(0x35);
}

void sendCommand(uint8_t cmd) {
    if (!heaterPaired) return;
    if (cmd != CMD_WAKEUP) wakeDisplay();

    if (heaterVersion == "V1") {
        lastCommandTimeV1 = millis();
        if (cmd == CMD_POWER) {
            if (isHeaterOffState(heaterStatus.state))
                sendFrame_V1(0x2B, 0xAD, 0x80, 0x00);
            else
                sendFrame_V1(0x2B, 0xAE, 0x00, 0x00);
        } else if (cmd == CMD_UP)   sendFrame_V1(0x2B, 0xA9, 0x00, 0x00);
        else if (cmd == CMD_DOWN)   sendFrame_V1(0x2B, 0xA9, 0x80, 0x00);
        else if (cmd == CMD_MODE)   sendFrame_V1(0x2B, 0xAA, 0x00, 0x00);
        return;
    }

    uint8_t v2cmd = cmd;
    uint8_t buf[10];
    buf[0] = 9; buf[1] = v2cmd;
    buf[2] = (heaterAddress >> 24) & 0xFF;
    buf[3] = (heaterAddress >> 16) & 0xFF;
    buf[4] = (heaterAddress >> 8) & 0xFF;
    buf[5] = heaterAddress & 0xFF;
    buf[6] = packetSeq++; buf[9] = 0;

    uint16_t crc = crc16_modbus(buf, 7);
    buf[7] = (crc >> 8) & 0xFF; buf[8] = crc & 0xFF;

    for (int i = 0; i < 10; i++) {
        txBurst(10, buf);
        unsigned long t = millis();
        while (cc1101_readReg(0xF5) != 0x01) {
            delay(1);
            if (millis() - t > 100) return;
        }
    }
}

void rxFlush() { cc1101_strobe(0x36); cc1101_readReg(0xBF); cc1101_strobe(0x3A); delay(16); }
void rxEnable() { cc1101_strobe(0x34); }

bool receivePacket(uint8_t* bytes, uint16_t timeout) {
    unsigned long t = millis();
    uint8_t rxLen;
    rxFlush(); rxEnable();
    while (1) {
        yield();
        feedWatchdog();
        if (millis() - t > timeout) return false;
        while (!digitalRead(PIN_GDO2)) {
            yield();
            feedWatchdog();
            if (millis() - t > timeout) return false;
        }
        delay(5);
        rxLen = cc1101_readReg(0xFB);
        if (rxLen >= 23 && rxLen <= 26) break;
        rxFlush(); rxEnable();
    }
    for (int i = 0; i < rxLen; i++) bytes[i] = cc1101_readReg(0xBF);
    rxFlush();
    uint16_t crc = crc16_modbus(bytes, 21);
    uint16_t rxCrc = (bytes[21] << 8) | bytes[22];
    return (crc == rxCrc);
}

void updateHeaterStatus() {
    if (!heaterPaired) return;

    sendCommand(CMD_WAKEUP);
    uint8_t buf[32];
    uint16_t rxTimeout = (v2ConsecutiveMisses >= 3) ? 1000 : 2000;

    if (receivePacket(buf, rxTimeout)) {
        uint32_t addr = ((uint32_t)buf[2] << 24) | ((uint32_t)buf[3] << 16) |
                        ((uint32_t)buf[4] << 8) | buf[5];

        if (addr == heaterAddress) {
            v2ConsecutiveMisses = 0;
            heaterStatus.state = buf[6];
            heaterStatus.power = buf[7];
            heaterStatus.errorCode = buf[7];
            heaterStatus.voltage = buf[9];
            heaterStatus.rawAmbientTemp = (int8_t)buf[10];
            hasFreshAmbientSample = true;
            heaterStatus.caseTemp = buf[12];

            // Odrzucanie błędu 0°C
            int8_t newSetpoint = (int8_t)buf[13];
            if (newSetpoint != 0) {
                if (heaterStatus.setpoint != newSetpoint) {
                    heaterStatus.setpoint = newSetpoint;
                    prefs.putInt("lastSet", (int)heaterStatus.setpoint);
                }
            }

            heaterStatus.autoMode = (buf[14] == 0x32);
            heaterStatus.pumpFreq = buf[15];
            heaterStatus.rssi = (buf[23] - (buf[23] >= 128 ? 256 : 0)) / 2 - 74;
            heaterStatus.lastUpdate = millis();
            if (heaterStatus.lastUpdate == 0) heaterStatus.lastUpdate = 1;

            addErrorToHistory(heaterStatus.errorCode);
            needMqttUpdate = true;
            return;
        }
    }

    if (v2ConsecutiveMisses < 255) v2ConsecutiveMisses++;
}

void updateAmbientSMA() {
    static const int TEMP_BUFFER_SIZE = 20;
    static int8_t tempBuf[TEMP_BUFFER_SIZE];
    static uint8_t tempBufIdx = 0;
    static bool tempBufInit = false;

    if (smaBufferResetPending) {
        tempBufInit = false;
        tempBufIdx = 0;
        smaBufferResetPending = false;
    }

    if (!hasFreshAmbientSample) return;
    hasFreshAmbientSample = false;

    if (!tempBufInit) {
        for (int i = 0; i < TEMP_BUFFER_SIZE; i++) tempBuf[i] = heaterStatus.rawAmbientTemp;
        tempBufInit = true;
    }

    tempBuf[tempBufIdx] = heaterStatus.rawAmbientTemp;
    tempBufIdx = (tempBufIdx + 1) % TEMP_BUFFER_SIZE;

    long sum = 0;
    for (int i = 0; i < TEMP_BUFFER_SIZE; i++) sum += tempBuf[i];
    heaterStatus.ambientTemp = (int8_t)round(sum / (float)TEMP_BUFFER_SIZE);
}

void processRfStepQueue() {
    if (!rfStepQueue.active) return;

    unsigned long now = millis();
    if (rfStepQueue.lastStepTime == 0 || (now - rfStepQueue.lastStepTime >= rfStepIntervalMs)) {
        rfStepQueue.lastStepTime = now;
        sendCommand(rfStepQueue.cmd);
        rfStepQueue.remaining--;
        pendingStartTime = now; // Odmierzaj timeout potwierdzenia od ostatniego wysłanego kroku

        if (rfStepQueue.remaining <= 0) {
            rfStepQueue.active = false;
            updateTaskStatus("Oczekiwanie na potwierdzenie...");
            needMqttUpdate = true;
        }
    }
}

uint32_t findHeater(uint16_t timeout) {
    Serial.println("System: Searching for heater...");
    displayLine2 = "Pairing...";
#if USE_OLED
    display.clearBuffer();
    display.setFont(u8g2_font_8x13_tf);
    display.drawStr(10, 32, "Pairing...");
    display.sendBuffer();
#endif
    uint8_t buf[32];
    if (receivePacket(buf, timeout)) {
        return ((uint32_t)buf[2] << 24) | ((uint32_t)buf[3] << 16) |
               ((uint32_t)buf[4] << 8) | buf[5];
    }
    return 0;
}

const char* getStateName(uint8_t state) {
    switch (state) {
        case STATE_OFF:            return "OFF";
        case STATE_STARTUP:        return "STARTUP";
        case STATE_WARMING:        return "WARMING";
        case STATE_WARMING_WAIT:   return "WARM WAIT";
        case STATE_PRE_RUN:        return "PRE-RUN";
        case STATE_RUNNING:        return "RUNNING";
        case STATE_SHUTDOWN:       return "SHUTDOWN";
        case STATE_SHUTTING_DOWN:  return "SHUTTING";
        case STATE_COOLING:        return "COOLING";
        default:                   return "UNKNOWN";
    }
}

// =======================================================================================
// [7] NADZÓR SIECI WI-FI (AUTO-RECONNECT + AP_STA FALLBACK)
// =======================================================================================

void onWiFiEvent(WiFiEvent_t event, WiFiEventInfo_t info) {
    switch (event) {
        case ARDUINO_EVENT_WIFI_STA_GOT_IP:
            wifiConnected = true;
            wifiJustConnected = true;
            wifiJustDisconnected = false;
            break;
        case ARDUINO_EVENT_WIFI_STA_DISCONNECTED:
            wifiLastDisconnectReason = info.wifi_sta_disconnected.reason;
            if (wifiConnected) {
                wifiJustDisconnected = true;
            }
            wifiConnected = false;
            break;
        default:
            break;
    }
}

void enableFallbackAP() {
    if (apFallbackActive) return;
    WiFi.mode(WIFI_AP_STA);
    WiFi.softAP(apSSID.c_str(), apPassword.c_str());
    apFallbackActive = true;
    useAP = true;
    Serial.println("Network: Fallback AP enabled (WIFI_AP_STA: " + apSSID + " / " + WiFi.softAPIP().toString() + ")");
}

void disableFallbackAP() {
    if (!apFallbackActive) return;
    if (WiFi.softAPgetStationNum() > 0) return; // Nie rozłączaj aktywnego klienta AP
    WiFi.softAPdisconnect(true);
    WiFi.mode(WIFI_STA);
    apFallbackActive = false;
    useAP = false;
    Serial.println("Network: Fallback AP disabled (pure STA mode)");
}

void handleWiFi() {
    if (staSSID.length() == 0) return; // Tryb wyłącznie AP (brak skonfigurowanej sieci domowej)

    // 1) Świeżo odzyskane połączenie STA
    if (wifiJustConnected) {
        wifiJustConnected = false;
        bool wasDisconnected = (wifiDisconnectStart > 0 || apFallbackActive);
        wifiDisconnectStart = 0;
        wifiRetryCount = 0;
        useAP = false;
        WiFi.setSleep(false);

        if (wasDisconnected) {
            wifiReconnectCount++;
        }

        Serial.printf("Network: STA Connected (IP: %s, RSSI: %d dBm, reconnects: %lu)\n",
                      WiFi.localIP().toString().c_str(), WiFi.RSSI(), wifiReconnectCount);

        disableFallbackAP();
        restartOTA();

        // Natychmiastowe wznowienie MQTT po powrocie sieci
        lastMQTTRetry = 0;
        mqttRetryCount = 0;
        needMqttUpdate = true;
        needStaticMqttPublish = true;
        return;
    }

    // Jeśli STA wróciło i klient AP właśnie się rozłączył — zamknij awaryjny AP
    if (wifiConnected && WiFi.status() == WL_CONNECTED) {
        if (apFallbackActive && WiFi.softAPgetStationNum() == 0) {
            disableFallbackAP();
        }
        return;
    }

    // 2) Wykrycie utraty połączenia
    if (wifiJustDisconnected) {
        wifiJustDisconnected = false;
        Serial.printf("Network: WiFi disconnected (reason: %u)\n", (unsigned)wifiLastDisconnectReason);
        if (wifiDisconnectStart == 0) {
            wifiDisconnectStart = millis();
            lastWiFiRetry = millis();
            wifiRetryCount = 0;
        }
        if (mqtt.connected()) {
            mqtt.disconnect();
        }
    }

    wifiConnected = false;
    unsigned long now = millis();
    if (wifiDisconnectStart == 0) {
        wifiDisconnectStart = now;
        lastWiFiRetry = now;
    }

    unsigned long downMs = now - wifiDisconnectStart;

    // 3) Po 3 minutach bez Wi-Fi uruchom awaryjny AP w trybie AP+STA (nadal próbując wrócić do STA)
    if (!apFallbackActive && downMs >= WIFI_AP_FALLBACK_MS) {
        enableFallbackAP();
    }

    // 4) Ostateczny fail-safe: po 15 min braku sieci zrestartuj ESP, o ile nie trwa nic krytycznego
    if (downMs >= WIFI_HARD_REBOOT_MS &&
        !timerActive &&
        !otaInProgress &&
        !isCommandPending &&
        !rfStepQueue.active &&
        (!apFallbackActive || WiFi.softAPgetStationNum() == 0)) {
        Serial.println("Network: WiFi offline >15 min — performing safety reboot...");
        delay(200);
        ESP.restart();
    }

    // 5) Cykliczne próby ponownego połączenia (nieblokujące)
    unsigned long retryInterval = WIFI_RETRY_INTERVAL_MS;
    if (apFallbackActive && WiFi.softAPgetStationNum() > 0) {
        retryInterval = WIFI_AP_CLIENT_RETRY_MS;
    } else if (wifiRetryCount == 0) {
        retryInterval = WIFI_FIRST_RETRY_MS;
    }

    if (now - lastWiFiRetry >= retryInterval) {
        lastWiFiRetry = now;
        wifiRetryCount++;

        if (wifiRetryCount % 4 == 0 && (!apFallbackActive || WiFi.softAPgetStationNum() == 0)) {
            // Co 4. próba (~60 s): pełny reset stosu radiowego Wi-Fi (bez restartu ESP)
            Serial.printf("Network: Full WiFi radio reset (attempt #%u)...\n", wifiRetryCount);
            WiFi.disconnect(true, true);
            WiFi.mode(WIFI_OFF);
            delay(150);
            feedWatchdog();
            WiFi.mode(apFallbackActive ? WIFI_AP_STA : WIFI_STA);
            WiFi.setHostname(deviceName.c_str());
            WiFi.setAutoReconnect(true);
            if (apFallbackActive) {
                WiFi.softAP(apSSID.c_str(), apPassword.c_str());
            }
            WiFi.begin(staSSID.c_str(), staPassword.c_str());
        } else {
            Serial.printf("Network: Reconnecting to %s (attempt #%u)...\n", staSSID.c_str(), wifiRetryCount);
            WiFi.disconnect(false, false);
            WiFi.begin(staSSID.c_str(), staPassword.c_str());
        }
    }
}

// =======================================================================================
// [8] MODUŁ OTA (ARDUINO OTA + WEB OTA)
// =======================================================================================

void setupOTA() {
    if (!otaEnabled || otaRunning) return;

    ArduinoOTA.setHostname(deviceName.c_str());
    if (otaPassword.length() > 0) ArduinoOTA.setPassword(otaPassword.c_str());

    ArduinoOTA.onStart([]() {
        otaInProgress = true;
        displayLine1 = "OTA UPDATE";
        displayLine2 = "Starting...";
        displayLine3 = "";
        displayLine4 = "";
        updateDisplay();
        feedWatchdog();
        Serial.println("OTA: Update started");
    });

    ArduinoOTA.onProgress([](unsigned int progress, unsigned int total) {
        static int lastPct = -1;
        static unsigned long lastOledMs = 0;
        feedWatchdog();
        int pct = total ? (int)((progress * 100UL) / total) : 0;
        if (pct != lastPct) {
            lastPct = pct;
            Serial.println("OTA: Flashing " + String(pct) + "%");
            if (millis() - lastOledMs >= 250 || pct == 100) {
                lastOledMs = millis();
                displayLine1 = "OTA UPDATE";
                displayLine2 = "Flashing " + String(pct) + "%";
                displayLine3 = "Do not power off";
                displayLine4 = "";
                updateDisplay();
            }
        }
    });

    ArduinoOTA.onEnd([]() {
        otaInProgress = false;
        displayLine1 = "OTA UPDATE";
        displayLine2 = "Complete!";
        displayLine3 = "Rebooting...";
        displayLine4 = "";
        updateDisplay();
        Serial.println("\nOTA: Update complete");
    });

    ArduinoOTA.onError([](ota_error_t error) {
        otaInProgress = false;
        displayLine1 = "OTA ERROR";
        displayLine2 = "Code: " + String((int)error);
        displayLine3 = "";
        displayLine4 = "";
        updateDisplay();
        Serial.printf("OTA: Error[%u]\n", error);
    });

    ArduinoOTA.begin();
    otaRunning = true;
    Serial.println("System: OTA Enabled");
}

void restartOTA() {
    if (!otaEnabled) return;
    if (otaRunning) {
        ArduinoOTA.end();
        otaRunning = false;
    }
    MDNS.end();
    setupOTA();
}

// =======================================================================================
// [9] ODBIÓR KOMEND MQTT (CALLBACK)
// =======================================================================================

void mqttCallback(char* topic, byte* payload, unsigned int length) {
    String message;
    message.reserve(length);
    for (unsigned int i = 0; i < length; i++) message += (char)payload[i];
    String topicStr = String(topic);

    // ── HOME ASSISTANT BIRTH MESSAGE (RESTART HA) ──
    if (topicStr == "homeassistant/status") {
        String lower = message;
        lower.toLowerCase();
        if (lower == "online") {
            Serial.println("MQTT: Home Assistant online — scheduling discovery & state refresh");
            needDiscoveryPublish = true;
            needStaticMqttPublish = true;
            needMqttUpdate = true;
        }
        return;
    }

    // ── SUROWE KOMENDY BEZ BLOKAD ──
    if (topicStr == mqttTopic + "/cmd/power")      sendCommand(CMD_POWER);
    else if (topicStr == mqttTopic + "/cmd/up")    sendCommand(CMD_UP);
    else if (topicStr == mqttTopic + "/cmd/down")  sendCommand(CMD_DOWN);
    else if (topicStr == mqttTopic + "/cmd/mode")  sendCommand(CMD_MODE);

    // ── BLOKOWANY INTERFEJS UX: POWER ──
    else if (topicStr == mqttTopic + "/cmd/switch") {
        message.toUpperCase();
        bool targetState = (message == "ON");

        if (targetState) {
            if (isCommandPending) {
                updateTaskStatus("Odrzucono: Trwa inne zadanie");
            } else if (heaterStatus.state == STATE_OFF) {
                updateTaskStatus("Wysyłanie: Włączanie ogrzewania...");
                sendCommand(CMD_POWER);
                pendingSwitchState = true;
                pendingStartTime = millis();
                isSwitchPending = true;
                isCommandPending = true;
                updateTaskStatus("Oczekiwanie na załączenie...");
            } else if (isHeaterOffState(heaterStatus.state)) {
                updateTaskStatus("Odrzucono: W trakcie chłodzenia");
            }
        } else {
            if (!isHeaterOffState(heaterStatus.state)) {
                rfStepQueue.active = false;
                updateTaskStatus("Wysyłanie: Wyłączanie ogrzewania...");
                sendCommand(CMD_POWER);

                isSwitchPending = true; pendingSwitchState = false;
                isModePending = false; isSetpointPending = false; isAutoSetpointPending = false;
                pendingStartTime = millis(); isCommandPending = true;
                updateTaskStatus("Oczekiwanie na wyłączenie...");
            }
        }
        needMqttUpdate = true;
    }

    // ── BLOKOWANY INTERFEJS UX: NATIVE CLIMATE MODE ──
    else if (topicStr == mqttTopic + "/cmd/climate_mode") {
        message.toLowerCase(); // "off", "auto", "heat"
        bool targetOff = (message == "off");

        // Polecenie WYŁĄCZ omija kolejkowanie (Fail-Safe)
        if (isCommandPending && !targetOff) {
            updateTaskStatus("Odrzucono: Trwa inne zadanie");
            needMqttUpdate = true; return;
        }

        bool actualOff = isHeaterOffState(heaterStatus.state);

        if (targetOff) {
            if (!actualOff) {
                rfStepQueue.active = false;
                updateTaskStatus("Wysyłanie: Wyłączanie (Termostat)...");
                sendCommand(CMD_POWER);
                isSwitchPending = true; pendingSwitchState = false;
                isModePending = false; isSetpointPending = false; isAutoSetpointPending = false;
                pendingStartTime = millis(); isCommandPending = true;
                updateTaskStatus("Oczekiwanie na wyłączenie...");
            }
        } else {
            bool targetIsAuto = (message == "auto");

            if (actualOff) {
                if (heaterStatus.state == STATE_OFF) {
                    updateTaskStatus("Wysyłanie: Włączanie (Termostat)...");
                    sendCommand(CMD_POWER);
                    isSwitchPending = true; pendingSwitchState = true;
                    pendingStartTime = millis(); isCommandPending = true;
                    updateTaskStatus("Oczekiwanie na załączenie...");
                } else {
                    updateTaskStatus("Odrzucono: W trakcie chłodzenia");
                }
            } else {
                if (heaterStatus.autoMode != targetIsAuto) {
                    String tName = targetIsAuto ? "Auto" : "Manual";
                    updateTaskStatus("Wysyłanie: Zmiana trybu na " + tName + "...");
                    sendCommand(CMD_MODE);
                    pendingModeIsAuto = targetIsAuto;
                    pendingStartTime = millis();
                    isModePending = true; isCommandPending = true;
                    updateTaskStatus("Oczekiwanie na potwierdzenie...");
                }
            }
        }
        needMqttUpdate = true;
    }

    // ── BLOKOWANY INTERFEJS UX: KARTA MODE SELECT ──
    else if (topicStr == mqttTopic + "/cmd/mode_select") {
        if (isCommandPending) {
            updateTaskStatus("Odrzucono: Trwa inne zadanie");
            needMqttUpdate = true; return;
        }

        bool targetIsAuto = (message == "Auto" || message == "AUTO");
        if (!isHeaterOffState(heaterStatus.state)) {
            if (heaterStatus.autoMode != targetIsAuto) {
                String targetName = targetIsAuto ? "Auto" : "Manual";
                updateTaskStatus("Wysyłanie: Zmiana trybu na " + targetName + "...");

                sendCommand(CMD_MODE);
                pendingModeIsAuto = targetIsAuto;
                pendingStartTime = millis();
                isModePending = true;
                isCommandPending = true;
                updateTaskStatus("Oczekiwanie na potwierdzenie...");
            }
        } else {
            updateTaskStatus("Odrzucono: Urządzenie wyłączone");
        }
        needMqttUpdate = true;
    }

    // ── BLOKOWANY INTERFEJS UX: MANUAL SETPOINT (H1-H6 Suwak, nieblokująca kolejka) ──
    else if (topicStr == mqttTopic + "/cmd/manual_setpoint") {
        if (isCommandPending) {
            updateTaskStatus("Odrzucono: Trwa inne zadanie");
            needMqttUpdate = true; return;
        }

        int target = round(message.toFloat());
        if (!isHeaterOffState(heaterStatus.state) && !heaterStatus.autoMode) {
            if (target >= 1 && target <= 6) {
                int currentPower = heaterStatus.power;
                if (currentPower < 1 || currentPower > 6) currentPower = 3;

                int diff = target - currentPower;
                if (diff != 0) {
                    updateTaskStatus("Wysyłanie: Zmiana nastawy na H" + String(target) + "...");
                    rfStepQueue.active = true;
                    rfStepQueue.cmd = (diff > 0) ? CMD_UP : CMD_DOWN;
                    rfStepQueue.remaining = abs(diff);
                    rfStepQueue.lastStepTime = 0;

                    pendingSetpointTarget = target;
                    pendingStartTime = millis();
                    isSetpointPending = true;
                    isCommandPending = true;
                }
            }
        } else {
            updateTaskStatus("Odrzucono: Zły tryb / wyłączone");
        }
        needMqttUpdate = true;
    }

    // ── BLOKOWANY INTERFEJS UX: CLIMATE PRESET (H1-H6, nieblokująca kolejka) ──
    else if (topicStr == mqttTopic + "/cmd/climate_preset") {
        if (isCommandPending) {
            updateTaskStatus("Odrzucono: Trwa inne zadanie");
            needMqttUpdate = true; return;
        }

        if (message.startsWith("H")) {
            int target = message.substring(1).toInt();

            if (!isHeaterOffState(heaterStatus.state) && !heaterStatus.autoMode) {
                if (target >= 1 && target <= 6) {
                    int currentPower = heaterStatus.power;
                    if (currentPower < 1 || currentPower > 6) currentPower = 3;

                    int diff = target - currentPower;
                    if (diff != 0) {
                        updateTaskStatus("Wysyłanie: Zmiana nastawy na H" + String(target) + "...");
                        rfStepQueue.active = true;
                        rfStepQueue.cmd = (diff > 0) ? CMD_UP : CMD_DOWN;
                        rfStepQueue.remaining = abs(diff);
                        rfStepQueue.lastStepTime = 0;

                        pendingSetpointTarget = target;
                        pendingStartTime = millis();
                        isSetpointPending = true;
                        isCommandPending = true;
                    }
                }
            } else {
                updateTaskStatus("Odrzucono: Wymagany tryb Grzanie (Manual)");
            }
        }
        needMqttUpdate = true;
    }

    // ── BLOKOWANY INTERFEJS UX: AUTO SETPOINT (Temperatura, nieblokująca kolejka) ──
    else if (topicStr == mqttTopic + "/cmd/auto_setpoint") {
        if (isCommandPending) {
            updateTaskStatus("Odrzucono: Trwa inne zadanie");
            needMqttUpdate = true;
            return;
        }

        int targetTemp = round(message.toFloat());
        if (!isHeaterOffState(heaterStatus.state) && heaterStatus.autoMode) {
            if (targetTemp >= 5 && targetTemp <= 40) {
                int currentTemp = heaterStatus.setpoint;
                int diff = targetTemp - currentTemp;

                if (diff != 0) {
                    updateTaskStatus("Wysyłanie: Zmiana temp. docelowej na " + String(targetTemp) + "°C...");
                    rfStepQueue.active = true;
                    rfStepQueue.cmd = (diff > 0) ? CMD_UP : CMD_DOWN;
                    rfStepQueue.remaining = abs(diff);
                    rfStepQueue.lastStepTime = 0;

                    pendingAutoSetpointTarget = targetTemp;
                    pendingStartTime = millis();
                    isAutoSetpointPending = true;
                    isCommandPending = true;
                }
            }
        } else {
            updateTaskStatus("Odrzucono: Wymagany tryb Auto / Włączone");
        }
        needMqttUpdate = true;
    }

    // ── AUTO-OFF TIMER ──
    else if (topicStr == mqttTopic + "/cmd/timer_switch") {
        message.toUpperCase();
        timerEnabled = (message == "ON");
        prefs.putBool("timerEn", timerEnabled);

        if (timerEnabled && !isHeaterOffState(heaterStatus.state)) {
            timerStartTime = millis();
            timerActive = true;
            updateTaskStatus("Timer włączony (" + String(timerDurationMins) + " min)", true);
        } else {
            timerActive = false;
            if (!timerEnabled) updateTaskStatus("Timer wyłączony", true);
        }
        needMqttUpdate = true;
    }
    else if (topicStr == mqttTopic + "/cmd/timer_duration") {
        timerDurationMins = message.toInt();
        if (timerDurationMins < 30) timerDurationMins = 30;
        if (timerDurationMins > 360) timerDurationMins = 360;
        prefs.putInt("timerDur", timerDurationMins);

        if (timerEnabled && !isHeaterOffState(heaterStatus.state)) {
            timerStartTime = millis();
            timerActive = true;
            updateTaskStatus("Timer zaktualizowany: " + String(timerDurationMins) + " min", true);
        }
        needMqttUpdate = true;
    }

    // ── POZOSTAŁE FUNKCJE SYSTEMOWE ──
    else if (topicStr == mqttTopic + "/cmd/reboot") {
        Serial.println("System: Rebooting via MQTT...");
        delay(500);
        ESP.restart();
    }
    else if (topicStr == mqttTopic + "/cmd/display") {
        message.toUpperCase();
        if (message == "ON") {
            displayEnabled = true;
            displayAutoAsleep = false;
            wakeDisplay();
        } else if (message == "OFF") {
            displayEnabled = false;
            displayAutoAsleep = false;
            displayDimmed = false;
        }

        prefs.putBool("dispEnabled", displayEnabled);
        needMqttUpdate = true;
    }
    else if (topicStr == mqttTopic + "/cmd/display_brightness") {
        displayBrightness = (uint8_t)constrain(message.toInt(), 0, 255);
        displayEnabled = true;
        wakeDisplay();
        prefs.putBool("dispEnabled", displayEnabled);
        prefs.putUInt("dispBright", displayBrightness);
        needMqttUpdate = true;
    }
}

// =======================================================================================
// [10] PUBLIKACJA DO HOME ASSISTANT (WYSYŁANIE MQTT)
// =======================================================================================

void publishDiscovery() {
    if (!mqtt.connected()) return;

    float freqMHz = 0.0;
    if (customFrequency > 0) {
        freqMHz = customFrequency / 1000000.0;
    } else {
        freqMHz = (heaterVersion == "V1") ? 433.952 : 433.937;
    }
    String modelName = heaterVersion + " (" + String(freqMHz, 3) + " MHz)";
    String safeDev = jsonEscape(deviceName);
    String safeTopic = jsonEscape(mqttTopic);

    String device = "\"device\":{\"identifiers\":[\"" + safeDev + "\"],\"name\":\"" + safeDev + "\",\"manufacturer\":\"PPTG\",\"model\":\"" + modelName + "\",\"sw_version\":\"" + version + "\"}";
    String avail  = "\"availability_topic\":\"" + safeTopic + "/status\",\"payload_available\":\"Online\",\"payload_not_available\":\"Offline\",";
    String topic, payload;

    auto pub = [&](const String& t, const String& p) {
        mqtt.publish(t.c_str(), p.c_str(), true);
        delay(5);
        yield();
        feedWatchdog();
    };

    topic = "homeassistant/sensor/" + deviceName + "/state/config";
    payload = "{\"name\":\"State\",\"state_topic\":\"" + safeTopic + "/state\",\"icon\":\"mdi:fire\",\"unique_id\":\"" + safeDev + "_state\"," + avail + device + "}";
    pub(topic, payload);

    topic = "homeassistant/sensor/" + deviceName + "/voltage/config";
    payload = "{\"name\":\"Voltage\",\"state_topic\":\"" + safeTopic + "/voltage\",\"unit_of_measurement\":\"V\",\"device_class\":\"voltage\",\"state_class\":\"measurement\",\"unique_id\":\"" + safeDev + "_voltage\"," + avail + device + "}";
    pub(topic, payload);

    topic = "homeassistant/sensor/" + deviceName + "/ambient/config";
    payload = "{\"name\":\"Ambient\",\"state_topic\":\"" + safeTopic + "/ambient\",\"unit_of_measurement\":\"°C\",\"device_class\":\"temperature\",\"state_class\":\"measurement\",\"unique_id\":\"" + safeDev + "_ambient\"," + avail + device + "}";
    pub(topic, payload);

    topic = "homeassistant/sensor/" + deviceName + "/case/config";
    payload = "{\"name\":\"Case\",\"state_topic\":\"" + safeTopic + "/case\",\"unit_of_measurement\":\"°C\",\"icon\":\"mdi:radiator\",\"device_class\":\"temperature\",\"state_class\":\"measurement\",\"unique_id\":\"" + safeDev + "_case\"," + avail + device + "}";
    pub(topic, payload);

    topic = "homeassistant/sensor/" + deviceName + "/setpoint/config";
    payload = "{\"name\":\"Setpoint\",\"state_topic\":\"" + safeTopic + "/setpoint\",\"unit_of_measurement\":\"°C\",\"icon\":\"mdi:thermometer-auto\",\"device_class\":\"temperature\",\"unique_id\":\"" + safeDev + "_setpoint\"," + avail + device + "}";
    pub(topic, payload);

    topic = "homeassistant/sensor/" + deviceName + "/pump/config";
    payload = "{\"name\":\"Pump\",\"state_topic\":\"" + safeTopic + "/pump\",\"unit_of_measurement\":\"Hz\",\"icon\":\"mdi:pump\",\"state_class\":\"measurement\",\"unique_id\":\"" + safeDev + "_pump\"," + avail + device + "}";
    pub(topic, payload);

    topic = "homeassistant/sensor/" + deviceName + "/mode/config";
    payload = "{\"name\":\"Mode\",\"state_topic\":\"" + safeTopic + "/mode\",\"icon\":\"mdi:cog\",\"unique_id\":\"" + safeDev + "_mode\"," + avail + device + "}";
    pub(topic, payload);

    topic = "homeassistant/sensor/" + deviceName + "/error/config";
    payload = "{\"name\":\"Error\",\"state_topic\":\"" + safeTopic + "/error\",\"icon\":\"mdi:alert\",\"unique_id\":\"" + safeDev + "_error\"," + avail + device + "}";
    pub(topic, payload);

    // ── GŁÓWNA ENCJA TERMOSTATU (CLIMATE) ──
    topic = "homeassistant/climate/" + deviceName + "/thermostat/config";
    payload = "{\"name\":\"Diesel Heater\",\"unique_id\":\"" + safeDev + "_climate\",\"current_temperature_topic\":\"" + safeTopic + "/ambient\",\"temperature_state_topic\":\"" + safeTopic + "/setpoint\",\"temperature_command_topic\":\"" + safeTopic + "/cmd/auto_setpoint\",\"mode_state_topic\":\"" + safeTopic + "/climate/mode\",\"mode_command_topic\":\"" + safeTopic + "/cmd/climate_mode\",\"modes\":[\"off\",\"auto\",\"heat\"],\"preset_modes\":[\"H1\",\"H2\",\"H3\",\"H4\",\"H5\",\"H6\"],\"preset_mode_state_topic\":\"" + safeTopic + "/climate/preset\",\"preset_mode_command_topic\":\"" + safeTopic + "/cmd/climate_preset\",\"min_temp\":5,\"max_temp\":40,\"temp_step\":1,\"temperature_unit\":\"C\"," + avail + device + "}";
    pub(topic, payload);

    topic = "homeassistant/sensor/" + deviceName + "/task_status/config";
    payload = "{\"name\":\"Task Status\",\"state_topic\":\"" + safeTopic + "/task_status\",\"icon\":\"mdi:information-outline\",\"entity_category\":\"diagnostic\",\"unique_id\":\"" + safeDev + "_task_status\"," + avail + device + "}";
    pub(topic, payload);

    // ── GŁÓWNE ENCJE TIMERA ──
    topic = "homeassistant/switch/" + deviceName + "/timer/config";
    payload = "{\"name\":\"Auto-Off Timer\",\"state_topic\":\"" + safeTopic + "/timer/state\",\"command_topic\":\"" + safeTopic + "/cmd/timer_switch\",\"icon\":\"mdi:timer\",\"unique_id\":\"" + safeDev + "_timer_switch\"," + avail + device + "}";
    pub(topic, payload);

    topic = "homeassistant/number/" + deviceName + "/timer_duration/config";
    payload = "{\"name\":\"Timer Duration\",\"state_topic\":\"" + safeTopic + "/timer_duration/state\",\"command_topic\":\"" + safeTopic + "/cmd/timer_duration\",\"min\":30,\"max\":360,\"step\":30,\"mode\":\"slider\",\"unit_of_measurement\":\"min\",\"icon\":\"mdi:timer-cog\",\"unique_id\":\"" + safeDev + "_timer_duration\"," + avail + device + "}";
    pub(topic, payload);

    topic = "homeassistant/sensor/" + deviceName + "/timer_remaining/config";
    payload = "{\"name\":\"Time Remaining\",\"state_topic\":\"" + safeTopic + "/timer_remaining/state\",\"unit_of_measurement\":\"min\",\"icon\":\"mdi:timer-sand\",\"unique_id\":\"" + safeDev + "_timer_remaining\"," + avail + device + "}";
    pub(topic, payload);

    // ── ENCJE KONFIGURACYJNE HA ──
    topic = "homeassistant/switch/" + deviceName + "/power/config";
    payload = "{\"name\":\"Power Switch\",\"state_topic\":\"" + safeTopic + "/switch/state\",\"command_topic\":\"" + safeTopic + "/cmd/switch\",\"icon\":\"mdi:power\",\"entity_category\":\"config\",\"unique_id\":\"" + safeDev + "_switch_power\"," + avail + device + "}";
    pub(topic, payload);

    topic = "homeassistant/select/" + deviceName + "/mode_select/config";
    payload = "{\"name\":\"Operation Mode\",\"state_topic\":\"" + safeTopic + "/mode_select/state\",\"command_topic\":\"" + safeTopic + "/cmd/mode_select\",\"options\":[\"Auto\",\"Manual\"],\"icon\":\"mdi:thermostat-box\",\"entity_category\":\"config\",\"unique_id\":\"" + safeDev + "_mode_select\"," + avail + device + "}";
    pub(topic, payload);

    topic = "homeassistant/number/" + deviceName + "/manual_setpoint/config";
    payload = "{\"name\":\"Manual Setpoint\",\"state_topic\":\"" + safeTopic + "/manual_setpoint/state\",\"command_topic\":\"" + safeTopic + "/cmd/manual_setpoint\",\"min\":1,\"max\":6,\"step\":1,\"mode\":\"slider\",\"unit_of_measurement\":\"Hz\",\"icon\":\"mdi:tune-vertical\",\"entity_category\":\"config\",\"unique_id\":\"" + safeDev + "_manual_setpoint\"," + avail + device + "}";
    pub(topic, payload);

    topic = "homeassistant/number/" + deviceName + "/auto_setpoint/config";
    payload = "{\"name\":\"Auto Setpoint Target\",\"state_topic\":\"" + safeTopic + "/auto_setpoint/state\",\"command_topic\":\"" + safeTopic + "/cmd/auto_setpoint\",\"min\":5,\"max\":40,\"step\":1,\"mode\":\"slider\",\"unit_of_measurement\":\"°C\",\"icon\":\"mdi:thermometer\",\"entity_category\":\"config\",\"unique_id\":\"" + safeDev + "_auto_setpoint\"," + avail + device + "}";
    pub(topic, payload);

    topic = "homeassistant/button/" + deviceName + "/power/config";
    payload = "{\"name\":\"POWER (Send)\",\"command_topic\":\"" + safeTopic + "/cmd/power\",\"payload_press\":\"1\",\"icon\":\"mdi:power\",\"entity_category\":\"config\",\"unique_id\":\"" + safeDev + "_btn_power\"," + avail + device + "}";
    pub(topic, payload);

    topic = "homeassistant/button/" + deviceName + "/up/config";
    payload = "{\"name\":\"UP\",\"command_topic\":\"" + safeTopic + "/cmd/up\",\"payload_press\":\"1\",\"icon\":\"mdi:arrow-up\",\"entity_category\":\"config\",\"unique_id\":\"" + safeDev + "_btn_up\"," + avail + device + "}";
    pub(topic, payload);

    topic = "homeassistant/button/" + deviceName + "/down/config";
    payload = "{\"name\":\"DOWN\",\"command_topic\":\"" + safeTopic + "/cmd/down\",\"payload_press\":\"1\",\"icon\":\"mdi:arrow-down\",\"entity_category\":\"config\",\"unique_id\":\"" + safeDev + "_btn_down\"," + avail + device + "}";
    pub(topic, payload);

    topic = "homeassistant/button/" + deviceName + "/cmd_mode/config";
    payload = "{\"name\":\"MODE\",\"command_topic\":\"" + safeTopic + "/cmd/mode\",\"payload_press\":\"1\",\"icon\":\"mdi:cog\",\"entity_category\":\"config\",\"unique_id\":\"" + safeDev + "_btn_mode\"," + avail + device + "}";
    pub(topic, payload);

    // ── OPCJE DIAGNOSTYCZNE HA ──
    topic = "homeassistant/light/" + deviceName + "/display/config";
    payload = "{\"name\":\"Screen\",\"state_topic\":\"" + safeTopic + "/display/state\",\"command_topic\":\"" + safeTopic + "/cmd/display\",\"brightness_state_topic\":\"" + safeTopic + "/display/brightness\",\"brightness_command_topic\":\"" + safeTopic + "/cmd/display_brightness\",\"icon\":\"mdi:monitor\",\"entity_category\":\"config\",\"unique_id\":\"" + safeDev + "_display\"," + avail + device + "}";
    pub(topic, payload);

    topic = "homeassistant/button/" + deviceName + "/reboot/config";
    payload = "{\"name\":\"Reboot\",\"command_topic\":\"" + safeTopic + "/cmd/reboot\",\"payload_press\":\"1\",\"icon\":\"mdi:restart\",\"entity_category\":\"config\",\"unique_id\":\"" + safeDev + "_btn_reboot\"," + avail + device + "}";
    pub(topic, payload);

    // MQTT Status celowo bez availability_topic — pokazuje Online/Offline (LWT)
    topic = "homeassistant/binary_sensor/" + deviceName + "/status/config";
    payload = "{\"name\":\"MQTT Status\",\"state_topic\":\"" + safeTopic + "/status\",\"payload_on\":\"Online\",\"payload_off\":\"Offline\",\"device_class\":\"connectivity\",\"entity_category\":\"diagnostic\",\"unique_id\":\"" + safeDev + "_status\"," + device + "}";
    pub(topic, payload);

    topic = "homeassistant/binary_sensor/" + deviceName + "/rf_status/config";
    payload = "{\"name\":\"RF Status\",\"state_topic\":\"" + safeTopic + "/rf_status\",\"payload_on\":\"Online\",\"payload_off\":\"Offline\",\"device_class\":\"connectivity\",\"entity_category\":\"diagnostic\",\"unique_id\":\"" + safeDev + "_rf_status\"," + avail + device + "}";
    pub(topic, payload);

    topic = "homeassistant/sensor/" + deviceName + "/ssid/config";
    payload = "{\"name\":\"SSID\",\"state_topic\":\"" + safeTopic + "/ssid\",\"icon\":\"mdi:wifi\",\"entity_category\":\"diagnostic\",\"unique_id\":\"" + safeDev + "_ssid\"," + avail + device + "}";
    pub(topic, payload);

    topic = "homeassistant/sensor/" + deviceName + "/mac/config";
    payload = "{\"name\":\"MAC Address\",\"state_topic\":\"" + safeTopic + "/mac\",\"icon\":\"mdi:network\",\"entity_category\":\"diagnostic\",\"unique_id\":\"" + safeDev + "_mac\"," + avail + device + "}";
    pub(topic, payload);

    topic = "homeassistant/sensor/" + deviceName + "/pairing_address/config";
    payload = "{\"name\":\"Pairing Address\",\"state_topic\":\"" + safeTopic + "/pairing_address\",\"icon\":\"mdi:identifier\",\"entity_category\":\"diagnostic\",\"unique_id\":\"" + safeDev + "_pairing_address\"," + avail + device + "}";
    pub(topic, payload);

    topic = "homeassistant/sensor/" + deviceName + "/ip/config";
    payload = "{\"name\":\"IP Address\",\"state_topic\":\"" + safeTopic + "/ip\",\"icon\":\"mdi:ip-network\",\"entity_category\":\"diagnostic\",\"unique_id\":\"" + safeDev + "_ip\"," + avail + device + "}";
    pub(topic, payload);

    topic = "homeassistant/sensor/" + deviceName + "/uptime/config";
    payload = "{\"name\":\"Uptime\",\"state_topic\":\"" + safeTopic + "/uptime\",\"unit_of_measurement\":\"min\",\"icon\":\"mdi:timer-outline\",\"entity_category\":\"diagnostic\",\"unique_id\":\"" + safeDev + "_uptime\"," + avail + device + "}";
    pub(topic, payload);

    topic = "homeassistant/sensor/" + deviceName + "/wifi_signal/config";
    payload = "{\"name\":\"WiFi Signal\",\"state_topic\":\"" + safeTopic + "/wifi_signal\",\"unit_of_measurement\":\"dBm\",\"device_class\":\"signal_strength\",\"entity_category\":\"diagnostic\",\"unique_id\":\"" + safeDev + "_wifi_signal\"," + avail + device + "}";
    pub(topic, payload);

    topic = "homeassistant/sensor/" + deviceName + "/wifi_percent/config";
    payload = "{\"name\":\"WiFi Signal Percent\",\"state_topic\":\"" + safeTopic + "/wifi_percent\",\"unit_of_measurement\":\"%\",\"icon\":\"mdi:wifi\",\"entity_category\":\"diagnostic\",\"unique_id\":\"" + safeDev + "_wifi_percent\"," + avail + device + "}";
    pub(topic, payload);

    topic = "homeassistant/sensor/" + deviceName + "/last_data/config";
    payload = "{\"name\":\"Last Unique Data Frame\",\"state_topic\":\"" + safeTopic + "/last_data\",\"icon\":\"mdi:code-string\",\"entity_category\":\"diagnostic\",\"unique_id\":\"" + safeDev + "_last_data\"," + avail + device + "}";
    pub(topic, payload);
}

void connectMQTT() {
    if (!mqttEnabled || mqttServer.length() == 0) return;
    if (WiFi.status() != WL_CONNECTED) return;

    if (mqtt.connected()) {
        mqtt.disconnect();
    }

    espClient.setTimeout(3);
    mqtt.setServer(mqttServer.c_str(), mqttPort);
    mqtt.setCallback(mqttCallback);
    mqtt.setBufferSize(1536);
    mqtt.setSocketTimeout(3);
    mqtt.setKeepAlive(15);

    String willTopic = mqttTopic + "/status";
    bool ok = mqttAuthEnabled
        ? mqtt.connect(deviceName.c_str(), mqttUser.c_str(), mqttPassword.c_str(), willTopic.c_str(), 0, true, "Offline")
        : mqtt.connect(deviceName.c_str(), NULL, NULL, willTopic.c_str(), 0, true, "Offline");

    if (ok) {
        mqttRetryCount = 0;
        Serial.println("MQTT: Connected to " + mqttServer);
        mqtt.publish(willTopic.c_str(), "Online", true);
        mqtt.subscribe((mqttTopic + "/cmd/#").c_str());
        mqtt.subscribe("homeassistant/status");
        publishDiscovery();
        needStaticMqttPublish = true;
        needMqttUpdate = true;
    } else {
        if (mqttRetryCount < 255) mqttRetryCount++;
        Serial.printf("MQTT: Connect failed (rc=%d, attempt #%u)\n", mqtt.state(), mqttRetryCount);
    }
}

void publishMQTT(bool includeStatic) {
    if (!mqtt.connected()) return;
    lastMqttPublish = millis();

    bool rfActive = (heaterPaired && heaterStatus.lastUpdate > 0 && (millis() - heaterStatus.lastUpdate <= 300000UL));
    mqtt.publish((mqttTopic + "/rf_status").c_str(), rfActive ? "Online" : "Offline");

    // Zabezpieczenie termostatu HA przed błędnym odczytem (odczyt < 5°C uszkadza UI HA)
    int safeSet = heaterStatus.setpoint;
    if (safeSet < 5 || safeSet > 40) safeSet = 22;

    bool actualOff = isHeaterOffState(heaterStatus.state);

    if (!rfActive) {
        // --- STAN: OFFLINE (Brak sygnału z pieca) ---
        mqtt.publish((mqttTopic + "/state").c_str(),   "");
        mqtt.publish((mqttTopic + "/voltage").c_str(), "");
        mqtt.publish((mqttTopic + "/ambient").c_str(), "");
        mqtt.publish((mqttTopic + "/case").c_str(),    "");

        mqtt.publish((mqttTopic + "/setpoint").c_str(), String(safeSet).c_str());
        mqtt.publish((mqttTopic + "/auto_setpoint/state").c_str(), String(safeSet).c_str());

        mqtt.publish((mqttTopic + "/pump").c_str(),    "");
        mqtt.publish((mqttTopic + "/mode").c_str(),    "");
        mqtt.publish((mqttTopic + "/rssi").c_str(),    "");
        mqtt.publish((mqttTopic + "/error").c_str(),   "");
        mqtt.publish((mqttTopic + "/switch/state").c_str(), "");
        mqtt.publish((mqttTopic + "/mode_select/state").c_str(), "");
        mqtt.publish((mqttTopic + "/manual_setpoint/state").c_str(), "");

        mqtt.publish((mqttTopic + "/climate/mode").c_str(), "off");
        mqtt.publish((mqttTopic + "/climate/preset").c_str(), "none");

        mqtt.publish((mqttTopic + "/timer/state").c_str(), timerEnabled ? "ON" : "OFF");
        mqtt.publish((mqttTopic + "/timer_duration/state").c_str(), String(timerDurationMins).c_str());
        mqtt.publish((mqttTopic + "/timer_remaining/state").c_str(), "0");

        mqtt.publish((mqttTopic + "/task_status").c_str(), "Brak połączenia", true);
    } else {
        // --- STAN: ONLINE (Piec połączony) ---
        bool hideCase = (heaterStatus.state == STATE_COOLING || heaterStatus.state == STATE_SHUTDOWN || heaterStatus.state == STATE_SHUTTING_DOWN);
        bool isPumpRunning = (heaterStatus.state == STATE_PRE_RUN || heaterStatus.state == STATE_RUNNING);

        int actualCaseTemp = heaterStatus.caseTemp;
        if (actualCaseTemp == 0) actualCaseTemp = heaterStatus.ambientTemp;

        String caseStr;
        if (heaterStatus.state == STATE_OFF) {
            caseStr = String(heaterStatus.ambientTemp);
        } else if (hideCase) {
            caseStr = "";
        } else {
            caseStr = String(actualCaseTemp);
        }

        String pumpStr = isPumpRunning ? String(heaterStatus.pumpFreq / 10.0, 1) : "0.0";

        int pLevel = heaterStatus.power;
        if (pLevel < 1 || pLevel > 6) pLevel = 3;
        String modeStr = heaterStatus.autoMode ? "AUTO" : ("MANUAL H" + String(pLevel));

        mqtt.publish((mqttTopic + "/state").c_str(),   getStateName(heaterStatus.state));
        mqtt.publish((mqttTopic + "/voltage").c_str(), String(heaterStatus.voltage / 10.0, 1).c_str());
        mqtt.publish((mqttTopic + "/ambient").c_str(), String(heaterStatus.ambientTemp).c_str());
        mqtt.publish((mqttTopic + "/case").c_str(),    caseStr.c_str());
        mqtt.publish((mqttTopic + "/setpoint").c_str(), String(safeSet).c_str());
        mqtt.publish((mqttTopic + "/pump").c_str(),    pumpStr.c_str());
        mqtt.publish((mqttTopic + "/mode").c_str(),    modeStr.c_str());
        mqtt.publish((mqttTopic + "/rssi").c_str(),    String(heaterStatus.rssi).c_str());
        mqtt.publish((mqttTopic + "/error").c_str(),   getErrorName(heaterStatus.errorCode));

        mqtt.publish((mqttTopic + "/task_status").c_str(), currentTaskMessage.c_str(), true);

        // Klasyczne przełączniki z uwzględnieniem "Opóźnienia UX" (Optimistic State)
        if (!isSwitchPending) {
            mqtt.publish((mqttTopic + "/switch/state").c_str(), actualOff ? "OFF" : "ON");
        } else {
            mqtt.publish((mqttTopic + "/switch/state").c_str(), pendingSwitchState ? "ON" : "OFF");
        }

        if (!isModePending) {
            mqtt.publish((mqttTopic + "/mode_select/state").c_str(), heaterStatus.autoMode ? "Auto" : "Manual");
        } else {
            mqtt.publish((mqttTopic + "/mode_select/state").c_str(), pendingModeIsAuto ? "Auto" : "Manual");
        }

        if (!isSetpointPending) {
            if (actualOff) {
                mqtt.publish((mqttTopic + "/manual_setpoint/state").c_str(), "3");
            } else {
                mqtt.publish((mqttTopic + "/manual_setpoint/state").c_str(), String(pLevel).c_str());
            }
        } else {
            mqtt.publish((mqttTopic + "/manual_setpoint/state").c_str(), String(pendingSetpointTarget).c_str());
        }

        if (!isAutoSetpointPending) {
            mqtt.publish((mqttTopic + "/auto_setpoint/state").c_str(), String(safeSet).c_str());
        } else {
            mqtt.publish((mqttTopic + "/auto_setpoint/state").c_str(), String(pendingAutoSetpointTarget).c_str());
        }

        // ── DEDYKOWANE STANY DLA KAFELKA CLIMATE ──
        String climateMode = "off";
        bool calcOff = isSwitchPending ? !pendingSwitchState : actualOff;

        if (!calcOff) {
            bool isAuto = isModePending ? pendingModeIsAuto : heaterStatus.autoMode;
            climateMode = isAuto ? "auto" : "heat";
        }
        mqtt.publish((mqttTopic + "/climate/mode").c_str(), climateMode.c_str());

        String currentPreset = "none";
        if (climateMode == "heat") {
            currentPreset = !isSetpointPending ? ("H" + String(pLevel)) : ("H" + String(pendingSetpointTarget));
        }
        mqtt.publish((mqttTopic + "/climate/preset").c_str(), currentPreset.c_str());

        // Dane systemowego Timera (Auto-Off)
        mqtt.publish((mqttTopic + "/timer/state").c_str(), timerEnabled ? "ON" : "OFF");
        mqtt.publish((mqttTopic + "/timer_duration/state").c_str(), String(timerDurationMins).c_str());

        int remainingMins = 0;
        if (timerActive && timerEnabled && !actualOff) {
            unsigned long elapsed = millis() - timerStartTime;
            unsigned long total = timerDurationMins * 60000UL;
            if (total > elapsed) {
                remainingMins = (int)((total - elapsed) / 60000UL + 1);
            }
        } else {
            remainingMins = timerEnabled ? timerDurationMins : 0;
        }
        mqtt.publish((mqttTopic + "/timer_remaining/state").c_str(), String(remainingMins).c_str());
    }

    // Diagnostyka zmienna
    int rssi = WiFi.RSSI();
    int wifiPercent = getWifiPercent(rssi);

    char uptimeBuf[24];
    snprintf(uptimeBuf, sizeof(uptimeBuf), "%llu", getUptimeMinutes());

    mqtt.publish((mqttTopic + "/display/state").c_str(), isDisplayPhysicallyOn() ? "ON" : "OFF");
    mqtt.publish((mqttTopic + "/display/brightness").c_str(), String(displayBrightness).c_str());
    mqtt.publish((mqttTopic + "/uptime").c_str(), uptimeBuf);
    mqtt.publish((mqttTopic + "/wifi_signal").c_str(), String(rssi).c_str());
    mqtt.publish((mqttTopic + "/wifi_percent").c_str(), String(wifiPercent).c_str());

    // Diagnostyka statyczna (wysyłana przy połączeniu / zmianie / co heartbeat)
    if (includeStatic) {
        String pAddr = getFormattedPairingAddress();
        mqtt.publish((mqttTopic + "/ip").c_str(), (WiFi.status() == WL_CONNECTED) ? WiFi.localIP().toString().c_str() : WiFi.softAPIP().toString().c_str());
        mqtt.publish((mqttTopic + "/ssid").c_str(), (WiFi.status() == WL_CONNECTED) ? WiFi.SSID().c_str() : apSSID.c_str());
        mqtt.publish((mqttTopic + "/mac").c_str(), WiFi.macAddress().c_str());
        mqtt.publish((mqttTopic + "/pairing_address").c_str(), pAddr.c_str());
    }

    static byte prevCmd = 0xFF, prevSub = 0xFF, prevB7 = 0xFF, prevB8 = 0xFF;
    if (heaterVersion == "V1" && haveFrameV1) {
        if (lastCmdV1 != prevCmd || lastSubV1 != prevSub || lastB7V1 != prevB7 || lastB8V1 != prevB8) {
            char pkt[32];
            sprintf(pkt, "#%lu: %02X %02X %02X %02X", frameCounterV1, lastCmdV1, lastSubV1, lastB7V1, lastB8V1);
            mqtt.publish((mqttTopic + "/last_data").c_str(), pkt, true);
            prevCmd = lastCmdV1; prevSub = lastSubV1; prevB7 = lastB7V1; prevB8 = lastB8V1;
        }
    }
}

// =======================================================================================
// [11] WYŚWIETLACZ OLED
// =======================================================================================

void updateDisplay() {
#if USE_OLED
    if (!displayEnabled && !otaInProgress) {
        displayAutoAsleep = false;
        displayDimmed = false;
        display.setPowerSave(1);
        return;
    }

    bool hasActiveError = (heaterStatus.errorCode > 1 && heaterStatus.errorCode != 12);
    bool inIdleOff = (!otaInProgress && heaterPaired && heaterStatus.lastUpdate > 0 &&
                      heaterStatus.state == STATE_OFF && !hasActiveError);

    if (inIdleOff) {
        if (!displayWasOff) {
            displayWasOff = true;
            displayOffStartTime = millis();
        }
        unsigned long offElapsed = millis() - displayOffStartTime;

        // Całkowite uśpienie ekranu OLED po 15 minutach w trybie OFF
        if (offElapsed >= OLED_SLEEP_AFTER_MS) {
            if (!displayAutoAsleep) {
                displayAutoAsleep = true;
                displayDimmed = false;
                needMqttUpdate = true; // Zsynchronizuj encję Screen w HA na OFF
            }
            display.setPowerSave(1);
            return;
        }

        if (displayAutoAsleep) {
            displayAutoAsleep = false;
            needMqttUpdate = true;
        }
        display.setPowerSave(0);
        // Ściemnienie OLED po 10 minutach w trybie OFF (przed uśpieniem)
        if (offElapsed >= OLED_DIM_AFTER_MS) {
            displayDimmed = true;
            display.setContrast(displayBrightness / 2);
        } else {
            displayDimmed = false;
            display.setContrast(displayBrightness);
        }
    } else {
        displayWasOff = false;
        displayDimmed = false;
        if (displayAutoAsleep) {
            displayAutoAsleep = false;
            needMqttUpdate = true; // Zsynchronizuj encję Screen w HA na ON po wybudzeniu
        }
        display.setPowerSave(0);
        display.setContrast(displayBrightness);
    }

    display.clearBuffer();
    int x_shift = otaInProgress ? 0 : (int)(sin(millis() / 2000.0) * 4); // Animacja pływania

    if (otaInProgress || !heaterPaired || heaterStatus.lastUpdate == 0) {
        display.setFont(u8g2_font_8x13B_tf);
        display.drawStr((128 - display.getStrWidth(displayLine1.c_str())) / 2 + x_shift, 16, displayLine1.c_str());
        display.setFont(u8g2_font_8x13_tf);
        display.drawStr((128 - display.getStrWidth(displayLine2.c_str())) / 2 + x_shift, 32, displayLine2.c_str());
        display.drawStr((128 - display.getStrWidth(displayLine3.c_str())) / 2 + x_shift, 48, displayLine3.c_str());
        display.setFont(u8g2_font_5x8_tf);
        display.drawStr((128 - display.getStrWidth(displayLine4.c_str())) / 2 + x_shift, 64, displayLine4.c_str());
    } else {
        bool hideCase = (heaterStatus.state == STATE_COOLING || heaterStatus.state == STATE_SHUTDOWN || heaterStatus.state == STATE_SHUTTING_DOWN);
        bool isPumpRunning = (heaterStatus.state == STATE_PRE_RUN || heaterStatus.state == STATE_RUNNING);

        int actualCaseTemp = heaterStatus.caseTemp;
        if (actualCaseTemp == 0) actualCaseTemp = heaterStatus.ambientTemp;

        String line1_state = String(getStateName(heaterStatus.state));
        String line2_info = "";
        String line3_info = "";

        if (heaterStatus.errorCode > 1 && heaterStatus.errorCode != 12) {
            line2_info = "! " + String(getErrorName(heaterStatus.errorCode)) + " !";
            line3_info = String(heaterStatus.voltage / 10.0, 1) + "V";
        } else {
            line2_info = String(heaterStatus.ambientTemp) + "\xB0" "C";
            if (heaterStatus.autoMode) {
                line2_info += " -> " + String(heaterStatus.setpoint) + "\xB0" "C";
            } else {
                String pFreq = isPumpRunning ? String(heaterStatus.pumpFreq / 10.0, 1) : "0.0";
                line2_info += "  P:" + pFreq + "Hz";
            }

            String modeIcon = heaterStatus.autoMode ? "A" : ("M" + String(heaterStatus.power));
            line3_info = String(heaterStatus.voltage / 10.0, 1) + "V [" + modeIcon + "]";

            if (heaterStatus.state == STATE_OFF) {
                line3_info += "  " + String(heaterStatus.ambientTemp) + "\xB0" "C";
            } else if (!hideCase) {
                line3_info += "  " + String(actualCaseTemp) + "\xB0" "C";
            }
        }

        display.setFont(u8g2_font_10x20_tf);
        display.drawStr((128 - display.getStrWidth(line1_state.c_str())) / 2 + x_shift, 20, line1_state.c_str());

        display.setFont(u8g2_font_8x13B_tf);
        display.drawStr((128 - display.getStrWidth(line2_info.c_str())) / 2 + x_shift, 38, line2_info.c_str());

        display.setFont(u8g2_font_8x13_tf);
        display.drawStr((128 - display.getStrWidth(line3_info.c_str())) / 2 + x_shift, 53, line3_info.c_str());

        String footer;
        if (staSSID.length() == 0) {
            footer = "AP ";
        } else if (WiFi.status() == WL_CONNECTED) {
            footer = "WiFi ";
        } else if (apFallbackActive) {
            footer = "AP+STA ";
        } else {
            footer = "WiFi! ";
        }
        if (mqttEnabled && mqtt.connected()) footer += "| MQTT ";
        if (otaEnabled)                      footer += "| OTA";

        display.setFont(u8g2_font_5x8_tf);
        display.drawStr((128 - display.getStrWidth(footer.c_str())) / 2 + x_shift, 64, footer.c_str());
    }

    display.sendBuffer();
#endif
}

// =======================================================================================
// [12] FUNKCJE WEB SERWERA (API + WEB OTA)
// =======================================================================================

void handleRoot() {
    File file = LittleFS.open("/index.html", "r");
    if (!file) { server.send(404, "text/plain", "File not found!"); return; }
    server.streamFile(file, "text/html");
    file.close();
}

void handleAPI_Status() {
    bool rfActive = (heaterPaired && heaterStatus.lastUpdate > 0 && (millis() - heaterStatus.lastUpdate <= 300000UL));
    String addrFormatted = getFormattedPairingAddress();

    if (!rfActive) {
        String json = "{";
        json += "\"rfOnline\":false,";
        json += "\"state\":\"Waiting... No data\",";
        json += "\"voltage\":null,";
        json += "\"ambient\":null,";
        json += "\"case\":null,";
        json += "\"setpoint\":" + String(heaterStatus.setpoint != 0 ? String(heaterStatus.setpoint) : "null") + ",";
        json += "\"pump\":null,";
        json += "\"mode\":\"-\",";
        json += "\"rssi\":null,";
        json += "\"addr\":\"" + jsonEscape(addrFormatted) + "\",";
        json += "\"version\":\"" + jsonEscape(heaterVersion) + "\",";
        json += "\"errorCode\":0,";
        json += "\"errorName\":\"OFFLINE\"";
        json += "}";
        server.send(200, "application/json", json);
        return;
    }

    bool hideCase = (heaterStatus.state == STATE_COOLING || heaterStatus.state == STATE_SHUTDOWN || heaterStatus.state == STATE_SHUTTING_DOWN);
    bool isPumpRunning = (heaterStatus.state == STATE_PRE_RUN || heaterStatus.state == STATE_RUNNING);
    String modeStr = heaterStatus.autoMode ? "AUTO" : ("MANUAL H" + String(heaterStatus.power));

    int actualCaseTemp = heaterStatus.caseTemp;
    if (actualCaseTemp == 0) actualCaseTemp = heaterStatus.ambientTemp;

    String caseJson;
    if (heaterStatus.state == STATE_OFF) {
        caseJson = String(heaterStatus.ambientTemp);
    } else if (hideCase) {
        caseJson = "null";
    } else {
        caseJson = String(actualCaseTemp);
    }

    String json = "{";
    json += "\"rfOnline\":true,";
    json += "\"state\":\"" + String(getStateName(heaterStatus.state)) + "\",";
    json += "\"voltage\":" + String(heaterStatus.voltage / 10.0, 1) + ",";
    json += "\"ambient\":" + String(heaterStatus.ambientTemp) + ",";
    json += "\"case\":" + caseJson + ",";
    json += "\"setpoint\":" + String(heaterStatus.setpoint != 0 ? String(heaterStatus.setpoint) : "null") + ",";
    json += "\"pump\":" + String(isPumpRunning ? String(heaterStatus.pumpFreq / 10.0, 1) : "0.0") + ",";
    json += "\"mode\":\"" + modeStr + "\",";
    json += "\"rssi\":" + String(heaterStatus.rssi) + ",";
    json += "\"addr\":\"" + jsonEscape(addrFormatted) + "\",";
    json += "\"version\":\"" + jsonEscape(heaterVersion) + "\",";
    json += "\"errorCode\":" + String(heaterStatus.errorCode) + ",";
    json += "\"errorName\":\"" + String(getErrorName(heaterStatus.errorCode)) + "\"";
    json += "}";
    server.send(200, "application/json", json);
}

void handleAPI_Config() {
    String json = "{";
    json += "\"deviceName\":\"" + jsonEscape(deviceName) + "\",";
    json += "\"staSSID\":\"" + jsonEscape(staSSID) + "\",";
    json += "\"hasStaPassword\":" + String(staPassword.length() > 0 ? "true" : "false") + ",";
    json += "\"mqttServer\":\"" + jsonEscape(mqttServer) + "\",";
    json += "\"mqttPort\":" + String(mqttPort) + ",";
    json += "\"mqttTopic\":\"" + jsonEscape(mqttTopic) + "\",";
    json += "\"mqttAuthEnabled\":" + String(mqttAuthEnabled ? "true" : "false") + ",";
    json += "\"mqttUser\":\"" + jsonEscape(mqttUser) + "\",";
    json += "\"hasMqttPassword\":" + String(mqttPassword.length() > 0 ? "true" : "false") + ",";
    json += "\"heaterVersion\":\"" + jsonEscape(heaterVersion) + "\",";
    json += "\"customFrequency\":" + String(customFrequency);
    json += "}";
    server.send(200, "application/json", json);
}

void handleAPI_OTAStatus() {
    String ipStr = (WiFi.status() == WL_CONNECTED) ? WiFi.localIP().toString() : WiFi.softAPIP().toString();
    String json = "{";
    json += "\"enabled\":" + String(otaEnabled ? "true" : "false") + ",";
    json += "\"running\":" + String(otaRunning ? "true" : "false") + ",";
    json += "\"hasPassword\":" + String(otaPassword.length() > 0 ? "true" : "false") + ",";
    json += "\"hostname\":\"" + jsonEscape(deviceName) + "\",";
    json += "\"ip\":\"" + jsonEscape(ipStr) + "\"";
    json += "}";
    server.send(200, "application/json", json);
}

void handleAPI_OTAConfig() {
    otaEnabled = (server.arg("enabled") == "1");
    if (server.hasArg("password")) {
        String p = server.arg("password");
        if (server.arg("clearPass") == "1") {
            otaPassword = "";
        } else if (p.length() > 0) {
            otaPassword = p;
        }
    }
    prefs.putBool("otaEnabled", otaEnabled);
    prefs.putString("otaPass", otaPassword);
    server.send(200, "text/plain", "OTA saved! Rebooting...");
    delay(800);
    ESP.restart();
}

void handleAPI_OTAUploadData() {
    HTTPUpload& upload = server.upload();

    if (upload.status == UPLOAD_FILE_START) {
        webOtaAuthorized = false;
        webOtaFailed = false;
        webOtaErrorMsg = "";
        webOtaLastPct = -1;

        if (!otaEnabled) {
            webOtaFailed = true;
            webOtaErrorMsg = "OTA is disabled in settings.";
            return;
        }

        if (otaPassword.length() > 0) {
            String supplied = server.hasHeader("X-OTA-Password")
                ? server.header("X-OTA-Password")
                : server.arg("password");
            if (supplied != otaPassword) {
                webOtaFailed = true;
                webOtaErrorMsg = "Invalid OTA password.";
                return;
            }
        }

        int cmd = (server.arg("target") == "fs") ? U_SPIFFS : U_FLASH;
        Serial.printf("WebOTA: Starting upload '%s' (target=%s)\n",
                      upload.filename.c_str(), (cmd == U_SPIFFS) ? "LittleFS" : "Firmware");

        otaInProgress = true;
        displayLine1 = "WEB OTA";
        displayLine2 = (cmd == U_SPIFFS) ? "Flashing FS..." : "Flashing FW...";
        displayLine3 = "Do not power off";
        displayLine4 = "";
        updateDisplay();
        feedWatchdog();

        if (!Update.begin(UPDATE_SIZE_UNKNOWN, cmd)) {
            webOtaFailed = true;
            webOtaErrorMsg = String(Update.errorString());
            otaInProgress = false;
            Serial.println("WebOTA: Update.begin failed: " + webOtaErrorMsg);
            return;
        }
        webOtaAuthorized = true;
    } else if (upload.status == UPLOAD_FILE_WRITE) {
        feedWatchdog();
        if (!webOtaAuthorized || webOtaFailed) return;

        if (Update.write(upload.buf, upload.currentSize) != upload.currentSize) {
            webOtaFailed = true;
            webOtaErrorMsg = String(Update.errorString());
            otaInProgress = false;
            Serial.println("WebOTA: Write error: " + webOtaErrorMsg);
            return;
        }

        int kb = (int)(upload.totalSize / 1024);
        if (kb / 32 != webOtaLastPct) {
            webOtaLastPct = kb / 32;
            displayLine1 = "WEB OTA";
            displayLine2 = String(kb) + " KB...";
            displayLine3 = "Do not power off";
            displayLine4 = "";
            updateDisplay();
        }
    } else if (upload.status == UPLOAD_FILE_END) {
        feedWatchdog();
        if (!webOtaAuthorized || webOtaFailed) {
            otaInProgress = false;
            return;
        }

        if (Update.end(true)) {
            Serial.printf("WebOTA: Success (%u bytes)\n", (unsigned)upload.totalSize);
            displayLine1 = "WEB OTA";
            displayLine2 = "Complete!";
            displayLine3 = "Rebooting...";
            displayLine4 = "";
            updateDisplay();
        } else {
            webOtaFailed = true;
            webOtaErrorMsg = String(Update.errorString());
            Serial.println("WebOTA: End error: " + webOtaErrorMsg);
        }
        otaInProgress = false;
    } else if (upload.status == UPLOAD_FILE_ABORTED) {
        Update.abort();
        webOtaFailed = true;
        webOtaErrorMsg = "Upload aborted.";
        otaInProgress = false;
        Serial.println("WebOTA: Aborted");
    }
}

void handleAPI_OTAUploadDone() {
    if (webOtaFailed || !webOtaAuthorized) {
        int code = (webOtaErrorMsg == "Invalid OTA password." || webOtaErrorMsg == "OTA is disabled in settings.") ? 403 : 500;
        server.send(code, "text/plain", "OTA failed: " + (webOtaErrorMsg.length() ? webOtaErrorMsg : String("Unknown error")));
        return;
    }
    server.send(200, "text/plain", "OTA update complete! Rebooting...");
    delay(800);
    ESP.restart();
}

void handleAPI_Command() {
    String cmd = server.arg("c");
    if (cmd == "power")      sendCommand(CMD_POWER);
    else if (cmd == "up")    sendCommand(CMD_UP);
    else if (cmd == "down")  sendCommand(CMD_DOWN);
    else if (cmd == "mode")  sendCommand(CMD_MODE);
    server.send(200, "text/plain", "OK");
}

void handleAPI_PairAuto() {
    String ver = server.arg("version");
    String customFreqStr = server.arg("customFreq");

    if (ver.length() == 0) ver = heaterVersion;

    customFreqStr.replace(',', '.');
    uint32_t newCustomFreq = 0;

    if (customFreqStr.length() > 0) {
        if (customFreqStr.indexOf('.') != -1) {
            newCustomFreq = (uint32_t)(customFreqStr.toFloat() * 1000000.0);
        } else {
            newCustomFreq = (uint32_t)customFreqStr.toInt();
            if (newCustomFreq > 0 && newCustomFreq < 1000) newCustomFreq *= 1000000;
        }
    }

    if (ver != heaterVersion || newCustomFreq != customFrequency) {
        heaterVersion = ver; customFrequency = newCustomFreq;
        prefs.putString("heaterVer", heaterVersion);
        prefs.putULong("customFreq", customFrequency);

        if (heaterVersion == "V1") cc1101_init_V1(); else cc1101_init();
        if (customFrequency > 0)   cc1101_setFrequency(customFrequency);
    }

    if (heaterVersion == "V1") {
        myAddrV1[0] = random(0x01, 0xFE); myAddrV1[1] = random(0x01, 0xFE); myAddrV1[2] = random(0x01, 0xFE);
        for (int i = 0; i < 20; i++) {
            sendFrame_V1(0x21, 0x00, 0x00, 0x00);
            delay(80);
            feedWatchdog();
        }
        prefs.putBytes("addrV1", myAddrV1, 3);
        heaterPaired = true; heaterAddress = 1; prefs.putUInt("heaterAddr", 1);
        needStaticMqttPublish = true;
        needMqttUpdate = true;

        server.send(200, "text/plain", "V1 Paired! ID: " + getFormattedPairingAddress());
    } else {
        uint32_t addr = findHeater(60000);
        if (addr != 0) {
            heaterAddress = addr; heaterPaired = true; prefs.putUInt("heaterAddr", heaterAddress);
            needStaticMqttPublish = true;
            needMqttUpdate = true;
            server.send(200, "text/plain", "V2 Paired: 0x" + String(heaterAddress, HEX));
        } else {
            server.send(200, "text/plain", "V2 Pairing failed!");
        }
    }
}

void handleAPI_PairManual() {
    String addrStr = server.arg("addr");
    String ver = server.arg("version");
    String customFreqStr = server.arg("customFreq");

    if (ver.length() == 0) ver = heaterVersion;

    customFreqStr.replace(',', '.');
    uint32_t newCustomFreq = 0;

    if (customFreqStr.length() > 0) {
        if (customFreqStr.indexOf('.') != -1) {
            newCustomFreq = (uint32_t)(customFreqStr.toFloat() * 1000000.0);
        } else {
            newCustomFreq = (uint32_t)customFreqStr.toInt();
            if (newCustomFreq > 0 && newCustomFreq < 1000) newCustomFreq *= 1000000;
        }
    }

    if (ver != heaterVersion || newCustomFreq != customFrequency) {
        heaterVersion = ver; customFrequency = newCustomFreq;
        prefs.putString("heaterVer", heaterVersion);
        prefs.putULong("customFreq", customFrequency);

        if (heaterVersion == "V1") cc1101_init_V1(); else cc1101_init();
        if (customFrequency > 0)   cc1101_setFrequency(customFrequency);
    }

    if (heaterVersion == "V1") {
        unsigned long addr = strtoul(addrStr.c_str(), NULL, 0);
        myAddrV1[0] = (addr >> 16) & 0xFF; myAddrV1[1] = (addr >> 8) & 0xFF; myAddrV1[2] = addr & 0xFF;
        prefs.putBytes("addrV1", myAddrV1, 3);
        heaterPaired = true; heaterAddress = 1; prefs.putUInt("heaterAddr", 1);
        needStaticMqttPublish = true;
        needMqttUpdate = true;

        server.send(200, "text/plain", "V1 Paired! ID: " + getFormattedPairingAddress());
    } else {
        heaterAddress = strtoul(addrStr.c_str(), NULL, 0);
        heaterPaired = true; prefs.putUInt("heaterAddr", heaterAddress);
        needStaticMqttPublish = true;
        needMqttUpdate = true;
        server.send(200, "text/plain", "V2 Paired: 0x" + String(heaterAddress, HEX));
    }
}

void handleAPI_WiFi() {
    String newName = server.arg("deviceName");
    String newSSID = server.arg("ssid");
    String newPass = server.arg("pass");

    if (newName.length() > 0) deviceName = newName;
    else if (deviceName.length() == 0) deviceName = "DieselPilot";

    bool ssidChanged = (newSSID != staSSID);
    staSSID = newSSID;

    // Nie nadpisuj zapisanego hasła pustym polem, jeśli SSID się nie zmieniło
    if (newPass.length() > 0 || ssidChanged || server.arg("clearPass") == "1") {
        staPassword = newPass;
    }

    prefs.putString("deviceName", deviceName);
    prefs.putString("staSSID", staSSID);
    prefs.putString("staPass", staPassword);
    server.send(200, "text/plain", "WiFi saved! Rebooting...");
    delay(800);
    ESP.restart();
}

void handleAPI_MQTT() {
    mqttServer = server.arg("server");
    int parsedPort = server.arg("port").toInt();
    mqttPort = (parsedPort > 0 && parsedPort <= 65535) ? parsedPort : 1883;
    String newTopic = server.arg("topic");
    if (newTopic.length() > 0) mqttTopic = newTopic;
    mqttAuthEnabled = (server.arg("authEnabled") == "1");
    mqttUser = server.arg("user");

    String newPass = server.arg("pass");
    if (newPass.length() > 0 || !mqttAuthEnabled || server.arg("clearPass") == "1") {
        mqttPassword = newPass;
    }

    mqttEnabled = (mqttServer.length() > 0);
    prefs.putString("mqttServer", mqttServer);
    prefs.putInt("mqttPort", mqttPort);
    prefs.putString("mqttTopic", mqttTopic);
    prefs.putBool("mqttAuthEn", mqttAuthEnabled);
    prefs.putString("mqttUser", mqttUser);
    prefs.putString("mqttPass", mqttPassword);
    prefs.putBool("mqttEnabled", mqttEnabled);
    server.send(200, "text/plain", "MQTT saved!");

    lastMQTTRetry = 0;
    mqttRetryCount = 0;
    if (mqttEnabled && WiFi.status() == WL_CONNECTED) connectMQTT();
    else if (!mqttEnabled && mqtt.connected()) mqtt.disconnect();
}

void handleAPI_Info() {
    bool staOk = (WiFi.status() == WL_CONNECTED);
    int rssi = staOk ? WiFi.RSSI() : 0;
    int wifiPct = staOk ? getWifiPercent(rssi) : 0;

    String wifiModeStr;
    if (staSSID.length() == 0) wifiModeStr = "AP";
    else if (staOk)            wifiModeStr = "STA";
    else if (apFallbackActive) wifiModeStr = "AP+STA (reconnecting)";
    else                       wifiModeStr = "STA (reconnecting)";

    char uptimeBuf[32];
    snprintf(uptimeBuf, sizeof(uptimeBuf), "%llu min", getUptimeMinutes());

    String json = "{";
    json += "\"hostname\":\"" + jsonEscape(deviceName) + "\",";
    json += "\"wifiMode\":\"" + wifiModeStr + "\",";
    json += "\"ip\":\"" + (staOk ? WiFi.localIP().toString() : WiFi.softAPIP().toString()) + "\",";
    json += "\"rssi\":" + String(rssi) + ",";
    json += "\"wifiPercent\":" + String(wifiPct) + ",";
    json += "\"wifiReconnects\":" + String(wifiReconnectCount) + ",";
    json += "\"freeHeap\":" + String(ESP.getFreeHeap()) + ",";
    json += "\"displayState\":\"" + String(getDisplayStateName()) + "\",";
    json += "\"mqtt\":\"" + String(mqttEnabled && mqtt.connected() ? "Connected" : "Disconnected") + "\",";
    json += "\"ota\":\"" + String(otaEnabled ? "Enabled" : "Disabled") + "\",";
    json += "\"uptime\":\"" + String(uptimeBuf) + "\",";
    json += "\"version\":\"" + version + "\"";
    json += "}";
    server.send(200, "application/json", json);
}

void handleAPI_Reboot() {
    server.send(200, "text/plain", "Rebooting...");
    delay(500); ESP.restart();
}

void handleAPI_Factory() {
    server.send(200, "text/plain", "Factory reset in progress...");
    Serial.println("\n⚠️ FACTORY RESET");
    prefs.clear();
    displayLine1 = "FACTORY RESET"; displayLine2 = "Clearing...";
    displayLine3 = "All settings"; displayLine4 = "erased!";
    updateDisplay(); delay(2000);
    ESP.restart();
}

// =======================================================================================
// [13] INICJALIZACJA SYSTEMU (SETUP)
// =======================================================================================

void setup() {
    Serial.begin(115200);
    delay(1000);
    Serial.println("\n\n═══════════════════════════════════════");
    Serial.println("    DIESEL PILOT V" + version + " FREE");
    Serial.println("═══════════════════════════════════════\n");

    // Inicjalizacja sprzętowego Watchdoga (TWDT)
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
    esp_task_wdt_config_t wdtCfg = {
        .timeout_ms = WDT_TIMEOUT_SEC * 1000,
        .idle_core_mask = 0,
        .trigger_panic = true
    };
    esp_task_wdt_init(&wdtCfg);
#else
    esp_task_wdt_init(WDT_TIMEOUT_SEC, true);
#endif
    esp_task_wdt_add(NULL);

    if (!LittleFS.begin(true)) {
        Serial.println("System: LittleFS Mount Failed!");
    } else {
        Serial.println("System: LittleFS mounted successfully");
    }

#if USE_OLED
    Wire.begin(PIN_SDA, PIN_SCL);
    display.begin(); display.setContrast(255);
    displayLine1 = "Diesel Pilot";
    displayLine2 = "V" + version + " Starting";
    displayLine3 = "Made by PPTG";
    displayLine4 = "Happy Heating :)";
    updateDisplay();
    Serial.println("Hardware: OLED initialized");
    delay(1500);
    feedWatchdog();
#endif

    // Wczytanie konfiguracji NVM
    prefs.begin("diesel", false);
    heaterAddress     = prefs.getUInt("heaterAddr", 0);
    heaterPaired      = (heaterAddress != 0);
    heaterVersion     = prefs.getString("heaterVer", "V2");
    customFrequency   = prefs.getULong("customFreq", 0);
    deviceName        = prefs.getString("deviceName", "DieselPilot");
    staSSID           = prefs.getString("staSSID", "");
    staPassword       = prefs.getString("staPass", "");
    mqttServer        = prefs.getString("mqttServer", "");
    mqttPort          = prefs.getInt("mqttPort", 1883);
    mqttTopic         = prefs.getString("mqttTopic", "diesel");
    mqttAuthEnabled   = prefs.getBool("mqttAuthEn", false);
    mqttUser          = prefs.getString("mqttUser", "");
    mqttPassword      = prefs.getString("mqttPass", "");
    mqttEnabled       = prefs.getBool("mqttEnabled", false);

    otaEnabled        = prefs.getBool("otaEnabled", false);
    otaPassword       = prefs.getString("otaPass", "");

    displayEnabled    = prefs.getBool("dispEnabled", true);
    displayBrightness = prefs.getUInt("dispBright", 255);

    timerEnabled      = prefs.getBool("timerEn", false);
    timerDurationMins = prefs.getInt("timerDur", 60);

    // Odtworzenie ostatniego stanu Setpoint z pamięci NVM po restarcie
    heaterStatus.setpoint = (int8_t)prefs.getInt("lastSet", 0);

    frameCounterV1 = 0;
    haveFrameV1 = false;

    if (heaterVersion == "V1") {
        if (prefs.getBytes("addrV1", myAddrV1, 3) != 3) {
            myAddrV1[0] = 0x19; myAddrV1[1] = 0x52; myAddrV1[2] = 0x4B;
        }
    }

    // Inicjalizacja SPI dla CC1101
    pinMode(PIN_SCK, OUTPUT); pinMode(PIN_MOSI, OUTPUT);
    pinMode(PIN_MISO, INPUT); pinMode(PIN_SS, OUTPUT); pinMode(PIN_GDO2, INPUT);
    digitalWrite(PIN_SS, HIGH);
    SPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI, PIN_SS);

    if (heaterVersion == "V1") cc1101_init_V1(); else cc1101_init();
    if (customFrequency > 0)   cc1101_setFrequency(customFrequency);
    feedWatchdog();

    // Konfiguracja Wi-Fi (z obsługą zdarzeń i bezpiecznym fallbackiem AP+STA)
    WiFi.persistent(false);
    WiFi.onEvent(onWiFiEvent);
    WiFi.setHostname(deviceName.c_str());

    if (staSSID.length() > 0) {
        Serial.println("Network: Connecting to WiFi " + staSSID);
        displayLine2 = "WiFi: " + staSSID;
        updateDisplay();

        WiFi.mode(WIFI_STA);
        WiFi.setAutoReconnect(true);
        WiFi.begin(staSSID.c_str(), staPassword.c_str());

        int attempts = 0;
        while (WiFi.status() != WL_CONNECTED && attempts < 30) {
            delay(500);
            feedWatchdog();
            Serial.print(".");
            attempts++;
        }

        if (WiFi.status() == WL_CONNECTED) {
            useAP = false;
            apFallbackActive = false;
            wifiConnected = true;
            wifiJustConnected = false; // Obsłużone już w setup()
            WiFi.setSleep(false);
            Serial.println("\nNetwork: Connected (IP: " + WiFi.localIP().toString() + ")");
        } else {
            Serial.println("\nNetwork: WiFi not ready at boot — enabling AP+STA fallback & background retries");
            wifiConnected = false;
            wifiDisconnectStart = millis();
            lastWiFiRetry = millis();
            enableFallbackAP();
            WiFi.begin(staSSID.c_str(), staPassword.c_str());
        }
    } else {
        useAP = true;
        apFallbackActive = false;
        WiFi.mode(WIFI_AP);
        WiFi.softAP(apSSID.c_str(), apPassword.c_str());
        Serial.println("Network: AP Mode initialized (" + apSSID + " / " + WiFi.softAPIP().toString() + ")");
    }

    if (mqttEnabled && WiFi.status() == WL_CONNECTED) connectMQTT();

    setupOTA();

    // Nagłówki zbierane przez WebServer (hasło dla Web OTA)
    const char* headerKeys[] = { "X-OTA-Password" };
    server.collectHeaders(headerKeys, 1);

    // Rejestracja endpointów serwera WWW
    server.on("/", handleRoot);
    server.on("/api/status",       handleAPI_Status);
    server.on("/api/config",       handleAPI_Config);
    server.on("/api/info",         handleAPI_Info);
    server.on("/api/cmd",          handleAPI_Command);
    server.on("/api/pair/auto",    handleAPI_PairAuto);
    server.on("/api/pair/manual",  handleAPI_PairManual);
    server.on("/api/wifi",         handleAPI_WiFi);
    server.on("/api/mqtt",         handleAPI_MQTT);
    server.on("/api/factory",      handleAPI_Factory);
    server.on("/api/reboot",       handleAPI_Reboot);
    server.on("/api/ota/status",   handleAPI_OTAStatus);
    server.on("/api/ota/config",   handleAPI_OTAConfig);
    server.on("/api/ota/upload",   HTTP_POST, handleAPI_OTAUploadDone, handleAPI_OTAUploadData);
    server.begin();

    Serial.println("System: Ready!");
}

// =======================================================================================
// [14] GŁÓWNA PĘTLA PROGRAMU (LOOP)
// =======================================================================================

void loop() {
    feedWatchdog();

    if (otaEnabled && otaRunning) ArduinoOTA.handle();
    if (otaInProgress) {
        yield();
        return;
    }

    static unsigned long lastHeaterUpdateV2 = 0;
    static unsigned long lastDisplayUpdate = 0;

    yield();
    handleWiFi();
    server.handleClient();

    // --- OBSŁUGA POŁĄCZENIA MQTT (TYLKO PRZY AKTYWNYM WI-FI) ---
    if (mqttEnabled && WiFi.status() == WL_CONNECTED) {
        if (!mqtt.connected()) {
            unsigned long retryInterval = (mqttRetryCount < 3) ? mqttFastRetryInterval : mqttSlowRetryInterval;
            if (lastMQTTRetry == 0 || (millis() - lastMQTTRetry >= retryInterval)) {
                lastMQTTRetry = millis();
                connectMQTT();
            }
        } else {
            mqtt.loop();
        }
    }

    // Odłożone ponowne wysłanie Discovery (np. po restarcie HA)
    if (needDiscoveryPublish && mqttEnabled && mqtt.connected()) {
        needDiscoveryPublish = false;
        publishDiscovery();
    }

    // Okresowy heartbeat MQTT (uptime, sygnał Wi-Fi, czas timera) co 30 s
    if (mqttEnabled && mqtt.connected() && (millis() - lastMqttPublish >= mqttHeartbeatInterval)) {
        needMqttUpdate = true;
        needStaticMqttPublish = true;
    }

    // Asynchroniczna publikacja danych do Home Assistant
    if (needMqttUpdate) {
        needMqttUpdate = false;
        if (mqttEnabled && mqtt.connected()) {
            publishMQTT(needStaticMqttPublish);
            needStaticMqttPublish = false;
        }
    }

    // --- NIEBLOKUJĄCA KOLEJKA KROKÓW RF (UP / DOWN) ---
    processRfStepQueue();

    // --- LOGIKA: AUTO-OFF TIMER ---
    bool currentHeaterOn = !isHeaterOffState(heaterStatus.state);

    if (currentHeaterOn && !lastHeaterOnState) {
        if (timerEnabled) {
            timerStartTime = millis();
            timerActive = true;
        }
    } else if (!currentHeaterOn && lastHeaterOnState) {
        timerActive = false;
    }
    lastHeaterOnState = currentHeaterOn;

    if (timerActive && timerEnabled && currentHeaterOn && !isCommandPending) {
        if (millis() - timerStartTime >= (timerDurationMins * 60000UL)) {
            rfStepQueue.active = false;
            sendCommand(CMD_POWER);

            isSwitchPending = true; pendingSwitchState = false;
            isModePending = false; isSetpointPending = false; isAutoSetpointPending = false;
            pendingStartTime = millis(); isCommandPending = true;
            updateTaskStatus("Auto-Off: Oczekiwanie na wyłączenie...");
            needMqttUpdate = true;
        }
    }

    // --- LOGIKA: WERYFIKACJA OCZEKUJĄCYCH ZADAŃ UI (OPTYMISTYCZNY UX) ---
    if (isCommandPending && !rfStepQueue.active) {
        if (isSwitchPending) {
            if (millis() - pendingStartTime > 15000UL) {
                isSwitchPending = false;
                isCommandPending = false;
                updateTaskStatus("Błąd: Przekroczony czas potwierdzenia", true);
                needMqttUpdate = true;
            } else {
                bool actualStateOn = !isHeaterOffState(heaterStatus.state);
                if (actualStateOn == pendingSwitchState) {
                    isSwitchPending = false;
                    isCommandPending = false;
                    String actionText = pendingSwitchState ? "Włączono ogrzewanie" : "Wyłączono ogrzewanie";
                    updateTaskStatus("Potwierdzenie: " + actionText, true);
                    needMqttUpdate = true;
                }
            }
        } else if (isModePending) {
            if (millis() - pendingStartTime > 30000UL) {
                isModePending = false;
                isCommandPending = false;
                updateTaskStatus("Błąd: Przekroczony czas potwierdzenia", true);
                needMqttUpdate = true;
            } else if (heaterStatus.autoMode == pendingModeIsAuto) {
                isModePending = false;
                isCommandPending = false;
                String modeName = pendingModeIsAuto ? "Auto" : "Manual";
                updateTaskStatus("Potwierdzenie: Zmieniono tryb na " + modeName, true);
                needMqttUpdate = true;
            }
        } else if (isSetpointPending) {
            if (millis() - pendingStartTime > 30000UL) {
                isSetpointPending = false;
                isCommandPending = false;
                updateTaskStatus("Błąd: Przekroczony czas potwierdzenia", true);
                needMqttUpdate = true;
            } else if (heaterStatus.power == pendingSetpointTarget) {
                isSetpointPending = false;
                isCommandPending = false;
                updateTaskStatus("Potwierdzenie: Nastawa zmieniona na H" + String(pendingSetpointTarget), true);
                needMqttUpdate = true;
            }
        } else if (isAutoSetpointPending) {
            if (millis() - pendingStartTime > 30000UL) {
                isAutoSetpointPending = false;
                isCommandPending = false;
                updateTaskStatus("Błąd: Przekroczony czas potwierdzenia", true);
                needMqttUpdate = true;
            } else if (heaterStatus.setpoint == pendingAutoSetpointTarget) {
                isAutoSetpointPending = false;
                isCommandPending = false;
                updateTaskStatus("Potwierdzenie: Ustawiono temperaturę " + String(pendingAutoSetpointTarget) + "°C", true);
                needMqttUpdate = true;
            }
        }
    }

    // --- LOGIKA: AUTOMATYCZNY POWRÓT STATUSU ZADANIA (DO "Gotowość") ---
    if (revertStatusPending && (millis() - statusMessageTime > 5000UL)) {
        revertStatusPending = false;
        bool isRfOnline = (heaterPaired && heaterStatus.lastUpdate > 0 && (millis() - heaterStatus.lastUpdate <= 300000UL));
        updateTaskStatus(isRfOnline ? "Gotowość" : "Oczekiwanie na dane...");
    }

    // --- LOGIKA: KOMUNIKACJA Z PIECEM ---
    if (heaterPaired) {
        if (heaterVersion == "V1") {
            // V1 ma własny 100 ms odczyt RX FIFO oraz 3.5 s interwał menu
            updateHeaterStatus_V1();
        } else {
            unsigned long v2Interval = (v2ConsecutiveMisses >= 3) ? 10000UL : 3000UL;
            if (millis() - lastHeaterUpdateV2 >= v2Interval) {
                lastHeaterUpdateV2 = millis();
                updateHeaterStatus();
            }
        }

        // Filtr SMA wygładzający wyłącznie świeże odczyty temperatury z RF
        updateAmbientSMA();
    }

    // --- LOGIKA: WYKRYWANIE UTRATY ZASIĘGU (OFFLINE PO 5 MIN) ---
    if (heaterPaired && heaterStatus.lastUpdate > 0) {
        if (millis() - heaterStatus.lastUpdate > 300000UL) {
            heaterStatus.lastUpdate = 0;
            smaBufferResetPending = true;
            needMqttUpdate = true;
        }
    }

    // --- LOGIKA: ODŚWIEŻANIE EKRANU OLED ---
    if (millis() - lastDisplayUpdate >= 1000UL) {
        lastDisplayUpdate = millis();

        if (!heaterPaired) {
            displayLine1 = "DIESEL PILOT";
            displayLine2 = "Not paired";
            displayLine3 = "";
            displayLine4 = (WiFi.status() == WL_CONNECTED) ? WiFi.localIP().toString() : WiFi.softAPIP().toString();
        } else if (heaterStatus.lastUpdate == 0) {
            displayLine1 = "DIESEL PILOT";
            displayLine2 = "Waiting...";
            displayLine3 = "No data";
            if (staSSID.length() == 0)             displayLine4 = "AP " + WiFi.softAPIP().toString();
            else if (WiFi.status() == WL_CONNECTED) displayLine4 = WiFi.localIP().toString();
            else if (apFallbackActive)              displayLine4 = "AP+STA retry...";
            else                                    displayLine4 = "WiFi reconnecting...";
        }
        updateDisplay();
    }
}
