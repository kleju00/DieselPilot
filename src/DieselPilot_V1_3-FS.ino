/*
 * =======================================================================================
 *                            DIESEL PILOT — FIRMWARE V1.9.0
 * =======================================================================================
 * Urządzenie: Seeed Studio XIAO ESP32S3
 * Moduł RF:   CC1101 (SPI)
 * Wyświetlacz:OLED SSD1306 (I2C)
 * 
 * KLUCZOWE FUNKCJE WERSJI PRODUKCYJNEJ:
 * - Komunikacja: Dwukierunkowa integracja MQTT z Home Assistant (Auto-Discovery).
 * - Termostat: Natywna encja "Climate" w HA (tryby Off/Auto/Heat, presety H1-H6).
 * - UX/UI: Optyczne blokowanie interfejsu w trakcie przetwarzania komend (Status Zadania).
 * - NVM: Zapis poprawnych nastaw Setpoint do pamięci stałej (odrzucanie błędów "0°C").
 * - SMA Filter: 60-sekundowa średnia krocząca wygładzająca odczyty temperatury z pieca.
 * - Auto-Off Timer: Wbudowany, niezawodny timer sprzętowy z aktywnym odliczaniem do zera.
 * - Hardware: Automatyczne wykrywanie protokołów V1/V2, płynne zarządzanie ekranem OLED.
 * - OTA: Bezprzewodowa aktualizacja oprogramowania z blokadą głównych procesów.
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

String version = "1.9.0";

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

// Sieć i MQTT
String apSSID = "Diesel-Pilot";
String apPassword = "12345678";
String staSSID = "";
String staPassword = "";
bool useAP = true;

String deviceName = "DieselPilot";
String mqttServer = "";
int mqttPort = 1883;
String mqttTopic = "diesel";
String mqttUser = "";
String mqttPassword = "";
bool mqttAuthEnabled = false;
bool mqttEnabled = false;
bool needMqttUpdate = false;

// OTA
bool   otaEnabled  = false;
String otaPassword = "";
bool   otaRunning  = false;
bool   otaInProgress = false; 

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

// Bufor wyświetlacza
String displayLine1 = "Diesel Pilot";
String displayLine2 = "Initializing...";
String displayLine3 = "";
String displayLine4 = "";

// Timery systemowe
unsigned long lastUpdate = 0;
unsigned long lastDisplay = 0;
unsigned long lastMQTTRetry = 0;
const unsigned long mqttRetryInterval = 30000;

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

// Deklaracje funkcji wywoływanych naprzód
void publishMQTT(); 

// =======================================================================================
// [4] FUNKCJE POMOCNICZE
// =======================================================================================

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

int8_t calibrateAmbientTemp(int8_t rawTemp) {
    int16_t corrected = ((int16_t)rawTemp * 5) / 2 - 43;
    return (int8_t)corrected;
}

const char* getErrorName(uint8_t code) {
    switch(code) {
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
    if(errorCode == ERR_NONE) return;
    if(errorHistoryIndex > 0 && errorHistory[(errorHistoryIndex - 1) % 10].errorCode == errorCode) return;
    errorHistory[errorHistoryIndex % 10].errorCode = errorCode;
    errorHistory[errorHistoryIndex % 10].timestamp = millis();
    errorHistoryIndex++;
}

// =======================================================================================
// [5] OBSŁUGA CC1101 I PROTOKOŁU SPI
// =======================================================================================

void cc1101_writeReg(uint8_t addr, uint8_t val) {
    digitalWrite(PIN_SS, LOW);
    while(digitalRead(PIN_MISO));
    SPI.transfer(addr);
    SPI.transfer(val);
    digitalWrite(PIN_SS, HIGH);
}

void cc1101_writeBurst(uint8_t addr, uint8_t len, uint8_t* bytes) {
    digitalWrite(PIN_SS, LOW);
    while(digitalRead(PIN_MISO));
    SPI.transfer(addr);
    for(int i = 0; i < len; i++) SPI.transfer(bytes[i]);
    digitalWrite(PIN_SS, HIGH);
}

void cc1101_strobe(uint8_t addr) {
    digitalWrite(PIN_SS, LOW);
    while(digitalRead(PIN_MISO));
    SPI.transfer(addr);
    digitalWrite(PIN_SS, HIGH);
}

uint8_t cc1101_readReg(uint8_t addr) {
    digitalWrite(PIN_SS, LOW);
    while(digitalRead(PIN_MISO));
    SPI.transfer(addr);
    uint8_t val = SPI.transfer(0xFF);
    digitalWrite(PIN_SS, HIGH);
    return val;
}

uint16_t crc16_modbus(uint8_t* buf, int len) {
    uint16_t crc = 0xFFFF;
    for(int pos = 0; pos < len; pos++) {
        crc ^= (uint8_t)buf[pos];
        for(int i = 8; i != 0; i--) {
            if((crc & 0x0001) != 0) { crc >>= 1; crc ^= 0xA001; }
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
    for(int i = 0; i < sizeof(configRegsV1); i += 2)
        cc1101_writeReg(configRegsV1[i], configRegsV1[i+1]);
    cc1101_strobe(0x36); delay(5); cc1101_strobe(0x34);
    
    Serial.println("Hardware: CC1101 initialized @ 433.952 MHz (V1)");
}

void cc1101_setFrequency(uint32_t freqHz) {
    if(freqHz > 0 && freqHz < 1000) freqHz *= 1000000; 
    cc1101_strobe(0x36); 
    delay(5);
    uint32_t freq = ((uint64_t)freqHz * 65536) / 26000000;
    cc1101_writeReg(0x0D, (freq >> 16) & 0xFF);
    cc1101_writeReg(0x0E, (freq >> 8) & 0xFF);
    cc1101_writeReg(0x0F, freq & 0xFF);
    
    Serial.printf("Hardware: Custom frequency set: %lu Hz\n", freqHz);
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
    for(int i = 0; i < 10; i++) cc1101_writeReg(0x3F, frame[i]);
    cc1101_strobe(0x35); delay(100);
    rxFlushV1(); rxEnableV1();
}

void decodePacket_V1(byte* data) {
    if(data[2] != myAddrV1[0] || data[3] != myAddrV1[1] || data[4] != myAddrV1[2]) return;
    
    uint8_t cmd = data[5], sub = data[6], b7 = data[7], b8 = data[8];
    Serial.printf("RF V1: CMD=%02X SUB=%02X B7=%02X B8=%02X\n", cmd, sub, b7, b8);

    lastCmdV1 = cmd; lastSubV1 = sub; lastB7V1 = b7; lastB8V1 = b8;
    frameCounterV1++;
    haveFrameV1 = true;

    uint8_t frameType = sub & 0xF0;
    bool fanOn  = sub & 0x08;
    bool pumpOn = sub & 0x04;
    bool glowOn = sub & 0x02;

    if(cmd == 0x31 || cmd == 0x32) {
        heaterStatus.errorCode = ERR_NONE;
    }

    if (frameType == 0x00) {
        heaterStatus.state = STATE_OFF;
        heaterStatus.autoMode = false;
        heaterStatus.power = 3;       
        heaterStatus.pumpFreq = 30;   
        
        if(b7 == 0x61)       heaterStatus.errorCode = ERR_OIL_PUMP;
        else if(b7 == 0x62)  heaterStatus.errorCode = ERR_SPARK_PLUG;
        else if(b7 == 0x63)  heaterStatus.errorCode = ERR_SENSOR;
        
    } else if (frameType == 0x60) {
        heaterStatus.state = STATE_COOLING;
        if(b7 == 0x64) heaterStatus.errorCode = ERR_EXTINGUISHED;
        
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
            }
        } else if (frameType == 0xA0) {
            heaterStatus.caseTemp = b7 * 2;
        }
    }
    heaterStatus.lastUpdate = millis();
}

void updateHeaterStatus_V1() {
    if(!heaterPaired) return;
    unsigned long now = millis();
    static unsigned long lastPoll = 0;
    
    if(now - lastPoll > 100) {
        lastPoll = now;
        uint8_t rxBytes = cc1101_readReg(0xBB) & 0x7F;
        if(rxBytes >= 10) {
            byte buf[10];
            for(int i = 0; i < 10; i++) buf[i] = cc1101_readReg(0xBF);
            decodePacket_V1(buf);
            rxFlushV1(); rxEnableV1();
        }
    }
    if(autoMenuV1 && heaterPaired) {
        if(now - lastCommandTimeV1 > commandLockTimeV1) {
            if(now - lastMenuChangeV1 >= menuIntervalV1) {
                lastMenuChangeV1 = now;
                sendFrame_V1(0x29, 0x00, 0x00, 0x00);
                delay(150);
                sendFrame_V1(0x2B, 0xAA, 0x80, 0x00);
            }
        }
    }
    needMqttUpdate = true;
}

void txFlush() { cc1101_strobe(0x36); cc1101_strobe(0x3B); delay(16); }

void txBurst(uint8_t len, uint8_t* bytes) {
    txFlush();
    cc1101_writeBurst(0x7F, len, bytes);
    cc1101_strobe(0x35);
}

void sendCommand(uint8_t cmd) {
    if(!heaterPaired) return;
    
    if(heaterVersion == "V1") {
        lastCommandTimeV1 = millis();
        if(cmd == CMD_POWER) {
            if(isHeaterOffState(heaterStatus.state))
                sendFrame_V1(0x2B, 0xAD, 0x80, 0x00);
            else
                sendFrame_V1(0x2B, 0xAE, 0x00, 0x00);
        } else if(cmd == CMD_UP)   sendFrame_V1(0x2B, 0xA9, 0x00, 0x00);
        else if(cmd == CMD_DOWN)   sendFrame_V1(0x2B, 0xA9, 0x80, 0x00);
        else if(cmd == CMD_MODE)   sendFrame_V1(0x2B, 0xAA, 0x00, 0x00);
        return;
    }
    
    uint8_t v2cmd = cmd;
    if(cmd == CMD_POWER) v2cmd = CMD_POWER; 

    uint8_t buf[10];
    buf[0] = 9; buf[1] = v2cmd;
    buf[2] = (heaterAddress >> 24) & 0xFF;
    buf[3] = (heaterAddress >> 16) & 0xFF;
    buf[4] = (heaterAddress >> 8) & 0xFF;
    buf[5] = heaterAddress & 0xFF;
    buf[6] = packetSeq++; buf[9] = 0;
    
    uint16_t crc = crc16_modbus(buf, 7);
    buf[7] = (crc >> 8) & 0xFF; buf[8] = crc & 0xFF;
    
    for(int i = 0; i < 10; i++) {
        txBurst(10, buf);
        unsigned long t = millis();
        while(cc1101_readReg(0xF5) != 0x01) {
            delay(1);
            if(millis() - t > 100) return;
        }
    }
}

void rxFlush() { cc1101_strobe(0x36); cc1101_readReg(0xBF); cc1101_strobe(0x3A); delay(16); }
void rxEnable() { cc1101_strobe(0x34); }

bool receivePacket(uint8_t* bytes, uint16_t timeout) {
    unsigned long t = millis();
    uint8_t rxLen;
    rxFlush(); rxEnable();
    while(1) {
        yield();
        if(millis() - t > timeout) return false;
        while(!digitalRead(PIN_GDO2)) { yield(); if(millis() - t > timeout) return false; }
        delay(5);
        rxLen = cc1101_readReg(0xFB);
        if(rxLen >= 23 && rxLen <= 26) break;
        rxFlush(); rxEnable();
    }
    for(int i = 0; i < rxLen; i++) bytes[i] = cc1101_readReg(0xBF);
    rxFlush();
    uint16_t crc = crc16_modbus(bytes, 21);
    uint16_t rxCrc = (bytes[21] << 8) | bytes[22];
    return (crc == rxCrc);
}

void updateHeaterStatus() {
    if(!heaterPaired) return;
    
    sendCommand(CMD_WAKEUP);
    uint8_t buf[32];
    
    if(receivePacket(buf, 2000)) {
        uint32_t addr = ((uint32_t)buf[2] << 24) | ((uint32_t)buf[3] << 16) |
                        ((uint32_t)buf[4] << 8) | buf[5];
                        
        if(addr == heaterAddress) {
            heaterStatus.state = buf[6];
            heaterStatus.power = buf[7];
            heaterStatus.errorCode = buf[7];
            heaterStatus.voltage = buf[9];
            heaterStatus.rawAmbientTemp = (int8_t)buf[10]; 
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
            
            addErrorToHistory(heaterStatus.errorCode);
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
    if(receivePacket(buf, timeout)) {
        return ((uint32_t)buf[2] << 24) | ((uint32_t)buf[3] << 16) |
               ((uint32_t)buf[4] << 8) | buf[5];
    }
    return 0;
}

const char* getStateName(uint8_t state) {
    switch(state) {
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
// [7] MODUŁ OTA (OVER-THE-AIR)
// =======================================================================================

void setupOTA() {
    if(!otaEnabled || otaRunning) return;
    
    ArduinoOTA.setHostname(deviceName.c_str());
    if(otaPassword.length() > 0) ArduinoOTA.setPassword(otaPassword.c_str());

    ArduinoOTA.onStart([]() {
        otaInProgress = true; 
        displayLine1 = "OTA UPDATE";
        displayLine2 = "Starting...";
        displayLine3 = "";
        displayLine4 = "";
        Serial.println("OTA: Update started");
    });
    
    ArduinoOTA.onProgress([](unsigned int progress, unsigned int total) {
        static int lastPct = -1;
        int pct = total ? (progress * 100) / total : 0;
        if (pct != lastPct) {
            lastPct = pct;
            Serial.println("OTA: Flashing " + String(pct) + "%");
        }
    });
    
    ArduinoOTA.onEnd([]() {
        otaInProgress = false;
        Serial.println("\nOTA: Update complete");
    });
    
    ArduinoOTA.onError([](ota_error_t error) {
        otaInProgress = false;
        Serial.printf("OTA: Error[%u]\n", error);
    });

    ArduinoOTA.begin();
    otaRunning = true;
    Serial.println("System: OTA Enabled");
}

// =======================================================================================
// [8] ODBIÓR KOMEND MQTT (CALLBACK)
// =======================================================================================

void mqttCallback(char* topic, byte* payload, unsigned int length) {
    String message;
    for(int i = 0; i < length; i++) message += (char)payload[i];
    String topicStr = String(topic);
    
    // ── SUROWE KOMENDY BEZ BLOKAD ──
    if(topicStr == mqttTopic + "/cmd/power")      sendCommand(CMD_POWER);
    else if(topicStr == mqttTopic + "/cmd/up")    sendCommand(CMD_UP);
    else if(topicStr == mqttTopic + "/cmd/down")  sendCommand(CMD_DOWN);
    else if(topicStr == mqttTopic + "/cmd/mode")  sendCommand(CMD_MODE);
    
    // ── BLOKOWANY INTERFEJS UX: POWER ──
    else if(topicStr == mqttTopic + "/cmd/switch") {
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
    else if(topicStr == mqttTopic + "/cmd/climate_mode") {
        message.toLowerCase(); // Wymuszone "off", "auto", "heat"
        bool targetOff = (message == "off");

        // Polecenie WYŁĄCZ omija kolejkowanie (Fail-Safe)
        if (isCommandPending && !targetOff) {
            updateTaskStatus("Odrzucono: Trwa inne zadanie");
            needMqttUpdate = true; return;
        }

        bool actualOff = isHeaterOffState(heaterStatus.state);

        if (targetOff) {
            if (!actualOff) {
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
    else if(topicStr == mqttTopic + "/cmd/mode_select") {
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
    
    // ── BLOKOWANY INTERFEJS UX: MANUAL SETPOINT (H1-H6 Suwak) ──
    else if(topicStr == mqttTopic + "/cmd/manual_setpoint") {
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
                    
                    bool sendingUp = (diff > 0);
                    int steps = abs(diff);
                    
                    for(int i=0; i<steps; i++) {
                        sendCommand(sendingUp ? CMD_UP : CMD_DOWN);
                        delay(600); 
                    }
                    
                    pendingSetpointTarget = target;
                    pendingStartTime = millis();
                    isSetpointPending = true;
                    isCommandPending = true;
                    updateTaskStatus("Oczekiwanie na potwierdzenie...");
                }
            }
        } else {
            updateTaskStatus("Odrzucono: Zły tryb / wyłączone");
        }
        needMqttUpdate = true;
    }

    // ── BLOKOWANY INTERFEJS UX: CLIMATE PRESET (H1-H6) ──
    else if(topicStr == mqttTopic + "/cmd/climate_preset") {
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
                        
                        bool sendingUp = (diff > 0);
                        int steps = abs(diff);
                        
                        for(int i=0; i<steps; i++) {
                            sendCommand(sendingUp ? CMD_UP : CMD_DOWN);
                            delay(600); 
                        }
                        
                        pendingSetpointTarget = target;
                        pendingStartTime = millis();
                        isSetpointPending = true;
                        isCommandPending = true;
                        updateTaskStatus("Oczekiwanie na potwierdzenie...");
                    }
                }
            } else {
                updateTaskStatus("Odrzucono: Wymagany tryb Grzanie (Manual)");
            }
        }
        needMqttUpdate = true;
    }

    // ── BLOKOWANY INTERFEJS UX: AUTO SETPOINT (Temperatura) ──
    else if(topicStr == mqttTopic + "/cmd/auto_setpoint") {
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
                    bool sendingUp = (diff > 0);
                    int steps = abs(diff);
                    
                    for(int i = 0; i < steps; i++) {
                        sendCommand(sendingUp ? CMD_UP : CMD_DOWN);
                        delay(600); 
                    }
                    
                    pendingAutoSetpointTarget = targetTemp;
                    pendingStartTime = millis();
                    isAutoSetpointPending = true;
                    isCommandPending = true;
                    updateTaskStatus("Oczekiwanie na potwierdzenie...");
                }
            }
        } else {
            updateTaskStatus("Odrzucono: Wymagany tryb Auto / Włączone");
        }
        needMqttUpdate = true;
    }
    
    // ── AUTO-OFF TIMER ──
    else if(topicStr == mqttTopic + "/cmd/timer_switch") {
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
    else if(topicStr == mqttTopic + "/cmd/timer_duration") {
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
    else if(topicStr == mqttTopic + "/cmd/reboot") {
        Serial.println("System: Rebooting via MQTT...");
        delay(500);
        ESP.restart();
    }
    else if(topicStr == mqttTopic + "/cmd/display") {
        message.toUpperCase();
        if(message == "ON") displayEnabled = true;
        else if(message == "OFF") displayEnabled = false;
        
        prefs.putBool("dispEnabled", displayEnabled);
        needMqttUpdate = true;
    }
    else if(topicStr == mqttTopic + "/cmd/display_brightness") {
        displayBrightness = message.toInt();
        prefs.putUInt("dispBright", displayBrightness);
        needMqttUpdate = true;
    }
}

// =======================================================================================
// [9] PUBLIKACJA DO HOME ASSISTANT (WYSYŁANIE MQTT)
// =======================================================================================

void publishDiscovery() {
    float freqMHz = 0.0;
    if (customFrequency > 0) {
        freqMHz = customFrequency / 1000000.0;
    } else {
        if (heaterVersion == "V1") freqMHz = 433.952;
        else freqMHz = 433.937;
    }
    String modelName = heaterVersion + " (" + String(freqMHz, 3) + " MHz)";

    String device = "\"device\":{\"identifiers\":[\"" + deviceName + "\"],\"name\":\"" + deviceName + "\",\"manufacturer\":\"PPTG\",\"model\":\"" + modelName + "\"}";
    String topic, payload;

    topic = "homeassistant/sensor/" + deviceName + "/state/config";
    payload = "{\"name\":\"State\",\"state_topic\":\"" + mqttTopic + "/state\",\"icon\":\"mdi:fire\",\"unique_id\":\"" + deviceName + "_state\"," + device + "}";
    mqtt.publish(topic.c_str(), payload.c_str(), true); delay(5); yield();

    topic = "homeassistant/sensor/" + deviceName + "/voltage/config";
    payload = "{\"name\":\"Voltage\",\"state_topic\":\"" + mqttTopic + "/voltage\",\"unit_of_measurement\":\"V\",\"device_class\":\"voltage\",\"state_class\":\"measurement\",\"unique_id\":\"" + deviceName + "_voltage\"," + device + "}";
    mqtt.publish(topic.c_str(), payload.c_str(), true); delay(5); yield();

    topic = "homeassistant/sensor/" + deviceName + "/ambient/config";
    payload = "{\"name\":\"Ambient\",\"state_topic\":\"" + mqttTopic + "/ambient\",\"unit_of_measurement\":\"°C\",\"device_class\":\"temperature\",\"state_class\":\"measurement\",\"unique_id\":\"" + deviceName + "_ambient\"," + device + "}";
    mqtt.publish(topic.c_str(), payload.c_str(), true); delay(5); yield();

    topic = "homeassistant/sensor/" + deviceName + "/case/config";
    payload = "{\"name\":\"Case\",\"state_topic\":\"" + mqttTopic + "/case\",\"unit_of_measurement\":\"°C\",\"icon\":\"mdi:radiator\",\"device_class\":\"temperature\",\"state_class\":\"measurement\",\"unique_id\":\"" + deviceName + "_case\"," + device + "}";
    mqtt.publish(topic.c_str(), payload.c_str(), true); delay(5); yield();

    topic = "homeassistant/sensor/" + deviceName + "/setpoint/config";
    payload = "{\"name\":\"Setpoint\",\"state_topic\":\"" + mqttTopic + "/setpoint\",\"unit_of_measurement\":\"°C\",\"icon\":\"mdi:thermometer-auto\",\"device_class\":\"temperature\",\"unique_id\":\"" + deviceName + "_setpoint\"," + device + "}";
    mqtt.publish(topic.c_str(), payload.c_str(), true); delay(5); yield();

    topic = "homeassistant/sensor/" + deviceName + "/pump/config";
    payload = "{\"name\":\"Pump\",\"state_topic\":\"" + mqttTopic + "/pump\",\"unit_of_measurement\":\"Hz\",\"icon\":\"mdi:pump\",\"state_class\":\"measurement\",\"unique_id\":\"" + deviceName + "_pump\"," + device + "}";
    mqtt.publish(topic.c_str(), payload.c_str(), true); delay(5); yield();

    topic = "homeassistant/sensor/" + deviceName + "/mode/config";
    payload = "{\"name\":\"Mode\",\"state_topic\":\"" + mqttTopic + "/mode\",\"icon\":\"mdi:cog\",\"unique_id\":\"" + deviceName + "_mode\"," + device + "}";
    mqtt.publish(topic.c_str(), payload.c_str(), true); delay(5); yield();

    topic = "homeassistant/sensor/" + deviceName + "/error/config";
    payload = "{\"name\":\"Error\",\"state_topic\":\"" + mqttTopic + "/error\",\"icon\":\"mdi:alert\",\"unique_id\":\"" + deviceName + "_error\"," + device + "}";
    mqtt.publish(topic.c_str(), payload.c_str(), true); delay(5); yield();

    // ── GŁÓWNA ENCJA TERMOSTATU ──
    topic = "homeassistant/climate/" + deviceName + "/thermostat/config";
    payload = "{\"name\":\"Diesel Heater\",\"unique_id\":\"" + deviceName + "_climate\",\"current_temperature_topic\":\"" + mqttTopic + "/ambient\",\"temperature_state_topic\":\"" + mqttTopic + "/setpoint\",\"temperature_command_topic\":\"" + mqttTopic + "/cmd/auto_setpoint\",\"mode_state_topic\":\"" + mqttTopic + "/climate/mode\",\"mode_command_topic\":\"" + mqttTopic + "/cmd/climate_mode\",\"modes\":[\"off\",\"auto\",\"heat\"],\"preset_modes\":[\"none\",\"H1\",\"H2\",\"H3\",\"H4\",\"H5\",\"H6\"],\"preset_mode_state_topic\":\"" + mqttTopic + "/climate/preset\",\"preset_mode_command_topic\":\"" + mqttTopic + "/cmd/climate_preset\",\"min_temp\":5,\"max_temp\":40,\"temp_step\":1,\"unit_of_measurement\":\"°C\"," + device + "}";
    mqtt.publish(topic.c_str(), payload.c_str(), true); delay(5); yield();

    topic = "homeassistant/sensor/" + deviceName + "/task_status/config";
    payload = "{\"name\":\"Task Status\",\"state_topic\":\"" + mqttTopic + "/task_status\",\"icon\":\"mdi:information-outline\",\"entity_category\":\"diagnostic\",\"unique_id\":\"" + deviceName + "_task_status\"," + device + "}";
    mqtt.publish(topic.c_str(), payload.c_str(), true); delay(5); yield();

    // ── GŁÓWNE ENCJE TIMERA ──
    topic = "homeassistant/switch/" + deviceName + "/timer/config";
    payload = "{\"name\":\"Auto-Off Timer\",\"state_topic\":\"" + mqttTopic + "/timer/state\",\"command_topic\":\"" + mqttTopic + "/cmd/timer_switch\",\"icon\":\"mdi:timer\",\"unique_id\":\"" + deviceName + "_timer_switch\"," + device + "}";
    mqtt.publish(topic.c_str(), payload.c_str(), true); delay(5); yield();

    topic = "homeassistant/number/" + deviceName + "/timer_duration/config";
    payload = "{\"name\":\"Timer Duration\",\"state_topic\":\"" + mqttTopic + "/timer_duration/state\",\"command_topic\":\"" + mqttTopic + "/cmd/timer_duration\",\"min\":30,\"max\":360,\"step\":30,\"mode\":\"slider\",\"unit_of_measurement\":\"min\",\"icon\":\"mdi:timer-cog\",\"unique_id\":\"" + deviceName + "_timer_duration\"," + device + "}";
    mqtt.publish(topic.c_str(), payload.c_str(), true); delay(5); yield();

    topic = "homeassistant/sensor/" + deviceName + "/timer_remaining/config";
    payload = "{\"name\":\"Time Remaining\",\"state_topic\":\"" + mqttTopic + "/timer_remaining/state\",\"unit_of_measurement\":\"min\",\"icon\":\"mdi:timer-sand\",\"unique_id\":\"" + deviceName + "_timer_remaining\"," + device + "}";
    mqtt.publish(topic.c_str(), payload.c_str(), true); delay(5); yield();

    // ── ENCJE SCHOWANE W KONFIGURACJI HA (Nadrzędne, używane sporadycznie) ──
    topic = "homeassistant/switch/" + deviceName + "/power/config";
    payload = "{\"name\":\"Power Switch\",\"state_topic\":\"" + mqttTopic + "/switch/state\",\"command_topic\":\"" + mqttTopic + "/cmd/switch\",\"icon\":\"mdi:power\",\"entity_category\":\"config\",\"unique_id\":\"" + deviceName + "_switch_power\"," + device + "}";
    mqtt.publish(topic.c_str(), payload.c_str(), true); delay(5); yield();

    topic = "homeassistant/select/" + deviceName + "/mode_select/config";
    payload = "{\"name\":\"Operation Mode\",\"state_topic\":\"" + mqttTopic + "/mode_select/state\",\"command_topic\":\"" + mqttTopic + "/cmd/mode_select\",\"options\":[\"Auto\",\"Manual\"],\"icon\":\"mdi:thermostat-box\",\"entity_category\":\"config\",\"unique_id\":\"" + deviceName + "_mode_select\"," + device + "}";
    mqtt.publish(topic.c_str(), payload.c_str(), true); delay(5); yield();

    topic = "homeassistant/number/" + deviceName + "/manual_setpoint/config";
    payload = "{\"name\":\"Manual Setpoint\",\"state_topic\":\"" + mqttTopic + "/manual_setpoint/state\",\"command_topic\":\"" + mqttTopic + "/cmd/manual_setpoint\",\"min\":1,\"max\":6,\"step\":1,\"mode\":\"slider\",\"unit_of_measurement\":\"Hz\",\"icon\":\"mdi:tune-vertical\",\"entity_category\":\"config\",\"unique_id\":\"" + deviceName + "_manual_setpoint\"," + device + "}";
    mqtt.publish(topic.c_str(), payload.c_str(), true); delay(5); yield();

    topic = "homeassistant/number/" + deviceName + "/auto_setpoint/config";
    payload = "{\"name\":\"Auto Setpoint Target\",\"state_topic\":\"" + mqttTopic + "/auto_setpoint/state\",\"command_topic\":\"" + mqttTopic + "/cmd/auto_setpoint\",\"min\":5,\"max\":40,\"step\":1,\"mode\":\"slider\",\"unit_of_measurement\":\"°C\",\"icon\":\"mdi:thermometer\",\"entity_category\":\"config\",\"unique_id\":\"" + deviceName + "_auto_setpoint\"," + device + "}";
    mqtt.publish(topic.c_str(), payload.c_str(), true); delay(5); yield();

    topic = "homeassistant/button/" + deviceName + "/power/config";
    payload = "{\"name\":\"POWER (Send)\",\"command_topic\":\"" + mqttTopic + "/cmd/power\",\"payload_press\":\"1\",\"icon\":\"mdi:power\",\"entity_category\":\"config\",\"unique_id\":\"" + deviceName + "_btn_power\"," + device + "}";
    mqtt.publish(topic.c_str(), payload.c_str(), true); delay(5); yield();

    topic = "homeassistant/button/" + deviceName + "/up/config";
    payload = "{\"name\":\"UP\",\"command_topic\":\"" + mqttTopic + "/cmd/up\",\"payload_press\":\"1\",\"icon\":\"mdi:arrow-up\",\"entity_category\":\"config\",\"unique_id\":\"" + deviceName + "_btn_up\"," + device + "}";
    mqtt.publish(topic.c_str(), payload.c_str(), true); delay(5); yield();

    topic = "homeassistant/button/" + deviceName + "/down/config";
    payload = "{\"name\":\"DOWN\",\"command_topic\":\"" + mqttTopic + "/cmd/down\",\"payload_press\":\"1\",\"icon\":\"mdi:arrow-down\",\"entity_category\":\"config\",\"unique_id\":\"" + deviceName + "_btn_down\"," + device + "}";
    mqtt.publish(topic.c_str(), payload.c_str(), true); delay(5); yield();

    topic = "homeassistant/button/" + deviceName + "/cmd_mode/config";
    payload = "{\"name\":\"MODE\",\"command_topic\":\"" + mqttTopic + "/cmd/mode\",\"payload_press\":\"1\",\"icon\":\"mdi:cog\",\"entity_category\":\"config\",\"unique_id\":\"" + deviceName + "_btn_mode\"," + device + "}";
    mqtt.publish(topic.c_str(), payload.c_str(), true); delay(5); yield();

    // ── OPCJE DIAGNOSTYCZNE HA ──
    topic = "homeassistant/light/" + deviceName + "/display/config";
    payload = "{\"name\":\"Screen\",\"state_topic\":\"" + mqttTopic + "/display/state\",\"command_topic\":\"" + mqttTopic + "/cmd/display\",\"brightness_state_topic\":\"" + mqttTopic + "/display/brightness\",\"brightness_command_topic\":\"" + mqttTopic + "/cmd/display_brightness\",\"icon\":\"mdi:monitor\",\"entity_category\":\"config\",\"unique_id\":\"" + deviceName + "_display\"," + device + "}";
    mqtt.publish(topic.c_str(), payload.c_str(), true); delay(5); yield();

    topic = "homeassistant/button/" + deviceName + "/reboot/config";
    payload = "{\"name\":\"Reboot\",\"command_topic\":\"" + mqttTopic + "/cmd/reboot\",\"payload_press\":\"1\",\"icon\":\"mdi:restart\",\"entity_category\":\"config\",\"unique_id\":\"" + deviceName + "_btn_reboot\"," + device + "}";
    mqtt.publish(topic.c_str(), payload.c_str(), true); delay(5); yield();

    topic = "homeassistant/binary_sensor/" + deviceName + "/status/config";
    payload = "{\"name\":\"MQTT Status\",\"state_topic\":\"" + mqttTopic + "/status\",\"payload_on\":\"Online\",\"payload_off\":\"Offline\",\"device_class\":\"connectivity\",\"entity_category\":\"diagnostic\",\"unique_id\":\"" + deviceName + "_status\"," + device + "}";
    mqtt.publish(topic.c_str(), payload.c_str(), true); delay(5); yield();

    topic = "homeassistant/binary_sensor/" + deviceName + "/rf_status/config";
    payload = "{\"name\":\"RF Status\",\"state_topic\":\"" + mqttTopic + "/rf_status\",\"payload_on\":\"Online\",\"payload_off\":\"Offline\",\"device_class\":\"connectivity\",\"entity_category\":\"diagnostic\",\"unique_id\":\"" + deviceName + "_rf_status\"," + device + "}";
    mqtt.publish(topic.c_str(), payload.c_str(), true); delay(5); yield();

    topic = "homeassistant/sensor/" + deviceName + "/ssid/config";
    payload = "{\"name\":\"SSID\",\"state_topic\":\"" + mqttTopic + "/ssid\",\"icon\":\"mdi:wifi\",\"entity_category\":\"diagnostic\",\"unique_id\":\"" + deviceName + "_ssid\"," + device + "}";
    mqtt.publish(topic.c_str(), payload.c_str(), true); delay(5); yield();

    topic = "homeassistant/sensor/" + deviceName + "/mac/config";
    payload = "{\"name\":\"MAC Address\",\"state_topic\":\"" + mqttTopic + "/mac\",\"icon\":\"mdi:network\",\"entity_category\":\"diagnostic\",\"unique_id\":\"" + deviceName + "_mac\"," + device + "}";
    mqtt.publish(topic.c_str(), payload.c_str(), true); delay(5); yield();

    topic = "homeassistant/sensor/" + deviceName + "/pairing_address/config";
    payload = "{\"name\":\"Pairing Address\",\"state_topic\":\"" + mqttTopic + "/pairing_address\",\"icon\":\"mdi:identifier\",\"entity_category\":\"diagnostic\",\"unique_id\":\"" + deviceName + "_pairing_address\"," + device + "}";
    mqtt.publish(topic.c_str(), payload.c_str(), true); delay(5); yield();

    topic = "homeassistant/sensor/" + deviceName + "/ip/config";
    payload = "{\"name\":\"IP Address\",\"state_topic\":\"" + mqttTopic + "/ip\",\"icon\":\"mdi:ip-network\",\"entity_category\":\"diagnostic\",\"unique_id\":\"" + deviceName + "_ip\"," + device + "}";
    mqtt.publish(topic.c_str(), payload.c_str(), true); delay(5); yield();

    topic = "homeassistant/sensor/" + deviceName + "/uptime/config";
    payload = "{\"name\":\"Uptime\",\"state_topic\":\"" + mqttTopic + "/uptime\",\"unit_of_measurement\":\"min\",\"icon\":\"mdi:timer-outline\",\"entity_category\":\"diagnostic\",\"unique_id\":\"" + deviceName + "_uptime\"," + device + "}";
    mqtt.publish(topic.c_str(), payload.c_str(), true); delay(5); yield();

    topic = "homeassistant/sensor/" + deviceName + "/wifi_signal/config";
    payload = "{\"name\":\"WiFi Signal\",\"state_topic\":\"" + mqttTopic + "/wifi_signal\",\"unit_of_measurement\":\"dBm\",\"device_class\":\"signal_strength\",\"entity_category\":\"diagnostic\",\"unique_id\":\"" + deviceName + "_wifi_signal\"," + device + "}";
    mqtt.publish(topic.c_str(), payload.c_str(), true); delay(5); yield();

    topic = "homeassistant/sensor/" + deviceName + "/wifi_percent/config";
    payload = "{\"name\":\"WiFi Signal Percent\",\"state_topic\":\"" + mqttTopic + "/wifi_percent\",\"unit_of_measurement\":\"%\",\"icon\":\"mdi:wifi\",\"entity_category\":\"diagnostic\",\"unique_id\":\"" + deviceName + "_wifi_percent\"," + device + "}";
    mqtt.publish(topic.c_str(), payload.c_str(), true); delay(5); yield();

    topic = "homeassistant/sensor/" + deviceName + "/last_data/config";
    payload = "{\"name\":\"Last Unique Data Frame\",\"state_topic\":\"" + mqttTopic + "/last_data\",\"icon\":\"mdi:code-string\",\"entity_category\":\"diagnostic\",\"unique_id\":\"" + deviceName + "_last_data\"," + device + "}";
    mqtt.publish(topic.c_str(), payload.c_str(), true); delay(5); yield();
}

void connectMQTT() {
    if(!mqttEnabled || mqttServer.length() == 0) return;
    if(mqtt.connected()) { mqtt.disconnect(); delay(100); }
    mqtt.setServer(mqttServer.c_str(), mqttPort);
    mqtt.setCallback(mqttCallback);
    
    mqtt.setBufferSize(1024);
    
    String willTopic = mqttTopic + "/status";

    for(int attempt = 1; attempt <= 3; attempt++) {
        bool ok = mqttAuthEnabled ?
            mqtt.connect(deviceName.c_str(), mqttUser.c_str(), mqttPassword.c_str(), willTopic.c_str(), 0, true, "Offline") :
            mqtt.connect(deviceName.c_str(), NULL, NULL, willTopic.c_str(), 0, true, "Offline");
            
        if(ok) { 
            mqtt.publish(willTopic.c_str(), "Online", true); 
            mqtt.subscribe((mqttTopic + "/cmd/#").c_str()); 
            publishDiscovery(); 
            return; 
        }
        if(attempt < 3) delay(2000);
    }
}

void publishMQTT() {
    if(!mqtt.connected()) return;

    bool rfActive = (heaterPaired && heaterStatus.lastUpdate > 0 && (millis() - heaterStatus.lastUpdate <= 300000));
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
            climateMode = isAuto ? "auto" : "heat"; // 'heat' (Grzanie) odpowiada trybowi Manual H1-H6
        }
        mqtt.publish((mqttTopic + "/climate/mode").c_str(), climateMode.c_str());
        
        // Zwracamy bieg H1-H6 TYLKO dla trybu "heat" (Manual). W trybie "auto" lub "off" HA dostaje "none" (Brak)
        String currentPreset = "none";
        if (climateMode == "heat") {
            if (!isSetpointPending) {
                currentPreset = "H" + String(pLevel);
            } else {
                currentPreset = "H" + String(pendingSetpointTarget);
            }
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
                remainingMins = (total - elapsed) / 60000UL + 1; 
            }
        } else {
            remainingMins = timerEnabled ? timerDurationMins : 0;
        }
        mqtt.publish((mqttTopic + "/timer_remaining/state").c_str(), String(remainingMins).c_str());
    }

    // Odczyty sygnału WiFi oraz stanu NVM
    int rssi = WiFi.RSSI();
    int wifiPercent = 0;
    if (rssi <= -100) wifiPercent = 0;
    else if (rssi >= -50) wifiPercent = 100;
    else wifiPercent = 2 * (rssi + 100);

    String pAddr = "Not paired";
    if (heaterPaired) {
        if (heaterVersion == "V1") {
            char bufA[16];
            sprintf(bufA, "%02X%02X%02X", myAddrV1[0], myAddrV1[1], myAddrV1[2]);
            pAddr = String(bufA);
        } else {
            pAddr = "0x" + String(heaterAddress, HEX);
        }
    }

    mqtt.publish((mqttTopic + "/display/state").c_str(), displayEnabled ? "ON" : "OFF");
    mqtt.publish((mqttTopic + "/display/brightness").c_str(), String(displayBrightness).c_str());
    mqtt.publish((mqttTopic + "/uptime").c_str(), String(millis() / 60000).c_str());
    mqtt.publish((mqttTopic + "/wifi_signal").c_str(), String(rssi).c_str());
    mqtt.publish((mqttTopic + "/wifi_percent").c_str(), String(wifiPercent).c_str());
    mqtt.publish((mqttTopic + "/ip").c_str(), useAP ? WiFi.softAPIP().toString().c_str() : WiFi.localIP().toString().c_str());
    mqtt.publish((mqttTopic + "/ssid").c_str(), useAP ? apSSID.c_str() : WiFi.SSID().c_str());
    mqtt.publish((mqttTopic + "/mac").c_str(), WiFi.macAddress().c_str());
    mqtt.publish((mqttTopic + "/pairing_address").c_str(), pAddr.c_str());

    static byte prevCmd = 0xFF, prevSub = 0xFF, prevB7 = 0xFF, prevB8 = 0xFF;
    if(heaterVersion == "V1" && haveFrameV1) {
        if (lastCmdV1 != prevCmd || lastSubV1 != prevSub || lastB7V1 != prevB7 || lastB8V1 != prevB8) {
            char pkt[32];
            sprintf(pkt, "#%lu: %02X %02X %02X %02X", frameCounterV1, lastCmdV1, lastSubV1, lastB7V1, lastB8V1);
            mqtt.publish((mqttTopic + "/last_data").c_str(), pkt, true); 
            prevCmd = lastCmdV1; prevSub = lastSubV1; prevB7 = lastB7V1; prevB8 = lastB8V1;
        }
    }
}

// =======================================================================================
// [10] WYŚWIETLACZ OLED
// =======================================================================================

void updateDisplay() {
#if USE_OLED

    if(!displayEnabled) {
        display.setPowerSave(1);
        return;
    } else {
        display.setPowerSave(0);
    }

    display.clearBuffer();
    int x_shift = (int)(sin(millis() / 2000.0) * 4); // Animacja pływania (zapobiega wypalaniu)

    static unsigned long offStartTime = 0;
    static bool wasOff = false;
    
    if (heaterStatus.state == STATE_OFF) {
        if (!wasOff) {
            wasOff = true;
            offStartTime = millis();
        }
    } else {
        wasOff = false;
    }

    // Ściemnianie OLED po 10 minutach w trybie OFF
    if (wasOff && (millis() - offStartTime > 10 * 60 * 1000UL)) {
        display.setContrast(displayBrightness / 2); 
    } else {
        display.setContrast(displayBrightness); 
    }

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

        if(heaterStatus.errorCode > 1 && heaterStatus.errorCode != 12) {
            line2_info = "! " + String(getErrorName(heaterStatus.errorCode)) + " !";
            line3_info = String(heaterStatus.voltage / 10.0, 1) + "V";
        } else {
            line2_info = String(heaterStatus.ambientTemp) + "\xB0" "C";
            if(heaterStatus.autoMode) {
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

        String footer = useAP ? "AP " : "WiFi ";
        if(mqttEnabled && mqtt.connected())   footer += "| MQTT ";
        if(otaEnabled)                        footer += "| OTA";
        display.setFont(u8g2_font_5x8_tf);
        display.drawStr((128 - display.getStrWidth(footer.c_str())) / 2 + x_shift, 64, footer.c_str());
    }

    display.sendBuffer();
#endif
}

// =======================================================================================
// [11] FUNKCJE WEB SERWERA (API)
// =======================================================================================

void handleRoot() {
    File file = LittleFS.open("/index.html", "r");
    if(!file) { server.send(404, "text/plain", "File not found!"); return; }
    server.streamFile(file, "text/html");
    file.close();
}

void handleAPI_Status() {
    bool rfActive = (heaterPaired && heaterStatus.lastUpdate > 0 && (millis() - heaterStatus.lastUpdate <= 300000));

    if (!rfActive) {
        String json = "{";
        json += "\"state\":\"Waiting... No data\",";
        json += "\"voltage\":null,";
        json += "\"ambient\":null,";
        json += "\"case\":null,";
        json += "\"setpoint\":" + String(heaterStatus.setpoint != 0 ? String(heaterStatus.setpoint) : "null") + ",";
        json += "\"pump\":null,";
        json += "\"mode\":\"-\",";
        json += "\"rssi\":null,";
        json += "\"addr\":\"" + (heaterPaired ? String(heaterAddress, HEX) : "Not paired") + "\",";
        json += "\"version\":\"" + heaterVersion + "\",";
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
    json += "\"state\":\"" + String(getStateName(heaterStatus.state)) + "\",";
    json += "\"voltage\":" + String(heaterStatus.voltage / 10.0, 1) + ",";
    json += "\"ambient\":" + String(heaterStatus.ambientTemp) + ",";
    json += "\"case\":" + caseJson + ",";
    json += "\"setpoint\":" + String(heaterStatus.setpoint != 0 ? String(heaterStatus.setpoint) : "null") + ",";
    json += "\"pump\":" + String(isPumpRunning ? String(heaterStatus.pumpFreq / 10.0, 1) : "0.0") + ",";
    json += "\"mode\":\"" + modeStr + "\",";
    json += "\"rssi\":" + String(heaterStatus.rssi) + ",";
    json += "\"addr\":\"" + (heaterPaired ? String(heaterAddress, HEX) : "Not paired") + "\",";
    json += "\"version\":\"" + heaterVersion + "\",";
    json += "\"errorCode\":" + String(heaterStatus.errorCode) + ",";
    json += "\"errorName\":\"" + String(getErrorName(heaterStatus.errorCode)) + "\"";
    json += "}";
    server.send(200, "application/json", json);
}

void handleAPI_OTAStatus() {
    String json = "{";
    json += "\"enabled\":" + String(otaEnabled ? "true" : "false") + ",";
    json += "\"running\":" + String(otaRunning ? "true" : "false") + ",";
    json += "\"hasPassword\":" + String(otaPassword.length() > 0 ? "true" : "false") + ",";
    json += "\"hostname\":\"" + deviceName + "\",";
    json += "\"ip\":\"" + (useAP ? WiFi.softAPIP().toString() : WiFi.localIP().toString()) + "\",";
    json += "}";
    server.send(200, "application/json", json);
}

void handleAPI_OTAConfig() {
    otaEnabled = (server.arg("enabled") == "1");
    if(server.hasArg("password")) otaPassword = server.arg("password");
    prefs.putBool("otaEnabled", otaEnabled);
    prefs.putString("otaPass", otaPassword);
    server.send(200, "text/plain", "OTA saved! Rebooting...");
    delay(1000); ESP.restart();
}

void handleAPI_Command() {
    String cmd = server.arg("c");
    if(cmd == "power")      sendCommand(CMD_POWER);
    else if(cmd == "up")    sendCommand(CMD_UP);
    else if(cmd == "down")  sendCommand(CMD_DOWN);
    else if(cmd == "mode")  sendCommand(CMD_MODE);
    server.send(200, "text/plain", "OK");
}

void handleAPI_PairAuto() {
    String ver = server.arg("version");
    String customFreqStr = server.arg("customFreq");
    
    if(ver.length() == 0) ver = heaterVersion; 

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

    if(ver != heaterVersion || newCustomFreq != customFrequency) {
        heaterVersion = ver; customFrequency = newCustomFreq;
        prefs.putString("heaterVer", heaterVersion);
        prefs.putULong("customFreq", customFrequency);

        if(heaterVersion == "V1") cc1101_init_V1(); else cc1101_init();
        if(customFrequency > 0)   cc1101_setFrequency(customFrequency);
    }

    if(heaterVersion == "V1") {
        myAddrV1[0] = random(0x01, 0xFE); myAddrV1[1] = random(0x01, 0xFE); myAddrV1[2] = random(0x01, 0xFE);
        for(int i = 0; i < 20; i++) { sendFrame_V1(0x21, 0x00, 0x00, 0x00); delay(80); }
        prefs.putBytes("addrV1", myAddrV1, 3);
        heaterPaired = true; heaterAddress = 1; prefs.putUInt("heaterAddr", 1);
        
        char addrStr[16]; sprintf(addrStr, "%02X%02X%02X", myAddrV1[0], myAddrV1[1], myAddrV1[2]);
        server.send(200, "text/plain", "V1 Paired! ID: " + String(addrStr));
    } else {
        uint32_t addr = findHeater(60000);
        if(addr != 0) {
            heaterAddress = addr; heaterPaired = true; prefs.putUInt("heaterAddr", heaterAddress);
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
    
    if(ver.length() == 0) ver = heaterVersion; 
    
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

    if(ver != heaterVersion || newCustomFreq != customFrequency) {
        heaterVersion = ver; customFrequency = newCustomFreq;
        prefs.putString("heaterVer", heaterVersion);
        prefs.putULong("customFreq", customFrequency);

        if(heaterVersion == "V1") cc1101_init_V1(); else cc1101_init();
        if(customFrequency > 0)   cc1101_setFrequency(customFrequency);
    }

    if(heaterVersion == "V1") {
        unsigned long addr = strtoul(addrStr.c_str(), NULL, 0);
        myAddrV1[0] = (addr >> 16) & 0xFF; myAddrV1[1] = (addr >> 8) & 0xFF; myAddrV1[2] = addr & 0xFF;
        prefs.putBytes("addrV1", myAddrV1, 3);
        heaterPaired = true; heaterAddress = 1; prefs.putUInt("heaterAddr", 1);
        
        char addrOut[16]; sprintf(addrOut, "%02X%02X%02X", myAddrV1[0], myAddrV1[1], myAddrV1[2]);
        server.send(200, "text/plain", "V1 Paired! ID: " + String(addrOut));
    } else {
        heaterAddress = strtoul(addrStr.c_str(), NULL, 0);
        heaterPaired = true; prefs.putUInt("heaterAddr", heaterAddress);
        server.send(200, "text/plain", "V2 Paired: 0x" + String(heaterAddress, HEX));
    }
}

void handleAPI_WiFi() {
    deviceName = server.arg("deviceName");
    if(deviceName.length() == 0) deviceName = "DieselPilot";
    staSSID = server.arg("ssid"); staPassword = server.arg("pass");
    prefs.putString("deviceName", deviceName);
    prefs.putString("staSSID", staSSID); prefs.putString("staPass", staPassword);
    server.send(200, "text/plain", "WiFi saved! Rebooting...");
    delay(1000); ESP.restart();
}

void handleAPI_MQTT() {
    mqttServer = server.arg("server");
    mqttPort = server.arg("port").toInt();
    mqttTopic = server.arg("topic");
    mqttAuthEnabled = (server.arg("authEnabled") == "1");
    mqttUser = server.arg("user"); mqttPassword = server.arg("pass");
    mqttEnabled = (mqttServer.length() > 0);
    prefs.putString("mqttServer", mqttServer); prefs.putInt("mqttPort", mqttPort);
    prefs.putString("mqttTopic", mqttTopic); prefs.putBool("mqttAuthEn", mqttAuthEnabled);
    prefs.putString("mqttUser", mqttUser); prefs.putString("mqttPass", mqttPassword);
    prefs.putBool("mqttEnabled", mqttEnabled);
    server.send(200, "text/plain", "MQTT saved!");
    if(mqttEnabled) connectMQTT();
}

void handleAPI_Info() {
    String json = "{";
    json += "\"hostname\":\"" + deviceName + "\",";
    json += "\"wifiMode\":\"" + String(useAP ? "AP" : "STA") + "\",";
    json += "\"ip\":\"" + (useAP ? WiFi.softAPIP().toString() : WiFi.localIP().toString()) + "\",";
    json += "\"mqtt\":\"" + String(mqttEnabled && mqtt.connected() ? "Connected" : "Disconnected") + "\",";
    json += "\"ota\":\"" + String(otaEnabled ? "Enabled" : "Disabled") + "\",";
    json += "\"uptime\":\"" + String(millis() / 1000 / 60) + " min\",";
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
// [12] INICJALIZACJA SYSTEMU (SETUP)
// =======================================================================================

void setup() {
    Serial.begin(115200);
    delay(1000);
    Serial.println("\n\n═══════════════════════════════════════");
    Serial.println("    DIESEL PILOT V" + (String)version + " FREE");
    Serial.println("═══════════════════════════════════════\n");

    if(!LittleFS.begin(true)) {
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
    delay(2000);
#endif

    // Wczytanie konfiguracji NVM
    prefs.begin("diesel", false);
    heaterAddress   = prefs.getUInt("heaterAddr", 0);
    heaterPaired    = (heaterAddress != 0);
    heaterVersion   = prefs.getString("heaterVer", "V2");
    customFrequency = prefs.getULong("customFreq", 0);
    deviceName      = prefs.getString("deviceName", "DieselPilot");
    staSSID         = prefs.getString("staSSID", "");
    staPassword     = prefs.getString("staPass", "");
    mqttServer      = prefs.getString("mqttServer", "");
    mqttPort        = prefs.getInt("mqttPort", 1883);
    mqttTopic       = prefs.getString("mqttTopic", "diesel");
    mqttAuthEnabled = prefs.getBool("mqttAuthEn", false);
    mqttUser        = prefs.getString("mqttUser", "");
    mqttPassword    = prefs.getString("mqttPass", "");
    mqttEnabled     = prefs.getBool("mqttEnabled", false);
    
    otaEnabled      = prefs.getBool("otaEnabled", false);
    otaPassword     = prefs.getString("otaPass", "");

    displayEnabled  = prefs.getBool("dispEnabled", true);
    displayBrightness = prefs.getUInt("dispBright", 255);

    timerEnabled = prefs.getBool("timerEn", false);
    timerDurationMins = prefs.getInt("timerDur", 60);
    
    // Odtworzenie ostatniego stanu Setpoint z pamięci NVM po restarcie
    heaterStatus.setpoint = (int8_t)prefs.getInt("lastSet", 0);

    frameCounterV1 = 0;
    haveFrameV1 = false;

    if(heaterVersion == "V1") {
        if(prefs.getBytes("addrV1", myAddrV1, 3) != 3) {
            myAddrV1[0] = 0x19; myAddrV1[1] = 0x52; myAddrV1[2] = 0x4B;
        }
    }

    // Inicjalizacja SPI dla CC1101
    pinMode(PIN_SCK, OUTPUT); pinMode(PIN_MOSI, OUTPUT);
    pinMode(PIN_MISO, INPUT); pinMode(PIN_SS, OUTPUT); pinMode(PIN_GDO2, INPUT);
    SPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI, PIN_SS);

    if(heaterVersion == "V1") cc1101_init_V1(); else cc1101_init();
    if(customFrequency > 0)   cc1101_setFrequency(customFrequency);

    WiFi.setHostname(deviceName.c_str());

    // Konfiguracja połączenia sieciowego
    if(staSSID.length() > 0) {
        Serial.println("Network: Connecting to WiFi " + staSSID);
        displayLine2 = "WiFi: " + staSSID; updateDisplay();
        WiFi.begin(staSSID.c_str(), staPassword.c_str());
        
        int attempts = 0;
        while(WiFi.status() != WL_CONNECTED && attempts < 20) { delay(500); Serial.print("."); attempts++; }
        
        if(WiFi.status() == WL_CONNECTED) {
            useAP = false;
            WiFi.setSleep(false); 
            Serial.println("\nNetwork: Connected (IP: " + WiFi.localIP().toString() + ")");
        } else {
            Serial.println("\nNetwork: WiFi connection failed, falling back to AP");
            useAP = true;
        }
    }

    if(useAP) {
        WiFi.softAP(apSSID.c_str(), apPassword.c_str());
        Serial.println("Network: AP Mode initialized (" + apSSID + " / " + WiFi.softAPIP().toString() + ")");
    }

    if(mqttEnabled) connectMQTT();

    setupOTA();

    // Rejestracja endpointów serwera WWW
    server.on("/", handleRoot);
    server.on("/api/status",       handleAPI_Status);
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
    server.begin();

    Serial.println("System: Ready!");
}

// =======================================================================================
// [13] GŁÓWNA PĘTLA PROGRAMU (LOOP)
// =======================================================================================

void loop() {
    if(otaEnabled && otaRunning) ArduinoOTA.handle();
    if(otaInProgress) return; 

    static unsigned long lastHeaterUpdate = 0;
    static unsigned long lastDisplayUpdate = 0;

    yield();
    server.handleClient();
    
    // --- OBSŁUGA POŁĄCZENIA MQTT ---
    if(mqttEnabled && !mqtt.connected()) {
        if(millis() - lastMQTTRetry > mqttRetryInterval) {
            lastMQTTRetry = millis();
            connectMQTT();
        }
    }
    if(mqttEnabled && mqtt.connected()) mqtt.loop();

    // Wymuszona asynchroniczna aktualizacja danych do Home Assistant
    if (needMqttUpdate) {
        needMqttUpdate = false;
        if (mqttEnabled && mqtt.connected()) publishMQTT();
    }

    // --- LOGIKA: AUTO-OFF TIMER ---
    bool currentHeaterOn = !isHeaterOffState(heaterStatus.state);
    
    // Detekcja włączenia pieca (start odliczania)
    if (currentHeaterOn && !lastHeaterOnState) {
        if (timerEnabled) {
            timerStartTime = millis();
            timerActive = true;
        }
    } 
    // Detekcja wyłączenia pieca (zatrzymanie i reset timera)
    else if (!currentHeaterOn && lastHeaterOnState) {
        timerActive = false;
    }
    lastHeaterOnState = currentHeaterOn;

    // Egzekucja wyłączenia po upływie czasu z natychmiastowym ponawianiem błędu (Auto-Retry)
    if (timerActive && timerEnabled && currentHeaterOn && !isCommandPending) {
        if (millis() - timerStartTime >= (timerDurationMins * 60000UL)) {
            updateTaskStatus("Wysyłanie: Wyłączanie (Auto-Off)...", true);
            sendCommand(CMD_POWER);
            
            isSwitchPending = true; pendingSwitchState = false;
            isModePending = false; isSetpointPending = false; isAutoSetpointPending = false;
            pendingStartTime = millis(); isCommandPending = true;
            updateTaskStatus("Oczekiwanie na wyłączenie...");
            needMqttUpdate = true;
        }
    }

    // --- LOGIKA: WERYFIKACJA OCZEKUJĄCYCH ZADAŃ UI (OPTYMISTYCZNY UX) ---
    if (isCommandPending) {
        
        // ZADANIE: Przycisk Zasilania
        if (isSwitchPending) {
            if (millis() - pendingStartTime > 15000) {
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
        }
        
        // ZADANIE: Wybór Trybu Pracy (Auto / Manual)
        else if (isModePending) {
            if (millis() - pendingStartTime > 30000) {
                isModePending = false;
                isCommandPending = false;
                updateTaskStatus("Błąd: Przekroczony czas potwierdzenia", true);
                needMqttUpdate = true;
            } else {
                if (heaterStatus.autoMode == pendingModeIsAuto) {
                    isModePending = false;
                    isCommandPending = false;
                    String modeName = pendingModeIsAuto ? "Auto" : "Manual";
                    updateTaskStatus("Potwierdzenie: Zmieniono tryb na " + modeName, true);
                    needMqttUpdate = true;
                }
            }
        }

        // ZADANIE: Poziom Nawiewu (Tryb Manualny H1-H6)
        else if (isSetpointPending) {
            if (millis() - pendingStartTime > 30000) {
                isSetpointPending = false;
                isCommandPending = false;
                updateTaskStatus("Błąd: Przekroczony czas potwierdzenia", true);
                needMqttUpdate = true;
            } else {
                if (heaterStatus.power == pendingSetpointTarget) {
                    isSetpointPending = false;
                    isCommandPending = false;
                    updateTaskStatus("Potwierdzenie: Nastawa zmieniona na H" + String(pendingSetpointTarget), true);
                    needMqttUpdate = true;
                }
            }
        }

        // ZADANIE: Temperatura Docelowa (Tryb Auto 5-40 C)
        else if (isAutoSetpointPending) {
            if (millis() - pendingStartTime > 30000) {
                isAutoSetpointPending = false;
                isCommandPending = false;
                updateTaskStatus("Błąd: Przekroczony czas potwierdzenia", true);
                needMqttUpdate = true;
            } else {
                if (heaterStatus.setpoint == pendingAutoSetpointTarget) {
                    isAutoSetpointPending = false;
                    isCommandPending = false;
                    updateTaskStatus("Potwierdzenie: Ustawiono temperaturę " + String(pendingAutoSetpointTarget) + "°C", true);
                    needMqttUpdate = true;
                }
            }
        }
    }

    // --- LOGIKA: AUTOMATYCZNY POWRÓT STATUSU ZADANIA (DO "Gotowość") ---
    if (revertStatusPending && (millis() - statusMessageTime > 5000)) {
        revertStatusPending = false;
        bool isRfOnline = (heaterPaired && heaterStatus.lastUpdate > 0 && (millis() - heaterStatus.lastUpdate <= 300000));
        
        if (isRfOnline) {
            updateTaskStatus("Gotowość"); 
        } else {
            updateTaskStatus("Oczekiwanie na dane..."); 
        }
    }

    // --- LOGIKA: KOMUNIKACJA Z PIECEM ---
    if(millis() - lastHeaterUpdate > 3000 && heaterPaired) {
        lastHeaterUpdate = millis();
        
        // Komunikacja RF i pobranie surowych danych
        if(heaterVersion == "V1") updateHeaterStatus_V1();
        else updateHeaterStatus();
        
        // Wygładzanie temperatury otoczenia - Filtr SMA (Średnia z 60 sek. / 20 próbek)
        if (heaterStatus.lastUpdate > 0) {
            static const int TEMP_BUFFER_SIZE = 20;
            static int8_t tempBuf[TEMP_BUFFER_SIZE];
            static uint8_t tempBufIdx = 0;
            static bool tempBufInit = false;

            // Inicjalizacja bufora aktualną temperaturą, by uniknąć startu od zera
            if (!tempBufInit) {
                for (int i = 0; i < TEMP_BUFFER_SIZE; i++) tempBuf[i] = heaterStatus.rawAmbientTemp;
                tempBufInit = true;
            }

            tempBuf[tempBufIdx] = heaterStatus.rawAmbientTemp;
            tempBufIdx = (tempBufIdx + 1) % TEMP_BUFFER_SIZE;

            long sum = 0;
            for (int i = 0; i < TEMP_BUFFER_SIZE; i++) {
                sum += tempBuf[i];
            }
            // Zapis ostatecznej, gładkiej wartości dla UI
            heaterStatus.ambientTemp = round(sum / (float)TEMP_BUFFER_SIZE);
        }
    }

    // --- LOGIKA: WYKRYWANIE UTRATY ZASIĘGU (OFFLINE PO 5 MIN) ---
    if (heaterPaired && heaterStatus.lastUpdate > 0) {
        if (millis() - heaterStatus.lastUpdate > 300000) {
            heaterStatus.lastUpdate = 0; 
            needMqttUpdate = true;
        }
    }

    // --- LOGIKA: ODŚWIEŻANIE EKRANU OLED ---
    if(millis() - lastDisplayUpdate > 1000) {
        lastDisplayUpdate = millis();
        
        if(!heaterPaired) {
            displayLine1 = "DIESEL PILOT";
            displayLine2 = "Not paired";
            displayLine3 = "";
            displayLine4 = "";
        } else if(heaterStatus.lastUpdate == 0) {
            displayLine1 = "DIESEL PILOT";
            displayLine2 = "Waiting...";
            displayLine3 = "No data";
            displayLine4 = "";
        }
        updateDisplay();
    }
}
