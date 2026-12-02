#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <Update.h>
#include <esp_task_wdt.h>
#include <stdlib.h>
#include <ESPTelnet.h>
#include <stdarg.h>

ESPTelnet telnet;
bool telnetReady = false;

#define DEBUG_MODE true

// ==================== ГЛОБАЛЬНЫЕ КОНСТАНТЫ ВЫСОТ ====================
const int MIN_HEIGHT = 405;
const int MAX_HEIGHT = 510;
const int AXIS_TARGET_TOLERANCE = 10;   // Допуск для подъема/опускания оси (мм)
const int FINE_TUNE_TOLERANCE = 5;      // Допуск для точной подстройки (мм)
const int EQUALIZE_DIFF_TOLERANCE = 10; // Разница колес для выравнивания давления (мм)
const int AXIS_MOVE_TOLERANCE = 8;      // Порог для определения нужно ли поднимать/опускат
const int DEFAULT_TARGETS[4] = {405, 445, 470, 510};
const char* LAST_MODE_KEY = "last_mode";

// Для определения версии ESP32 ядра
#if __has_include("esp_arduino_version.h")
  #include <esp_arduino_version.h>
#else
  #define ESP_ARDUINO_VERSION_MAJOR 2
  #define ESP_ARDUINO_VERSION_MINOR 0
  #define ESP_ARDUINO_VERSION_PATCH 0
#endif

// ==================== ПИНЫ КНОПОК ====================
#define BTN_UP      5
#define BTN_DOWN    14

// ==================== ПИНЫ ДАТЧИКОВ ОБОРОТОВ ====================
#define ENGINE_RPM_PIN    2
#define VEHICLE_SPEED_PIN 15

// Глобальные переменные для ручного режима
struct ManualOperation {
    bool active = false;
    unsigned long startTime = 0;
    unsigned long duration = 0;
    String target = "";
    bool isRaise = false;  // true=подъем, false=опускание
} manualOp;


void logBothf(const char* fmt, ...) {
    char buf[256];
    va_list args;
    va_start(args, fmt);
    vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);

    Serial.print(buf);
    if (telnetReady && telnet.isConnected()) {   // ← добавить telnetReady
        telnet.print(buf);
    }
}

// ==================== НАСТРОЙКИ ЗАЩИТЫ ====================
const unsigned long VALVE_MIN_OPEN_TIME = 100;
const unsigned long VALVE_MAX_OPEN_TIME = 30000;
unsigned long lastValveCommand = 0;

const unsigned long STAGE_TIMEOUT = 15000;
unsigned long lastLevelingStartTime = 0;

struct ValveCommand {
  String target;
  unsigned long startTime;
  unsigned long duration;
  bool active;
} currentValveCommand = {"", 0, 0, false};

// ==================== УПРАВЛЕНИЕ ИМПУЛЬСАМИ КЛАПАНОВ ====================
struct ValvePulse {
    int valve1;
    int valve2;
    unsigned long startTime;
    unsigned long duration;
    bool active;
};
ValvePulse activePulses[4]; // Максимум 4 одновременных импульса

// ==================== НАСТРОЙКИ WiFi ====================
const char* ssid = "EAS-RangeRover-P38";
const char* password = "12345678";


#include "secrets.h"


WebServer server(80);
Preferences preferences;

// Обёртка, которая дублирует вывод в Serial и Telnet
void logBoth(const String &msg) {
    Serial.println(msg); 
    if (telnetReady && telnet.isConnected()) {   // ← добавить telnetReady
        telnet.println(msg);
    }
}

// ==================== ПИНЫ КЛАПАНОВ ====================
#define VALVE_FRONT_LEFT    22
#define VALVE_FRONT_RIGHT   18
#define VALVE_REAR_LEFT     21
#define VALVE_REAR_RIGHT    4
#define VALVE_INFLATE       19
#define VALVE_DEFLATE       23

int VALVE_PINS[6] = {22, 18, 21, 4, 19, 23};

// ==================== СВЕТОДИОДЫ ПОЛОЖЕНИЯ ====================
#define LED_ACCESS          13
#define LED_HIGHWAY         12
#define LED_NORMAL          27
#define LED_OFFROAD         26

// ==================== UART ДЛЯ КОМПРЕССОРА ====================
#define UART_RX_PIN 16
#define UART_TX_PIN 17
#define UART_COMPRESSOR Serial2
#define UART_BAUD_RATE 9600

// ==================== ДАТЧИКИ ВЫСОТЫ ====================
#define SENSOR_FL  32
#define SENSOR_FR  33
#define SENSOR_RL  34
#define SENSOR_RR  35

// ==================== КОМАНДЫ ПРОТОКОЛА ====================
#define CMD_START       0x01
#define CMD_STOP        0x02
#define CMD_REQ_STATUS  0x04
#define CMD_EMERGENCY   0x05
#define CMD_WIFI_ON     0x06
#define CMD_WIFI_OFF    0x07
#define CMD_OTA_STATUS  0x08
#define CMD_PAUSE_COMPRESSOR   0x09
#define CMD_RESUME_COMPRESSOR  0x0A

#define RSP_STATUS      0x82
#define RSP_EMERGENCY   0x85
#define RSP_LEAK        0x86
#define RSP_WIFI_STATUS 0x87
#define RSP_PAUSE_ACK          0x89
#define RSP_RESUME_ACK         0x8A

#define PKG_START       0xAA
#define PKG_END         0x55

// ==================== ЗАЩИТА ОТ DDOS ====================
unsigned long lastRequestTime = 0;
int requestCount = 0;
const int MAX_REQUESTS_PER_SECOND = 20;

bool checkRateLimit() {
  unsigned long now = millis();
  if (now - lastRequestTime > 1000) {
    requestCount = 0;
    lastRequestTime = now;
  }
  requestCount++;
  return requestCount <= MAX_REQUESTS_PER_SECOND;
}

// ==================== ПЕРЕМЕННЫЕ ДЛЯ ЧАСТОТЫ (ЗАГЛУШКИ) ====================
volatile unsigned long enginePulseCount = 0;
volatile unsigned long speedPulseCount = 0;
volatile unsigned long lastEnginePulseTime = 0;
volatile unsigned long lastSpeedPulseTime = 0;

unsigned long engineRPM = 1500;
float vehicleSpeed = 0;
bool engineRunning = true;
bool vehicleMoving = false;

const float PULSES_PER_REV_ENGINE = 2.0;
const float PULSES_PER_KMH = 2.0;

// ==================== ФУНКЦИИ-ЗАГЛУШКИ ДЛЯ ПРОВЕРОК ====================
bool isEngineOk() { return true; }
bool isSpeedOk() { return true; }
bool isCompressorAllowed() { return true; }
bool isLevelingAllowed() { return true; }

// ==================== ПЕРЕМЕННЫЕ ====================
int currentWheelValve = -1;
int currentActionValve = -1;
unsigned long valveTimer = 0;
unsigned long valveDuration = 0;

int sensorBufferFL[15] = {0};
int sensorBufferFR[15] = {0};
int sensorBufferRL[15] = {0};
int sensorBufferRR[15] = {0};

bool targetChanged = false;      // Флаг смены цели
int newTargetMode = 2;           // Новый запрошенный режим

bool eepromDataChanged = false;
// Время последнего теста для защиты в updateSimulation()
unsigned long lastTestTime = 0;

// Данные системы
struct SystemData {
  int height_fl = 470;
  int height_fr = 470;
  int height_rl = 470;
  int height_rr = 470;
  int sensor_raw_fl = 2000;
  int sensor_raw_fr = 2000;
  int sensor_raw_rl = 2000;
  int sensor_raw_rr = 2000;
  int height_mode = 2;
  bool compressor = false;
  float pressure = 12.0;
  bool compressor_running = false;
  bool compressor_error = false;
  String compressor_status = "DISCONNECTED";
  bool error_state = false;
  String error_message = "";
  String version = "2.5.3";
  unsigned long compressorRuntime = 0;
  unsigned long compressorStartTime = 0;
  
  bool compressor_leak = false;
  int compressor_overheat_count = 0;
  bool compressor_overheat_active = false;
  unsigned long compressor_overheat_time = 0;
  String compressor_leak_message = "";
  
  bool slave_wifi_enabled = false;
  bool slave_ota_mode = false;
  unsigned long slave_wifi_timeout = 300;
  unsigned long last_wifi_status_request = 0;
  
  bool valve_fl = false;
  bool valve_fr = false;
  bool valve_rl = false;
  bool valve_rr = false;
  bool valve_in = false;
  bool valve_out = false;
  
  int saved_fl[4] = {MIN_HEIGHT, 445, 470, MAX_HEIGHT};
  int saved_fr[4] = {MIN_HEIGHT, 445, 470, MAX_HEIGHT};
  int saved_rl[4] = {MIN_HEIGHT, 445, 470, MAX_HEIGHT};
  int saved_rr[4] = {MIN_HEIGHT, 445, 470, MAX_HEIGHT};
  
  int sensor_min[4] = {0, 0, 0, 0};
  int sensor_max[4] = {4095, 4095, 4095, 4095};
  int height_min[4] = {MIN_HEIGHT, MIN_HEIGHT, MIN_HEIGHT, MIN_HEIGHT};
  int height_max[4] = {MAX_HEIGHT, MAX_HEIGHT, MAX_HEIGHT, MAX_HEIGHT};
};

SystemData sys;
unsigned long lastSensorRead = 0;
const long sensorInterval = 50;
unsigned long lastPacketTime = 0;
const unsigned long CONNECTION_TIMEOUT = 10000;

bool isLeveling = false;
unsigned long levelingStartTime = 0;
int targetMode = 2;
const unsigned long LEVELING_TIMEOUT = 60000;

// ==================== ПИД-РЕГУЛЯТОР И СИМУЛЯТОР ====================
#define MODE_REAL 0
#define MODE_SIMULATE 1

int operatingMode = MODE_REAL;  // По умолчанию РЕАЛЬНЫЙ режим

struct PIDController {
    float Kp, Ki, Kd;
    float integral;
    float prevError;
    unsigned long lastTime;
    float outputMin, outputMax;
    
    void init(float p, float i, float d, float minOut, float maxOut) {
        Kp = p; Ki = i; Kd = d;
        integral = 0;
        prevError = 0;
        lastTime = millis();
        outputMin = minOut;
        outputMax = maxOut;
    }
    
    float compute(float setpoint, float input) {
        unsigned long now = millis();
        float dt = (now - lastTime) / 1000.0;
        if (dt <= 0) return 0;
        
        float error = setpoint - input;
        float P = Kp * error;
        integral += error * dt;
        float I = Ki * integral;
        float derivative = (error - prevError) / dt;
        float D = Kd * derivative;
        float output = P + I + D;
        
        if (output > outputMax) output = outputMax;
        if (output < outputMin) output = outputMin;
        
        if (output == outputMax || output == outputMin) {
            integral -= error * dt;
        }
        
        prevError = error;
        lastTime = now;
        return output;
    }
    
    void reset() {
        integral = 0;
        prevError = 0;
        lastTime = millis();
    }
};

PIDController pidFL, pidFR, pidRL, pidRR;

struct PneumaticModel {
    float heightFL = 470.0;
    float heightFR = 470.0;
    float heightRL = 470.0;
    float heightRR = 470.0;
    float timeConstant = 500.0;
    unsigned long lastUpdate = 0;
    
    void reset() {
        heightFL = 470.0;
        heightFR = 470.0;
        heightRL = 470.0;
        heightRR = 470.0;
        lastUpdate = millis();
    }
} sim;

struct PIDSettings {
    float Kp, Ki, Kd, timeConstant;
} pidSettings = {2.0, 0.1, 0.5, 500.0};

// ==================== АЛГОРИТМ ВЫРАВНИВАНИЯ ====================

enum AxisAction { ACTION_NONE, ACTION_RAISE, ACTION_LOWER };

struct LevelingState {
    int stage;
    unsigned long stageStartTime;
    int targetMode;
    bool frontEqualized;
    bool rearEqualized;
    bool frontRaised;
    bool rearRaised;
    
    // НОВЫЕ ПЕРЕМЕННЫЕ ДЛЯ ВЫРАВНИВАНИЯ ДАВЛЕНИЯ
    unsigned long equalizeStartTime;
    bool equalizing;
    
    LevelingState() { reset(); }
    
    void reset() {
        stage = 0;
        stageStartTime = 0;
        targetMode = 2;
        frontEqualized = false;
        rearEqualized = false;
        frontRaised = false;
        rearRaised = false;
        equalizeStartTime = 0;
        equalizing = false;
    }
};

LevelingState levelingState;

enum LevelingStage {
    STAGE_IDLE = 0,
    STAGE_EQUALIZE_REAR,
    STAGE_EQUALIZE_FRONT,
    STAGE_RAISE_LOWER_REAR,
    STAGE_RAISE_LOWER_FRONT,
    STAGE_FINE_TUNE
};

// ==================== ЛОГИРОВАНИЕ ====================
const int MAX_ERROR_LOG = 20;
String errorLog[MAX_ERROR_LOG];
int errorLogIndex = 0;

void logError(String error) {
  String timestamp = "[" + String(millis()/1000) + "s] ";
  errorLog[errorLogIndex] = timestamp + error;
  errorLogIndex = (errorLogIndex + 1) % MAX_ERROR_LOG;
  logBoth("❌ " + error);
}

// ==================== ПРОТОТИПЫ ФУНКЦИЙ ====================
// ==================== ПРОТОТИПЫ ФУНКЦИЙ ====================
void sendCompressorPause();
void closeAllValvesHard();
void sendCompressorResume();
void handleCmd();
void closeAllValvesForced();
void enableCORS();
void updatePositionLEDs();
int readFilteredSensor(int pin, int* buffer);
void updateSensors();
void loadEEPROMData();
void saveEEPROMDataIfNeeded();
void saveLastMode(int mode);
int loadLastMode();
void ventAllValves();
void testValve(String valve);
void autoCompressorControl();
void debugCompressorStatus();
void debugValveStatus();
void updateValveStates();
void handleSetMode();
void handleSaveTargets();
void handleAutoLevel();
void handleStopLeveling();
void startAutoLevel(int mode);
void stopAutoLevel();
int extractJsonValue(String json, String key);
void handleWifiCommand();
void updateSimulation();
void handlePIDUpdate();
void handleSetOperationMode();
void handleSimStart();
void handleGetPIDStatus();
void advancedLeveling();
void calibrateAllSensors(int rawValue, int heightValue);
bool isDigit(char c);

// ==================== ВСПОМОГАТЕЛЬНЫЕ ФУНКЦИИ ====================
void manualValveControl(String valve, bool state) {
    // При ручном управлении отключаем автовыравнивание
    if (isLeveling) {
        stopAutoLevel();
        logBoth("⚠️ Автовыравнивание остановлено для ручного режима");
    }
    
    // ========== НОВАЯ ЛОГИКА: ПАУЗА КОМПРЕССОРА ПРИ СПУСКЕ ==========
    static bool compressorPausedForManual = false;
    
    // Если открываем клапан DEFLATE (спуск)
    if (valve == "DEFLATE" && state == true) {
        if (sys.compressor_running) {
            sendCompressorPause();
            compressorPausedForManual = true;
            logBoth("⏸️ Компрессор поставлен на паузу для спуска подвески");
            delay(100); // Даем время на выполнение команды
        }
    }
    
    // Если закрываем DEFLATE (спуск завершен)
    if (valve == "DEFLATE" && state == false && compressorPausedForManual) {
        if (!sys.compressor_running && sys.compressor_status != "ERROR" && 
            sys.compressor_status != "LEAK" && sys.compressor_status != "OVERHEAT") {
            sendCompressorResume();
            compressorPausedForManual = false;
            logBoth("▶️ Компрессор возобновляет работу после спуска");
        }
    }
    // ================================================================
    
    int pin = -1;
    if (valve == "FL") pin = VALVE_FRONT_LEFT;
    else if (valve == "FR") pin = VALVE_FRONT_RIGHT;
    else if (valve == "RL") pin = VALVE_REAR_LEFT;
    else if (valve == "RR") pin = VALVE_REAR_RIGHT;
    else if (valve == "INFLATE") pin = VALVE_INFLATE;
    else if (valve == "DEFLATE") pin = VALVE_DEFLATE;
    
    if (pin != -1) {
        digitalWrite(pin, state ? HIGH : LOW);
        logBothf("🔧 Ручное управление: %s = %s\n", valve.c_str(), state ? "ОТКРЫТ" : "ЗАКРЫТ");
        delay(10);
    }
    
    // Обновляем флаги
    sys.valve_fl = digitalRead(VALVE_FRONT_LEFT);
    sys.valve_fr = digitalRead(VALVE_FRONT_RIGHT);
    sys.valve_rl = digitalRead(VALVE_REAR_LEFT);
    sys.valve_rr = digitalRead(VALVE_REAR_RIGHT);
    sys.valve_in = digitalRead(VALVE_INFLATE);
    sys.valve_out = digitalRead(VALVE_DEFLATE);
}

void handleManual() {
    if (!checkRateLimit()) {
        server.send(429, "text/plain", "Too Many Requests");
        return;
    }
    enableCORS();
    
    if (server.hasArg("cmd")) {
        String cmd = server.arg("cmd");
        
        // ========== АВАРИЙНАЯ ОСТАНОВКА ==========
        if (cmd == "STOP") {
            closeAllValvesHard();
            manualOp.active = false;
            server.send(200, "text/plain", "STOP");
            logBothf("[%lu ms] 🔧 Ручной режим: аварийная остановка\n", millis());
            return;
        }
        
        // ========== ВЫРАВНИВАНИЕ ПЕРЕДНЕЙ ОСИ ==========
        if (cmd == "EQUALIZE_FRONT") {
            int duration = server.hasArg("duration") ? server.arg("duration").toInt() : 3;
            duration = constrain(duration, 1, 5);
            
            // Останавливаем текущую операцию
            if (manualOp.active) {
                closeAllValvesHard();
            }
            
            logBothf("[%lu ms] 🔧 Ручной режим: выравнивание ПЕРЕДНЕЙ оси на %d сек\n", millis(), duration);
            
            // Открываем клапаны передней оси (только колёсные, без IN/OUT)
            digitalWrite(VALVE_FRONT_LEFT, HIGH);
            digitalWrite(VALVE_FRONT_RIGHT, HIGH);
            sys.valve_fl = true;
            sys.valve_fr = true;
            
            manualOp.active = true;
            manualOp.startTime = millis();
            manualOp.duration = duration * 1000;
            manualOp.target = "EQUALIZE_FRONT";
            manualOp.isRaise = false;
            
            server.send(200, "text/plain", "EQUALIZE_FRONT started");
            return;
        }
        
        // ========== ВЫРАВНИВАНИЕ ЗАДНЕЙ ОСИ ==========
        if (cmd == "EQUALIZE_REAR") {
            int duration = server.hasArg("duration") ? server.arg("duration").toInt() : 3;
            duration = constrain(duration, 1, 5);
            
            if (manualOp.active) {
                closeAllValvesHard();
            }
            
            logBothf("[%lu ms] 🔧 Ручной режим: выравнивание ЗАДНЕЙ оси на %d сек\n", millis(), duration);
            
            digitalWrite(VALVE_REAR_LEFT, HIGH);
            digitalWrite(VALVE_REAR_RIGHT, HIGH);
            sys.valve_rl = true;
            sys.valve_rr = true;
            
            manualOp.active = true;
            manualOp.startTime = millis();
            manualOp.duration = duration * 1000;
            manualOp.target = "EQUALIZE_REAR";
            manualOp.isRaise = false;
            
            server.send(200, "text/plain", "EQUALIZE_REAR started");
            return;
        }
        
// ========== ОСТАЛЬНЫЕ КОМАНДЫ (RAISE/LOWER) ==========
if (cmd == "RAISE" || cmd == "LOWER") {
    if (server.hasArg("target") && server.hasArg("duration")) {
        String target = server.arg("target");
        String action = cmd;
        int duration = server.arg("duration").toInt();
        duration = constrain(duration, 1, 5);
        
        if (manualOp.active) {
            closeAllValvesHard();
        }
        
        // ========== НОВАЯ ЛОГИКА: ПАУЗА ПРИ СПУСКЕ ==========
        bool isLower = (action == "LOWER");
        
        if (isLower && sys.compressor_running) {
            sendCompressorPause();
            logBoth("⏸️ Компрессор поставлен на паузу для ручного спуска");
            delay(100);
        }
        // =================================================
        
        manualOp.active = true;
        manualOp.startTime = millis();
        manualOp.duration = duration * 1000;
        manualOp.target = target;
        manualOp.isRaise = (action == "RAISE");
        
        if (manualOp.isRaise) {
            digitalWrite(VALVE_INFLATE, HIGH);
            manualValveControl("INFLATE", true);
        } else {
            digitalWrite(VALVE_DEFLATE, HIGH);
            manualValveControl("DEFLATE", true);
        }
        
        if (target == "FRONT" || target == "FL") manualValveControl("FL", true);
        if (target == "FRONT" || target == "FR") manualValveControl("FR", true);
        if (target == "REAR" || target == "RL") manualValveControl("RL", true);
        if (target == "REAR" || target == "RR") manualValveControl("RR", true);
        
        logBothf("[%lu ms] 🔧 Ручной режим: %s %s на %d сек\n", millis(),
                      manualOp.isRaise ? "ПОДЪЕМ" : "ОПУСКАНИЕ", target.c_str(), duration);
        
        server.send(200, "text/plain", "OK");
        return;
    }
}
    }
}

bool isDigit(char c) {
    return (c >= '0' && c <= '9');
}

void sendCompressorPause() {
    uint8_t packet[4] = {PKG_START, CMD_PAUSE_COMPRESSOR, 0x00, PKG_END};
    UART_COMPRESSOR.write(packet, 4);
    UART_COMPRESSOR.flush();
    logBoth("📤 PAUSE компрессора");
}

void sendCompressorResume() {
    uint8_t packet[4] = {PKG_START, CMD_RESUME_COMPRESSOR, 0x00, PKG_END};
    UART_COMPRESSOR.write(packet, 4);
    UART_COMPRESSOR.flush();
    logBoth("📤 RESUME компрессора");
}

void startValvePulse(int valve1, int valve2, unsigned long duration) {
    
        // Если все высоты уже в допуске - не открываем клапаны
    if (abs(sys.height_fl - sys.saved_fl[targetMode]) <= FINE_TUNE_TOLERANCE &&
        abs(sys.height_fr - sys.saved_fr[targetMode]) <= FINE_TUNE_TOLERANCE &&
        abs(sys.height_rl - sys.saved_rl[targetMode]) <= FINE_TUNE_TOLERANCE &&
        abs(sys.height_rr - sys.saved_rr[targetMode]) <= FINE_TUNE_TOLERANCE) {
        return;  // Не открываем клапаны
    }
    // Защита от дурака
    if (duration < 50 || duration > 2000) {
        logBothf("⚠️ Некорректная длительность импульса: %lu, ограничиваем\n", duration);
        duration = constrain(duration, 50, 2000);
    }
    
    // Ищем свободный слот
    for (int i = 0; i < 4; i++) {
        if (!activePulses[i].active) {
            activePulses[i].valve1 = valve1;
            activePulses[i].valve2 = valve2;
            activePulses[i].duration = duration;
            activePulses[i].startTime = millis();
            activePulses[i].active = true;
            
            // Открываем клапаны
            digitalWrite(valve1, HIGH);
            digitalWrite(valve2, HIGH);
            
            // Обновляем флаги
            if (valve1 == VALVE_FRONT_LEFT || valve2 == VALVE_FRONT_LEFT) sys.valve_fl = true;
            if (valve1 == VALVE_FRONT_RIGHT || valve2 == VALVE_FRONT_RIGHT) sys.valve_fr = true;
            if (valve1 == VALVE_REAR_LEFT || valve2 == VALVE_REAR_LEFT) sys.valve_rl = true;
            if (valve1 == VALVE_REAR_RIGHT || valve2 == VALVE_REAR_RIGHT) sys.valve_rr = true;
            if (valve1 == VALVE_INFLATE || valve2 == VALVE_INFLATE) sys.valve_in = true;
            if (valve1 == VALVE_DEFLATE || valve2 == VALVE_DEFLATE) sys.valve_out = true;
            
            return;
        }
    }
    Serial.printf("PULSE: valve1=%d, valve2=%d, duration=%lu\n", valve1, valve2, duration);
}

void updateValvePulses() {
    for (int i = 0; i < 4; i++) {
        if (activePulses[i].active) {
            if (millis() - activePulses[i].startTime >= activePulses[i].duration) {
                // Закрываем клапаны
                digitalWrite(activePulses[i].valve1, LOW);
                digitalWrite(activePulses[i].valve2, LOW);
                
                // Сбрасываем флаги
                if (activePulses[i].valve1 == VALVE_FRONT_LEFT || activePulses[i].valve2 == VALVE_FRONT_LEFT) sys.valve_fl = false;
                if (activePulses[i].valve1 == VALVE_FRONT_RIGHT || activePulses[i].valve2 == VALVE_FRONT_RIGHT) sys.valve_fr = false;
                if (activePulses[i].valve1 == VALVE_REAR_LEFT || activePulses[i].valve2 == VALVE_REAR_LEFT) sys.valve_rl = false;
                if (activePulses[i].valve1 == VALVE_REAR_RIGHT || activePulses[i].valve2 == VALVE_REAR_RIGHT) sys.valve_rr = false;
                if (activePulses[i].valve1 == VALVE_INFLATE || activePulses[i].valve2 == VALVE_INFLATE) sys.valve_in = false;
                if (activePulses[i].valve1 == VALVE_DEFLATE || activePulses[i].valve2 == VALVE_DEFLATE) sys.valve_out = false;
                
                activePulses[i].active = false;
            }
        }
    }
}

// ==================== УПРОЩЕННАЯ КАЛИБРОВКА ====================
void calibrateAllSensors(int rawValue, int heightValue) {
    // Проверка валидности
    if (heightValue != MIN_HEIGHT && heightValue != MAX_HEIGHT) {
        logBoth("❌ Неверная высота для калибровки!");
        return;
    }
    
    for (int i = 0; i < 4; i++) {
        int currentRaw;
        if (rawValue == -1) {
            switch(i) {
                case 0: currentRaw = sys.sensor_raw_fl; break;
                case 1: currentRaw = sys.sensor_raw_fr; break;
                case 2: currentRaw = sys.sensor_raw_rl; break;
                case 3: currentRaw = sys.sensor_raw_rr; break;
                default: currentRaw = 2000; break;
            }
        } else {
            currentRaw = rawValue;
        }
        
        if (heightValue == MIN_HEIGHT) {
            sys.sensor_min[i] = currentRaw;
            sys.height_min[i] = heightValue;
        } else if (heightValue == MAX_HEIGHT) {
            sys.sensor_max[i] = currentRaw;
            sys.height_max[i] = heightValue;
        }
        
        preferences.begin("eas-eeprom", false);
        preferences.putInt(("sensor_min_" + String(i)).c_str(), sys.sensor_min[i]);
        preferences.putInt(("sensor_max_" + String(i)).c_str(), sys.sensor_max[i]);
        preferences.putInt(("height_min_" + String(i)).c_str(), sys.height_min[i]);
        preferences.putInt(("height_max_" + String(i)).c_str(), sys.height_max[i]);
        preferences.end();
    }
    
    logBothf("🎯 Калибровка: %s положение (высота=%d мм)\n", 
                  heightValue == MIN_HEIGHT ? "MIN" : "MAX", heightValue);
}

// ==================== WATCHDOG ====================
void initWatchdog() {
    // Проверяем, не инициализирован ли уже watchdog
    static bool watchdogInitialized = false;
    if (watchdogInitialized) return;
    
  #if ESP_ARDUINO_VERSION_MAJOR >= 3
    esp_task_wdt_config_t wdt_config = {
      .timeout_ms = 10000,
      .idle_core_mask = 0,
      .trigger_panic = true
    };
    esp_err_t err = esp_task_wdt_init(&wdt_config);
    if (err == ESP_OK || err == ESP_ERR_INVALID_STATE) {
      logBoth("🔧 Watchdog initialized (new API) - 10 seconds");
      watchdogInitialized = true;
    } else {
      logBothf("❌ Watchdog init failed: %d\n", err);
    }
  #else
    // Для старых версий ядра watchdog уже может быть инициализирован
    esp_err_t err = esp_task_wdt_init(10, true);
    if (err == ESP_OK || err == ESP_ERR_INVALID_STATE) {
      logBoth("🔧 Watchdog initialized (old API) - 10 seconds");
      watchdogInitialized = true;
    } else {
      logBothf("❌ Watchdog init failed: %d\n", err);
    }
  #endif
  
  if (watchdogInitialized) {
    esp_task_wdt_add(NULL);
  }
}

// ==================== UART КОММУНИКАЦИЯ ====================
class UARTCommunicator {
private:
    unsigned long lastStatusRequest = 0;
    const unsigned long STATUS_REQUEST_INTERVAL = 2000;

    void sendCommand(uint8_t command, uint8_t data = 0) {
        uint8_t packet[4] = {PKG_START, command, data, PKG_END};
        UART_COMPRESSOR.write(packet, 4);
        UART_COMPRESSOR.flush();
    }

    void processStatusResponse(uint8_t* packet, int length) {
        uint8_t statusData = packet[2];
        uint16_t runtime = 0;
        
        if (length >= 5 && packet[4] != PKG_END) {
            runtime = (packet[3] << 8) | packet[4];
        } else {
            runtime = packet[3];
        }
        
        bool isRunning = (statusData & 0x01);
        bool hasSensorError = (statusData & 0x02);
        bool isOverheat = (statusData & 0x04);
        bool lowPressure = (statusData & 0x08);
        bool hasLeak = (statusData & 0x10);
        
        sys.compressor_running = isRunning;
        sys.compressor_error = hasSensorError;
        sys.compressor_leak = hasLeak;
        
        if (hasLeak) {
            sys.compressor_status = "LEAK";
            sys.compressor = false;
            sys.compressor_leak_message = "Обнаружена утечка! Время работы: " + String(runtime) + " сек";
            logError("LEAK in system: runtime=" + String(runtime) + "s");
        }
        else if (hasSensorError) {
            sys.compressor_status = "ERROR";
            sys.compressor = false;
        } else if (isOverheat) {
            sys.compressor_status = "OVERHEAT";
            sys.compressor = false;
            if (!sys.compressor_overheat_active) {
                sys.compressor_overheat_count++;
                sys.compressor_overheat_active = true;
                sys.compressor_overheat_time = millis();
                logError("Compressor overheat #" + String(sys.compressor_overheat_count));
            }
        } else if (isRunning) {
            sys.compressor_status = "RUNNING";
            sys.compressor = true;
            if (sys.compressorStartTime == 0) {
                sys.compressorStartTime = millis();
            }
            sys.compressorRuntime = runtime;
        } else {
            sys.compressor_status = "READY";
            sys.compressor = false;
            sys.compressorStartTime = 0;
            
            // Автоматическое восстановление после перегрева
            if (sys.compressor_overheat_active) {
                float temp = temperatureRead();
                if (temp < 60.0) {
                    sys.compressor_overheat_active = false;
                    logBoth("✅ Компрессор остыл, готов к работе");
                }
            }
        }
        
        if (!hasLeak) {
            sys.compressor_leak = false;
            sys.compressor_leak_message = "";
        }
        
        if (lowPressure) {
            sys.pressure = 8.0f;
        } else if (isRunning) {
            sys.pressure = 14.5f;
        } else {
            sys.pressure = 12.0f;
        }
    }

    void processLeakResponse(uint8_t* packet, int length) {
        uint16_t runtime = 0;
        uint8_t leakFlag = 0;
        
        if (length >= 5) {
            runtime = (packet[2] << 8) | packet[3];
            leakFlag = packet[4];
        } else {
            runtime = packet[2];
            leakFlag = packet[3];
        }
        
        sys.compressor_leak = true;
        sys.compressor_leak_message = "Утечка! Компрессор работал " + String(runtime) + " сек";
        logBoth("🚨🚨🚨 ОБНАРУЖЕНА УТЕЧКА!");
        logBothf("   Время работы компрессора: %d секунд\n", runtime);
        sys.compressor = false;
        sys.compressor_running = false;
        sys.compressor_status = "LEAK";
        logError("LEAK DETECTED: compressor ran " + String(runtime) + "s");
    }

    void processWifiStatusResponse(uint8_t* packet, int length) {
        uint8_t status = packet[2];
        uint16_t timeout = (packet[3] << 8) | packet[4];
        sys.slave_wifi_enabled = (status & 0x01) != 0;
        sys.slave_ota_mode = (status & 0x02) != 0;
        sys.slave_wifi_timeout = timeout;
        logBothf("📡 WiFi статус Slave: enabled=%d, OTA mode=%d, timeout=%d сек\n",
                     sys.slave_wifi_enabled, sys.slave_ota_mode, timeout);
    }

public:
    void begin() {
        UART_COMPRESSOR.begin(UART_BAUD_RATE, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);
        UART_COMPRESSOR.setTimeout(10);
        logBoth("🔧 UART Compressor initialized");
        lastPacketTime = millis();
    }
    
    void startCompressor(uint8_t duration = 0) {
        sendCommand(CMD_START, duration);
        logBothf("🔧 Starting compressor\n");
    }
    
    void stopCompressor() {
        sendCommand(CMD_STOP);
        logBoth("🔧 Stopping compressor");
    }
    
    void emergencyStop() {
        sendCommand(CMD_EMERGENCY);
        logBoth("🔧 Emergency stop");
    }
    
    void requestStatus() {
        sendCommand(CMD_REQ_STATUS);
    }
    
    void wifiOn() {
        sendCommand(CMD_WIFI_ON);
        logBoth("📡 Отправлена команда: Включить WiFi на Slave");
    }
    
    void wifiOff() {
        sendCommand(CMD_WIFI_OFF);
        logBoth("📡 Отправлена команда: Выключить WiFi на Slave");
    }
    
    void requestWifiStatus() {
        sendCommand(CMD_OTA_STATUS);
        sys.last_wifi_status_request = millis();
        logBoth("📡 Запрос статуса WiFi");
    }

    void handleResponses() {
        while (UART_COMPRESSOR.available() >= 4) {
            if (UART_COMPRESSOR.peek() == PKG_START) {
                uint8_t packet[6];
                int bytesRead = UART_COMPRESSOR.readBytes(packet, 6);
                if (bytesRead >= 4 && packet[bytesRead-1] == PKG_END) {
                    processCompressorResponse(packet, bytesRead);
                } else {
                    UART_COMPRESSOR.read();
                }
            } else {
                UART_COMPRESSOR.read();
            }
        }
    }

    void processCompressorResponse(uint8_t* packet, int length) {
        // Проверка валидности пакета
        if (length < 4 || packet[0] != PKG_START || packet[length-1] != PKG_END) {
            logBoth("❌ Неверный пакет от компрессора");
            return;
        }
        
        lastPacketTime = millis();
        uint8_t command = packet[1];
        switch (command) {
            case RSP_STATUS: processStatusResponse(packet, length); break;
            case RSP_EMERGENCY: logBoth("📥 Emergency ACK received"); break;
            case RSP_LEAK: processLeakResponse(packet, length); break;
            case RSP_WIFI_STATUS: processWifiStatusResponse(packet, length); break;
            case RSP_PAUSE_ACK: logBoth("📥 PAUSE ACK received"); break;
            case RSP_RESUME_ACK: logBoth("📥 RESUME ACK received"); break;
            default: logBothf("❓ Unknown response: 0x%02X\n", command); break;
        }
    }

    void updateCompressorStatus() {
        if (millis() - lastStatusRequest > STATUS_REQUEST_INTERVAL) {
            requestStatus();
            lastStatusRequest = millis();
        }
        if (sys.slave_wifi_enabled && millis() - sys.last_wifi_status_request > 30000) {
            requestWifiStatus();
        }
    }

    void checkConnectionTimeout() {
        if (sys.compressor_status != "DISCONNECTED" && 
            millis() - lastPacketTime > CONNECTION_TIMEOUT) {
            sys.compressor_status = "DISCONNECTED";
            sys.compressor = false;
            sys.compressor_running = false;
            sys.compressor_error = false;
            sys.compressor_leak = false;
            sys.compressorRuntime = 0;
            sys.compressorStartTime = 0;
            sys.slave_wifi_enabled = false;
            logBoth("🔴 COMPRESSOR DISCONNECTED");
        }
    }

    bool isConnected() {
        return (millis() - lastPacketTime) < CONNECTION_TIMEOUT;
    }
    
    unsigned long getLastPacketTime() {
        return lastPacketTime;
    }
};

UARTCommunicator uartComm;

// ==================== СОХРАНЕНИЕ ПОСЛЕДНЕГО РЕЖИМА ====================
void saveLastMode(int mode) {
    preferences.begin("eas-eeprom", false);
    preferences.putInt(LAST_MODE_KEY, mode);
    preferences.end();
    logBothf("💾 Режим %d сохранен в EEPROM\n", mode);
}

int loadLastMode() {
    preferences.begin("eas-eeprom", false);
    int mode = preferences.getInt(LAST_MODE_KEY, 2); // По умолчанию НОРМА (2)
    preferences.end();
    logBothf("📁 Загружен последний режим: %d\n", mode);
    return mode;
}

void equalizeAxis(int leftValve, int rightValve, bool inflate) {
    logBothf("[%lu ms] 🔓 equalizeAxis() ВЫЗВАНА!\n", millis());
    
    digitalWrite(VALVE_INFLATE, LOW);
    digitalWrite(VALVE_DEFLATE, LOW);
    sys.valve_in = false;
    sys.valve_out = false;
    
    delay(10);
    
    digitalWrite(leftValve, HIGH);
    digitalWrite(rightValve, HIGH);
    
    if (leftValve == VALVE_FRONT_LEFT || rightValve == VALVE_FRONT_LEFT)
        sys.valve_fl = true;
    if (leftValve == VALVE_FRONT_RIGHT || rightValve == VALVE_FRONT_RIGHT)
        sys.valve_fr = true;
    if (leftValve == VALVE_REAR_LEFT || rightValve == VALVE_REAR_LEFT)
        sys.valve_rl = true;
    if (leftValve == VALVE_REAR_RIGHT || rightValve == VALVE_REAR_RIGHT)
        sys.valve_rr = true;
    
    logBothf("[%lu ms] 🔓 equalizeAxis: ПОСЛЕ открытия FL=%d, FR=%d, RL=%d, RR=%d\n",
                  millis(), sys.valve_fl, sys.valve_fr, sys.valve_rl, sys.valve_rr);
}

// Подъем или опускание оси
void moveAxis(int leftValve, int rightValve, int leftHeight, int rightHeight, int targetHeight, bool isFront) {
    logBothf("[%lu ms] 🚀 moveAxis: (ось=%s, цель=%d)\n",
                  millis(), isFront ? "передняя" : "задняя", targetHeight);

    static unsigned long moveStartTime   = 0;
    static int  lastTarget               = -1;
    static bool lastDirection            = false;
    static unsigned long lastCallTime    = 0;
    static unsigned long lastLevelingId  = 0;
    static bool valvesSetForThisOp       = false;
    static bool currentOpIsRaise         = false;
    static bool currentOpIsFront         = false;

    static unsigned long operationStartTime = 0;
    static int  startLeftHeight  = 0;
    static int  startRightHeight = 0;
    static bool heightCheckDone  = false;

    if (lastLevelingId != lastLevelingStartTime) {
        moveStartTime = 0; lastTarget = -1; lastDirection = false;
        lastCallTime = 0; lastLevelingId = lastLevelingStartTime;
        valvesSetForThisOp = false;
        logBothf("[%lu ms] moveAxis: НОВОЕ ВЫРАВНИВАНИЕ, сброс\n", millis());
    }

    if (lastCallTime > 0 && (millis() - lastCallTime) > 10000) {
        moveStartTime = 0; lastTarget = -1; lastDirection = false;
        valvesSetForThisOp = false;
    }
    lastCallTime = millis();

    if (targetHeight < MIN_HEIGHT || targetHeight > MAX_HEIGHT) {
        logBothf("❌ moveAxis: Некорректная цель %d мм!\n", targetHeight);
        stopAutoLevel();
        return;
    }

    int  leftDiff  = targetHeight - leftHeight;
    int  rightDiff = targetHeight - rightHeight;
    bool needRaise = (leftDiff > AXIS_MOVE_TOLERANCE || rightDiff > AXIS_MOVE_TOLERANCE);

    bool newOperation = (lastTarget != targetHeight) ||
                        (lastDirection != needRaise) ||
                        (currentOpIsFront != isFront);

    if (newOperation) {
        moveStartTime = millis();
        lastTarget    = targetHeight;
        lastDirection = needRaise;
        currentOpIsRaise = needRaise;
        currentOpIsFront = isFront;

        operationStartTime = millis();
        startLeftHeight    = leftHeight;
        startRightHeight   = rightHeight;
        heightCheckDone    = false;
        valvesSetForThisOp = false;

        logBothf("[%lu ms] 🔄 moveAxis: Новая операция (цель=%d, подъем=%d, ось=%s)\n",
                      millis(), targetHeight, needRaise, isFront ? "перед" : "зад");
    }

    if (moveStartTime > 0 && (millis() - moveStartTime) > 15000) {
        logBothf("❌ ТАЙМАУТ ДВИЖЕНИЯ ОСИ! (%lu ms)\n", millis() - moveStartTime);
        closeAllValvesHard();
        valvesSetForThisOp = false;
        stopAutoLevel();
        return;
    }

    if (!heightCheckDone && (millis() - operationStartTime) > 10000) {
        int currentLeft  = isFront ? sys.height_fl : sys.height_rl;
        int currentRight = isFront ? sys.height_fr : sys.height_rr;
        int leftDelta  = abs(currentLeft  - startLeftHeight);
        int rightDelta = abs(currentRight - startRightHeight);

        if (leftDelta < 3 && rightDelta < 3) {
            logBothf("🚨 АВАРИЯ! Высота не меняется! L:%d→%d (%d), R:%d→%d (%d)\n",
                          startLeftHeight, currentLeft, leftDelta,
                          startRightHeight, currentRight, rightDelta);
            closeAllValvesHard();
            valvesSetForThisOp = false;
            stopAutoLevel();
            sys.error_state   = true;
            sys.error_message = "SENSOR STUCK - NO HEIGHT CHANGE";
            logError("SENSOR STUCK: no height change for 10 seconds");
            return;
        }
        logBothf("[%lu ms] ✅ Контроль высоты OK (L=%d мм, R=%d мм)\n",
                      millis(), leftDelta, rightDelta);
        heightCheckDone = true;
    }

    // ============ КЛЮЧЕВОЕ: клапаны переключаются ТОЛЬКО ОДИН РАЗ ============
    if (!valvesSetForThisOp) {
        for (int i = 0; i < 6; i++) digitalWrite(VALVE_PINS[i], LOW);
        sys.valve_fl = sys.valve_fr = sys.valve_rl = sys.valve_rr = false;
        sys.valve_in = sys.valve_out = false;
        delay(50);

        if (needRaise) {
            digitalWrite(VALVE_INFLATE, HIGH);
            sys.valve_in = true;
            sendCompressorResume();
            logBothf("[%lu ms] ⬆️ ПОДЪЕМ %s оси (цель=%d, L=%d, R=%d)\n",
                          millis(), isFront ? "передней" : "задней",
                          targetHeight, leftHeight, rightHeight);
        } else {
            digitalWrite(VALVE_DEFLATE, HIGH);
            sys.valve_out = true;
            sendCompressorPause();
            logBothf("[%lu ms] ⬇️ ОПУСКАНИЕ %s оси (цель=%d, L=%d, R=%d)\n",
                          millis(), isFront ? "передней" : "задней",
                          targetHeight, leftHeight, rightHeight);
        }

        digitalWrite(leftValve,  HIGH);
        digitalWrite(rightValve, HIGH);
        if (isFront) { sys.valve_fl = true; sys.valve_fr = true; }
        else         { sys.valve_rl = true; sys.valve_rr = true; }

        valvesSetForThisOp = true;
    }
}

bool axisAtTarget(int leftHeight, int rightHeight, int targetHeight, int tolerance = 5) {
    return (abs(leftHeight - targetHeight) <= tolerance && 
            abs(rightHeight - targetHeight) <= tolerance);
}

// ==================== ОСНОВНАЯ ФУНКЦИЯ ВЫРАВНИВАНИЯ ====================
void advancedLeveling() {
    static unsigned long lastDebug = 0;

    if (levelingState.stage != STAGE_IDLE && levelingState.stageStartTime == 0) {
        levelingState.stageStartTime = millis();
        logBothf("[%lu ms] ⚠️ stageStartTime был 0, установлен в %lu\n", millis(), levelingState.stageStartTime);
    }


    if (millis() - lastDebug > 500) {
        lastDebug = millis();
        logBothf("📊 advancedLeveling: sys.FL=%d, FR=%d, RL=%d, RR=%d, stage=%d\n",
                      sys.height_fl, sys.height_fr, sys.height_rl, sys.height_rr,
                      levelingState.stage);
    }

    if (!isLeveling) return;
    
    // ========== ОБРАБОТКА СМЕНЫ ЦЕЛИ ==========
    if (targetChanged) {
        targetMode = newTargetMode;
        targetChanged = false;
        
        pidFL.reset();
        pidFR.reset();
        pidRL.reset();
        pidRR.reset();
        
        logBothf("🔄 Продолжаем выравнивание с новой целью: режим %d\n", targetMode);
    }

    // ========== КОНТРОЛЬ ИЗМЕНЕНИЯ ВЫСОТ (ЗАЩИТА ОТ ЗАВИСАНИЯ) ==========
    static unsigned long lastHeightChangeTime = 0;
    static int lastHeights[4] = {0, 0, 0, 0};
    static bool firstRun = true;
    
    if (firstRun) {
        lastHeights[0] = sys.height_fl;
        lastHeights[1] = sys.height_fr;
        lastHeights[2] = sys.height_rl;
        lastHeights[3] = sys.height_rr;
        lastHeightChangeTime = millis();
        firstRun = false;
    }
    
    // Проверка каждые 3 секунды (только если есть активные клапаны)
    if (isLeveling && (sys.valve_fl || sys.valve_fr || sys.valve_rl || sys.valve_rr || 
                       sys.valve_in || sys.valve_out)) {
        if (millis() - lastHeightChangeTime > 3000) {
            bool hasChanged = false;
            int currFL = sys.height_fl;
            int currFR = sys.height_fr;
            int currRL = sys.height_rl;
            int currRR = sys.height_rr;
            
            if (abs(currFL - lastHeights[0]) > 3) hasChanged = true;
            if (abs(currFR - lastHeights[1]) > 3) hasChanged = true;
            if (abs(currRL - lastHeights[2]) > 3) hasChanged = true;
            if (abs(currRR - lastHeights[3]) > 3) hasChanged = true;
            
            if (!hasChanged) {
                logBothf("\n🚨🚨🚨 АВАРИЯ! Высоты не меняются 3 секунды!\n");
                logBothf("   FL: %d→%d, FR: %d→%d, RL: %d→%d, RR: %d→%d\n",
                              lastHeights[0], currFL, lastHeights[1], currFR,
                              lastHeights[2], currRL, lastHeights[3], currRR);
                logBothf("   Открытые клапаны: FL=%d, FR=%d, RL=%d, RR=%d, IN=%d, OUT=%d\n",
                              sys.valve_fl, sys.valve_fr, sys.valve_rl, sys.valve_rr,
                              sys.valve_in, sys.valve_out);
                emergencyStop();
                sys.error_state = true;
                sys.error_message = "SENSOR STUCK - NO HEIGHT CHANGE";
                logError("SENSOR STUCK: heights not changing for 3 seconds");
                return;
            }
            
            // Обновляем значения
            lastHeights[0] = currFL;
            lastHeights[1] = currFR;
            lastHeights[2] = currRL;
            lastHeights[3] = currRR;
            lastHeightChangeTime = millis();
        }
    } else if (!isLeveling) {
        // Сброс при остановке выравнивания
        firstRun = true;
    }
    // ==================================================================

    if (!isLevelingAllowed()) {
        if (vehicleMoving) {
            logBothf("⚠️ Выравнивание прервано: автомобиль движется (%.1f км/ч)!\n", vehicleSpeed);
        }
        stopAutoLevel();
        return;
    }
    
    if (millis() - levelingStartTime > LEVELING_TIMEOUT) {
        logBoth("⚠️ Таймаут автовыравнивания");
        stopAutoLevel();
        return;
    }
    
if (levelingState.stage != STAGE_IDLE && 
    millis() - levelingState.stageStartTime > STAGE_TIMEOUT) {
    logBothf("[%lu ms] ⚠️ ТАЙМАУТ ЭТАПА ВЫРАВНИВАНИЯ! Этап %d, прошло %lu ms (лимит %lu ms)\n",
                  millis(), levelingState.stage, 
                  millis() - levelingState.stageStartTime, STAGE_TIMEOUT);
        stopAutoLevel();
        return;
    }
    
    int targetFL = sys.saved_fl[targetMode];
    int targetFR = sys.saved_fr[targetMode];
    int targetRL = sys.saved_rl[targetMode];
    int targetRR = sys.saved_rr[targetMode];
    
    if (targetFL < MIN_HEIGHT || targetFL > MAX_HEIGHT || targetFR < MIN_HEIGHT || targetFR > MAX_HEIGHT ||
        targetRL < MIN_HEIGHT || targetRL > MAX_HEIGHT || targetRR < MIN_HEIGHT || targetRR > MAX_HEIGHT) {
        logBothf("❌ ОШИБКА: Некорректные целевые высоты! FL=%d, FR=%d, RL=%d, RR=%d\n", 
                      targetFL, targetFR, targetRL, targetRR);
        logBoth("   Останавливаем выравнивание! Проверьте настройки EEPROM.");
        stopAutoLevel();
        return;
    }
    
    int currFL = sys.height_fl;
    int currFR = sys.height_fr;
    int currRL = sys.height_rl;
    int currRR = sys.height_rr;
    
    switch(levelingState.stage) {
        case STAGE_IDLE:
            logBothf("[%lu ms] 🔄 Переход на этап STAGE_IDLE (%d)\n", millis(), levelingState.stage);
            levelingState.reset();
            levelingState.stage = STAGE_EQUALIZE_REAR;
            levelingState.stageStartTime = millis();
            levelingState.targetMode = targetMode;
            firstRun = true;  // Сброс контроля высот
            logBothf("[%lu ms] 🚀 Начало автовыравнивания\n", millis());
            logBoth("   Этап 1: Выравнивание давления на задней оси");
            break;
            
        case STAGE_EQUALIZE_REAR:
            logBothf("[%lu ms] 🔄 Переход на этап STAGE_EQUALIZE_REAR (%d)\n", millis(), levelingState.stage);
            if (!levelingState.rearEqualized) {
                int diff = abs(currRL - currRR);
                
                if (diff > EQUALIZE_DIFF_TOLERANCE) {
                    if (!levelingState.equalizing) {
                        equalizeAxis(VALVE_REAR_LEFT, VALVE_REAR_RIGHT, false);
                        levelingState.equalizing = true;
                        levelingState.equalizeStartTime = millis();
                        logBothf("[%lu ms]    Выравнивание задней оси: разница %d мм, ждем 3 секунды\n", millis(), diff);
                    } 
                    else if (millis() - levelingState.equalizeStartTime >= 3000) {
                        levelingState.rearEqualized = true;
                        levelingState.equalizing = false;
                        closeAllValvesForced();
                        logBothf("[%lu ms]    ✅ Давление на задней оси выровнялось\n", millis());
                    }
                } else {
                    levelingState.rearEqualized = true;
                    logBoth("   ✅ Давление на задней оси уже в норме");
                }
                
                if (levelingState.rearEqualized) {
                    levelingState.stage = STAGE_EQUALIZE_FRONT;
                    levelingState.stageStartTime = millis();
                    levelingState.equalizing = false;
                    logBoth("   Этап 2: Выравнивание давления на передней оси");
                }
            }
            break;
            
        case STAGE_EQUALIZE_FRONT:
            logBothf("[%lu ms] 🔄 Переход на этап STAGE_EQUALIZE_FRONT (%d)\n", millis(), levelingState.stage);
            if (!levelingState.frontEqualized) {
                int diff = abs(currFL - currFR);
                
                if (diff > EQUALIZE_DIFF_TOLERANCE) {
                    if (!levelingState.equalizing) {
                        equalizeAxis(VALVE_FRONT_LEFT, VALVE_FRONT_RIGHT, false);
                        levelingState.equalizing = true;
                        levelingState.equalizeStartTime = millis();
                        logBothf("[%lu ms]    Выравнивание передней оси: разница %d мм, ждем 3 секунды\n", millis(), diff);
                    } 
                    else if (millis() - levelingState.equalizeStartTime >= 3000) {
                        levelingState.frontEqualized = true;
                        levelingState.equalizing = false;
                        closeAllValvesForced();
                        logBothf("[%lu ms]    ✅ Давление на передней оси выровнялось\n", millis());
                    }
                } else {
                    levelingState.frontEqualized = true;
                    logBoth("   ✅ Давление на передней оси уже в норме");
                }
                
                if (levelingState.frontEqualized) {
                    levelingState.stage = STAGE_RAISE_LOWER_REAR;
                    levelingState.stageStartTime = millis();
                    levelingState.equalizing = false;
                    logBoth("   Этап 3: Подъем/опускание задней оси");
                }
            }
            break;
            
        case STAGE_RAISE_LOWER_REAR:
            logBothf("[%lu ms] 🔄 Переход на этап STAGE_RAISE_LOWER_REAR (%d)\n", millis(), levelingState.stage);
            if (targetRL < MIN_HEIGHT || targetRL > MAX_HEIGHT) {
                logBothf("❌ Некорректная цель задней оси: %d мм! Останавливаем.\n", targetRL);
                stopAutoLevel();
                break;
            }
            
            logBothf("[%lu ms] STAGE_RAISE_LOWER_REAR: RL=%d, RR=%d, target=%d, tolerance=%d\n", 
                          millis(), currRL, currRR, targetRL, AXIS_TARGET_TOLERANCE);
            
            if (!axisAtTarget(currRL, currRR, targetRL, AXIS_TARGET_TOLERANCE)) {
                logBothf("[%lu ms] ВЫЗОВ moveAxis для задней оси\n", millis());
                moveAxis(VALVE_REAR_LEFT, VALVE_REAR_RIGHT, currRL, currRR, targetRL, false);
            } else {
                logBothf("[%lu ms] ПРОПУСК moveAxis (ось уже на месте)\n", millis());
                closeAllValvesForced();
                levelingState.stage = STAGE_RAISE_LOWER_FRONT;
                levelingState.stageStartTime = millis();
                logBoth("   ✅ Задняя ось достигла цели");
                logBoth("   Этап 4: Подъем/опускание передней оси");
            }
            break;
            
        case STAGE_RAISE_LOWER_FRONT:
            logBothf("[%lu ms] 🔄 Переход на этап STAGE_RAISE_LOWER_FRONT (%d)\n", millis(), levelingState.stage);
            if (targetFL < MIN_HEIGHT || targetFL > MAX_HEIGHT) {
                logBothf("❌ Некорректная цель передней оси: %d мм! Останавливаем.\n", targetFL);
                stopAutoLevel();
                break;
            }
            
            logBothf("[%lu ms] STAGE_RAISE_LOWER_FRONT: FL=%d, FR=%d, target=%d, tolerance=%d\n", 
                          millis(), currFL, currFR, targetFL, AXIS_TARGET_TOLERANCE);
            
            if (!axisAtTarget(currFL, currFR, targetFL, AXIS_TARGET_TOLERANCE)) {
                logBothf("[%lu ms] ВЫЗОВ moveAxis для передней оси\n", millis());
                moveAxis(VALVE_FRONT_LEFT, VALVE_FRONT_RIGHT, currFL, currFR, targetFL, true);
            } else {
                logBothf("[%lu ms] ПРОПУСК moveAxis (ось уже на месте)\n", millis());
                levelingState.stage = STAGE_FINE_TUNE;
                levelingState.stageStartTime = millis();
                logBoth("   ✅ Передняя ось достигла цели");
                logBoth("   Этап 5: Точная подстройка каждого колеса");
            }
            break;
            
        case STAGE_FINE_TUNE:
        logBothf("[%lu ms] 🔄 Переход на этап STAGE_FINE_TUNE (%d)\n", millis(), levelingState.stage);
        {
            closeAllValvesForced();
            delay(50);

            if (currFL == targetFL && currFR == targetFR && 
                currRL == targetRL && currRR == targetRR) {
                logBothf("[%lu ms] ✅ Все высоты точно на месте!\n", millis());
                sendCompressorResume();
                stopAutoLevel();
                break;
            }

            bool allAdjusted = true;
            const int FINE_TOLERANCE = FINE_TUNE_TOLERANCE;

            logBothf("🎯 Fine-tune: FL=%d/%d, FR=%d/%d, RL=%d/%d, RR=%d/%d\n",
                      currFL, targetFL, currFR, targetFR, 
                      currRL, targetRL, currRR, targetRR);

            if (targetFL < MIN_HEIGHT || targetFL > MAX_HEIGHT || targetFR < MIN_HEIGHT || targetFR > MAX_HEIGHT ||
                targetRL < MIN_HEIGHT || targetRL > MAX_HEIGHT || targetRR < MIN_HEIGHT || targetRR > MAX_HEIGHT) {
                logBoth("❌ Некорректные цели в финальной подстройке!");
                stopAutoLevel();
                break;
            }
            
            float outFL = pidFL.compute(targetFL, currFL);
            float outFR = pidFR.compute(targetFR, currFR);
            float outRL = pidRL.compute(targetRL, currRL);
            float outRR = pidRR.compute(targetRR, currRR);
            
            outFL = constrain(outFL, -100, 100);
            outFR = constrain(outFR, -100, 100);
            outRL = constrain(outRL, -100, 100);
            outRR = constrain(outRR, -100, 100);
            
            int flDiff = abs(currFL - targetFL);
            int frDiff = abs(currFR - targetFR);
            int rlDiff = abs(currRL - targetRL);
            int rrDiff = abs(currRR - targetRR);
            
            const int MIN_PULSE = 300;
            const int MAX_PULSE = 800;
            
            int durationFL = map(constrain(abs(outFL), 0, 100), 0, 100, MIN_PULSE, MAX_PULSE);
            int durationFR = map(constrain(abs(outFR), 0, 100), 0, 100, MIN_PULSE, MAX_PULSE);
            int durationRL = map(constrain(abs(outRL), 0, 100), 0, 100, MIN_PULSE, MAX_PULSE);
            int durationRR = map(constrain(abs(outRR), 0, 100), 0, 100, MIN_PULSE, MAX_PULSE);
            
            if (flDiff > FINE_TOLERANCE) {
                allAdjusted = false;
                if (outFL > 5) {
                    startValvePulse(VALVE_FRONT_LEFT, VALVE_INFLATE, durationFL);
                    logBothf("🎯 FL: цель=%d, текущая=%d, diff=%d, ПИД=%.1f%%, импульс=%d мс наполнение\n", 
                                  targetFL, currFL, flDiff, outFL, durationFL);
                } else if (outFL < -5) {
                    startValvePulse(VALVE_FRONT_LEFT, VALVE_DEFLATE, durationFL);
                    logBothf("🎯 FL: цель=%d, текущая=%d, diff=%d, ПИД=%.1f%%, импульс=%d мс стравливание\n", 
                                  targetFL, currFL, flDiff, outFL, durationFL);
                }
            }
            
            if (frDiff > FINE_TOLERANCE) {
                allAdjusted = false;
                if (outFR > 5) {
                    startValvePulse(VALVE_FRONT_RIGHT, VALVE_INFLATE, durationFR);
                    logBothf("🎯 FR: цель=%d, текущая=%d, diff=%d, ПИД=%.1f%%, импульс=%d мс наполнение\n", 
                                  targetFR, currFR, frDiff, outFR, durationFR);
                } else if (outFR < -5) {
                    startValvePulse(VALVE_FRONT_RIGHT, VALVE_DEFLATE, durationFR);
                    logBothf("🎯 FR: цель=%d, текущая=%d, diff=%d, ПИД=%.1f%%, импульс=%d мс стравливание\n", 
                                  targetFR, currFR, frDiff, outFR, durationFR);
                }
            }
            
            if (rlDiff > FINE_TOLERANCE) {
                allAdjusted = false;
                if (outRL > 5) {
                    startValvePulse(VALVE_REAR_LEFT, VALVE_INFLATE, durationRL);
                    logBothf("🎯 RL: цель=%d, текущая=%d, diff=%d, ПИД=%.1f%%, импульс=%d мс наполнение\n", 
                                  targetRL, currRL, rlDiff, outRL, durationRL);
                } else if (outRL < -5) {
                    startValvePulse(VALVE_REAR_LEFT, VALVE_DEFLATE, durationRL);
                    logBothf("🎯 RL: цель=%d, текущая=%d, diff=%d, ПИД=%.1f%%, импульс=%d мс стравливание\n", 
                                  targetRL, currRL, rlDiff, outRL, durationRL);
                }
            }
            
            if (rrDiff > FINE_TOLERANCE) {
                allAdjusted = false;
                if (outRR > 5) {
                    startValvePulse(VALVE_REAR_RIGHT, VALVE_INFLATE, durationRR);
                    logBothf("🎯 RR: цель=%d, текущая=%d, diff=%d, ПИД=%.1f%%, импульс=%d мс наполнение\n", 
                                  targetRR, currRR, rrDiff, outRR, durationRR);
                } else if (outRR < -5) {
                    startValvePulse(VALVE_REAR_RIGHT, VALVE_DEFLATE, durationRR);
                    logBothf("🎯 RR: цель=%d, текущая=%d, diff=%d, ПИД=%.1f%%, импульс=%d мс стравливание\n", 
                                  targetRR, currRR, rrDiff, outRR, durationRR);
                }
            }
            
            static unsigned long lastPIDDebug = 0;
            if (millis() - lastPIDDebug > 2000 && !allAdjusted) {
                lastPIDDebug = millis();
                logBothf("📊 ПИД: FL=%.1f%%, FR=%.1f%%, RL=%.1f%%, RR=%.1f%%\n",
                             outFL, outFR, outRL, outRR);
            }
            
            if (allAdjusted) {
                logBothf("[%lu ms] ✅ Автовыравнивание успешно завершено!\n", millis());
                sendCompressorResume();
                stopAutoLevel();
            }
            break;
        }
    }
}

// ==================== ФУНКЦИИ ФИЛЬТРАЦИИ ДАТЧИКОВ ====================
int readFilteredSensor(int pin, int* buffer) {
    const int SAMPLES = 15;
    
    for(int i = 0; i < SAMPLES-1; i++) {
        buffer[i] = buffer[i+1];
    }
    buffer[SAMPLES-1] = analogRead(pin);
    
    int sorted[SAMPLES];
    memcpy(sorted, buffer, sizeof(sorted));
    
    for(int i = 0; i < SAMPLES-1; i++) {
        for(int j = 0; j < SAMPLES-i-1; j++) {
            if(sorted[j] > sorted[j+1]) {
                int temp = sorted[j];
                sorted[j] = sorted[j+1];
                sorted[j+1] = temp;
            }
        }
    }
    
    return sorted[SAMPLES/2];
}

void updateSensors() {
    if (operatingMode == MODE_REAL) {
        sys.sensor_raw_fl = readFilteredSensor(SENSOR_FL, sensorBufferFL);
        sys.sensor_raw_fr = readFilteredSensor(SENSOR_FR, sensorBufferFR);
        sys.sensor_raw_rl = readFilteredSensor(SENSOR_RL, sensorBufferRL);
        sys.sensor_raw_rr = readFilteredSensor(SENSOR_RR, sensorBufferRR);
        
        sys.height_fl = map(sys.sensor_raw_fl, sys.sensor_min[0], sys.sensor_max[0], sys.height_min[0], sys.height_max[0]);
        sys.height_fr = map(sys.sensor_raw_fr, sys.sensor_min[1], sys.sensor_max[1], sys.height_min[1], sys.height_max[1]);
        sys.height_rl = map(sys.sensor_raw_rl, sys.sensor_min[2], sys.sensor_max[2], sys.height_min[2], sys.height_max[2]);
        sys.height_rr = map(sys.sensor_raw_rr, sys.sensor_min[3], sys.sensor_max[3], sys.height_min[3], sys.height_max[3]);
        
        sys.height_fl = constrain(sys.height_fl, MIN_HEIGHT, MAX_HEIGHT);
        sys.height_fr = constrain(sys.height_fr, MIN_HEIGHT, MAX_HEIGHT);
        sys.height_rl = constrain(sys.height_rl, MIN_HEIGHT, MAX_HEIGHT);
        sys.height_rr = constrain(sys.height_rr, MIN_HEIGHT, MAX_HEIGHT);
    }
}

void updateSimulation() {
    if (operatingMode != MODE_SIMULATE) return;
    
    // Защита от сброса высот сразу после теста
    if (millis() - lastTestTime < 500) return;
    
    unsigned long now = millis();
    if (now - sim.lastUpdate < 20) return;
    
    // Ограничиваем dt для стабильности
    float dt = min((now - sim.lastUpdate) / 1000.0f, 0.1f);
    sim.lastUpdate = now;
    
    float tau = sim.timeConstant / 1000.0;
    float gain = 2.0;
    
    int targetFL = sys.saved_fl[targetMode];
    int targetFR = sys.saved_fr[targetMode];
    int targetRL = sys.saved_rl[targetMode];
    int targetRR = sys.saved_rr[targetMode];
    
    // ========== ПЕРЕТЕКАНИЕ ВОЗДУХА НА ЗАДНЕЙ ОСИ ==========
    if (sys.valve_rl && sys.valve_rr && !sys.valve_in && !sys.valve_out) {
        float avg = (sim.heightRL + sim.heightRR) / 2.0;
        float diff = abs(sim.heightRL - sim.heightRR);
        
        // Реальная скорость перетекания: 5-8 мм в секунду
        // Скорость пропорциональна корню из разницы (как в реальной пневматике)
        float speed = 5.0 + sqrt(diff) * 0.5;
        speed = constrain(speed, 5.0, 10.0);
        
        // Знак потока (от большего к меньшему)
        float flow = speed * dt;
        if (flow > diff / 2.0) flow = diff / 2.0;  // не перескакиваем среднее
        
        if (sim.heightRL > sim.heightRR) {
            sim.heightRL -= flow;
            sim.heightRR += flow;
        } else {
            sim.heightRL += flow;
            sim.heightRR -= flow;
        }
        
        // Ограничиваем
        sim.heightRL = constrain(sim.heightRL, MIN_HEIGHT, MAX_HEIGHT);
        sim.heightRR = constrain(sim.heightRR, MIN_HEIGHT, MAX_HEIGHT);
        
        // Логируем каждые 500 мс при выравнивании
        static unsigned long lastFlowLog = 0;
        if (levelingState.equalizing && millis() - lastFlowLog > 500) {
            lastFlowLog = millis();
            logBothf("🔄 SIM: перетекание задней оси: RL=%.1f, RR=%.1f (среднее=%.1f, скорость=%.1f мм/с)\n",
                          sim.heightRL, sim.heightRR, avg, speed);
        }
    }
    
    // ========== ПЕРЕТЕКАНИЕ ВОЗДУХА НА ПЕРЕДНЕЙ ОСИ ==========
    if (sys.valve_fl && sys.valve_fr && !sys.valve_in && !sys.valve_out) {
        float avg = (sim.heightFL + sim.heightFR) / 2.0;
        float diff = abs(sim.heightFL - sim.heightFR);
        
        float speed = 5.0 + sqrt(diff) * 0.5;
        speed = constrain(speed, 5.0, 10.0);
        
        float flow = speed * dt;
        if (flow > diff / 2.0) flow = diff / 2.0;
        
        if (sim.heightFL > sim.heightFR) {
            sim.heightFL -= flow;
            sim.heightFR += flow;
        } else {
            sim.heightFL += flow;
            sim.heightFR -= flow;
        }
        
        sim.heightFL = constrain(sim.heightFL, MIN_HEIGHT, MAX_HEIGHT);
        sim.heightFR = constrain(sim.heightFR, MIN_HEIGHT, MAX_HEIGHT);
        
        static unsigned long lastFlowLog = 0;
        if (levelingState.equalizing && millis() - lastFlowLog > 500) {
            lastFlowLog = millis();
            logBothf("🔄 SIM: перетекание передней оси: FL=%.1f, FR=%.1f (среднее=%.1f, скорость=%.1f мм/с)\n",
                          sim.heightFL, sim.heightFR, avg, speed);
        }
    }
    
    // ========== FL ==========
    if (sys.valve_fl && sys.valve_in) {
        float error = targetFL - sim.heightFL;
        float delta = error * (1.0 - exp(-dt / tau)) * gain;
        sim.heightFL += delta;
        sim.heightFL = constrain(sim.heightFL, MIN_HEIGHT, MAX_HEIGHT);
    } else if (sys.valve_fl && sys.valve_out) {
        float error = targetFL - sim.heightFL;
        float delta = error * (1.0 - exp(-dt / tau)) * gain;
        sim.heightFL += delta;
        sim.heightFL = constrain(sim.heightFL, MIN_HEIGHT, MAX_HEIGHT);
    }
    
    // ========== FR ==========
    if (sys.valve_fr && sys.valve_in) {
        float error = targetFR - sim.heightFR;
        float delta = error * (1.0 - exp(-dt / tau)) * gain;
        sim.heightFR += delta;
        sim.heightFR = constrain(sim.heightFR, MIN_HEIGHT, MAX_HEIGHT);
    } else if (sys.valve_fr && sys.valve_out) {
        float error = targetFR - sim.heightFR;
        float delta = error * (1.0 - exp(-dt / tau)) * gain;
        sim.heightFR += delta;
        sim.heightFR = constrain(sim.heightFR, MIN_HEIGHT, MAX_HEIGHT);
    }
    
    // ========== RL ==========
    if (sys.valve_rl && sys.valve_in) {
        float error = targetRL - sim.heightRL;
        float delta = error * (1.0 - exp(-dt / tau)) * gain;
        sim.heightRL += delta;
        sim.heightRL = constrain(sim.heightRL, MIN_HEIGHT, MAX_HEIGHT);
    } else if (sys.valve_rl && sys.valve_out) {
        float error = targetRL - sim.heightRL;
        float delta = error * (1.0 - exp(-dt / tau)) * gain;
        sim.heightRL += delta;
        sim.heightRL = constrain(sim.heightRL, MIN_HEIGHT, MAX_HEIGHT);
        Serial.printf("SIM: RL deflate, height=%.1f\n", sim.heightRL);
    }
    
    // ========== RR ==========
    if (sys.valve_rr && sys.valve_in) {
        float error = targetRR - sim.heightRR;
        float delta = error * (1.0 - exp(-dt / tau)) * gain;
        sim.heightRR += delta;
        sim.heightRR = constrain(sim.heightRR, MIN_HEIGHT, MAX_HEIGHT);
    } else if (sys.valve_rr && sys.valve_out) {
        float error = targetRR - sim.heightRR;
        float delta = error * (1.0 - exp(-dt / tau)) * gain;
        sim.heightRR += delta;
        sim.heightRR = constrain(sim.heightRR, MIN_HEIGHT, MAX_HEIGHT);
    }
    
    // ========== ОБНОВЛЯЕМ ОТОБРАЖАЕМЫЕ ВЫСОТЫ ==========
    sys.height_fl = (int)sim.heightFL;
    sys.height_fr = (int)sim.heightFR;
    sys.height_rl = (int)sim.heightRL;
    sys.height_rr = (int)sim.heightRR;
    
    // ========== КРАТКИЙ ЛОГ ==========
    static unsigned long lastDebug = 0;
    if (millis() - lastDebug > 1000 && (sys.valve_fl || sys.valve_fr || sys.valve_rl || sys.valve_rr || sys.valve_in || sys.valve_out)) {
        lastDebug = millis();
        logBothf("📊 SIM: FL=%d, FR=%d, RL=%d, RR=%d | V: %d%d%d%d IN=%d OUT=%d\n",
                      sys.height_fl, sys.height_fr, sys.height_rl, sys.height_rr,
                      sys.valve_fl, sys.valve_fr, sys.valve_rl, sys.valve_rr,
                      sys.valve_in, sys.valve_out);
    }
}
// ==================== УПРАВЛЕНИЕ КЛАПАНАМИ ====================
bool safeValveControl(int pin, bool state) {
    if (state == HIGH && !isEngineOk()) {
        logBoth("❌ Клапан заблокирован: двигатель не работает");
        return false;
    }
    
    if (state == HIGH && vehicleMoving && !isLeveling) {
        logBothf("❌ Клапан заблокирован: автомобиль движется (%.1f км/ч)\n", vehicleSpeed);
        return false;
    }
    
    if (state == HIGH) {
        if (millis() - lastValveCommand < VALVE_MIN_OPEN_TIME) {
            logBoth("⚠️ Защита: слишком частое переключение клапана");
            return false;
        }
        lastValveCommand = millis();
    }
    
    digitalWrite(pin, state);
    return true;
}

// ============ БЕЗУСЛОВНОЕ закрытие — всегда работает ============
void closeAllValvesHard() {
    for (int i = 0; i < 6; i++) {
        digitalWrite(VALVE_PINS[i], LOW);
    }
    sys.valve_fl = sys.valve_fr = sys.valve_rl = sys.valve_rr = false;
    sys.valve_in = sys.valve_out = false;

    currentWheelValve  = -1;
    currentActionValve = -1;
    currentValveCommand.active = false;

    levelingState.equalizing = false;

    logBothf("[%lu ms] 🔒 Все клапаны закрыты (HARD)\n", millis());
}

// ============ Мягкое закрытие — не мешает equalizing ============
void closeAllValvesForced() {
    if (levelingState.equalizing) {
        logBothf("[%lu ms] ⚠️ closeAllValvesForced: пропуск (equalizing)\n", millis());
        return;
    }
    closeAllValvesHard();
}

void emergencyStop() {
    logBoth("🚨 АВАРИЙНАЯ ОСТАНОВКА!");

    closeAllValvesHard();          // ← вместо ручного цикла
    sendCompressorResume();

    uartComm.emergencyStop();
    sys.error_state   = true;
    sys.error_message = "EMERGENCY STOP";
    logError("EMERGENCY STOP activated");
    isLeveling      = false;
    manualOp.active = false;
    levelingState.reset();

    logBoth("🔒 Все клапаны принудительно закрыты (EMERGENCY)");
}

void ventAllValves() {
    logBoth("💨 СБРОС ДАВЛЕНИЯ");
    closeAllValvesHard();
    delay(100);
    digitalWrite(VALVE_DEFLATE, HIGH);
    sys.valve_out = true;
    delay(3000);
    digitalWrite(VALVE_DEFLATE, LOW);
    sys.valve_out = false;
    closeAllValvesHard();
}

void testValve(String valve) {
    if (!isEngineOk()) {
        logBoth("❌ Тест клапана невозможен: двигатель не работает");
        return;
    }
    
    closeAllValvesForced();
    delay(50);
    
    if (valve == "FL") {
        digitalWrite(VALVE_FRONT_LEFT, HIGH);
        sys.valve_fl = true;
    } else if (valve == "FR") {
        digitalWrite(VALVE_FRONT_RIGHT, HIGH);
        sys.valve_fr = true;
    } else if (valve == "RL") {
        digitalWrite(VALVE_REAR_LEFT, HIGH);
        sys.valve_rl = true;
    } else if (valve == "RR") {
        digitalWrite(VALVE_REAR_RIGHT, HIGH);
        sys.valve_rr = true;
    } else if (valve == "INFLATE") {
        digitalWrite(VALVE_INFLATE, HIGH);
        sys.valve_in = true;
    } else if (valve == "DEFLATE") {
        digitalWrite(VALVE_DEFLATE, HIGH);
        sys.valve_out = true;
    }
}

void updateValveStates() {
    // ========== АВТОМАТИЧЕСКОЕ ЗАКРЫТИЕ КЛАПАНА ПОСЛЕ ТЕСТА ==========
    if (currentValveCommand.active) {
        if (millis() - currentValveCommand.startTime >= currentValveCommand.duration) {
            // Закрываем все клапаны
            for(int i = 0; i < 6; i++) {
                digitalWrite(VALVE_PINS[i], LOW);
            }
            
            // Сбрасываем флаги
            sys.valve_fl = false;
            sys.valve_fr = false;
            sys.valve_rl = false;
            sys.valve_rr = false;
            sys.valve_in = false;
            sys.valve_out = false;
            
            currentValveCommand.active = false;
        }
    }
    // ==================================================================
    
    // Если идет выравнивание давления, НЕ меняем состояние клапанов
    if (levelingState.equalizing) {
        return;
    }
    
    // На этапе точной подстройки тоже не трогаем
    if (levelingState.stage == STAGE_FINE_TUNE) {
        return;
    }
    
    // Только здесь читаем реальное состояние пинов
    sys.valve_fl = digitalRead(VALVE_FRONT_LEFT);
    sys.valve_fr = digitalRead(VALVE_FRONT_RIGHT);
    sys.valve_rl = digitalRead(VALVE_REAR_LEFT);
    sys.valve_rr = digitalRead(VALVE_REAR_RIGHT);
    sys.valve_in = digitalRead(VALVE_INFLATE);
    sys.valve_out = digitalRead(VALVE_DEFLATE);
}

// ==================== АВТОМАТИЧЕСКОЕ УПРАВЛЕНИЕ КОМПРЕССОРОМ ====================
void autoCompressorControl() {
    static unsigned long lastPressureCheck = 0;
    
    if (millis() - lastPressureCheck > 5000 && uartComm.isConnected()) {
        lastPressureCheck = millis();
        
        if (isCompressorAllowed() && sys.pressure < 8.0 && !sys.compressor_running && 
            !sys.compressor_error && !sys.compressor_leak && !sys.compressor_overheat_active) {
            
            logBothf("✅ Запуск компрессора: давление=%.1f бар\n", sys.pressure);
            uartComm.startCompressor(0);
        } 
        else if (sys.pressure > 12.0 && sys.compressor_running) {
            uartComm.stopCompressor();
        }
    }
}

void startAutoLevel(int mode) {
    if (!isLevelingAllowed()) {
        if (vehicleMoving) {
            logBothf("❌ Невозможно начать выравнивание: автомобиль движется (%.1f км/ч)!\n", vehicleSpeed);
        }
        return;
    }
    
    // Если выравнивание уже активно
    if (isLeveling) {
        if (mode != targetMode) {
            newTargetMode = mode;
            targetChanged = true;
            logBothf("🎯 Цель выравнивания изменена: %d → %d (плавный переход)\n", targetMode, mode);
        }
        return;
    }
    
    // ========== НОВОЕ ВЫРАВНИВАНИЕ ==========
    
    // Полный сброс состояния этапов
    levelingState.reset();
    levelingState.stage = STAGE_IDLE;
    levelingState.stageStartTime = 0;
    levelingState.rearEqualized = false;
    levelingState.frontEqualized = false;
    levelingState.equalizing = false;
    levelingState.equalizeStartTime = 0;
    
    // Основные параметры выравнивания
    targetMode = mode;
    newTargetMode = mode;
    isLeveling = true;
    levelingStartTime = millis();
    lastLevelingStartTime = levelingStartTime;
    targetChanged = false;
    
    // Сброс ПИД
    pidFL.reset();
    pidFR.reset();
    pidRL.reset();
    pidRR.reset();
    
    logBothf("[%lu ms] ⚖️ Запуск автовыравнивания в режим %d\n", millis(), mode);
}

void stopAutoLevel() {
    closeAllValvesHard();            // ← всегда закрываем клапаны

    if (!sys.compressor_running &&
        sys.compressor_status != "ERROR" &&
        sys.compressor_status != "LEAK" &&
        sys.compressor_status != "OVERHEAT") {
        sendCompressorResume();
    }

    isLeveling    = false;
    targetChanged = false;
    levelingState.reset();
    levelingState.stageStartTime = 0;

    logBothf("[%lu ms] ⏹️ Автовыравнивание остановлено (valves closed)\n", millis());
}

// ==================== EEPROM ФУНКЦИИ ====================
void loadEEPROMData() {
    preferences.begin("eas-eeprom", false);
    
    for (int i = 0; i < 4; i++) {
        sys.saved_fl[i] = preferences.getInt(("fl_mode" + String(i)).c_str(), DEFAULT_TARGETS[i]);
        sys.saved_fr[i] = preferences.getInt(("fr_mode" + String(i)).c_str(), DEFAULT_TARGETS[i]);
        sys.saved_rl[i] = preferences.getInt(("rl_mode" + String(i)).c_str(), DEFAULT_TARGETS[i]);
        sys.saved_rr[i] = preferences.getInt(("rr_mode" + String(i)).c_str(), DEFAULT_TARGETS[i]);
        
        sys.sensor_min[i] = preferences.getInt(("sensor_min_" + String(i)).c_str(), 0);
        sys.sensor_max[i] = preferences.getInt(("sensor_max_" + String(i)).c_str(), 4095);
        sys.height_min[i] = preferences.getInt(("height_min_" + String(i)).c_str(), MIN_HEIGHT);
        sys.height_max[i] = preferences.getInt(("height_max_" + String(i)).c_str(), MAX_HEIGHT);
    }
    
    logBoth("📁 EEPROM loaded");
    preferences.end();
    eepromDataChanged = false;
}

void saveEEPROMDataIfNeeded() {
    if (!eepromDataChanged) return;
    
    preferences.begin("eas-eeprom", false);
    
    // Сохраняем целевые высоты
    for (int i = 0; i < 4; i++) {
        preferences.putInt(("fl_mode" + String(i)).c_str(), sys.saved_fl[i]);
        preferences.putInt(("fr_mode" + String(i)).c_str(), sys.saved_fr[i]);
        preferences.putInt(("rl_mode" + String(i)).c_str(), sys.saved_rl[i]);
        preferences.putInt(("rr_mode" + String(i)).c_str(), sys.saved_rr[i]);
    }
    
    // Сохраняем калибровочные данные
    for (int i = 0; i < 4; i++) {
        preferences.putInt(("sensor_min_" + String(i)).c_str(), sys.sensor_min[i]);
        preferences.putInt(("sensor_max_" + String(i)).c_str(), sys.sensor_max[i]);
        preferences.putInt(("height_min_" + String(i)).c_str(), sys.height_min[i]);
        preferences.putInt(("height_max_" + String(i)).c_str(), sys.height_max[i]);
    }
    
    logBoth("💾 EEPROM saved (changes detected)");
    preferences.end();
    eepromDataChanged = false;
}

// ==================== СВЕТОДИОДЫ ====================
void updatePositionLEDs() {
    digitalWrite(LED_ACCESS, LOW);
    digitalWrite(LED_HIGHWAY, LOW);
    digitalWrite(LED_NORMAL, LOW);
    digitalWrite(LED_OFFROAD, LOW);
    
    switch(sys.height_mode) {
        case 0: digitalWrite(LED_ACCESS, HIGH); break;
        case 1: digitalWrite(LED_HIGHWAY, HIGH); break;
        case 2: digitalWrite(LED_NORMAL, HIGH); break;
        case 3: digitalWrite(LED_OFFROAD, HIGH); break;
    }
}

// ==================== ВЕБ-ОБРАБОТЧИКИ ====================
void enableCORS() {
    server.sendHeader("Access-Control-Allow-Origin", "*");
    server.sendHeader("Access-Control-Allow-Methods", "GET, POST, OPTIONS, PUT");
    server.sendHeader("Access-Control-Allow-Headers", "Origin, X-Requested-With, Content-Type, Accept, Authorization");
    server.sendHeader("Access-Control-Allow-Credentials", "true");
}

// ==================== ПОЛНЫЙ HTML ИНТЕРФЕЙС ====================
static const char PROGMEM HTML_PAGE[] = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
    <meta charset="UTF-8">
    <meta name="viewport" content="width=device-width, initial-scale=1.0, user-scalable=yes">
    <title>EAS P38</title>
    <style>
        *{margin:0;padding:0;box-sizing:border-box}
        body{font-family:-apple-system,BlinkMacSystemFont,'Segoe UI',Arial,sans-serif;background:#0a0e1a;color:#ddd;padding:12px}
        .container{max-width:500px;margin:0 auto}
        .card{background:#141a2a;border-radius:12px;padding:14px;margin-bottom:12px;border:1px solid #2a3344}
        .row{display:flex;justify-content:space-between;align-items:center;margin-bottom:8px}
        .row:last-child{margin-bottom:0}
        .grid{display:grid;grid-template-columns:1fr 1fr;gap:10px}
        .heights{display:grid;grid-template-columns:1fr 1fr;gap:10px;margin:10px 0}
        .height-box{background:#0f1322;border-radius:10px;padding:10px;text-align:center}
        .height-label{font-size:12px;color:#6c7a8e}
        .height-value{font-size:28px;font-weight:bold;color:#4fc3f7}
        .height-unit{font-size:12px;color:#6c7a8e}
        button{background:#1e2a3a;border:none;color:#fff;padding:10px 14px;border-radius:8px;font-size:14px;cursor:pointer;transition:0.2s}
        button:active{transform:scale(0.97)}
        .btn-mode{background:#2a3a4a;flex:1;text-align:center}
        .btn-mode.active{background:#4fc3f7;color:#0a0e1a}
        .btn-danger{background:#c62828}
        .btn-warning{background:#f39c12;color:#0a0e1a}
        .btn-success{background:#2e7d32}
        .btn-sim{background:#9b59b6}
        .badge{display:inline-block;padding:4px 10px;border-radius:20px;font-size:12px;font-weight:bold}
        .badge.ok{background:#2e7d32}
        .badge.warn{background:#f39c12;color:#0a0e1a}
        .badge.error{background:#c62828}
        .badge.off{background:#4a5568}
        .badge.on{background:#2e7d32}
        .badge.sim{background:#9b59b6}
        .badge.engine-off{background:#c62828}
        .badge.engine-on{background:#2e7d32}
        .valve-status{display:inline-block;width:8px;height:8px;border-radius:50%;margin-right:5px}
        .valve-status.on{background:#4fc3f7;box-shadow:0 0 4px #4fc3f7}
        .valve-status.off{background:#4a5568}
        .collapse{cursor:pointer;user-select:none}
        .collapse-icon{font-size:12px;margin-right:5px}
        .hidden{display:none}
        .mt-2{margin-top:8px}
        .mb-1{margin-bottom:4px}
        .text-center{text-align:center}
        .flex{display:flex;gap:8px;flex-wrap:wrap}
        .flex-between{display:flex;justify-content:space-between;align-items:center}
        hr{border-color:#2a3344;margin:8px 0}
        .small{font-size:11px;color:#6c7a8e}
        input{background:#0f1322;border:1px solid #2a3344;color:#fff;padding:8px;border-radius:6px;width:100%}
        input[type=number]{width:80px}
        .progress-bar{background:#2a3344;border-radius:10px;overflow:hidden;margin-top:5px}
        .progress-fill{background:#4fc3f7;height:6px;width:0%;transition:width 0.3s}
        .toast{position:fixed;bottom:20px;left:50%;transform:translateX(-50%);background:#2e7d32;color:#fff;padding:8px 16px;border-radius:20px;font-size:12px;z-index:1000;animation:fadeOut 3s forwards}
        @keyframes fadeOut{0%{opacity:1}70%{opacity:1}100%{opacity:0}}
    </style>
</head>
<body>
<div class="container">

<div class="card">
    <div class="flex-between">
        <span>🔧 EAS P38 <span id="version">2.5.3</span></span>
        <span class="small" id="uptime">--</span>
    </div>
</div>

<div id="errorCard" class="card" style="background:#2a0a0a;border-color:#c62828;display:none">
    <div class="row">
        <span>⚠️ ОШИБКА</span>
        <span id="errorMsg" class="small">---</span>
    </div>
</div>


<div class="card">
    <div class="flex">
        <button id="modeRealBtn" onclick="setOpMode('real')" style="flex:1;background:#2e7d32">🔧 РЕАЛЬНЫЙ</button>
        <button id="modeSimBtn" onclick="setOpMode('sim')" style="flex:1;background:#9b59b6">🖥️ СИМУЛЯЦИЯ</button>
    </div>
    <div class="row mt-2">
        <span>🧪 Текущий режим:</span>
        <span id="currentOpMode" class="badge sim">СИМУЛЯЦИЯ</span>
    </div>
</div>

<div class="card">
    <div class="row">
        <span>🚗 Двигатель:</span>
        <span><span id="engineStatus" class="badge engine-on">РАБОТАЕТ</span> <span id="engineRpm" class="small">1500 об/мин</span></span>
    </div>
    <div class="row">
        <span>📊 Скорость:</span>
        <span><span id="vehicleSpeed">0</span> км/ч <span id="vehicleMoving" class="small"></span></span>
    </div>
    <div class="row">
        <span>🔒 Система:</span>
        <span><span id="systemBlocked" class="badge ok">АКТИВНА</span></span>
    </div>
</div>

<div class="card">
    <div class="heights">
        <div class="height-box"><div class="height-label">FL</div><div class="height-value" id="fl">---</div><div class="height-unit">мм</div></div>
        <div class="height-box"><div class="height-label">FR</div><div class="height-value" id="fr">---</div><div class="height-unit">мм</div></div>
        <div class="height-box"><div class="height-label">RL</div><div class="height-value" id="rl">---</div><div class="height-unit">мм</div></div>
        <div class="height-box"><div class="height-label">RR</div><div class="height-value" id="rr">---</div><div class="height-unit">мм</div></div>
    </div>
</div>

<div class="card">
    <div class="row">
        <span>💨 Давление</span>
        <span><span id="pressure">--</span> бар</span>
    </div>
    <div class="row">
        <span>🔄 Компрессор</span>
        <span><span id="compressorState" class="badge off">---</span></span>
    </div>
    <div class="row">
        <span>⏱️ Время работы</span>
        <span><span id="compressorRuntime">0</span> сек</span>
    </div>
    <div class="row" id="leakRow" style="display:none">
        <span>💧 УТЕЧКА!</span>
        <span><span class="badge error">ОБНАРУЖЕНА</span></span>
    </div>
</div>

<div class="card">
    <div class="collapse" onclick="toggleSection('slave')">
        <span class="collapse-icon">▶</span> 📡 SLAVE (WiFi компрессора)
    </div>
    <div id="slaveSection" class="hidden mt-2">
        <div class="grid">
            <div>Статус WiFi: <span id="slaveWifi" class="badge off">ВЫКЛ</span></div>
            <div>OTA режим: <span id="slaveOta" class="badge off">НЕТ</span></div>
            <div>Таймаут: <span id="slaveTimeout">300</span> сек</div>
            <div>Соединение: <span id="slaveConnection" class="badge ok">ЕСТЬ</span></div>
        </div>
        <div class="flex mt-2">
            <button class="btn-success" onclick="slaveWifiOn()" style="flex:1">📡 ВКЛ WiFi</button>
            <button class="btn-warning" onclick="slaveWifiOff()" style="flex:1">📴 ВЫКЛ WiFi</button>
            <button onclick="slaveWifiStatus()" style="flex:1">🔄 СТАТУС</button>
        </div>
        <div class="small text-center mt-2">SSID: EAS-Compressor | IP: 192.168.5.1</div>
    </div>
</div>

<div class="card">
    <div class="flex">
        <button class="btn-mode" data-mode="0" onclick="setMode(0)">🚪 РАЗГРУЗКА</button>
        <button class="btn-mode" data-mode="1" onclick="setMode(1)">🛣️ МАГИСТРАЛЬ</button>
        <button class="btn-mode" data-mode="2" onclick="setMode(2)">🏠 НОРМА</button>
        <button class="btn-mode" data-mode="3" onclick="setMode(3)">⛰️ OFFROAD</button>
    </div>
    <div class="flex mt-2">
        <button class="btn-success" onclick="autoLevel()" style="flex:2">⚖️ АВТОВЫРОВНИВАНИЕ</button>
        <button onclick="stopLeveling()" style="flex:1">⏹️ СТОП</button>
    </div>
    <div id="levelingStatus" class="small text-center mt-2" style="color:#f39c12;display:none">
        ⏳ Выравнивание... <span id="levelingProgress">0</span>%
    </div>
    <div class="progress-bar mt-2"><div class="progress-fill" id="levelingBar" style="width:0%"></div></div>
</div>

<div class="card">
    <div class="collapse" onclick="toggleSection('valves')">
        <span class="collapse-icon">▶</span> 🔧 КЛАПАНЫ / RAW ДАТЧИКИ
    </div>
    <div id="valvesSection" class="hidden mt-2">
        <div class="grid">
            <div><span class="valve-status off" id="valveFL"></span> FL: <span id="valveFLtxt">закрыт</span></div>
            <div>RAW FL: <span id="rawFL">---</span></div>
            <div><span class="valve-status off" id="valveFR"></span> FR: <span id="valveFRtxt">закрыт</span></div>
            <div>RAW FR: <span id="rawFR">---</span></div>
            <div><span class="valve-status off" id="valveRL"></span> RL: <span id="valveRLtxt">закрыт</span></div>
            <div>RAW RL: <span id="rawRL">---</span></div>
            <div><span class="valve-status off" id="valveRR"></span> RR: <span id="valveRRtxt">закрыт</span></div>
            <div>RAW RR: <span id="rawRR">---</span></div>
            <div><span class="valve-status off" id="valveIN"></span> НАПОЛН: <span id="valveINtxt">закрыт</span></div>
            <div><span class="valve-status off" id="valveOUT"></span> СБРОС: <span id="valveOUTtxt">закрыт</span></div>
        </div>
        <div class="flex mt-2">
            <button onclick="testValve('FL')">FL</button>
            <button onclick="testValve('FR')">FR</button>
            <button onclick="testValve('RL')">RL</button>
            <button onclick="testValve('RR')">RR</button>
            <button onclick="testValve('INFLATE')">НАП</button>
            <button onclick="testValve('DEFLATE')">СБР</button>
        </div>
        <button class="mt-2" style="width:100%" onclick="closeAllValves()">🚫 ЗАКРЫТЬ ВСЕ</button>
    </div>
</div>

<div class="card">
    <div class="collapse" onclick="toggleSection('pid')">
        <span class="collapse-icon">▶</span> 🎛️ ПИД-РЕГУЛЯТОР
    </div>
    <div id="pidSection" class="hidden mt-2">
        <div class="grid">
            <div><span class="small">Kp</span><br><input type="number" id="kp" step="0.1" value="2.0"></div>
            <div><span class="small">Ki</span><br><input type="number" id="ki" step="0.01" value="0.1"></div>
            <div><span class="small">Kd</span><br><input type="number" id="kd" step="0.01" value="0.5"></div>
            <div><span class="small">Пост.время</span><br><input type="number" id="tau" step="10" value="500"></div>
        </div>
        <div class="flex mt-2">
            <button class="btn-success" onclick="updatePID()" style="flex:2">💾 СОХРАНИТЬ</button>
            <button onclick="resetPID()" style="flex:1">↺ СБРОС</button>
        </div>
        <div class="small text-center mt-2" id="pidStatus">Kp=2.0 Ki=0.1 Kd=0.5 Tau=500</div>
        <div class="flex mt-2">
            <button class="btn-sim" onclick="startSimTest()" style="flex:1">🚀 ТЕСТ ПИД</button>
        </div>
        <div class="flex mt-2">
    <button class="btn-sim" onclick="startSimTest(1)">🧪 ТЕСТ 1: Перекос задней оси</button>
    <button class="btn-sim" onclick="startSimTest(2)">🧪 ТЕСТ 2: Перекос передней оси</button>
</div>
<div class="flex mt-2">
    <button class="btn-sim" onclick="startSimTest(3)">🧪 ТЕСТ 3: Перекос обеих осей</button>
    <button class="btn-sim" onclick="startSimTest(4)">🧪 ТЕСТ 4: Отставание колеса</button>
</div>
<div class="flex mt-2">
    <button class="btn-sim" onclick="startSimTest(5)">🧪 ТЕСТ 5: Все разные</button>
    <button class="btn-sim" onclick="startSimTest(0)">🎲 Случайный разброс</button>
</div>
    </div>
</div>

<div class="card">
    <div class="collapse" onclick="toggleSection('eeprom')">
        <span class="collapse-icon">▶</span> 💾 ЦЕЛЕВЫЕ ВЫСОТЫ
    </div>
    <div id="eepromSection" class="hidden mt-2">
        <div class="grid">
            <div><span class="small">🚪 РАЗГРУЗКА</span><br><input type="number" id="target0" value="405" step="5" min="405" max="510"></div>
            <div><span class="small">🛣️ МАГИСТРАЛЬ</span><br><input type="number" id="target1" value="445" step="5" min="405" max="510"></div>
            <div><span class="small">🏠 НОРМА</span><br><input type="number" id="target2" value="470" step="5" min="405" max="510"></div>
            <div><span class="small">⛰️ OFFROAD</span><br><input type="number" id="target3" value="510" step="5" min="405" max="510"></div>
        </div>
        <div class="flex mt-2">
            <button class="btn-success" onclick="saveTargets()" style="flex:2">💾 СОХРАНИТЬ</button>
            <button onclick="loadTargetsFromEEPROM()" style="flex:1">↺ ЗАГРУЗИТЬ</button>
        </div>
    </div>
</div>

<div class="card">
    <div class="collapse" onclick="toggleSection('calibrate')">
        <span class="collapse-icon">▶</span> 📏 КАЛИБРОВКА ДАТЧИКОВ
    </div>
    <div id="calibrateSection" class="hidden mt-2">
        <div class="small text-center mb-1">
            ⚠️ Вся подвеска калибруется одновременно!
        </div>
        <div class="small text-center mb-1" style="color:#f39c12">
            1. Опустите подвеску в MIN положение (405 мм)
        </div>
        <div class="flex mt-2">
            <button class="btn-warning" onclick="calibrateAll('MIN')" style="flex:1">📉 КАЛИБРОВКА MIN (405 мм)</button>
        </div>
        <div class="small text-center mb-1 mt-2" style="color:#f39c12">
            2. Поднимите подвеску в MAX положение (510 мм)
        </div>
        <div class="flex mt-2">
            <button class="btn-warning" onclick="calibrateAll('MAX')" style="flex:1">📈 КАЛИБРОВКА MAX (510 мм)</button>
        </div>
        <div class="small text-center mt-2" style="color:#6c7a8e">
            Текущие RAW значения:<br>
            FL: <span id="rawFL">---</span> | FR: <span id="rawFR">---</span><br>
            RL: <span id="rawRL">---</span> | RR: <span id="rawRR">---</span>
        </div>
    </div>
</div>

<div class="card">
    <div class="collapse" onclick="toggleSection('manual')">
        <span class="collapse-icon">▶</span> 🔧 РУЧНОЕ УПРАВЛЕНИЕ
    </div>
    <div id="manualSection" class="hidden mt-2">
        <div class="small text-center mb-1" style="color:#f39c12">
            ⚠️ Клапаны закроются автоматически через указанное время
        </div>
        
        <div class="grid">
            <div>
                <span class="small">Время (сек):</span>
                <input type="number" id="manualDuration" value="10" min="1" max="60">
            </div>
        </div>
        <div class="flex mt-2">
    <button onclick="manualEqualize('FRONT')" style="background:#9b59b6">🔄 ВЫРОВНЯТЬ ПЕРЕДНЮЮ ОСЬ</button>
    <button onclick="manualEqualize('REAR')" style="background:#9b59b6">🔄 ВЫРОВНЯТЬ ЗАДНЮЮ ОСЬ</button>
</div>
        <div class="flex mt-2">
            <button onclick="manualRaise('FRONT')" style="background:#2e7d32">⬆️ ПОДНЯТЬ ПЕРЕДНЮЮ ОСЬ</button>
            <button onclick="manualLower('FRONT')" style="background:#c62828">⬇️ ОПУСТИТЬ ПЕРЕДНЮЮ ОСЬ</button>
        </div>
        <div class="flex mt-2">
            <button onclick="manualRaise('REAR')" style="background:#2e7d32">⬆️ ПОДНЯТЬ ЗАДНЮЮ ОСЬ</button>
            <button onclick="manualLower('REAR')" style="background:#c62828">⬇️ ОПУСТИТЬ ЗАДНЮЮ ОСЬ</button>
        </div>
        <div class="flex mt-2">
            <button onclick="manualRaise('FL')" style="background:#4fc3f7">⬆️ FL</button>
            <button onclick="manualLower('FL')" style="background:#f39c12">⬇️ FL</button>
            <button onclick="manualRaise('FR')" style="background:#4fc3f7">⬆️ FR</button>
            <button onclick="manualLower('FR')" style="background:#f39c12">⬇️ FR</button>
        </div>
        <div class="flex mt-2">
            <button onclick="manualRaise('RL')" style="background:#4fc3f7">⬆️ RL</button>
            <button onclick="manualLower('RL')" style="background:#f39c12">⬇️ RL</button>
            <button onclick="manualRaise('RR')" style="background:#4fc3f7">⬆️ RR</button>
            <button onclick="manualLower('RR')" style="background:#f39c12">⬇️ RR</button>
        </div>
        <button class="btn-danger mt-2" onclick="manualStop()" style="width:100%">🛑 АВАРИЙНАЯ ОСТАНОВКА (ЗАКРЫТЬ ВСЕ)</button>
    </div>
</div>


<div class="card">
    <div class="collapse" onclick="toggleSection('service')">
        <span class="collapse-icon">▶</span> ⚙️ СЕРВИС
    </div>
    <div id="serviceSection" class="hidden mt-2">
        <div class="flex">
            <button class="btn-warning" onclick="restartSystem()">🔄 ПЕРЕЗАГРУЗИТЬ</button>
            <button class="btn-danger" onclick="emergencyStop()">🚨 АВАРИЙНЫЙ СТОП</button>
        </div>
        <hr>
        <div class="small">OTA ОБНОВЛЕНИЕ</div>
        <input type="file" id="firmwareFile" accept=".bin" style="margin:8px 0">
        <button onclick="startOTA()" style="width:100%">📤 ЗАГРУЗИТЬ</button>
        <div id="otaProgress" class="hidden mt-2"><div class="progress-bar"><div id="otaBar" style="width:0%;background:#4fc3f7;height:20px;text-align:center;font-size:11px">0%</div></div></div>
        <div id="otaStatus" class="small mt-2 text-center"></div>
    </div>
</div>

<div class="text-center small" style="padding:12px;color:#4a5568">EAS Master v2.5.3</div>

</div>

<script>
let updateInterval = null;
let currentMode = 2;



function manualRaise(target) {
    let duration = document.getElementById('manualDuration').value;
    fetch('/manual?cmd=RAISE&target=' + target + '&duration=' + duration)
        .then(() => showToast('⬆️ Подъем ' + target + ' на ' + duration + ' сек'));
}

function manualLower(target) {
    let duration = document.getElementById('manualDuration').value;
    fetch('/manual?cmd=LOWER&target=' + target + '&duration=' + duration)
        .then(() => showToast('⬇️ Опускание ' + target + ' на ' + duration + ' сек'));
}

function manualStop() {
    fetch('/manual?cmd=STOP')
        .then(() => showToast('🛑 Аварийная остановка'));
}

function manualEqualize(axis) {
    let duration = document.getElementById('manualDuration').value;
    fetch('/manual?cmd=EQUALIZE_' + axis + '&duration=' + duration)
        .then(() => showToast('🔄 Выравнивание ' + axis + ' на ' + duration + ' сек'));
}


function showToast(msg) {
    const toast = document.createElement('div');
    toast.className = 'toast';
    toast.textContent = msg;
    document.body.appendChild(toast);
    setTimeout(() => toast.remove(), 3000);
}

function init() {
    loadTargetsFromEEPROM();
    updateStatus();
    getCurrentOpMode();
    if (updateInterval) clearInterval(updateInterval);
    updateInterval = setInterval(updateStatus, 2000);
    setInterval(getCurrentOpMode, 5000);
}

function updateStatus() {
    fetch('/status')
        .then(r => r.text())
        .then(data => {
            const parts = data.split(',');
            parts.forEach(part => {
                const [key, val] = part.split(':');
                switch(key) {
                    case 'FL': document.getElementById('fl').innerHTML = val; break;
                    case 'FR': document.getElementById('fr').innerHTML = val; break;
                    case 'RL': document.getElementById('rl').innerHTML = val; break;
                    case 'RR': document.getElementById('rr').innerHTML = val; break;
                    case 'RAW_FL': document.getElementById('rawFL').innerHTML = val; break;
                    case 'RAW_FR': document.getElementById('rawFR').innerHTML = val; break;
                    case 'RAW_RL': document.getElementById('rawRL').innerHTML = val; break;
                    case 'RAW_RR': document.getElementById('rawRR').innerHTML = val; break;
                    case 'PRESSURE': document.getElementById('pressure').innerHTML = parseFloat(val).toFixed(1); break;
                    case 'COMPRESSOR_STATE': updateCompressorBadge(val); break;
                    case 'COMPRESSOR_RUNTIME': document.getElementById('compressorRuntime').innerHTML = val; break;
                    case 'COMPRESSOR_LEAK': if(val=='YES') document.getElementById('leakRow').style.display='flex'; break;
                    case 'SLAVE_WIFI': updateSlaveWifiBadge(val); break;
                    case 'SLAVE_OTA': updateSlaveOtaBadge(val); break;
                    case 'SLAVE_WIFI_TIMEOUT': document.getElementById('slaveTimeout').innerHTML = val; break;
                    case 'ERROR': if(val!='NO') showError(val); break;
                    case 'VERSION': document.getElementById('version').innerHTML = val; break;
                    case 'HEIGHT_MODE': updateModeButtons(parseInt(val)); break;
                    case 'IS_LEVELING': updateLevelingDisplay(val); break;
                    case 'ENGINE_RUNNING': updateEngineStatus(val); break;
                    case 'ENGINE_RPM': document.getElementById('engineRpm').innerHTML = val + ' об/мин'; break;
                    case 'VEHICLE_SPEED': document.getElementById('vehicleSpeed').innerHTML = parseFloat(val).toFixed(1); break;
                    case 'VEHICLE_MOVING': updateVehicleMoving(val); break;
                    case 'VALVE_FL': updateValveIndicator('FL', val); break;
                    case 'VALVE_FR': updateValveIndicator('FR', val); break;
                    case 'VALVE_RL': updateValveIndicator('RL', val); break;
                    case 'VALVE_RR': updateValveIndicator('RR', val); break;
                    case 'VALVE_IN': updateValveIndicator('IN', val); break;
                    case 'VALVE_OUT': updateValveIndicator('OUT', val); break;
                }
            });
        })
        .catch(err => console.error(err));
}

function updateEngineStatus(state) {
    const el = document.getElementById('engineStatus');
    const blockEl = document.getElementById('systemBlocked');
    if(state == 'YES') {
        el.innerHTML = 'РАБОТАЕТ';
        el.className = 'badge engine-on';
        blockEl.innerHTML = 'АКТИВНА';
        blockEl.className = 'badge ok';
    } else {
        el.innerHTML = 'ОСТАНОВЛЕН';
        el.className = 'badge engine-off';
        blockEl.innerHTML = 'ЗАБЛОКИРОВАНА';
        blockEl.className = 'badge warn';
    }
}

function updateVehicleMoving(state) {
    const el = document.getElementById('vehicleMoving');
    if(state == 'YES') {
        el.innerHTML = '🚗 ДВИЖЕТСЯ';
        el.style.color = '#f39c12';
    } else {
        el.innerHTML = '🅿️ СТОИТ';
        el.style.color = '#2e7d32';
    }
}

function updateCompressorBadge(state) {
    const el = document.getElementById('compressorState');
    const states = {
        'RUNNING': {class:'on', text:'РАБОТАЕТ'},
        'READY': {class:'ok', text:'ГОТОВ'},
        'ERROR': {class:'error', text:'ОШИБКА'},
        'LEAK': {class:'error', text:'УТЕЧКА'},
        'OVERHEAT': {class:'warn', text:'ПЕРЕГРЕВ'},
        'DISCONNECTED': {class:'off', text:'НЕТ СВЯЗИ'}
    };
    const s = states[state] || states['DISCONNECTED'];
    el.className = 'badge ' + s.class;
    el.innerHTML = s.text;
}

function updateSlaveWifiBadge(state) {
    const el = document.getElementById('slaveWifi');
    if(state == 'ON') {
        el.className = 'badge on';
        el.innerHTML = 'ВКЛЮЧЕН';
    } else {
        el.className = 'badge off';
        el.innerHTML = 'ВЫКЛЮЧЕН';
    }
}

function updateSlaveOtaBadge(state) {
    const el = document.getElementById('slaveOta');
    if(state == 'ACTIVE') {
        el.className = 'badge warn';
        el.innerHTML = 'АКТИВЕН';
    } else {
        el.className = 'badge off';
        el.innerHTML = 'НЕАКТИВЕН';
    }
}

function updateValveIndicator(valve, state) {
    const isOn = state === '1';
    const span = document.getElementById('valve' + valve);
    const txt = document.getElementById('valve' + valve + 'txt');
    if(span) span.className = 'valve-status ' + (isOn ? 'on' : 'off');
    if(txt) txt.innerHTML = isOn ? 'открыт' : 'закрыт';
}

function updateModeButtons(mode) {
    currentMode = mode;
    document.querySelectorAll('.btn-mode').forEach((btn, i) => {
        if(i == mode) btn.classList.add('active');
        else btn.classList.remove('active');
    });
}

function updateLevelingDisplay(val) {
    const isLeveling = (val == '1');
    const statusDiv = document.getElementById('levelingStatus');
    if(isLeveling) {
        statusDiv.style.display = 'block';
    } else {
        statusDiv.style.display = 'none';
        document.getElementById('levelingBar').style.width = '0%';
        document.getElementById('levelingProgress').innerHTML = '0';
    }
}

function showError(msg) {
    const card = document.getElementById('errorCard');
    const errSpan = document.getElementById('errorMsg');
    errSpan.innerHTML = msg;
    card.style.display = 'block';
    setTimeout(() => card.style.display = 'none', 10000);
}

function setOpMode(mode) {
    fetch('/set_op_mode?mode=' + mode)
        .then(() => {
            const modeSpan = document.getElementById('currentOpMode');
            if(mode === 'real') {
                modeSpan.innerHTML = 'РЕАЛЬНЫЙ';
                modeSpan.className = 'badge ok';
                showToast('🔧 Режим: РЕАЛЬНЫЙ');
            } else {
                modeSpan.innerHTML = 'СИМУЛЯЦИЯ';
                modeSpan.className = 'badge sim';
                showToast('🖥️ Режим: СИМУЛЯЦИЯ');
            }
        });
}

function getCurrentOpMode() {
    fetch('/pid_status')
        .then(r => r.text())
        .then(data => {
            const parts = data.split(',');
            parts.forEach(part => {
                const [key, val] = part.split(':');
                if(key === 'MODE') {
                    const modeSpan = document.getElementById('currentOpMode');
                    if(val === 'REAL') {
                        modeSpan.innerHTML = 'РЕАЛЬНЫЙ';
                        modeSpan.className = 'badge ok';
                    } else {
                        modeSpan.innerHTML = 'СИМУЛЯЦИЯ';
                        modeSpan.className = 'badge sim';
                    }
                }
            });
        });
}

function startSimTest(testNum) {
    fetch('/sim_start?test=' + testNum)
        .then(() => {
            showToast('🧪 Тест ' + testNum + ' запущен');
            setOpMode('sim');
        });
}

function setMode(mode) {
    fetch('/set_mode?mode=' + mode)
        .then(() => updateStatus());
}

function autoLevel() {
    fetch('/auto_level?mode=' + currentMode)
        .then(() => updateStatus());
}

function stopLeveling() {
    fetch('/stop_leveling')
        .then(() => updateStatus());
}

function testValve(valve) {
    fetch('/cmd?c=TEST:' + valve)
        .then(() => setTimeout(updateStatus, 1000));
}

function closeAllValves() {
    fetch('/cmd?c=STOP:ALL')
        .then(() => setTimeout(updateStatus, 500));
}

function emergencyStop() {
    if(confirm('АВАРИЙНАЯ ОСТАНОВКА? Компрессор и клапаны будут отключены.')) {
        fetch('/cmd?c=EMERGENCY')
            .then(() => setTimeout(updateStatus, 500));
    }
}

function slaveWifiOn() {
    fetch('/wifi_cmd?cmd=SLAVE_WIFI_ON')
        .then(() => showToast('📡 Команда: Включить WiFi на компрессоре'));
}

function slaveWifiOff() {
    fetch('/wifi_cmd?cmd=SLAVE_WIFI_OFF')
        .then(() => showToast('📴 Команда: Выключить WiFi на компрессоре'));
}

function slaveWifiStatus() {
    fetch('/wifi_cmd?cmd=SLAVE_WIFI_STATUS')
        .then(() => {
            showToast('🔄 Запрос статуса WiFi');
            setTimeout(updateStatus, 500);
        });
}

function updatePID() {
    const kp = document.getElementById('kp').value;
    const ki = document.getElementById('ki').value;
    const kd = document.getElementById('kd').value;
    const tau = document.getElementById('tau').value;
    
    fetch('/pid?param=0&value=' + kp)
        .then(() => fetch('/pid?param=1&value=' + ki))
        .then(() => fetch('/pid?param=2&value=' + kd))
        .then(() => fetch('/pid?param=3&value=' + tau))
        .then(() => {
            document.getElementById('pidStatus').innerHTML = 'Kp='+kp+' Ki='+ki+' Kd='+kd+' Tau='+tau;
            showToast('✅ ПИД параметры сохранены');
        });
}

function resetPID() {
    document.getElementById('kp').value = '2.0';
    document.getElementById('ki').value = '0.1';
    document.getElementById('kd').value = '0.5';
    document.getElementById('tau').value = '500';
    updatePID();
}

function loadTargetsFromEEPROM() {
    fetch('/eeprom/get')
        .then(r => r.text())
        .then(data => {
            if(data.startsWith('EEPROM:')) {
                const vals = data.substring(7).split(',');
                for(let i=0; i<4; i++) {
                    const fl = vals.find(v => v.startsWith('FL'+i));
                    if(fl) document.getElementById('target'+i).value = fl.split(':')[1];
                }
            }
        });
}

function saveTargets() {
    const targets = {
        access: parseInt(document.getElementById('target0').value),
        highway: parseInt(document.getElementById('target1').value),
        normal: parseInt(document.getElementById('target2').value),
        offroad: parseInt(document.getElementById('target3').value)
    };
    fetch('/save_targets', {
        method: 'POST',
        headers: {'Content-Type': 'application/json'},
        body: JSON.stringify(targets)
    }).then(() => {
        showToast('✅ Целевые высоты сохранены');
        loadTargetsFromEEPROM();
    });
}

function calibrateAll(type) {
    const cmd = (type === 'MIN') ? 'ALL_MIN' : 'ALL_MAX';
    const height = (type === 'MIN') ? 405 : 510;
    
    if(confirm(`Калибровка ${type} (${height} мм)?\nУбедитесь, что подвеска в ${type} положении.`)) {
        fetch('/calibrate?cmd=' + cmd)
            .then(r => r.text())
            .then(response => {
                showToast('✅ ' + response);
                setTimeout(updateStatus, 500);
            });
    }
}

function restartSystem() {
    if(confirm('Перезагрузить контроллер?')) {
        fetch('/restart');
        showToast('🔄 Перезагрузка...');
        setTimeout(() => { window.location.reload(); }, 5000);
    }
}

function startOTA() {
    const file = document.getElementById('firmwareFile').files[0];
    if(!file) { alert('Выберите файл прошивки (.bin)'); return; }
    
    const formData = new FormData();
    formData.append('firmware', file);
    const xhr = new XMLHttpRequest();
    
    document.getElementById('otaProgress').classList.remove('hidden');
    xhr.upload.onprogress = (e) => {
        if(e.lengthComputable) {
            const pct = Math.round((e.loaded/e.total)*100);
            document.getElementById('otaBar').style.width = pct+'%';
            document.getElementById('otaBar').innerHTML = pct+'%';
        }
    };
    xhr.onload = () => {
        document.getElementById('otaStatus').innerHTML = '✅ Загрузка завершена, перезагрузка...';
        showToast('✅ OTA завершена, перезагрузка');
        setTimeout(() => window.location.reload(), 5000);
    };
    xhr.onerror = () => {
        document.getElementById('otaStatus').innerHTML = '❌ Ошибка загрузки';
        document.getElementById('otaProgress').classList.add('hidden');
    };
    xhr.open('POST', '/update');
    xhr.send(formData);
}

function toggleSection(section) {
    const el = document.getElementById(section + 'Section');
    const icon = event.currentTarget.querySelector('.collapse-icon');
    if(el.classList.contains('hidden')) {
        el.classList.remove('hidden');
        icon.innerHTML = '▼';
    } else {
        el.classList.add('hidden');
        icon.innerHTML = '▶';
    }
}

init();
</script>
</body>
</html>
)rawliteral";

void handleRoot() {
    if (!checkRateLimit()) {
        server.send(429, "text/plain", "Too Many Requests");
        return;
    }
    enableCORS();
    server.send_P(200, "text/html", HTML_PAGE);
}

void handleStatus() {
    if (!checkRateLimit()) {
        server.send(429, "text/plain", "Too Many Requests");
        return;
    }
    enableCORS();
    
    String status = "VERSION:" + sys.version +
                    ",FL:" + String(sys.height_fl) + 
                    ",FR:" + String(sys.height_fr) + 
                    ",RL:" + String(sys.height_rl) + 
                    ",RR:" + String(sys.height_rr) +
                    ",RAW_FL:" + String(sys.sensor_raw_fl) + 
                    ",RAW_FR:" + String(sys.sensor_raw_fr) + 
                    ",RAW_RL:" + String(sys.sensor_raw_rl) + 
                    ",RAW_RR:" + String(sys.sensor_raw_rr) +
                    ",HEIGHT_MODE:" + String(sys.height_mode) +
                    ",PRESSURE:" + String(sys.pressure, 1) +
                    ",COMPRESSOR_STATE:" + sys.compressor_status +
                    ",COMPRESSOR_RUNTIME:" + String(sys.compressorRuntime) +
                    ",COMPRESSOR_LEAK:" + String(sys.compressor_leak ? "YES" : "NO") +
                    ",SLAVE_WIFI:" + String(sys.slave_wifi_enabled ? "ON" : "OFF") +
                    ",SLAVE_OTA:" + String(sys.slave_ota_mode ? "ACTIVE" : "INACTIVE") +
                    ",SLAVE_WIFI_TIMEOUT:" + String(sys.slave_wifi_timeout) +
                    ",ERROR:" + String(sys.error_state ? sys.error_message : "NO") +
                    ",IS_LEVELING:" + String(isLeveling ? "1" : "0") +
                    ",ENGINE_RUNNING:" + String(engineRunning ? "YES" : "NO") +
                    ",ENGINE_RPM:" + String(engineRPM) +
                    ",VEHICLE_SPEED:" + String(vehicleSpeed, 1) +
                    ",VEHICLE_MOVING:" + String(vehicleMoving ? "YES" : "NO") +
                    ",VALVE_FL:" + String(sys.valve_fl ? "1" : "0") +
                    ",VALVE_FR:" + String(sys.valve_fr ? "1" : "0") +
                    ",VALVE_RL:" + String(sys.valve_rl ? "1" : "0") +
                    ",VALVE_RR:" + String(sys.valve_rr ? "1" : "0") +
                    ",VALVE_IN:" + String(sys.valve_in ? "1" : "0") +
                    ",VALVE_OUT:" + String(sys.valve_out ? "1" : "0") +
                    ",STA_IP:" + WiFi.localIP().toString() +
                    ",AP_IP:" + WiFi.softAPIP().toString();
    
    server.send(200, "text/plain", status);
}

void handleCompressor() {
    if (!checkRateLimit()) { server.send(429, "text/plain", "Too Many Requests"); return; }
    enableCORS();
    if (server.hasArg("cmd")) {
        String command = server.arg("cmd");
        if (command == "START") { uartComm.startCompressor(); server.send(200, "text/plain", "Компрессор запущен"); }
        else if (command == "STOP") { uartComm.stopCompressor(); server.send(200, "text/plain", "Компрессор остановлен"); }
        else if (command == "EMERGENCY_STOP") { uartComm.emergencyStop(); server.send(200, "text/plain", "Аварийная остановка"); }
        else { server.send(400, "text/plain", "Неизвестная команда"); }
    } else { server.send(400, "text/plain", "Нет команды"); }
}

void handleCmd() {
    if (!checkRateLimit()) { 
        server.send(429, "text/plain", "Too Many Requests"); 
        return; 
    }
    enableCORS();
    
    if (server.hasArg("c")) {
        String command = server.arg("c");
        
        if (command == "EMERGENCY") { 
            emergencyStop(); 
            server.send(200, "text/plain", "EMERGENCY STOP"); 
        }
else if (command == "STOP:ALL") {
    closeAllValvesHard();
    manualOp.active = false;
    server.send(200, "text/plain", "ALL VALVES CLOSED");
}
        else if (command == "VENT:ALL") { 
            ventAllValves(); 
            server.send(200, "text/plain", "VENTING ALL"); 
        }
        else if (command.startsWith("TEST:")) { 
            String valve = command.substring(5);
            
            if (currentValveCommand.active) {
                closeAllValvesForced();
                currentValveCommand.active = false;
                delay(50);
            }
            
            testValve(valve);
            
            currentValveCommand.target = valve;
            currentValveCommand.startTime = millis();
            currentValveCommand.duration = 5000;
            currentValveCommand.active = true;
            
            logBothf("[%lu ms] 🔧 ТЕСТ: %s открыт на 5 секунд\n", millis(), valve.c_str());
            server.send(200, "text/plain", "TESTING " + valve + " for 5 seconds"); 
        }
        else { 
            server.send(200, "text/plain", "UNKNOWN_CMD"); 
        }
    } else { 
        server.send(400, "text/plain", "NO_COMMAND"); 
    }
}

static bool   otaError        = false;
static String otaErrorMessage = "";

void handleUpload() {
    logBothf("🟢 handleUpload CALLED status=%d size=%u\n", 
                  server.upload().status, server.upload().currentSize);
    HTTPUpload& upload = server.upload();

    if (upload.status == UPLOAD_FILE_START) {
        otaError = false;
        otaErrorMessage = "";

        String filename = upload.filename;
        if (!filename.endsWith(".bin")) {
            otaError = true;
            otaErrorMessage = "Invalid file type (need .bin)";
            logBoth("❌ OTA: " + otaErrorMessage);
            return;
        }

        logBothf("\n📤 OTA Start: %s\n", filename.c_str());
        if (!Update.begin(UPDATE_SIZE_UNKNOWN)) {
            otaError = true;
            otaErrorMessage = "Update.begin failed: " + String(Update.errorString());
            logBoth("❌ " + otaErrorMessage);
            return;
        }
        logBoth("✅ Update.begin OK");
    }
    else if (upload.status == UPLOAD_FILE_WRITE) {
        if (otaError) return;

        size_t written = Update.write(upload.buf, upload.currentSize);
        if (written != upload.currentSize) {
            otaError = true;
            otaErrorMessage = "Update.write failed: " + String(Update.errorString());
            logBoth("❌ " + otaErrorMessage);
            Update.abort();
            return;
        }
        esp_task_wdt_reset();
    }
    else if (upload.status == UPLOAD_FILE_END) {
        if (otaError) {
            logBoth("❌ OTA aborted: " + otaErrorMessage);
            return;
        }
        if (!Update.end(true)) {
            otaError = true;
            otaErrorMessage = "Update.end failed: " + String(Update.errorString());
            logBoth("❌ " + otaErrorMessage);
            return;
        }
        logBoth("✅ Update success! Waiting for final handler...");
    }
}

void handleUpdate() {
    if (!checkRateLimit()) { server.send(429, "text/plain", "Too Many Requests"); return; }
    enableCORS();

    if (server.method() == HTTP_OPTIONS) {
        server.send(200, "text/plain", "");
        return;
    }

    server.sendHeader("Connection", "close");

    if (otaError) {
        server.send(500, "text/plain", "OTA failed: " + otaErrorMessage);
        otaError = false;
        otaErrorMessage = "";
        return;
    }

    server.send(200, "text/plain", "OTA Update Success! Rebooting...");
    logBoth("🔄 Rebooting after OTA...");
    delay(1000);
    ESP.restart();
}

void handleRestart() {
    if (!checkRateLimit()) { server.send(429, "text/plain", "Too Many Requests"); return; }
    enableCORS();
    server.send(200, "text/plain", "Restarting...");
    logBoth("Manual restart");
    delay(1000);
    ESP.restart();
}

void handleCheckUpdate() {
    if (!checkRateLimit()) { server.send(429, "text/plain", "Too Many Requests"); return; }
    enableCORS();
    String response = "Версия: " + sys.version + "\nСтатус: Актуально";
    server.send(200, "text/plain", response);
}

void handleGetEEPROM() {
    if (!checkRateLimit()) { server.send(429, "text/plain", "Too Many Requests"); return; }
    enableCORS();
    String eepromData = "EEPROM:";
    eepromData += "FL0:" + String(sys.saved_fl[0]) + ",";
    eepromData += "FL1:" + String(sys.saved_fl[1]) + ",";
    eepromData += "FL2:" + String(sys.saved_fl[2]) + ",";
    eepromData += "FL3:" + String(sys.saved_fl[3]) + ",";
    eepromData += "FR0:" + String(sys.saved_fr[0]) + ",";
    eepromData += "FR1:" + String(sys.saved_fr[1]) + ",";
    eepromData += "FR2:" + String(sys.saved_fr[2]) + ",";
    eepromData += "FR3:" + String(sys.saved_fr[3]) + ",";
    eepromData += "RL0:" + String(sys.saved_rl[0]) + ",";
    eepromData += "RL1:" + String(sys.saved_rl[1]) + ",";
    eepromData += "RL2:" + String(sys.saved_rl[2]) + ",";
    eepromData += "RL3:" + String(sys.saved_rl[3]) + ",";
    eepromData += "RR0:" + String(sys.saved_rr[0]) + ",";
    eepromData += "RR1:" + String(sys.saved_rr[1]) + ",";
    eepromData += "RR2:" + String(sys.saved_rr[2]) + ",";
    eepromData += "RR3:" + String(sys.saved_rr[3]);
    server.send(200, "text/plain", eepromData);
}

void handleSetEEPROM() {
    if (!checkRateLimit()) { server.send(429, "text/plain", "Too Many Requests"); return; }
    enableCORS();
    if (server.hasArg("mode") && server.hasArg("wheel") && server.hasArg("height")) {
        int mode = server.arg("mode").toInt();
        String wheel = server.arg("wheel");
        int height = server.arg("height").toInt();
        if (mode < 0 || mode > 3) { server.send(400, "text/plain", "INVALID_MODE"); return; }
        height = constrain(height, MIN_HEIGHT, MAX_HEIGHT);
        if (wheel == "FL") { sys.saved_fl[mode] = height; eepromDataChanged = true; }
        else if (wheel == "FR") { sys.saved_fr[mode] = height; eepromDataChanged = true; }
        else if (wheel == "RL") { sys.saved_rl[mode] = height; eepromDataChanged = true; }
        else if (wheel == "RR") { sys.saved_rr[mode] = height; eepromDataChanged = true; }
        else { server.send(400, "text/plain", "INVALID_WHEEL"); return; }
        saveEEPROMDataIfNeeded();
        server.send(200, "text/plain", "EEPROM_UPDATED");
    } else { server.send(400, "text/plain", "BAD_REQUEST"); }
}

void handleCalibrate() {
    if (!checkRateLimit()) {
        server.send(429, "text/plain", "Too Many Requests");
        return;
    }
    enableCORS();
    
    if (server.hasArg("cmd")) {
        String command = server.arg("cmd");
        
        if (command == "ALL_MIN") {
            calibrateAllSensors(-1, MIN_HEIGHT);
            server.send(200, "text/plain", "ALL MIN calibrated (height=" + String(MIN_HEIGHT) + "mm)");
        }
        else if (command == "ALL_MAX") {
            calibrateAllSensors(-1, MAX_HEIGHT);
            server.send(200, "text/plain", "ALL MAX calibrated (height=" + String(MAX_HEIGHT) + "mm)");
        }
        else {
            server.send(400, "text/plain", "UNKNOWN_COMMAND");
        }
    } else {
        server.send(400, "text/plain", "NO_COMMAND");
    }
}

void handleDebug() {
    if (!checkRateLimit()) { server.send(429, "text/plain", "Too Many Requests"); return; }
    enableCORS();
    String debugInfo = "ESP32 EAS Master Debug\n";
    debugInfo += "WiFi Status: " + String(WiFi.status()) + "\n";
    debugInfo += "Connected Clients: " + String(WiFi.softAPgetStationNum()) + "\n";
    debugInfo += "Free Heap: " + String(ESP.getFreeHeap()) + " bytes\n";
    debugInfo += "Uptime: " + String(millis() / 1000) + " seconds\n";
    debugInfo += "IP: " + WiFi.softAPIP().toString() + "\n";
    debugInfo += "Engine: " + String(engineRunning ? "RUNNING" : "OFF") + " RPM=" + String(engineRPM) + "\n";
    debugInfo += "Speed: " + String(vehicleSpeed, 1) + " km/h, Moving=" + String(vehicleMoving ? "YES" : "NO") + "\n";
    debugInfo += "Compressor: " + sys.compressor_status + "\n";
    debugInfo += "Pressure: " + String(sys.pressure, 1) + " bar\n";
    debugInfo += "Current Mode: " + String(sys.height_mode) + "\n";
    debugInfo += "Op Mode: " + String(operatingMode == MODE_REAL ? "REAL" : "SIM") + "\n";
    server.send(200, "text/plain", debugInfo);
}

void handleTest() {
    if (!checkRateLimit()) { server.send(429, "text/plain", "Too Many Requests"); return; }
    enableCORS();
    server.send(200, "text/html", "<html><body><h1>EAS Master Test</h1><p>System OK</p></body></html>");
}

void handleSetMode() {
    if (!checkRateLimit()) { server.send(429, "text/plain", "Too Many Requests"); return; }
    enableCORS();
    if (server.hasArg("mode")) {
        int mode = server.arg("mode").toInt();
        if (mode >= 0 && mode <= 3) {
            sys.height_mode = mode;
            saveLastMode(mode);
            updatePositionLEDs();
            startAutoLevel(mode);
            server.send(200, "text/plain", "Режим изменен");
        } else { server.send(400, "text/plain", "Неверный режим"); }
    } else { server.send(400, "text/plain", "Нет параметра mode"); }
}

void handleSaveTargets() {
    if (!checkRateLimit()) { server.send(429, "text/plain", "Too Many Requests"); return; }
    enableCORS();
    if (server.hasArg("plain")) {
        String json = server.arg("plain");
        int access = extractJsonValue(json, "access");
        int highway = extractJsonValue(json, "highway");
        int normal = extractJsonValue(json, "normal");
        int offroad = extractJsonValue(json, "offroad");
        
        access = constrain(access, MIN_HEIGHT, MAX_HEIGHT);
        highway = constrain(highway, MIN_HEIGHT, MAX_HEIGHT);
        normal = constrain(normal, MIN_HEIGHT, MAX_HEIGHT);
        offroad = constrain(offroad, MIN_HEIGHT, MAX_HEIGHT);
        
        for (int i = 0; i < 4; i++) {
            if (i == 0) {
                sys.saved_fl[i] = access; sys.saved_fr[i] = access;
                sys.saved_rl[i] = access; sys.saved_rr[i] = access;
            } else if (i == 1) {
                sys.saved_fl[i] = highway; sys.saved_fr[i] = highway;
                sys.saved_rl[i] = highway; sys.saved_rr[i] = highway;
            } else if (i == 2) {
                sys.saved_fl[i] = normal; sys.saved_fr[i] = normal;
                sys.saved_rl[i] = normal; sys.saved_rr[i] = normal;
            } else if (i == 3) {
                sys.saved_fl[i] = offroad; sys.saved_fr[i] = offroad;
                sys.saved_rl[i] = offroad; sys.saved_rr[i] = offroad;
            }
        }
        eepromDataChanged = true;
        saveEEPROMDataIfNeeded();
        server.send(200, "text/plain", "Целевые высоты сохранены");
    } else { server.send(400, "text/plain", "Нет данных"); }
}

int extractJsonValue(String json, String key) {
    String searchKey = "\"" + key + "\"";
    int keyIndex = json.indexOf(searchKey);
    if (keyIndex == -1) return -1;
    
    int colonIndex = json.indexOf(":", keyIndex);
    if (colonIndex == -1) return -1;
    
    int valueStart = colonIndex + 1;
    while (valueStart < json.length() && json.charAt(valueStart) == ' ') valueStart++;
    
    // Проверяем отрицательные числа
    bool isNegative = false;
    if (json.charAt(valueStart) == '-') {
        isNegative = true;
        valueStart++;
    }
    
    int valueEnd = valueStart;
    while (valueEnd < json.length() && (isDigit(json.charAt(valueEnd)) || json.charAt(valueEnd) == '.')) {
        valueEnd++;
    }
    
    if (valueStart < valueEnd) {
        int value = json.substring(valueStart, valueEnd).toInt();
        return isNegative ? -value : value;
    }
    return -1;
}

void handleAutoLevel() {
    if (!checkRateLimit()) { server.send(429, "text/plain", "Too Many Requests"); return; }
    enableCORS();
    if (server.hasArg("mode")) {
        int mode = server.arg("mode").toInt();
        startAutoLevel(mode);
        server.send(200, "text/plain", "Автовыравнивание запущено");
    } else { server.send(400, "text/plain", "Нет параметра mode"); }
}

void handleStopLeveling() {
    if (!checkRateLimit()) { server.send(429, "text/plain", "Too Many Requests"); return; }
    enableCORS();
    stopAutoLevel();
    server.send(200, "text/plain", "Автовыравнивание остановлено");
}

void handleWifiCommand() {
    if (!checkRateLimit()) { server.send(429, "text/plain", "Too Many Requests"); return; }
    enableCORS();
    if (server.hasArg("cmd")) {
        String command = server.arg("cmd");
        if (command == "SLAVE_WIFI_ON") { uartComm.wifiOn(); server.send(200, "text/plain", "Команда включения WiFi отправлена на Slave"); }
        else if (command == "SLAVE_WIFI_OFF") { uartComm.wifiOff(); server.send(200, "text/plain", "Команда выключения WiFi отправлена на Slave"); }
        else if (command == "SLAVE_WIFI_STATUS") { uartComm.requestWifiStatus(); server.send(200, "text/plain", "Запрос статуса WiFi отправлен на Slave"); }
        else { server.send(400, "text/plain", "Неизвестная WiFi команда"); }
    } else { server.send(400, "text/plain", "Нет команды"); }
}

void handlePIDUpdate() {
    if (!checkRateLimit()) { server.send(429, "text/plain", "Too Many Requests"); return; }
    enableCORS();
    if (server.hasArg("param") && server.hasArg("value")) {
        int param = server.arg("param").toInt();
        float value = server.arg("value").toFloat();
        switch(param) {
            case 0: pidFL.Kp = value; pidFR.Kp = value; pidRL.Kp = value; pidRR.Kp = value; pidSettings.Kp = value; break;
            case 1: pidFL.Ki = value; pidFR.Ki = value; pidRL.Ki = value; pidRR.Ki = value; pidSettings.Ki = value; break;
            case 2: pidFL.Kd = value; pidFR.Kd = value; pidRL.Kd = value; pidRR.Kd = value; pidSettings.Kd = value; break;
            case 3: sim.timeConstant = value; pidSettings.timeConstant = value; break;
        }
        preferences.begin("eas-pid", false);
        preferences.putFloat("kp", pidSettings.Kp);
        preferences.putFloat("ki", pidSettings.Ki);
        preferences.putFloat("kd", pidSettings.Kd);
        preferences.putFloat("tau", pidSettings.timeConstant);
        preferences.end();
        server.send(200, "text/plain", "OK");
    } else { server.send(400, "text/plain", "Missing parameters"); }
}

void handleSetOperationMode() {
    if (!checkRateLimit()) { server.send(429, "text/plain", "Too Many Requests"); return; }
    enableCORS();
    if (server.hasArg("mode")) {
        String mode = server.arg("mode");
        if (mode == "real") {
            operatingMode = MODE_REAL;
            logBoth("🔧 Режим: РЕАЛЬНЫЙ");
            server.send(200, "text/plain", "Mode set to REAL");
        } else if (mode == "sim") {
            operatingMode = MODE_SIMULATE;
            logBoth("🖥️ Режим: СИМУЛЯЦИЯ");
            server.send(200, "text/plain", "Mode set to SIMULATION");
        } else {
            server.send(400, "text/plain", "Invalid mode");
        }
    } else {
        server.send(400, "text/plain", "Missing mode");
    }
}

void handleSimStart() {
    if (!checkRateLimit()) { server.send(429, "text/plain", "Too Many Requests"); return; }
    enableCORS();
    lastTestTime = millis();
    
    if (operatingMode == MODE_SIMULATE) {
        int targetFL = sys.saved_fl[targetMode];
        int targetFR = sys.saved_fr[targetMode];
        int targetRL = sys.saved_rl[targetMode];
        int targetRR = sys.saved_rr[targetMode];
        
        // ========== СБРОС ФЛАГОВ КЛАПАНОВ ==========
        sys.valve_fl = false;
        sys.valve_fr = false;
        sys.valve_rl = false;
        sys.valve_rr = false;
        sys.valve_in = false;
        sys.valve_out = false;
        
        // Сброс активных импульсов
        for (int i = 0; i < 4; i++) {
            activePulses[i].active = false;
        }

        // ========== ТЕСТОВЫЕ СЦЕНАРИИ ==========
        int testType = 0;
        if (server.hasArg("test")) {
            testType = server.arg("test").toInt();
        }
        
        switch(testType) {
            case 1:
                sim.heightFL = targetFL;
                sim.heightFR = targetFR;
                sim.heightRL = targetRL + 25;
                sim.heightRR = targetRR - 15;
                logBoth("🧪 ТЕСТ 1: Перекос на задней оси (RL выше, RR ниже)");
                break;
                
            case 2:
                sim.heightFL = targetFL + 20;
                sim.heightFR = targetFR - 20;
                sim.heightRL = targetRL;
                sim.heightRR = targetRR;
                logBoth("🧪 ТЕСТ 2: Перекос на передней оси (FL выше, FR ниже)");
                break;
                
            case 3:
                sim.heightFL = targetFL + 15;
                sim.heightFR = targetFR - 10;
                sim.heightRL = targetRL + 25;
                sim.heightRR = targetRR - 15;
                logBoth("🧪 ТЕСТ 3: Перекос на обеих осях");
                break;
                
            case 4:
                sim.heightFL = targetFL - 15;
                sim.heightFR = targetFR - 5;
                sim.heightRL = targetRL - 20;
                sim.heightRR = targetRR - 8;
                logBoth("🧪 ТЕСТ 4: Неравномерный подъем (одно колесо отстает)");
                break;
                
            case 5:
                sim.heightFL = targetFL - 12;
                sim.heightFR = targetFR + 8;
                sim.heightRL = targetRL - 18;
                sim.heightRR = targetRR + 5;
                logBoth("🧪 ТЕСТ 5: Все колеса на разных высотах");
                break;
                
            default:
                sim.heightFL = constrain(targetFL - random(15, 30), MIN_HEIGHT, MAX_HEIGHT);
                sim.heightFR = constrain(targetFR + random(15, 30), MIN_HEIGHT, MAX_HEIGHT);
                sim.heightRL = constrain(targetRL - random(10, 25), MIN_HEIGHT, MAX_HEIGHT);
                sim.heightRR = constrain(targetRR + random(10, 25), MIN_HEIGHT, MAX_HEIGHT);
                logBoth("🚀 Запуск теста ПИД в симуляции (случайный разброс)");
                break;
        }
        
        sim.heightFL = constrain(sim.heightFL, MIN_HEIGHT, MAX_HEIGHT);
        sim.heightFR = constrain(sim.heightFR, MIN_HEIGHT, MAX_HEIGHT);
        sim.heightRL = constrain(sim.heightRL, MIN_HEIGHT, MAX_HEIGHT);
        sim.heightRR = constrain(sim.heightRR, MIN_HEIGHT, MAX_HEIGHT);
        
        isLeveling = true;
        levelingStartTime = millis();
        pidFL.reset();
        pidFR.reset();
        pidRL.reset();
        pidRR.reset();
        
        logBothf("📊 Начальные высоты: FL=%.0f, FR=%.0f, RL=%.0f, RR=%.0f\n", 
                      sim.heightFL, sim.heightFR, sim.heightRL, sim.heightRR);
        logBothf("📊 Целевые высоты: FL=%d, FR=%d, RL=%d, RR=%d\n", 
                      targetFL, targetFR, targetRL, targetRR);
        
        server.send(200, "text/plain", "Simulation test started");
    } else {
        server.send(400, "text/plain", "Not in simulation mode");
    }
}

void handleGetPIDStatus() {
    if (!checkRateLimit()) { server.send(429, "text/plain", "Too Many Requests"); return; }
    enableCORS();
    String status = "MODE:" + String(operatingMode == MODE_REAL ? "REAL" : "SIM") +
                    ",KP:" + String(pidFL.Kp) +
                    ",KI:" + String(pidFL.Ki) +
                    ",KD:" + String(pidFL.Kd) +
                    ",TAU:" + String(sim.timeConstant) +
                    ",FL:" + String(sim.heightFL) +
                    ",FR:" + String(sim.heightFR) +
                    ",RL:" + String(sim.heightRL) +
                    ",RR:" + String(sim.heightRR);
    server.send(200, "text/plain", status);
}

void debugCompressorStatus() {
    static unsigned long lastDebug = 0;
    if (millis() - lastDebug > 3000) {
        lastDebug = millis();
    }
}

void debugValveStatus() {
    static unsigned long lastDebug = 0;
    if (millis() - lastDebug > 5000) {
        lastDebug = millis();
        logBothf("📊 Valves: FL=%d, FR=%d, RL=%d, RR=%d, IN=%d, OUT=%d\n",
          sys.valve_fl, sys.valve_fr, sys.valve_rl, sys.valve_rr,
          sys.valve_in, sys.valve_out);
    }
}

// ==================== ОБРАБОТКА КНОПОК С АНТИДРЕБЕЗГОМ ====================
void handleButtons() {
    bool btnUpPressed = (digitalRead(BTN_UP) == LOW);
    bool btnDownPressed = (digitalRead(BTN_DOWN) == LOW);
    
    static unsigned long lastUpDebounceTime = 0;
    static unsigned long lastDownDebounceTime = 0;
    static bool lastUpState = HIGH;
    static bool lastDownState = HIGH;
    static bool upProcessed = false;
    static bool downProcessed = false;
    
    const unsigned long DEBOUNCE_DELAY = 50;  // 50 мс антидребезг
    
    // ========== ОБРАБОТКА КНОПКИ UP ==========
    if (btnUpPressed != lastUpState) {
        lastUpDebounceTime = millis();
    }
    
    if ((millis() - lastUpDebounceTime) > DEBOUNCE_DELAY && btnUpPressed != upProcessed) {
// ========== ОБРАБОТКА КНОПКИ UP ==========
if (btnUpPressed && !upProcessed) {
    upProcessed = true;
    
    int newMode = sys.height_mode;
    if (newMode < 3) {
        newMode = newMode + 1;  // следующий режим вверх
    } else {
        newMode = 3;  // уже максимум
    }
    
    if (newMode != sys.height_mode) {
        sys.height_mode = newMode;
        saveLastMode(newMode);
        updatePositionLEDs();
        startAutoLevel(newMode);
        logBothf("🔘 Кнопка UP: режим %d\n", newMode);
    }
} else if (!btnUpPressed) {
            upProcessed = false;
        }
    }
    
    // ========== ОБРАБОТКА КНОПКИ DOWN ==========
    if (btnDownPressed != lastDownState) {
        lastDownDebounceTime = millis();
    }
    
    if ((millis() - lastDownDebounceTime) > DEBOUNCE_DELAY && btnDownPressed != downProcessed) {
 // ========== ОБРАБОТКА КНОПКИ DOWN ==========
if (btnDownPressed && !downProcessed) {
    downProcessed = true;
    
    int newMode = sys.height_mode;
    if (newMode > 0) {
        newMode = newMode - 1;  // предыдущий режим вниз
    } else {
        newMode = 0;  // уже минимум
    }
    
    if (newMode != sys.height_mode) {
        sys.height_mode = newMode;
        saveLastMode(newMode);
        updatePositionLEDs();
        startAutoLevel(newMode);
        logBothf("🔘 Кнопка DOWN: режим %d\n", newMode);
    }
} else if (!btnDownPressed) {
            downProcessed = false;
        }
    }
    
    lastUpState = btnUpPressed;
    lastDownState = btnDownPressed;
}

// ==================== SETUP ====================
void setup() {
    Serial.begin(115200);
    delay(1000);

    WiFi.setSleep(false);
    WiFi.setTxPower(WIFI_POWER_19_5dBm);
    WiFi.softAP(ssid, password);
    // --- STA: подключение к домашней сети ---
    WiFi.begin(home_ssid, home_password);
    Serial.printf("📶 Подключение к '%s'", home_ssid);
    unsigned long startAttempt = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - startAttempt < 10000) {
    delay(500);
    Serial.print(".");
    // esp_task_wdt_reset();
    }


if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("✅ STA подключён, IP: %s\n", WiFi.localIP().toString().c_str());
} else {
    Serial.print("⚠️ STA не подключился (AP работает)");
}
    IPAddress ip = WiFi.softAPIP();
    Serial.print("\n📶 WiFi AP: " + String(ssid) + " IP: " + ip.toString());
    
    server.on("/", handleRoot);
    server.on("/cmd", handleCmd);
    server.on("/status", handleStatus);
    server.on("/update", HTTP_POST, handleUpdate, handleUpload);
    server.on("/update", HTTP_OPTIONS, []() { enableCORS(); server.send(200, "text/plain", ""); });
    server.on("/restart", handleRestart);
    server.on("/check_update", handleCheckUpdate);
    server.on("/eeprom/get", handleGetEEPROM);
    server.on("/eeprom/set", handleSetEEPROM);
    server.on("/calibrate", handleCalibrate);
    server.on("/debug", handleDebug);
    server.on("/test", handleTest);
    server.on("/compressor", handleCompressor);
    server.on("/set_mode", handleSetMode);
    server.on("/save_targets", handleSaveTargets);
    server.on("/auto_level", handleAutoLevel);
    server.on("/stop_leveling", handleStopLeveling);
    server.on("/wifi_cmd", handleWifiCommand);
    server.on("/pid", handlePIDUpdate);
    server.on("/set_op_mode", handleSetOperationMode);
    server.on("/sim_start", handleSimStart);
    server.on("/pid_status", handleGetPIDStatus);
    server.on("/manual", handleManual);
    
    // server.enableCORS(true);
    // server.enableDelay(true);
    server.client().setTimeout(30);
    server.begin();
    
    Serial.print("✅ СЕРВЕР ЗАПУЩЕН");

    telnet.begin(); // Порт по умолчанию 23
    telnetReady = true;
    Serial.print("Telnet сервер запущен. Подключайся: telnet ");
    Serial.print(WiFi.localIP().toString()); // или WiFi.softAPIP().toString()


    
Serial.printf("\n🚀 ЗАПУСК EAS MASTER P38 v%s\n", sys.version.c_str());
Serial.println("📋 Схема подключения:");
Serial.println("   Клапаны: FL=22, FR=18, RL=21, RR=4, IN=19, OUT=23");
Serial.println("   LED режимов: ACC=13, HIGH=12, NORM=27, OFF=26");
Serial.println("   UART: RX=16, TX=17");
Serial.println("   Датчики: FL=32, FR=33, RL=34, RR=35");
    
    initWatchdog();
    randomSeed(analogRead(0));

    for(int i = 0; i < 6; i++) {
        pinMode(VALVE_PINS[i], OUTPUT);
        digitalWrite(VALVE_PINS[i], LOW);
    }
    
    pinMode(BTN_UP, INPUT_PULLUP);
    pinMode(BTN_DOWN, INPUT_PULLUP);
    
    pinMode(LED_ACCESS, OUTPUT);
    pinMode(LED_HIGHWAY, OUTPUT);
    pinMode(LED_NORMAL, OUTPUT);
    pinMode(LED_OFFROAD, OUTPUT);
    
    digitalWrite(LED_ACCESS, LOW);
    digitalWrite(LED_HIGHWAY, LOW);
    digitalWrite(LED_NORMAL, LOW);
    digitalWrite(LED_OFFROAD, LOW);
    
    analogReadResolution(12);
    analogSetAttenuation(ADC_11db);
    analogSetPinAttenuation(SENSOR_FL, ADC_11db);
    analogSetPinAttenuation(SENSOR_FR, ADC_11db);
    analogSetPinAttenuation(SENSOR_RL, ADC_11db);
    analogSetPinAttenuation(SENSOR_RR, ADC_11db);
    
    delay(100);
    
    int testFL = analogRead(SENSOR_FL);
    int testFR = analogRead(SENSOR_FR);
    int testRL = analogRead(SENSOR_RL);
    int testRR = analogRead(SENSOR_RR);
    
    int connectedCount = 0;
    if (testFL > 100 && testFL < 4000) connectedCount++;
    if (testFR > 100 && testFR < 4000) connectedCount++;
    if (testRL > 100 && testRL < 4000) connectedCount++;
    if (testRR > 100 && testRR < 4000) connectedCount++;
    
    if (connectedCount < 4) {
        Serial.print("\n🚨 КРИТИЧЕСКАЯ ОШИБКА: Не все датчики подключены!");
        Serial.printf("   Подключено датчиков: %d из 4\n", connectedCount);
        if (testFL < 100 || testFL > 4000) logBoth("   ❌ FL датчик - ОТСУТСТВУЕТ!");
        if (testFR < 100 || testFR > 4000) logBoth("   ❌ FR датчик - ОТСУТСТВУЕТ!");
        if (testRL < 100 || testRL > 4000) logBoth("   ❌ RL датчик - ОТСУТСТВУЕТ!");
        if (testRR < 100 || testRR > 4000) logBoth("   ❌ RR датчик - ОТСУТСТВУЕТ!");
        Serial.print("   Система не может работать в РЕАЛЬНОМ режиме!");
        Serial.print("   Переключитесь в режим СИМУЛЯЦИИ через веб-интерфейс");
        
        // Короткое мигание без длительных задержек
        for(int i = 0; i < 5; i++) {
            digitalWrite(LED_NORMAL, HIGH);
            delay(50);
            digitalWrite(LED_NORMAL, LOW);
            delay(50);
            esp_task_wdt_reset();  // Кормим watchdog
        }
    }
    
    for(int i = 0; i < 15; i++) {
        sensorBufferFL[i] = testFL;
        sensorBufferFR[i] = testFR;
        sensorBufferRL[i] = testRL;
        sensorBufferRR[i] = testRR;
    }
    
    loadEEPROMData();
    Serial.printf("🔧 Режим по умолчанию: %s\n", operatingMode == MODE_REAL ? "РЕАЛЬНЫЙ" : "СИМУЛЯЦИЯ");
    
    // Загружаем последний режим
    int lastMode = loadLastMode();
    sys.height_mode = lastMode;
    targetMode = lastMode;
    
    preferences.begin("eas-pid", true);
    pidSettings.Kp = preferences.getFloat("kp", 2.0);
    pidSettings.Ki = preferences.getFloat("ki", 0.1);
    pidSettings.Kd = preferences.getFloat("kd", 0.5);
    pidSettings.timeConstant = preferences.getFloat("tau", 500.0);
    preferences.end();
    
    pidFL.init(pidSettings.Kp, pidSettings.Ki, pidSettings.Kd, -100, 100);
    pidFR.init(pidSettings.Kp, pidSettings.Ki, pidSettings.Kd, -100, 100);
    pidRL.init(pidSettings.Kp, pidSettings.Ki, pidSettings.Kd, -100, 100);
    pidRR.init(pidSettings.Kp, pidSettings.Ki, pidSettings.Kd, -100, 100);
    sim.timeConstant = pidSettings.timeConstant;
    
    uartComm.begin();
    
 
    // Короткая индикация запуска (без длительных задержек)
    digitalWrite(LED_NORMAL, HIGH);
    delay(50);
    digitalWrite(LED_HIGHWAY, HIGH);
    delay(50);
    digitalWrite(LED_OFFROAD, HIGH);
    delay(50);
    digitalWrite(LED_ACCESS, HIGH);
    delay(100);
    digitalWrite(LED_ACCESS, LOW);
    digitalWrite(LED_HIGHWAY, LOW);
    digitalWrite(LED_NORMAL, LOW);
    digitalWrite(LED_OFFROAD, LOW);
    
    updatePositionLEDs();
    
    Serial.print("\n✅ СИСТЕМА ГОТОВА");
    Serial.print("🔒 ВСЕ КЛАПАНЫ ЗАКРЫТЫ");
    Serial.print("📡 Поддержка WiFi на Slave: ДА");
    Serial.print("🚗 ДВИГАТЕЛЬ: РАБОТАЕТ (ЗАГЛУШКА)");
    Serial.print("🛑 Регулировка подвески разрешена (имитация работающего двигателя)");
    Serial.printf("🔧 Текущий режим: %d (%s)\n", sys.height_mode, 
                  sys.height_mode == 0 ? "РАЗГРУЗКА" : (sys.height_mode == 1 ? "МАГИСТРАЛЬ" : (sys.height_mode == 2 ? "НОРМА" : "OFFROAD")));
    
    // Если нет датчиков, напоминаем о симуляции
    if (connectedCount < 4) {
        Serial.print("\n⚠️ ВНИМАНИЕ: Нет реальных датчиков!");
        Serial.print("   Переключитесь в режим СИМУЛЯЦИИ через веб-интерфейс");
    }
    
    uartComm.requestStatus();
    uartComm.requestWifiStatus();
}

// ==================== LOOP ====================
void loop() {
    esp_task_wdt_reset();
    
    handleButtons();
    
    server.handleClient();
    uartComm.handleResponses();
    uartComm.updateCompressorStatus();
    uartComm.checkConnectionTimeout();
    if (telnetReady) {
    telnet.loop();
    }   

    static unsigned long lastSensorRead = 0;
    if (millis() - lastSensorRead >= sensorInterval) {
        lastSensorRead = millis();
        updateSensors();
    }
    
    updateSimulation();
    updateValvePulses();

    static unsigned long lastControlAction = 0;
    if (millis() - lastControlAction >= 500) {
        lastControlAction = millis();
        if (isLeveling) {
            advancedLeveling();
        }
    }
    
    updateValveStates();

    static unsigned long lastEqualizeDebug = 0;
    if (levelingState.equalizing && millis() - lastEqualizeDebug > 500) {
        lastEqualizeDebug = millis();
        logBothf("🔍 Equalizing active: FL=%d, FR=%d, RL=%d, RR=%d, IN=%d, OUT=%d\n",
                      sys.valve_fl, sys.valve_fr, sys.valve_rl, sys.valve_rr,
                      sys.valve_in, sys.valve_out);
    }

    autoCompressorControl();
    
    static unsigned long lastTempCheck = 0;
    if (millis() - lastTempCheck > 10000) {
        lastTempCheck = millis();
        float temp = temperatureRead();
        if (temp > 80.0) {
            emergencyStop();
            sys.error_state = true;
            sys.error_message = "OVERHEAT";
        }
    }
    
    // ========== КОНТРОЛЬ РУЧНОГО РЕЖИМА (ТАЙМАУТ) ==========
if (manualOp.active) {
    if (millis() - manualOp.startTime >= manualOp.duration) {
        logBothf("[%lu ms] 🔧 Ручной режим завершён (%lu сек)\n",
                      millis(), manualOp.duration / 1000);
        closeAllValvesHard();           // ← HARD, не обычный

        if (!manualOp.isRaise && !sys.compressor_running &&
            sys.compressor_status != "ERROR" &&
            sys.compressor_status != "LEAK") {
            sendCompressorResume();
            logBoth("▶️ Компрессор возобновляет работу после ручного спуска");
        }
        manualOp.active = false;
    }
}
    
    // Остальные проверки (клапаны, таймеры и т.д.)
    if ((currentWheelValve != -1 || currentActionValve != -1) && 
        millis() - valveTimer > valveDuration) {
        closeAllValvesHard();
    }
    
    updatePositionLEDs();
    debugCompressorStatus();
    debugValveStatus();
    
    saveEEPROMDataIfNeeded();
    
    delay(10);
}