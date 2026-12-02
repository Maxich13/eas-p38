#include <ESP8266WiFi.h>
#include <SoftwareSerial.h>
#include <Esp.h>
#include <ESP8266WebServer.h>
#include <ESP8266HTTPUpdateServer.h>

// ==================== ПИНЫ ====================
#define PUMP_RELAY      5   // D1 - реле насоса
#define PRESSURE_PIN    4   // D2 - датчик давления (LOW = давление есть, HIGH = нужно качать) - ИНВЕРТИРОВАНО В КОДЕ
#define TEMP_PIN        14  // D5 - датчик температуры (HIGH = перегрев, LOW = норма)
#define STATUS_LED      15  // D8 - статусный светодиод
#define UART_RX_PIN     12  // D6 - RX от Master
#define UART_TX_PIN     2   // D4 - TX к Master

// ==================== UART ПРОТОКОЛ ====================
#define UART_BAUD       9600
#define PKG_START       0xAA
#define PKG_END         0x55

// Команды от Master
#define CMD_START       0x01
#define CMD_STOP        0x02
#define CMD_REQ_STATUS  0x04
#define CMD_EMERGENCY   0x05
#define CMD_WIFI_ON     0x06
#define CMD_WIFI_OFF    0x07
#define CMD_OTA_STATUS  0x08
#define CMD_PAUSE_COMPRESSOR   0x09
#define CMD_RESUME_COMPRESSOR  0x0A

// Ответы Slave
#define RSP_STATUS      0x82
#define RSP_EMERGENCY   0x85
#define RSP_LEAK        0x86
#define RSP_WIFI_STATUS 0x87
#define RSP_PAUSE_ACK          0x89
#define RSP_RESUME_ACK         0x8A

// ==================== НАСТРОЙКИ ====================
#define COMMAND_TIMEOUT_CRIT 60000     // 60 сек без команд -> авария
#define DEBOUNCE_TIME       50         // 50 мс антидребезг
#define MAX_RUNTIME         600000     // 10 минут макс работа (600000 мс)
#define WATCHDOG_TIMEOUT    5000       // 5 сек watchdog
#define COOLDOWN_TIME       90000      // 90 сек охлаждения
#define MAX_CONSECUTIVE_OVERHEAT 3     // Макс перегревов подряд
#define WIFI_AUTO_OFF_TIMEOUT 300000   // 5 мин автоотключение WiFi
#define OTA_UPDATE_TIMEOUT   180000    // 3 мин на OTA
#define STARTUP_DELAY       30000      // 30 секунд задержка при старте
#define AFTER_EMERGENCY_BLOCK 60000    // 1 минута блокировки после аварии

// ==================== НАСТРОЙКИ WIFI ====================
const char* ap_ssid = "EAS-Compressor";
const char* ap_password = "12345678";
IPAddress local_ip(192,168,5,1);
IPAddress gateway(192,168,5,1);
IPAddress subnet(255,255,255,0);

// ==================== УНИФИЦИРОВАННЫЕ СОСТОЯНИЯ ====================
enum SystemState {
  STATE_NORMAL,       // 0 - норма
  STATE_LOW_PRESSURE, // 1 - низкое давление
  STATE_OVERHEAT,     // 2 - перегрев
  STATE_ERROR,        // 3 - критическая ошибка
  STATE_LEAK,         // 4 - утечка
  STATE_OTA_MODE      // 5 - OTA режим
};

// ==================== РЕЖИМЫ СВЕТОДИОДА ====================
enum LedMode {
  LED_OFF,               // 0 - выключен
  LED_ON,                // 1 - постоянно горит (норма)
  LED_SLOW_BLINK,        // 2 - медленно мигает (1 сек) - низкое давление/работа
  LED_FAST_BLINK,        // 3 - быстро мигает (200 мс) - перегрев/предупреждение
  LED_VERY_FAST_BLINK,   // 4 - очень быстро (100 мс) - критическая ошибка/OTA
  LED_LEAK_BLINK,        // 5 - специфичный режим для утечки
  LED_WIFI_BLINK         // 6 - режим WiFi активен
};

// ==================== СТРУКТУРА СОСТОЯНИЯ ====================
struct StateManager {
  SystemState mode;
  unsigned long modeStartTime;
  unsigned long pumpStartTime;
  unsigned long lastCommandTime;
  unsigned long wifiStartTime;
  unsigned long otaStartTime;
  unsigned long startupTime;
  unsigned long lastEmergencyTime;
  int consecutiveOverheatCount;
  bool wifiEnabled;
  bool otaInProgress;
  bool startupComplete;
  bool emergencyBlockActive;
  
  StateManager() : mode(STATE_NORMAL), modeStartTime(0), pumpStartTime(0),
                   lastCommandTime(0), wifiStartTime(0), otaStartTime(0),
                   startupTime(0), lastEmergencyTime(0), consecutiveOverheatCount(0),
                   wifiEnabled(false), otaInProgress(false), startupComplete(false),
                   emergencyBlockActive(false) {}
  
  void setMode(SystemState newMode) {
    if (mode != newMode) {
      mode = newMode;
      modeStartTime = millis();
    }
  }
  
  bool isMode(SystemState checkMode) { return mode == checkMode; }
  bool isError() { return mode == STATE_ERROR || mode == STATE_LEAK; }
  unsigned long getModeTime() { return millis() - modeStartTime; }
  
  bool isStartupDelayComplete() {
    if (startupComplete) return true;
    if (millis() - startupTime >= STARTUP_DELAY) {
      startupComplete = true;
      Serial.printf("✅ Стартовая задержка завершена (%d сек)\n", STARTUP_DELAY/1000);
      return true;
    }
    return false;
  }
  
  unsigned long getStartupRemaining() {
    if (startupComplete) return 0;
    unsigned long elapsed = millis() - startupTime;
    if (elapsed >= STARTUP_DELAY) return 0;
    return (STARTUP_DELAY - elapsed) / 1000;
  }
  
  bool isEmergencyBlocked() {
    if (!emergencyBlockActive) return false;
    if (millis() - lastEmergencyTime > AFTER_EMERGENCY_BLOCK) {
      emergencyBlockActive = false;
      Serial.println("🔓 Блокировка после аварии снята");
      return false;
    }
    return true;
  }
  
  void setEmergencyBlock() {
    lastEmergencyTime = millis();
    emergencyBlockActive = true;
    Serial.printf("🔒 Блокировка на %d секунд после аварии\n", AFTER_EMERGENCY_BLOCK/1000);
  }
} state;

// ==================== СТРУКТУРА ДАТЧИКОВ (С ИНВЕРТИРОВАННОЙ ЛОГИКОЙ ДЛЯ ДАВЛЕНИЯ) ====================
struct Sensor {
  int pin;
  bool rawValue;
  bool debouncedValue;
  unsigned long lastChange;
  
  Sensor(int p) : pin(p), rawValue(HIGH), debouncedValue(HIGH), lastChange(0) {
    pinMode(pin, INPUT_PULLUP);
  }
  
  void update() {
    bool current = digitalRead(pin);
    if (current != rawValue) {
      rawValue = current;
      lastChange = millis();
    }
    if (millis() - lastChange > DEBOUNCE_TIME) {
      debouncedValue = rawValue;
    }
  }
  
  // Датчик давления: 
  // Физически: LOW = давление есть, HIGH = нет давления
  // НО МЫ ИНВЕРТИРУЕМ в коде для удобства!
  bool isPressureOK() { 
    return debouncedValue == HIGH;  // ИНВЕРТИРОВАНО: HIGH = давление в норме
  }
  
  bool isPressureLow() { 
    return debouncedValue == LOW;   // ИНВЕРТИРОВАНО: LOW = давление упало, нужно качать
  }
  
  // Датчик температуры: HIGH = перегрев, LOW = норма
  bool isOverheat() { 
    return debouncedValue == HIGH;  // HIGH = перегрев
  }
  
  bool isTempOK() { 
    return debouncedValue == LOW;   // LOW = температура в норме
  }
  
  // Старые методы для обратной совместимости
  bool isLow() { return debouncedValue == LOW; }
  bool isHigh() { return debouncedValue == HIGH; }
};

// ==================== СТРУКТУРА LED ====================
struct LEDController {
  int pin;
  LedMode currentMode;
  bool state;
  unsigned long lastUpdate;
  unsigned long patternStart;
  
  LEDController(int p) : pin(p), currentMode(LED_ON), state(false), 
                         lastUpdate(0), patternStart(0) {
    pinMode(pin, OUTPUT);
  }
  
  void setMode(LedMode mode) {
    if (currentMode != mode) {
      currentMode = mode;
      patternStart = millis();
      lastUpdate = 0;
      Serial.printf("LED mode: %d\n", mode);
    }
  }
  
  void update() {
    bool newState = false;
    unsigned long now = millis();
    
    switch(currentMode) {
      case LED_OFF: newState = false; break;
      case LED_ON: newState = true; break;
      
      case LED_SLOW_BLINK:
        if (now - lastUpdate > 1000) {
          state = !state;
          lastUpdate = now;
        }
        newState = state;
        break;
        
      case LED_FAST_BLINK:
        if (now - lastUpdate > 200) {
          state = !state;
          lastUpdate = now;
        }
        newState = state;
        break;
        
      case LED_VERY_FAST_BLINK:
        if (now - lastUpdate > 100) {
          state = !state;
          lastUpdate = now;
        }
        newState = state;
        break;
        
      case LED_LEAK_BLINK: {
        int cycle = (now - patternStart) % 1200;
        newState = (cycle < 200) || (cycle >= 400 && cycle < 600);
        break;
      }
      
      case LED_WIFI_BLINK: {
        int cycle = (now - patternStart) % 800;
        newState = (cycle < 100) || (cycle >= 200 && cycle < 300);
        break;
      }
      
      default: newState = false; break;
    }
    
    digitalWrite(pin, newState ? HIGH : LOW);
  }
};

// ==================== ГЛОБАЛЬНЫЕ ОБЪЕКТЫ ====================
Sensor pressureSensor(PRESSURE_PIN);
Sensor tempSensor(TEMP_PIN);
LEDController led(STATUS_LED);
SoftwareSerial uartcomm(UART_RX_PIN, UART_TX_PIN);
ESP8266WebServer httpServer(80);
ESP8266HTTPUpdateServer httpUpdater;

bool pumpRunning = false;
bool leakDetected = false;
bool compressorPaused = false;

// ==================== ПЕРЕМЕННЫЕ ДЛЯ КОНТРОЛЯ ВРЕМЕНИ (С НАКОПЛЕНИЕМ) ====================
unsigned long totalRuntime = 0;      // Суммарное время работы компрессора (НЕ СБРАСЫВАТЬ!)
unsigned long lastPumpUpdate = 0;    // Время последнего обновления
bool wasRunning = false;             // Был ли запущен в прошлом цикле

// ==================== ФУНКЦИЯ СТАТУСА ====================
struct StatusData {
  bool pumpRunning;
  unsigned long runtime;
  uint8_t errorFlags;
  
  StatusData() {
    pumpRunning = ::pumpRunning;
    runtime = pumpRunning ? (millis() - state.pumpStartTime) / 1000 : 0;
    errorFlags = 0;
    if (state.isError()) errorFlags |= 0x02;
    if (tempSensor.isOverheat() || state.isMode(STATE_OVERHEAT)) errorFlags |= 0x04;
    if (pressureSensor.isPressureLow()) errorFlags |= 0x08;  // Низкое давление
    if (state.isMode(STATE_LEAK) || leakDetected) errorFlags |= 0x10;
  }
  
  void sendUART() {
    uint8_t response[6] = {
      PKG_START, RSP_STATUS,
      (uint8_t)((pumpRunning ? 0x01 : 0) | errorFlags),
      (uint8_t)((runtime >> 8) & 0xFF),
      (uint8_t)(runtime & 0xFF),
      PKG_END
    };
    uartcomm.write(response, 6);
    uartcomm.flush();
  }
  
  String toJSON() {
    String json = "{";
    json += "\"pump\":" + String(pumpRunning ? "true" : "false") + ",";
    json += "\"runtime\":" + String(runtime) + ",";
    json += "\"total_runtime\":" + String(totalRuntime / 1000) + ",";
    json += "\"pressure_ok\":" + String(pressureSensor.isPressureOK() ? "true" : "false") + ",";
    json += "\"pressure_low\":" + String(pressureSensor.isPressureLow() ? "true" : "false") + ",";
    json += "\"temp_ok\":" + String(tempSensor.isTempOK() ? "true" : "false") + ",";
    json += "\"overheat\":" + String(tempSensor.isOverheat() ? "true" : "false") + ",";
    json += "\"leak\":" + String(leakDetected ? "true" : "false") + ",";
    json += "\"mode\":" + String(state.mode) + ",";
    json += "\"startup_remaining\":" + String(state.getStartupRemaining());
    json += "}";
    return json;
  }
};

// ==================== УПРАВЛЕНИЕ WiFi ====================
void initWiFiAP() {
  if (!state.wifiEnabled) return;
  
  Serial.println("\n📡 ВКЛЮЧЕНИЕ WiFi");
  WiFi.mode(WIFI_AP);
  WiFi.softAPConfig(local_ip, gateway, subnet);
  WiFi.softAP(ap_ssid, ap_password);
  
  httpUpdater.setup(&httpServer, "/update");
  
  httpServer.on("/", HTTP_GET, []() {
    String html = "<!DOCTYPE html><html>";
    html += "<head><title>EAS Compressor</title>";
    html += "<meta charset='UTF-8'>";
    html += "<meta name='viewport' content='width=device-width, initial-scale=1'>";
    html += "<style>body{font-family:Arial;background:#2c3e50;color:white;padding:20px;}</style>";
    html += "</head><body>";
    html += "<h1>🔧 EAS Compressor</h1>";
    html += "<p>Status: " + String(state.mode) + "</p>";
    html += "<p>Pump: " + String(pumpRunning ? "ON 🟢" : "OFF ⚪") + "</p>";
    html += "<p>Pressure: " + String(pressureSensor.isPressureLow() ? "LOW ⚠️" : "NORMAL ✅") + "</p>";
    html += "<p>Temperature: " + String(tempSensor.isOverheat() ? "OVERHEAT 🔥" : "NORMAL ✅") + "</p>";
    html += "<p>Total runtime: " + String(totalRuntime / 1000) + " sec</p>";
    if (!state.isStartupDelayComplete()) {
      html += "<p>⏳ Startup delay: " + String(state.getStartupRemaining()) + " sec</p>";
    }
    html += "<br><a href='/update' style='background:#9b59b6;color:white;padding:10px 20px;text-decoration:none;border-radius:5px;'>📤 OTA UPDATE</a>";
    html += "</body></html>";
    httpServer.send(200, "text/html", html);
  });
  
  httpServer.on("/status", HTTP_GET, []() {
    httpServer.send(200, "application/json", StatusData().toJSON());
  });
  
  httpServer.on("/api/pump/on", HTTP_GET, []() {
    if (!state.isError() && !tempSensor.isOverheat() && state.isStartupDelayComplete() && !state.isEmergencyBlocked()) {
      pumpRunning = true;
      state.pumpStartTime = millis();
      digitalWrite(PUMP_RELAY, HIGH);
      httpServer.send(200, "text/plain", "PUMP ON");
    } else {
      httpServer.send(403, "text/plain", "FORBIDDEN");
    }
  });
  
  httpServer.on("/api/pump/off", HTTP_GET, []() {
    pumpRunning = false;
    digitalWrite(PUMP_RELAY, LOW);
    httpServer.send(200, "text/plain", "PUMP OFF");
  });
  
  httpServer.begin();
  state.wifiStartTime = millis();
  led.setMode(LED_WIFI_BLINK);
  
  Serial.println("✅ WiFi AP запущен: " + String(ap_ssid));
  Serial.println("   IP: " + WiFi.softAPIP().toString());
}

void stopWiFi() {
  if (!state.wifiEnabled) return;
  
  httpServer.stop();
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_OFF);
  state.wifiEnabled = false;
  updateLEDFromState();
  Serial.println("📴 WiFi отключен");
}

void checkWiFiTimeout() {
  if (!state.wifiEnabled) return;
  
  unsigned long now = millis();
  if (state.otaInProgress && (now - state.otaStartTime > OTA_UPDATE_TIMEOUT)) {
    state.otaInProgress = false;
  }
  
  if (!state.otaInProgress && (now - state.wifiStartTime > WIFI_AUTO_OFF_TIMEOUT)) {
    stopWiFi();
  }
}

// ==================== ОБРАБОТКА КОМАНД ====================
void handleStartCommand() {
  if (state.isError() || tempSensor.isOverheat()) return;
  if (!state.isStartupDelayComplete()) {
    Serial.printf("⏳ Стартовая задержка: %lu сек до включения насоса\n", state.getStartupRemaining());
    return;
  }
  if (state.isEmergencyBlocked()) {
    Serial.println("🔒 Компрессор заблокирован после аварии");
    return;
  }
  
  if (pressureSensor.isPressureLow() && !pumpRunning) {
    pumpRunning = true;
    state.pumpStartTime = millis();
    digitalWrite(PUMP_RELAY, HIGH);
    state.setMode(STATE_LOW_PRESSURE);
    Serial.println("✅ Насос включен по команде");
  }
}

void handleStopCommand() {
  if (pumpRunning) {
    pumpRunning = false;
    digitalWrite(PUMP_RELAY, LOW);
    updateStateFromSensors();
    Serial.println("⏹️ Насос выключен по команде");
  }
}

void handleEmergencyCommand() {
  pumpRunning = false;
  digitalWrite(PUMP_RELAY, LOW);
  state.setMode(STATE_ERROR);
  state.setEmergencyBlock();
  uint8_t response[4] = {PKG_START, RSP_EMERGENCY, 0x01, PKG_END};
  uartcomm.write(response, 4);
  uartcomm.flush();
  Serial.println("🚨 АВАРИЙНАЯ ОСТАНОВКА!");
}

void handleWifiStatusCommand() {
  uint8_t response[6] = {
    PKG_START, RSP_WIFI_STATUS,
    (uint8_t)((state.wifiEnabled ? 0x01 : 0) | (state.otaInProgress ? 0x02 : 0)),
    (uint8_t)((WIFI_AUTO_OFF_TIMEOUT/1000) >> 8),
    (uint8_t)(WIFI_AUTO_OFF_TIMEOUT/1000),
    PKG_END
  };
  uartcomm.write(response, 6);
  uartcomm.flush();
}

void updateStateFromSensors() {
  if (leakDetected) {
    state.setMode(STATE_LEAK);
    return;
  }
  
  // Приоритет 2: Перегрев
  if (tempSensor.isOverheat()) {
    if (!state.isMode(STATE_OVERHEAT)) {
      state.consecutiveOverheatCount++;
      Serial.printf("🔥 Перегрев #%d\n", state.consecutiveOverheatCount);
      
      // СБРОС СЧЁТЧИКА РАБОТЫ ПРИ ПЕРЕГРЕВЕ
      if (totalRuntime > 0) {
        Serial.printf("🔄 Сброс счётчика работы компрессора из-за перегрева (было %lu сек)\n", totalRuntime / 1000);
        totalRuntime = 0;
        wasRunning = false;
        lastPumpUpdate = 0;
      }
      
      if (state.consecutiveOverheatCount >= MAX_CONSECUTIVE_OVERHEAT) {
        state.setMode(STATE_ERROR);
        return;
      }
    }
    
    if (state.isMode(STATE_OVERHEAT) && state.getModeTime() > COOLDOWN_TIME) {
      state.setMode(STATE_ERROR);
    } else {
      state.setMode(STATE_OVERHEAT);
    }
    return;
  }
  
  // Охлаждение завершено
  if (state.isMode(STATE_OVERHEAT)) {
    Serial.println("✅ Охлаждение завершено");
    state.consecutiveOverheatCount = 0;
  }
  
  if (pumpRunning) {
    state.setMode(STATE_LOW_PRESSURE);
  } else {
    state.setMode(STATE_NORMAL);
  }
}

void updateLEDFromState() {
  if (state.wifiEnabled) {
    led.setMode(LED_WIFI_BLINK);
  } else if (state.isMode(STATE_LEAK)) {
    led.setMode(LED_LEAK_BLINK);
  } else if (state.isMode(STATE_ERROR)) {
    led.setMode(LED_VERY_FAST_BLINK);
  } else if (state.isMode(STATE_OVERHEAT)) {
    led.setMode(LED_FAST_BLINK);
  } else if (state.isMode(STATE_LOW_PRESSURE) || pumpRunning) {
    led.setMode(LED_SLOW_BLINK);
  } else {
    led.setMode(LED_ON);
  }
}

// ==================== КОНТРОЛЬ ВРЕМЕНИ РАБОТЫ КОМПРЕССОРА (С НАКОПЛЕНИЕМ) ====================
void checkCompressorRuntime() {
    static unsigned long lastWarningAt300 = 0;
    static unsigned long lastWarningAt540 = 0;
    
    // Если компрессор работает сейчас
    if (pumpRunning) {
        if (!wasRunning) {
            // Только что включился - запоминаем время старта
            lastPumpUpdate = millis();
            wasRunning = true;
        }
        
        // Добавляем время работы с прошлого замера
        unsigned long now = millis();
        unsigned long delta = now - lastPumpUpdate;
        if (delta > 0 && delta < 2000) {  // Защита от скачков
            totalRuntime += delta;
        }
        lastPumpUpdate = now;
        
    } else {
        // Компрессор не работает
        if (wasRunning) {
            wasRunning = false;
        }
        lastWarningAt300 = 0;
        lastWarningAt540 = 0;
        return;
    }
    
    unsigned long runtimeSeconds = totalRuntime / 1000;
    unsigned long runtimeMinutes = runtimeSeconds / 60;
    
    // Отладка (каждую секунду)
    static unsigned long lastLog = 0;
    if (millis() - lastLog > 1000) {
        lastLog = millis();
        Serial.printf("⏱️ Суммарное время работы компрессора: %lu мин %lu сек (лимит 10 мин)\n", 
                      runtimeMinutes, runtimeSeconds % 60);
    }
    
    // Предупреждение на 5 минутах
    if (runtimeSeconds >= 300 && lastWarningAt300 == 0) {
        lastWarningAt300 = millis();
        Serial.printf("\n⚠️⚠️⚠️ КОМПРЕССОР РАБОТАЛ УЖЕ %lu МИНУТ (СУММАРНО)! ⚠️⚠️⚠️\n", runtimeMinutes);
        Serial.printf("   Осталось %lu секунд до аварийной остановки\n", 600 - runtimeSeconds);
    }
    
    // Предупреждение на 9 минутах
    if (runtimeSeconds >= 540 && lastWarningAt540 == 0) {
        lastWarningAt540 = millis();
        Serial.printf("\n🔴🔴🔴 КРИТИЧЕСКОЕ ВРЕМЯ! %lu МИНУТ (СУММАРНО)! 🔴🔴🔴\n", runtimeMinutes);
        Serial.println("   Компрессор будет аварийно остановлен через 60 секунд!");
    }
    
    // АВАРИЙНАЯ ОСТАНОВКА НА 10 МИНУТАХ СУММАРНО
    if (totalRuntime >= MAX_RUNTIME) {
        Serial.println("\n🚨🚨🚨 АВАРИЯ! Компрессор работал более 10 минут (суммарно)! 🚨🚨🚨");
        Serial.printf("   Суммарное время работы: %lu секунд (%.1f минут)\n", runtimeSeconds, runtimeSeconds / 60.0);
        Serial.println("   Причина: не может создать давление (износ поршневой или утечка)");
        Serial.println("   КОМПРЕССОР АВАРИЙНО ОСТАНОВЛЕН!");
        
        // Принудительная остановка
        pumpRunning = false;
        digitalWrite(PUMP_RELAY, LOW);
        leakDetected = true;
        
        // Форсированная установка состояния
        state.mode = STATE_LEAK;
        state.modeStartTime = millis();
        led.setMode(LED_LEAK_BLINK);
        
        // Отправка по UART
        uint8_t alert[6] = {
            PKG_START, RSP_LEAK,
            (uint8_t)((MAX_RUNTIME/1000) >> 8),
            (uint8_t)(MAX_RUNTIME/1000),
            0x01, PKG_END
        };
        uartcomm.write(alert, 6);
        uartcomm.flush();
        
        state.setEmergencyBlock();
    }
}

// Сброс суммарного таймера при успешном наборе давления
void resetTotalRuntimeIfPressureNormal() {
    if (pressureSensor.isPressureOK() && totalRuntime > 0) {
        Serial.printf("✅ Давление в норме! Компрессор справился за %lu секунд. Сброс счётчика.\n", totalRuntime / 1000);
        totalRuntime = 0;
        wasRunning = false;
        lastPumpUpdate = 0;
    }
}

// ==================== UART ОБРАБОТКА ====================
void processUARTCommand() {
  if (uartcomm.available() < 4) return;
  
  if (uartcomm.peek() == PKG_START) {
    uint8_t packet[4];
    uartcomm.readBytes(packet, 4);
    
    if (packet[3] == PKG_END) {
      state.lastCommandTime = millis();
      
      switch(packet[1]) {
        case CMD_START: handleStartCommand(); break;
        case CMD_STOP: handleStopCommand(); break;
        case CMD_REQ_STATUS: StatusData().sendUART(); break;
        case CMD_EMERGENCY: handleEmergencyCommand(); break;
        case CMD_WIFI_ON: state.wifiEnabled = true; initWiFiAP(); handleWifiStatusCommand(); break;
        case CMD_WIFI_OFF: state.wifiEnabled = false; stopWiFi(); handleWifiStatusCommand(); break;
        case CMD_OTA_STATUS: handleWifiStatusCommand(); break;
        case CMD_PAUSE_COMPRESSOR:
          compressorPaused = true;
          if (pumpRunning) {
              pumpRunning = false;
              digitalWrite(PUMP_RELAY, LOW);
              Serial.println("⏸️ Компрессор ПАУЗА");
          } else {
              Serial.println("⏸️ Режим ПАУЗЫ");
          }
          {
              uint8_t response[4] = {PKG_START, RSP_PAUSE_ACK, 0x01, PKG_END};
              uartcomm.write(response, 4);
          }
          break;
        
        case CMD_RESUME_COMPRESSOR:
          compressorPaused = false;
          Serial.println("▶️ Снятие паузы");
          {
              uint8_t response[4] = {PKG_START, RSP_RESUME_ACK, 0x01, PKG_END};
              uartcomm.write(response, 4);
          }
          if (pressureSensor.isPressureLow() && !pumpRunning && state.isStartupDelayComplete() && !state.isEmergencyBlocked()) {
              pumpRunning = true;
              state.pumpStartTime = millis();
              digitalWrite(PUMP_RELAY, HIGH);
              Serial.println("🟢 Компрессор запущен");
          }
          break;
          
        default: Serial.printf("❓ Неизвестная команда: 0x%02X\n", packet[1]); break;
      }
    }
  } else {
    uartcomm.read();
  }
}

// ==================== ПРОВЕРКИ БЕЗОПАСНОСТИ ====================
void checkSafety() {
  if (millis() - state.lastCommandTime > COMMAND_TIMEOUT_CRIT) {
    if (pumpRunning || !state.isMode(STATE_ERROR)) {
      pumpRunning = false;
      digitalWrite(PUMP_RELAY, LOW);
      state.setMode(STATE_ERROR);
      Serial.println("🔴 ТАЙМАУТ СВЯЗИ!");
    }
  }
}

// ==================== SETUP ====================
void setup() {
  Serial.begin(115200);
  delay(1000);
  
  Serial.println("\n🔧 КОМПРЕССОР SLAVE (С НАКОПЛЕНИЕМ ВРЕМЕНИ)");
  Serial.println("============================================");
  
  uartcomm.begin(UART_BAUD);
  
  pinMode(PUMP_RELAY, OUTPUT);
  digitalWrite(PUMP_RELAY, LOW);
  
  state.lastCommandTime = millis();
  state.startupTime = millis();
  state.startupComplete = false;
  
  totalRuntime = 0;
  wasRunning = false;
  
  Serial.printf("⏳ Стартовая задержка: %d секунд\n", STARTUP_DELAY/1000);
  Serial.println("   Компрессор не будет включаться до завершения задержки");
  Serial.printf("⏱️ Максимальное СУММАРНОЕ время работы компрессора: %d минут\n", MAX_RUNTIME/60000);
  Serial.println("   Счётчик сбрасывается только при успешном наборе давления!");
  
  // Тест LED
  Serial.println("🧪 Тест светодиода...");
  led.setMode(LED_ON);
  led.update();
  delay(500);
  led.setMode(LED_SLOW_BLINK);
  led.update();
  delay(1000);
  led.setMode(LED_FAST_BLINK);
  led.update();
  delay(1000);
  led.setMode(LED_ON);
  led.update();
  
  ESP.wdtEnable(WATCHDOG_TIMEOUT);
  
  Serial.println("✅ Система готова");
  Serial.println("   Режим: НОРМА");
  Serial.println("   WiFi: ВЫКЛЮЧЕН");
  Serial.printf("   ⏳ Насос будет доступен через %d секунд\n", STARTUP_DELAY/1000);
  
  // Диагностика датчиков
  Serial.println("\n=== ДИАГНОСТИКА ДАТЧИКОВ ===");
  Serial.printf("Датчик давления (D2): %s\n", pressureSensor.isPressureLow() ? "⚠️ ДАВЛЕНИЕ НИЗКОЕ (нужно качать)" : "✅ ДАВЛЕНИЕ В НОРМЕ");
  Serial.printf("  - Сигнал: %d (LOW=давление есть, HIGH=нет давления)\n", digitalRead(PRESSURE_PIN));
  Serial.printf("  - isPressureOK(): %s\n", pressureSensor.isPressureOK() ? "true" : "false");
  Serial.printf("  - isPressureLow(): %s\n", pressureSensor.isPressureLow() ? "true" : "false");
  Serial.printf("Датчик температуры (D5): %s\n", tempSensor.isOverheat() ? "🔥 ПЕРЕГРЕВ" : "✅ ТЕМПЕРАТУРА В НОРМЕ");
  Serial.printf("  - Сигнал: %d (LOW=норма, HIGH=перегрев)\n", digitalRead(TEMP_PIN));
  Serial.println("============================\n");
}

// ==================== LOOP ====================
void loop() {
  ESP.wdtFeed();
  
  pressureSensor.update();
  tempSensor.update();
  
  processUARTCommand();
  
  // Контроль времени работы компрессора
  checkCompressorRuntime();
  
  // Автоматическое управление насосом
  if (!state.isError() && !tempSensor.isOverheat() && !state.isMode(STATE_OVERHEAT) && !compressorPaused) {
    
    if (!state.isStartupDelayComplete()) {
      if (pumpRunning) {
        pumpRunning = false;
        digitalWrite(PUMP_RELAY, LOW);
      }
      static unsigned long lastDelayMsg = 0;
      if (millis() - lastDelayMsg > 5000) {
        lastDelayMsg = millis();
        Serial.printf("⏳ Стартовая задержка: %lu сек до включения насоса\n",
                      state.getStartupRemaining());
      }
    }
    else if (state.isEmergencyBlocked()) {
      if (pumpRunning) {
        pumpRunning = false;
        digitalWrite(PUMP_RELAY, LOW);
      }
      static unsigned long lastBlockMsg = 0;
      if (millis() - lastBlockMsg > 5000) {
        lastBlockMsg = millis();
        Serial.println("🔒 Компрессор заблокирован после аварии");
      }
    }
    else if (pressureSensor.isPressureLow() && !pumpRunning) {
      pumpRunning = true;
      state.pumpStartTime = millis();
      digitalWrite(PUMP_RELAY, HIGH);
      Serial.println("🟢 АВТО: Насос включен (низкое давление)");
    }
    else if (pressureSensor.isPressureOK() && pumpRunning) {
      pumpRunning = false;
      digitalWrite(PUMP_RELAY, LOW);
      unsigned long runtime = (millis() - state.pumpStartTime) / 1000;
      Serial.printf("⚪ АВТО: Насос выключен (работал %lu сек)\n", runtime);
      
      // Сброс суммарного таймера при успешном наборе давления
      resetTotalRuntimeIfPressureNormal();
    }
  }
  
  // При перегреве - выключаем насос
  if (tempSensor.isOverheat() && pumpRunning) {
    pumpRunning = false;
    digitalWrite(PUMP_RELAY, LOW);
    Serial.println("🔥 Насос остановлен из-за перегрева");
  }
  
  updateStateFromSensors();
  updateLEDFromState();
  checkSafety();
  
  if (state.wifiEnabled) {
    httpServer.handleClient();
    checkWiFiTimeout();
  }
  
  led.update();
  
  // Отладка работы компрессора (раз в 10 секунд)
  static unsigned long lastCompressorDebug = 0;
  if (millis() - lastCompressorDebug > 10000) {
    lastCompressorDebug = millis();
    if (pumpRunning) {
      unsigned long runtime = (millis() - state.pumpStartTime) / 1000;
      Serial.printf("⏱️ Текущий цикл: %lu мин %lu сек, Суммарно: %lu мин %lu сек\n", 
                    runtime / 60, runtime % 60,
                    (totalRuntime / 1000) / 60, (totalRuntime / 1000) % 60);
      if (totalRuntime / 1000 > 540) {
        Serial.println("   🔴 КРИТИЧЕСКОЕ ВРЕМЯ! Скоро аварийная остановка!");
      }
    }
  }
  
  // Периодический вывод статуса
  static unsigned long lastStatus = 0;
  if (millis() - lastStatus > 10000) {
    lastStatus = millis();
    Serial.printf("📊 Статус: режим=%d, насос=%d, давление=%s, темп=%s, WiFi=%d, суммарно=%lu сек\n",
                  state.mode, pumpRunning, 
                  pressureSensor.isPressureOK() ? "НОРМА" : "НИЗКОЕ",
                  tempSensor.isOverheat() ? "ПЕРЕГРЕВ" : "НОРМА",
                  state.wifiEnabled, totalRuntime / 1000);
  }
  
  delay(10);
}