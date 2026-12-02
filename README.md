# EAS P38 — Electronic Air Suspension Controller

Контроллер пневмоподвески Range Rover P38 на ESP32.

## Возможности

- 4 режима высоты: Access (405), Highway (445), Normal (470), Offroad (510)
- Авто-выравнивание (5 этапов): equalize → raise/lower → fine-tune
- Ручное управление клапанами и осями
- OTA-обновление по WiFi
- Веб-интерфейс (встроен в прошивку, `HTML_PAGE` в PROGMEM)
- Симуляция для отладки без железа
- Telnet (опционально)

## Железо

- ESP32 Dev Module
- 6 клапанов: FL, FR, RL, RR, INFLATE, DEFLATE
- 4 датчика высоты (ADC, 0–3.3 В)
- Компрессор (UART, 9600)
- 4 LED режимов
- 2 кнопки (UP/DOWN)

## Пины

| Компонент | GPIO |
|---|---|
| Клапаны | 22 (FL), 18 (FR), 21 (RL), 4 (RR), 19 (IN), 23 (OUT) |
| LED | 13 (ACC), 12 (HIGH), 27 (NORM), 26 (OFF) |
| UART | 16 (RX), 17 (TX) |
| Датчики | 32 (FL), 33 (FR), 34 (RL), 35 (RR) |
| Кнопки | 5 (UP), 14 (DOWN) |

## Сборка

1. Установить ESP32 core (Arduino IDE → Boards Manager → esp32 by Espressif).
2. Установить библиотеки: `WebServer`, `Preferences`, `Update` (встроены в core), `ESP Telnet` (Library Manager).
3. Скопировать `secrets.h.example` → `secrets.h`, заполнить `home_ssid` / `home_password`.
4. Открыть `.ino` в Arduino IDE, выбрать плату `ESP32 Dev Module`, залить.

## OTA

```bash
curl -X POST -F "firmware=@firmware.bin" http://<IP>/update#pragma once

// Скопируйте в secrets.h и заполните:
//   cp secrets.h.example secrets.h

const char* home_ssid     = "YOUR_SSID";
const char* home_password = "YOUR_PASSWORD";
