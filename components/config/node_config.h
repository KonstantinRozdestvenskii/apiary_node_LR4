#pragma once

#define HIVE_ID "HIVE-01"
#define NODE_ADDRESS 0x17

/* --- HX711 --- */
#define PIN_HX_DOUT 47
#define PIN_HX_CLOCK 48

/* --- Внешний I2S-микрофон ---
 * ВАЖНО (Heltec WiFi LoRa 32 V4.3): GPIO5 занят входом CTX RF-фронтенда
 * KCT8103L. Если оставить WS на GPIO5, I2S будет дёргать LNA/байпас
 * с частотой дискретизации и ломать приём и передачу.
 * WS перенесён на GPIO3 (вывод 14 разъёма J3). Если микрофон физически
 * подключён к GPIO5 — переставьте провод на GPIO3 либо подставьте
 * любой свободный пин (15, 16, 45, 46) сюда же. */
#define PIN_MIC_BCLK 4
#define PIN_MIC_WS 3
#define PIN_MIC_DATA 6

/* --- OLED --- */
#define PIN_OLED_SDA 17
#define PIN_OLED_SCL 18
#define PIN_OLED_RESET 21

/* --- Питание / кнопка / АЦП --- */
#define PIN_VEXT 36
#define VEXT_ON_LEVEL 0
#define PIN_ADC_CTRL 37
#define PIN_BUTTON 0

/* --- Весы --- */
#define SCALE_TARE 84215.0
#define SCALE_COUNTS_PER_GRAM 21.425

#define WATCHDOG_DEMO 0
