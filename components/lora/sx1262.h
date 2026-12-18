#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/* ==========================================================================
 * Heltec WiFi LoRa 32 V4 — SX1262 + RF-фронтенд (FEM)
 *
 * V4.2 (GC1109):    CTX -> DIO2 (авто),  CSD -> GPIO2,  CPS -> GPIO46
 * V4.3 (KCT8103L):  CPS -> DIO2 (авто),  CSD -> GPIO2,  CTX -> GPIO5
 * Питание фронтенда в обоих вариантах — GPIO7 (VFEM_Control).
 * ========================================================================== */

/* 1 = V4.3 (KCT8103L), 0 = V4.2 (GC1109) */
#define HELTEC_BOARD_V43   1

/* --- SPI / управление SX1262 --- */
#define PIN_LORA_NSS       8
#define PIN_LORA_SCK       9
#define PIN_LORA_MOSI      10
#define PIN_LORA_MISO      11
#define PIN_LORA_RST       12
#define PIN_LORA_BUSY      13
#define PIN_LORA_DIO1      14

/* --- RF-фронтенд --- */
#define PIN_FEM_PWR        7    /* VFEM_Control: питание LDO фронтенда, 1 = вкл. */
#define PIN_FEM_CSD        2    /* CSD: 1 = чип включён */
#if HELTEC_BOARD_V43
#define PIN_FEM_CTX        5    /* CTX: 1 = TX PA / RX bypass, 0 = RX LNA */
#else
#define PIN_FEM_CPS        46   /* CPS: 1 = полный PA (только GC1109) */
#endif

/* --- Радиоканал --- */
#define LORA_FREQ_HZ       868000000
#define LORA_SF            9
#define LORA_BW_KHZ        125
#define LORA_CR            5      /* 4/5 */
#define LORA_PREAMBLE      8

/* Мощность SX1262. На плате между SX1262 и PA фронтенда стоит
 * пи-аттенюатор ~17 дБ, поэтому 22 дБм от чипа дают около +16 дБм
 * на антенне. Если антенна подключена напрямую к SX1262 — ставьте 14. */
#define LORA_TX_DBM        22

/* Инициализация SPI, сброс и полная конфигурация чипа + включение фронтенда */
void sx1262_init(void);

/* Передача пакета. Блокирующая: ждёт TxDone. Возвращает true при успехе. */
bool sx1262_transmit(const uint8_t *data, size_t len);

/* Переход в непрерывный приём (RX continuous) */
void sx1262_start_receive(void);

/* Чтение принятого пакета. Возвращает длину или 0, если пакета нет.
 * При наличии пакета обновляет значение для sx1262_get_packet_rssi(). */
size_t sx1262_read_received(uint8_t *buffer, size_t max_len);

/* RSSI последнего принятого пакета, дБм */
int8_t sx1262_get_packet_rssi(void);
