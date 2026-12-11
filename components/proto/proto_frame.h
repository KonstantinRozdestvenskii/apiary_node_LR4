#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

// Магия кадра: 0x4C48 ("HL" в little-endian, байты 0x48, 0x4C)
#define PROTO_MAGIC 0x4C48
#define PROTO_VERSION 0x01

// Адреса
#define PROTO_ADDR_BROADCAST 0xFF
#define PROTO_ADDR_GATEWAY   0x01

// Типы кадров
typedef enum {
    PROTO_TYPE_DATA = 0x01,
    PROTO_TYPE_ACK  = 0x02,
    PROTO_TYPE_NACK = 0x03,
} proto_type_t;

// Заголовок кадра (ровно 9 байт)
typedef struct __attribute__((packed)) {
    uint16_t magic;     // Смещение 0: 0x4C48
    uint8_t  version;   // Смещение 2: 0x01
    uint8_t  type;      // Смещение 3: 0x01, 0x02, 0x03
    uint8_t  src;       // Смещение 4
    uint8_t  dst;       // Смещение 5
    uint8_t  seq;       // Смещение 6
    uint16_t crc16;     // Смещение 7: CRC от байт 2-6 и 9-до конца
} proto_header_t;

// Полезная нагрузка DATA (ровно 15 байт)
typedef struct __attribute__((packed)) {
    int32_t weight_g;   // Масса, г; INT32_MIN — нет данных
    float   rms;        // 0...1; -1.0 — микрофон недоступен
    float   band_ratio; // доля энергии 100-200 Гц, 0...1
    uint8_t swarm_flag; // 0 — норма, 1 — порог
    uint8_t battery_pct;// заряд 0...100 %
    uint8_t status;     // биты: 0 — масса не откалибрована, 1 — нет HX711,
                        // 2 — нет микрофона, 3 — неполное окно
} proto_payload_t;

// Функции упаковки/распаковки
// Возвращают размер итогового буфера или -1 при ошибке
int proto_frame_pack(const proto_header_t *hdr, const proto_payload_t *payload, uint8_t *buf, size_t max_len);
bool proto_frame_unpack(const uint8_t *buf, size_t len, proto_header_t *out_hdr, proto_payload_t *out_payload);

// Функция подсчета CRC16
uint16_t proto_crc16(const uint8_t *data, size_t len);