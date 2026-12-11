#include "proto_frame.h"
#include <string.h>

// CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF)
uint16_t proto_crc16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (int j = 0; j < 8; j++) {
            if (crc & 0x8000) {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc <<= 1;
            }
        }
    }
    return crc;
}

int proto_frame_pack(const proto_header_t *hdr, const proto_payload_t *payload, uint8_t *buf, size_t max_len)
{
    size_t payload_len = (hdr->type == PROTO_TYPE_DATA) ? sizeof(proto_payload_t) : 0;
    size_t total_len = sizeof(proto_header_t) + payload_len;

    if (max_len < total_len) {
        return -1; // Буфер слишком мал
    }

    // 1. Копируем заголовок в буфер (9 байт)
    memcpy(buf, hdr, sizeof(proto_header_t));

    // 2. Копируем данные, если это DATA (15 байт)
    if (payload_len > 0 && payload != NULL) {
        memcpy(buf + sizeof(proto_header_t), payload, payload_len);
    }

    // 3. Считаем CRC (байты 2-6 и 9-до конца)
    uint16_t calc_crc = 0xFFFF;
    
    // Байты 2-6 (version, type, src, dst, seq) - это 5 байт
    calc_crc = proto_crc16(buf + 2, 5); 
    
    // Если есть payload, считаем CRC и для него, объединяя с предыдущим
    // Для простоты пересчитаем вручную или используем функцию, которая продолжает считать.
    // Но лучше написать функцию, которая считает за один проход, пропуская байты CRC.
    
    // Давай сделаем проще: соберем временный буфер для расчета или посчитаем вручную.
    // В методичке: crc16 считается по байтам со 2 по 6 и с 9 до конца.
    // Напишем свою функцию для точного соответствия.
    
    uint16_t crc = 0xFFFF;
    // Байты 2-6
    for (int i = 2; i <= 6; i++) {
        crc ^= (uint16_t)buf[i] << 8;
        for (int j = 0; j < 8; j++) {
            if (crc & 0x8000) crc = (crc << 1) ^ 0x1021;
            else crc <<= 1;
        }
    }
    // Байты с 9 до конца
    for (size_t i = 9; i < total_len; i++) {
        crc ^= (uint16_t)buf[i] << 8;
        for (int j = 0; j < 8; j++) {
            if (crc & 0x8000) crc = (crc << 1) ^ 0x1021;
            else crc <<= 1;
        }
    }

    // 4. Записываем CRC в заголовок (смещение 7)
    memcpy(buf + 7, &crc, sizeof(uint16_t));
    
    return total_len;
}

bool proto_frame_unpack(const uint8_t *buf, size_t len, proto_header_t *out_hdr, proto_payload_t *out_payload)
{
    // Минимальный размер кадра (только заголовок)
    size_t min_len = sizeof(proto_header_t);
    if (len < min_len) {
        return false;
    }

    // 1. Читаем заголовок
    memcpy(out_hdr, buf, sizeof(proto_header_t));
    
    // Проверка магии и версии
    if (out_hdr->magic != PROTO_MAGIC || out_hdr->version != PROTO_VERSION) {
        return false; 
    }

    // 2. Проверяем CRC
    uint16_t rx_crc = out_hdr->crc16;
    uint16_t calc_crc = 0xFFFF;
    
    // Байты 2-6
    for (int i = 2; i <= 6; i++) {
        calc_crc ^= (uint16_t)buf[i] << 8;
        for (int j = 0; j < 8; j++) {
            if (calc_crc & 0x8000) calc_crc = (calc_crc << 1) ^ 0x1021;
            else calc_crc <<= 1;
        }
    }
    
    // Байты с 9 до конца
    for (size_t i = 9; i < len; i++) {
        calc_crc ^= (uint16_t)buf[i] << 8;
        for (int j = 0; j < 8; j++) {
            if (calc_crc & 0x8000) calc_crc = (calc_crc << 1) ^ 0x1021;
            else calc_crc <<= 1;
        }
    }

    if (rx_crc != calc_crc) {
        return false; // Битый кадр
    }

    // 3. Читаем payload, если это DATA
    if (out_hdr->type == PROTO_TYPE_DATA && out_payload != NULL) {
        size_t expected_len = sizeof(proto_header_t) + sizeof(proto_payload_t);
        if (len < expected_len) {
            return false;
        }
        memcpy(out_payload, buf + sizeof(proto_header_t), sizeof(proto_payload_t));
    }

    return true;
}