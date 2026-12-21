#ifndef PROTOCOL_H
#define PROTOCOL_H

#include <stdint.h>

/* 帧：0xAA | LEN | CMD | PAYLOAD... | CRC8
 * LEN = 1(CMD) + payload_len + 1(CRC) */
#define PROTO_HEAD 0xAAu
#define PROTO_MAX_PAYLOAD 16

#define CMD_ACTION 0x01u
#define CMD_EXPR   0x02u
#define CMD_GAIT   0x03u
#define CMD_ESTOP  0x04u
#define CMD_STATUS 0x10u
#define CMD_SERVO  0x11u

typedef void (*proto_cb_t)(uint8_t cmd, const uint8_t *payload, uint8_t len);

uint8_t crc8(const uint8_t *data, uint16_t len);
void proto_init(proto_cb_t cb);
void proto_feed(uint8_t byte);
void proto_send(uint8_t cmd, const uint8_t *payload, uint8_t len);

#endif
