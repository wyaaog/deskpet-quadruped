#include "protocol.h"

#include "hal.h"

#include <string.h>

static proto_cb_t g_cb;
static uint8_t g_state;
static uint8_t g_len;
static uint8_t g_idx;
static uint8_t g_buf[PROTO_MAX_PAYLOAD + 3];

uint8_t crc8(const uint8_t *data, uint16_t len)
{
    uint8_t crc = 0x00u;
    uint16_t i;
    int b;
    for (i = 0; i < len; i++) {
        crc ^= data[i];
        for (b = 0; b < 8; b++)
            crc = (crc & 0x80u) ? (uint8_t)((crc << 1) ^ 0x07u) : (uint8_t)(crc << 1);
    }
    return crc;
}

void proto_init(proto_cb_t cb)
{
    g_cb = cb;
    g_state = 0;
    g_len = 0;
    g_idx = 0;
}

void proto_feed(uint8_t byte)
{
    switch (g_state) {
    case 0:
        if (byte == PROTO_HEAD) g_state = 1;
        break;
    case 1:
        if (byte < 2 || byte > PROTO_MAX_PAYLOAD + 2) {
            g_state = 0;
        } else {
            g_len = byte;
            g_idx = 0;
            g_state = 2;
        }
        break;
    case 2:
        g_buf[g_idx++] = byte;
        if (g_idx >= g_len) {
            uint8_t crc = crc8(g_buf, (uint16_t)(g_len - 1));
            if (crc == g_buf[g_len - 1] && g_cb)
                g_cb(g_buf[0], &g_buf[1], (uint8_t)(g_len - 2));
            g_state = 0;
        }
        break;
    default:
        g_state = 0;
        break;
    }
}

void proto_send(uint8_t cmd, const uint8_t *payload, uint8_t len)
{
    uint8_t frame[PROTO_MAX_PAYLOAD + 4];
    if (len > PROTO_MAX_PAYLOAD) len = PROTO_MAX_PAYLOAD;
    frame[0] = PROTO_HEAD;
    frame[1] = (uint8_t)(len + 2);
    frame[2] = cmd;
    if (len) memcpy(&frame[3], payload, len);
    frame[3 + len] = crc8(&frame[2], (uint16_t)(len + 1));   /* CMD + PAYLOAD */
    hal_uart_write(frame, len + 4);
}
