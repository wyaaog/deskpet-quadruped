/* PC 端口：虚拟时钟 + 标准输出 CSV，用于与 Python 仿真对照 */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "behavior.h"
#include "face.h"
#include "hal.h"
#include "protocol.h"
#include "robot.h"

static uint32_t g_ms;
static float g_out[16];

void hal_servo_init(void)
{
}

void hal_servo_write(int ch, float rad)
{
    if (ch >= 0 && ch < 16) g_out[ch] = rad;
}

int hal_i2c_write(uint8_t addr, const uint8_t *data, uint16_t len)
{
    (void)addr; (void)data; (void)len;
    return 0;
}

int hal_i2c_read(uint8_t addr, uint8_t reg, uint8_t *data, uint16_t len)
{
    (void)addr; (void)reg;
    for (uint16_t i = 0; i < len; i++) data[i] = 0;
    return 0;
}

void hal_uart_init(void)
{
}

int hal_uart_read(uint8_t *buf, int maxlen)
{
    (void)buf; (void)maxlen;
    return 0;
}

void hal_uart_write(const uint8_t *buf, int len)
{
    (void)buf; (void)len;
}

uint16_t hal_adc_mv(void)
{
    return 7400;
}

void hal_led_set(int on)
{
    (void)on;
}

uint32_t hal_millis(void)
{
    return g_ms;
}

int main(int argc, char **argv)
{
    float dur = (argc > 1) ? (float)atof(argv[1]) : 8.0f;
    float dt = 0.01f;
    int steps = (int)(dur / dt);
    int i, j;
    robot_t r;
    behavior_t b;

    robot_init(&r);
    face_init();
    proto_init(behavior_on_cmd);
    behavior_init(&b, &r);

    if (argc > 2 && strcmp(argv[2], "selftest") == 0) {
        uint8_t frame[5];
        frame[0] = PROTO_HEAD;
        frame[1] = 3;                 /* CMD + 1 payload + CRC */
        frame[2] = CMD_EXPR;
        frame[3] = (uint8_t)EXPR_HAPPY;
        frame[4] = crc8(&frame[2], 2);
        for (i = 0; i < 5; i++) proto_feed(frame[i]);
        printf("expr=%d\n", (int)face_get());
        return 0;
    }

    behavior_action(&b, ACT_WALK_FWD);

    printf("t,blend");
    for (j = 0; j < 4; j++) printf(",r%d", j);
    for (j = 0; j < 4; j++) printf(",p%d", j);
    for (j = 0; j < 4; j++) printf(",k%d", j);
    printf(",tail\n");

    for (i = 0; i <= steps; i++) {
        behavior_tick(&b, dt);
        robot_step(&r, dt);
        robot_apply(&r);
        g_ms += (uint32_t)(dt * 1000.0f);
        if (i % 2 == 0) {
            printf("%.3f,%.3f", r.t_total, r.blend);
            for (j = 0; j < 4; j++) printf(",%.5f", r.roll[j]);
            for (j = 0; j < 4; j++) printf(",%.5f", r.pitch[j]);
            for (j = 0; j < 4; j++) printf(",%.5f", r.knee[j]);
            printf(",%.5f\n", r.tail);
        }
    }
    return 0;
}
