/* SSD1306 128×64 单色表情：8 页帧缓存 + 7 种表情 */
#include "face.h"

#include "hal.h"

#include <string.h>

#define OLED_ADDR 0x3Cu
#define W 128
#define H 64
#define PAGES (H / 8)

static uint8_t fb[PAGES][W];
static face_expr_t g_expr = EXPR_NEUTRAL;
static float g_blink_t;
static int g_blink;
static uint8_t g_page;
static uint8_t g_dirty;

static void clear(void)
{
    memset(fb, 0, sizeof(fb));
}

static void px(int x, int y, int on)
{
    if (x < 0 || x >= W || y < 0 || y >= H) return;
    if (on) fb[y >> 3][x] |= (uint8_t)(1u << (y & 7));
    else fb[y >> 3][x] &= (uint8_t)~(1u << (y & 7));
}

static void rect(int x0, int y0, int x1, int y1, int on)
{
    int x, y;
    for (y = y0; y <= y1; y++)
        for (x = x0; x <= x1; x++) px(x, y, on);
}

static void line(int x0, int y0, int x1, int y1, int on)
{
    int dx = (x1 > x0) ? (x1 - x0) : (x0 - x1);
    int dy = (y1 > y0) ? (y1 - y0) : (y0 - y1);
    int sx = (x0 < x1) ? 1 : -1;
    int sy = (y0 < y1) ? 1 : -1;
    int err = dx - dy;
    int e2;
    for (;;) {
        px(x0, y0, on);
        if (x0 == x1 && y0 == y1) break;
        e2 = 2 * err;
        if (e2 > -dy) { err -= dy; x0 += sx; }
        if (e2 < dx) { err += dx; y0 += sy; }
    }
}

static void circle(int cx, int cy, int r, int on)
{
    int x = r, y = 0, err = 1 - r;
    while (x >= y) {
        px(cx + x, cy + y, on); px(cx + y, cy + x, on);
        px(cx - y, cy + x, on); px(cx - x, cy + y, on);
        px(cx - x, cy - y, on); px(cx - y, cy - x, on);
        px(cx + y, cy - x, on); px(cx + x, cy - y, on);
        y++;
        if (err < 0) err += 2 * y + 1;
        else { x--; err += 2 * (y - x) + 1; }
    }
}

static void eye(int cx, int cy, face_expr_t e, int left)
{
    switch (e) {
    case EXPR_BLINK:
        line(cx - 11, cy, cx + 11, cy, 1);
        break;
    case EXPR_HAPPY:
        line(cx - 12, cy + 4, cx, cy - 8, 1);
        line(cx, cy - 8, cx + 12, cy + 4, 1);
        break;
    case EXPR_SLEEPY:
        circle(cx, cy, 11, 1);
        rect(cx - 12, cy - 12, cx + 12, cy - 1, 0);
        line(cx - 10, cy, cx + 10, cy, 1);
        break;
    case EXPR_ANGRY:
        rect(cx - 10, cy - 5, cx + 10, cy + 5, 1);
        line(cx - 14, cy - 13, cx + 10, cy - 9, 1);
        break;
    case EXPR_CURIOUS:
        circle(cx, cy, left ? 13 : 9, 1);
        break;
    case EXPR_DIZZY:
        line(cx - 9, cy - 9, cx + 9, cy + 9, 1);
        line(cx + 9, cy - 9, cx - 9, cy + 9, 1);
        break;
    default:
        circle(cx, cy, 11, 1);
        break;
    }
}

static void draw(void)
{
    face_expr_t e = g_blink ? EXPR_BLINK : g_expr;
    clear();
    eye(34, 27, e, 1);
    eye(94, 27, e, 0);

    switch (g_expr) {
    case EXPR_HAPPY:
        circle(64, 46, 14, 1);
        rect(50, 46, 78, 60, 0);
        break;
    case EXPR_SLEEPY:
        line(56, 50, 72, 50, 1);
        break;
    case EXPR_ANGRY:
        line(52, 54, 64, 46, 1);
        line(64, 46, 76, 54, 1);
        break;
    case EXPR_CURIOUS:
        circle(64, 50, 5, 1);
        break;
    case EXPR_DIZZY:
        line(52, 50, 76, 50, 1);
        line(58, 46, 70, 54, 1);
        break;
    default:
        line(54, 50, 74, 50, 1);
        break;
    }
}

void face_init(void)
{
    static const uint8_t init_cmds[] = {
        0x00,
        0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40,
        0x8D, 0x14, 0x20, 0x00, 0xA1, 0xC8, 0xDA, 0x12,
        0x81, 0xCF, 0xD9, 0xF1, 0xDB, 0x40, 0xA4, 0xA6, 0xAF
    };
    face_set(EXPR_NEUTRAL);
    hal_i2c_write(OLED_ADDR, init_cmds, sizeof(init_cmds));
    face_flush();
}

void face_set(face_expr_t e)
{
    if (e >= EXPR_COUNT) e = EXPR_NEUTRAL;
    g_expr = e;
    g_blink_t = 0.0f;
    g_blink = 0;
    draw();
    g_dirty = 1;
}

face_expr_t face_get(void)
{
    return g_expr;
}

void face_tick(float dt)
{
    g_blink_t += dt;
    if (g_expr == EXPR_BLINK) return;
    if (g_blink) {
        if (g_blink_t > 0.12f) {
            g_blink = 0;
            g_blink_t = 0.0f;
            draw();
            g_dirty = 1;
        }
    } else if (g_blink_t > 3.0f) {
        g_blink = 1;
        g_blink_t = 0.0f;
        draw();
        g_dirty = 1;
    }
}

static void flush_page(int page)
{
    uint8_t buf[W + 1];
    uint8_t cmd[4];
    int i;

    cmd[0] = 0x00;
    cmd[1] = (uint8_t)(0xB0 | page);
    cmd[2] = 0x00;
    cmd[3] = 0x10;
    hal_i2c_write(OLED_ADDR, cmd, 4);
    buf[0] = 0x40;
    for (i = 0; i < W; i++) buf[1 + i] = fb[page][i];
    hal_i2c_write(OLED_ADDR, buf, W + 1);
}

void face_flush(void)
{
    int page;
    for (page = 0; page < PAGES; page++) flush_page(page);
    g_page = 0;
    g_dirty = 0;
}

void face_flush_step(void)
{
    if (!g_dirty) return;
    flush_page(g_page);
    g_page = (uint8_t)((g_page + 1) % PAGES);
    if (g_page == 0) g_dirty = 0;
}
