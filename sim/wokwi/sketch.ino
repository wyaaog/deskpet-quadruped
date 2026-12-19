// DeskPet V5 · Wokwi 演示（STM32F103C8 Blue Pill 替代 STM32F411）
// 移植自 嵌入式/firmware/app 的 face.c / gait.c / robot.c / behavior.c / protocol.c
// 外设：SSD1306(0x3C) + MPU6050(0x68) 共用 I2C1(PB6/PB7)；5 路舵机直驱替代 PCA9685；USART1(PA9/PA10) 协议

#include <Arduino.h>
#include <Wire.h>
#include <Servo.h>
#include <math.h>
#include <string.h>

#define OLED_ADDR 0x3Cu
#define MPU_ADDR 0x68u
#define W 128
#define H 64
#define PAGES (H / 8)

#define LEG_L1_MM 64.0f
#define LEG_L2_MM 64.0f
#define TH1M_DEG -122.4617f
#define QNM_DEG 64.9235f
#define GAIT_FREQ_HZ 1.30f
#define GAIT_DUTY 0.75f
#define GAIT_STROKE_MM 24.0f
#define GAIT_LIFT_MM 16.0f
#define STAND_HEIGHT_MM 100.0f
#define CROUCH_HEIGHT_MM 80.0f
#define SLEEP_HEIGHT_MM 76.0f
#define HEIGHT_SLEW_MM_S 40.0f
#define BLEND_S 0.8f
#define SLEW_RAD_S 6.0f
#define P_CMD_MIN -0.65383f
#define P_CMD_MAX 0.56790f
#define K_CMD_MIN -0.87400f
#define K_CMD_MAX 0.34773f
#define TAIL_SWEEP_RAD 0.61087f
#define TAIL_FREQ_HZ 1.30f
#define DEG2RAD 0.017453293f
#define RAD2DEG 57.295780f
#define TWO_PI 6.283185307f
static const float GAIT_PHASE[4] = { 0.0f, 0.5f, 0.75f, 0.25f };

#define SERVO_FL PA8
#define SERVO_FR PB0
#define SERVO_RL PA1
#define SERVO_RR PA0
#define SERVO_TAIL PA2
#define PIN_LED PC13

#define VBAT_LOW_MV 6600
#define VBAT_DIV_RATIO 0.2481f
#define PROTO_HEAD 0xAAu
#define PROTO_MAX_PAYLOAD 32

typedef enum {
    ST_BOOT = 0, ST_STAND, ST_WALK, ST_TURN, ST_CROUCH, ST_SLEEP, ST_FAULT
} robot_state_t;

typedef enum {
    EXPR_NEUTRAL = 0, EXPR_HAPPY, EXPR_BLINK, EXPR_CURIOUS,
    EXPR_SLEEPY, EXPR_ANGRY, EXPR_DIZZY, EXPR_COUNT
} face_expr_t;

typedef enum {
    ACT_STAND = 0, ACT_WALK_FWD, ACT_WALK_BACK, ACT_TURN_LEFT, ACT_TURN_RIGHT,
    ACT_CROUCH, ACT_STRETCH, ACT_WAVE, ACT_WAG_TAIL, ACT_DANCE, ACT_SLEEP, ACT_WAKE,
    ACT_COUNT
} action_t;

typedef struct { float x, y, z; } foot_t;
typedef struct {
    robot_state_t state;
    float t, height_mm, height_target_mm, blend, walk_dir;
    int tail_wag;
    float pitch[4], knee[4], tail;
} robot_t;

static robot_t r;
static int g_action = ACT_STAND;
static float g_action_t = 0.0f;
static uint16_t g_vbat_mv = 7400;
static bool g_low_latched = false;
static bool g_imu_ok = false;
static float g_roll_deg = 0.0f, g_pitch_deg = 0.0f;
static unsigned long g_next = 0, g_last_imu = 0, g_last_log = 0;

/* ---------------- SSD1306 表情（face.c 移植） ---------------- */
static uint8_t fb[PAGES][W];
static face_expr_t g_expr = EXPR_NEUTRAL;
static float g_blink_t = 0.0f;
static int g_blink = 0;
static uint8_t g_page = 0, g_dirty = 0;

static void oled_cmd(const uint8_t *d, size_t n)
{
    Wire.beginTransmission(OLED_ADDR);
    Wire.write((uint8_t)0x00);
    for (size_t i = 0; i < n; i++) Wire.write(d[i]);
    Wire.endTransmission();
}

static void px(int x, int y, int on)
{
    if (x < 0 || x >= W || y < 0 || y >= H) return;
    if (on) fb[y >> 3][x] |= (uint8_t)(1u << (y & 7));
    else fb[y >> 3][x] &= (uint8_t)~(1u << (y & 7));
}

static void rect(int x0, int y0, int x1, int y1, int on)
{
    for (int y = y0; y <= y1; y++)
        for (int x = x0; x <= x1; x++) px(x, y, on);
}

static void line(int x0, int y0, int x1, int y1, int on)
{
    int dx = (x1 > x0) ? (x1 - x0) : (x0 - x1);
    int dy = (y1 > y0) ? (y1 - y0) : (y0 - y1);
    int sx = (x0 < x1) ? 1 : -1;
    int sy = (y0 < y1) ? 1 : -1;
    int err = dx - dy;
    for (;;) {
        px(x0, y0, on);
        if (x0 == x1 && y0 == y1) break;
        int e2 = 2 * err;
        if (e2 > -dy) { err -= dy; x0 += sx; }
        if (e2 < dx) { err += dx; y0 += sy; }
    }
}

static void circle(int cx, int cy, int rad, int on)
{
    int x = rad, y = 0, err = 1 - rad;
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
    memset(fb, 0, sizeof(fb));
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

static void flush_page(int page)
{
    uint8_t cmd[3] = { (uint8_t)(0xB0 | page), 0x00, 0x10 };
    oled_cmd(cmd, 3);
    for (int off = 0; off < W; off += 16) {
        int n = (W - off < 16) ? (W - off) : 16;
        Wire.beginTransmission(OLED_ADDR);
        Wire.write((uint8_t)0x40);
        for (int i = 0; i < n; i++) Wire.write(fb[page][off + i]);
        Wire.endTransmission();
    }
}

static void face_flush(void)
{
    for (int p = 0; p < PAGES; p++) flush_page(p);
    g_page = 0;
    g_dirty = 0;
}

static void face_flush_step(void)
{
    if (!g_dirty) return;
    flush_page(g_page);
    g_page = (uint8_t)((g_page + 1) % PAGES);
    if (g_page == 0) g_dirty = 0;
}

static void face_init(void)
{
    static const uint8_t init_cmds[] = {
        0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40,
        0x8D, 0x14, 0x20, 0x00, 0xA1, 0xC8, 0xDA, 0x12,
        0x81, 0xCF, 0xD9, 0xF1, 0xDB, 0x40, 0xA4, 0xA6, 0xAF
    };
    g_expr = EXPR_NEUTRAL;
    draw();
    g_dirty = 1;
    oled_cmd(init_cmds, sizeof(init_cmds));
    face_flush();
}

static void face_set(face_expr_t e)
{
    if (e >= EXPR_COUNT) e = EXPR_NEUTRAL;
    g_expr = e;
    g_blink_t = 0.0f;
    g_blink = 0;
    draw();
    g_dirty = 1;
}

static face_expr_t face_get(void)
{
    return g_expr;
}

static void face_tick(float dt)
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

/* ---------------- 步态与逆运动学（gait.c 移植） ---------------- */
static float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

static float wrap01(float v)
{
    v -= floorf(v);
    return v < 0.0f ? v + 1.0f : v;
}

static void gait_foot(int leg, float t, float height, foot_t *f)
{
    float ph = wrap01(t * GAIT_FREQ_HZ + GAIT_PHASE[leg]);
    f->y = 0.0f;
    if (ph < GAIT_DUTY) {
        f->x = GAIT_STROKE_MM - 2.0f * GAIT_STROKE_MM * (ph / GAIT_DUTY);
        f->z = -height;
    } else {
        float u = (ph - GAIT_DUTY) / (1.0f - GAIT_DUTY);
        float w = 0.5f - 0.5f * cosf((float)M_PI * u);
        f->x = -GAIT_STROKE_MM + 2.0f * GAIT_STROKE_MM * w;
        f->z = -height + GAIT_LIFT_MM * sinf((float)M_PI * u);
    }
}

static void gait_ik(float x, float z, float *th_deg, float *q_deg)
{
    float d = sqrtf(x * x + z * z);
    if (d > LEG_L1_MM + LEG_L2_MM - 0.5f) d = LEG_L1_MM + LEG_L2_MM - 0.5f;
    if (d < 1.0f) d = 1.0f;
    float al = atan2f(z, x) * RAD2DEG;
    float c1 = (d * d + LEG_L1_MM * LEG_L1_MM - LEG_L2_MM * LEG_L2_MM) / (2.0f * d * LEG_L1_MM);
    float c2 = (LEG_L1_MM * LEG_L1_MM + LEG_L2_MM * LEG_L2_MM - d * d) / (2.0f * LEG_L1_MM * LEG_L2_MM);
    float be = acosf(clampf(c1, -1.0f, 1.0f)) * RAD2DEG;
    float ga = acosf(clampf(c2, -1.0f, 1.0f)) * RAD2DEG;
    *th_deg = al - be;
    *q_deg = 180.0f - ga;
}

static void gait_cmd(float x, float z, float *pitch_rad, float *knee_rad)
{
    float th, q;
    gait_ik(x, z, &th, &q);
    *pitch_rad = clampf(-(th - TH1M_DEG) * DEG2RAD, P_CMD_MIN, P_CMD_MAX);
    *knee_rad = clampf(-(q - QNM_DEG) * DEG2RAD, K_CMD_MIN, K_CMD_MAX);
}

static float slewf(float cur, float tgt, float max_delta)
{
    float d = tgt - cur;
    if (d > max_delta) d = max_delta;
    if (d < -max_delta) d = -max_delta;
    return cur + d;
}

static void robot_set_state(robot_state_t st)
{
    if (r.state != st) {
        r.state = st;
        r.t = 0.0f;
    }
}

static void robot_init(void)
{
    memset(&r, 0, sizeof(r));
    r.state = ST_STAND;
    r.height_mm = STAND_HEIGHT_MM;
    r.height_target_mm = STAND_HEIGHT_MM;
    r.walk_dir = 1.0f;
}

static void robot_step(float dt)
{
    float tgt_blend = (r.state == ST_WALK || r.state == ST_TURN) ? 1.0f : 0.0f;
    float step = dt / BLEND_S;
    float target_h = r.height_target_mm;
    if (r.state == ST_CROUCH) target_h = CROUCH_HEIGHT_MM;
    if (r.state == ST_SLEEP) target_h = SLEEP_HEIGHT_MM;

    r.t += dt;
    r.height_mm = slewf(r.height_mm, target_h, HEIGHT_SLEW_MM_S * dt);
    if (r.blend < tgt_blend) {
        r.blend += step;
        if (r.blend > tgt_blend) r.blend = tgt_blend;
    } else if (r.blend > tgt_blend) {
        r.blend -= step;
        if (r.blend < tgt_blend) r.blend = tgt_blend;
    }
    float b = r.blend;

    for (int i = 0; i < 4; i++) {
        foot_t g = { 0.0f, 0.0f, -r.height_mm };
        if (r.state == ST_WALK) {
            gait_foot(i, r.t, r.height_mm, &g);
            g.x *= r.walk_dir;
        }
        float x = b * g.x;
        float z = -r.height_mm + b * (g.z + r.height_mm);
        float p, k;
        gait_cmd(x, z, &p, &k);
        r.pitch[i] = slewf(r.pitch[i], p, SLEW_RAD_S * dt);
        r.knee[i] = slewf(r.knee[i], k, SLEW_RAD_S * dt);
        if (r.state == ST_FAULT) {
            r.pitch[i] = 0.0f;
            r.knee[i] = 0.0f;
        }
    }
    if (r.tail_wag) r.tail = TAIL_SWEEP_RAD * sinf(TWO_PI * TAIL_FREQ_HZ * r.t);
    else r.tail = b * TAIL_SWEEP_RAD * sinf(TWO_PI * TAIL_FREQ_HZ * r.t);
}

static Servo s_leg[4];
static Servo s_tail;

static void robot_apply(void)
{
    for (int i = 0; i < 4; i++) {
        float deg = 90.0f + r.pitch[i] * RAD2DEG;
        s_leg[i].write((int)constrain((int)roundf(deg), 0, 180));
    }
    float tdeg = 90.0f + r.tail * RAD2DEG;
    s_tail.write((int)constrain((int)roundf(tdeg), 0, 180));
}

/* ---------------- MPU6050 读取与安全监控 ---------------- */
static bool mpu_read(uint8_t reg, uint8_t *buf, size_t n)
{
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom((int)MPU_ADDR, (int)n) != (int)n) return false;
    for (size_t i = 0; i < n; i++) buf[i] = Wire.read();
    return true;
}

static void mpu_write(uint8_t reg, uint8_t val)
{
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(reg);
    Wire.write(val);
    Wire.endTransmission();
}

static void imu_init(void)
{
    uint8_t who = 0;
    mpu_read(0x75, &who, 1);
    mpu_write(0x6B, 0x00);
    mpu_write(0x1A, 0x03);
    mpu_write(0x1C, 0x00);
    Serial.print("[IMU] MPU6050 WHO_AM_I=0x");
    Serial.println(who, HEX);
}

static void imu_update(void)
{
    uint8_t b[6];
    if (!mpu_read(0x3B, b, 6)) {
        g_imu_ok = false;
        return;
    }
    int16_t ax = (int16_t)((b[0] << 8) | b[1]);
    int16_t ay = (int16_t)((b[2] << 8) | b[3]);
    int16_t az = (int16_t)((b[4] << 8) | b[5]);
    if (ax == 0 && ay == 0 && az == 0) {
        g_imu_ok = false;
        return;
    }
    g_imu_ok = true;
    float fx = ax / 16384.0f;
    float fy = ay / 16384.0f;
    float fz = az / 16384.0f;
    g_roll_deg = atan2f(fy, fz) * RAD2DEG;
    g_pitch_deg = atan2f(-fx, sqrtf(fy * fy + fz * fz)) * RAD2DEG;
}

static void check_safety(void)
{
    bool tilt = g_imu_ok && (fabsf(g_roll_deg) > 45.0f || fabsf(g_pitch_deg) > 45.0f);
    if (tilt && r.state != ST_FAULT) {
        r.state = ST_FAULT;
        r.t = 0.0f;
        r.tail_wag = 0;
        face_set(EXPR_DIZZY);
        Serial.println("[SAFE] IMU 倾角超限（>45°）→ ST_FAULT / DIZZY");
    } else if (!tilt && r.state == ST_FAULT) {
        r.height_target_mm = STAND_HEIGHT_MM;
        robot_set_state(ST_STAND);
        face_set(EXPR_NEUTRAL);
        Serial.println("[SAFE] 恢复水平 → ST_STAND");
    }

    if (g_vbat_mv < VBAT_LOW_MV && !g_low_latched) {
        g_low_latched = true;
        r.height_target_mm = CROUCH_HEIGHT_MM;
        r.tail_wag = 0;
        robot_set_state(ST_CROUCH);
        face_set(EXPR_SLEEPY);
        Serial.println("[SAFE] 电池 < 6.6 V → 降速蹲伏 / SLEEPY");
    } else if (g_vbat_mv >= VBAT_LOW_MV + 200 && g_low_latched) {
        g_low_latched = false;
        r.height_target_mm = STAND_HEIGHT_MM;
        robot_set_state(ST_STAND);
        face_set(EXPR_NEUTRAL);
        Serial.println("[SAFE] 电压恢复 → ST_STAND");
    }
}

/* ---------------- 动作库（behavior.c 移植） ---------------- */
static void behavior_action(uint8_t id)
{
    if (id >= ACT_COUNT) id = ACT_STAND;
    g_action = id;
    g_action_t = 0.0f;
    r.tail_wag = 0;
    switch (id) {
    case ACT_WALK_FWD:
        r.walk_dir = 1.0f;
        robot_set_state(ST_WALK);
        face_set(EXPR_HAPPY);
        break;
    case ACT_WALK_BACK:
        r.walk_dir = -1.0f;
        robot_set_state(ST_WALK);
        face_set(EXPR_CURIOUS);
        break;
    case ACT_TURN_LEFT:
    case ACT_TURN_RIGHT:
        r.walk_dir = 1.0f;
        robot_set_state(ST_STAND);
        face_set(EXPR_CURIOUS);
        Serial.println("[ACT] Wokwi 无外展舵机，转向仅演示表情");
        break;
    case ACT_CROUCH:
        robot_set_state(ST_CROUCH);
        face_set(EXPR_SLEEPY);
        break;
    case ACT_SLEEP:
        robot_set_state(ST_SLEEP);
        face_set(EXPR_SLEEPY);
        break;
    case ACT_WAKE:
        r.height_target_mm = STAND_HEIGHT_MM;
        robot_set_state(ST_STAND);
        face_set(EXPR_BLINK);
        break;
    case ACT_WAG_TAIL:
        robot_set_state(ST_STAND);
        r.tail_wag = 1;
        face_set(EXPR_HAPPY);
        break;
    case ACT_STRETCH:
    case ACT_WAVE:
    case ACT_DANCE:
        robot_set_state(ST_STAND);
        r.tail_wag = 1;
        face_set(EXPR_HAPPY);
        break;
    default:
        r.height_target_mm = STAND_HEIGHT_MM;
        robot_set_state(ST_STAND);
        face_set(EXPR_NEUTRAL);
        break;
    }
}

static void behavior_tick(float dt)
{
    g_action_t += dt;
    face_tick(dt);
    if (g_action_t > 2.5f &&
        (g_action == ACT_STRETCH || g_action == ACT_WAVE || g_action == ACT_DANCE)) {
        behavior_action(ACT_STAND);
    }
}

/* ---------------- 0xAA 协议（protocol.c 移植） ---------------- */
static uint8_t crc8(const uint8_t *data, uint16_t len)
{
    uint8_t crc = 0x00u;
    for (uint16_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++)
            crc = (crc & 0x80u) ? (uint8_t)((crc << 1) ^ 0x07u) : (uint8_t)(crc << 1);
    }
    return crc;
}

static void proto_send(uint8_t cmd, const uint8_t *payload, uint8_t len)
{
    uint8_t frame[PROTO_MAX_PAYLOAD + 4];
    if (len > PROTO_MAX_PAYLOAD) len = PROTO_MAX_PAYLOAD;
    frame[0] = PROTO_HEAD;
    frame[1] = (uint8_t)(len + 2);
    frame[2] = cmd;
    if (len) memcpy(&frame[3], payload, len);
    frame[3 + len] = crc8(&frame[2], (uint16_t)(len + 1));
    Serial.write(frame, len + 4);
}

static void behavior_send_status(void)
{
    uint8_t p[4];
    p[0] = (uint8_t)r.state;
    p[1] = (uint8_t)face_get();
    p[2] = (uint8_t)(g_vbat_mv / 100u);
    p[3] = (uint8_t)(r.blend * 100.0f);
    proto_send(0x10, p, 4);
}

static void handle_cmd(uint8_t cmd, const uint8_t *payload, uint8_t len)
{
    Serial.print("[PROTO] cmd=0x");
    Serial.print(cmd, HEX);
    Serial.print(" len=");
    Serial.println(len);
    switch (cmd) {
    case 0x01:
        if (len >= 1) behavior_action(payload[0]);
        break;
    case 0x02:
        if (len >= 1) face_set((face_expr_t)payload[0]);
        break;
    case 0x03:
        if (len >= 1 && payload[0] >= 70 && payload[0] <= 115)
            r.height_target_mm = (float)payload[0];
        break;
    case 0x10:
        behavior_send_status();
        break;
    default:
        break;
    }
}

static uint8_t g_pstate = 0, g_plen = 0, g_pidx = 0;
static uint8_t g_pbuf[PROTO_MAX_PAYLOAD + 3];

static void proto_feed(uint8_t byte)
{
    switch (g_pstate) {
    case 0:
        if (byte == PROTO_HEAD) g_pstate = 1;
        break;
    case 1:
        if (byte < 2 || byte > PROTO_MAX_PAYLOAD + 2) g_pstate = 0;
        else {
            g_plen = byte;
            g_pidx = 0;
            g_pstate = 2;
        }
        break;
    case 2:
        g_pbuf[g_pidx++] = byte;
        if (g_pidx >= g_plen) {
            uint8_t crc = crc8(g_pbuf, (uint16_t)(g_plen - 1));
            if (crc == g_pbuf[g_plen - 1]) handle_cmd(g_pbuf[0], &g_pbuf[1], (uint8_t)(g_plen - 2));
            else {
                Serial.print("[PROTO] CRC8 error: calc=0x");
                Serial.print(crc, HEX);
                Serial.print(" got=0x");
                Serial.println(g_pbuf[g_plen - 1], HEX);
            }
            g_pstate = 0;
        }
        break;
    default:
        g_pstate = 0;
        break;
    }
}

/* ---------------- 串口文本命令行 ---------------- */
static char g_line[72];
static uint8_t g_line_len = 0;
static const char *const EXPR_NAME[EXPR_COUNT] = {
    "NEUTRAL", "HAPPY", "BLINK", "CURIOUS", "SLEEPY", "ANGRY", "DIZZY"
};
static const char *const STATE_NAME[7] = {
    "BOOT", "STAND", "WALK", "TURN", "CROUCH", "SLEEP", "FAULT"
};
static const char *const ACT_NAME[ACT_COUNT] = {
    "stand", "walk", "back", "left", "right", "crouch", "stretch",
    "wave", "wag", "dance", "sleep", "wake"
};

static void print_help(void)
{
    Serial.println(F("--- 命令 ---"));
    Serial.println(F("help | status | tilt          : 帮助 / 状态 / 姿态"));
    Serial.println(F("walk | back | stand           : 前进 / 后退 / 站立"));
    Serial.println(F("crouch | sleep | wake | wag   : 蹲 / 睡 / 醒 / 摇尾"));
    Serial.println(F("stretch | wave | dance       : 伸展 / 挥爪 / 跳舞"));
    Serial.println(F("act <0-11> | expr <0-6>      : 按编号执行动作 / 表情"));
    Serial.println(F("simv <mv>                   : 模拟电池电压 6000-8400 mV"));
    Serial.println(F("hex AA 03 02 01 2D          : 注入 0xAA 二进制帧（CRC8 校验）"));
}

static void print_status(void)
{
    Serial.print("state="); Serial.print(STATE_NAME[r.state]);
    Serial.print(" act="); Serial.print(ACT_NAME[g_action]);
    Serial.print(" expr="); Serial.print(EXPR_NAME[face_get()]);
    Serial.print(" roll="); Serial.print(g_roll_deg, 1);
    Serial.print(" pitch="); Serial.print(g_pitch_deg, 1);
    Serial.print(" vbat="); Serial.print(g_vbat_mv);
    Serial.print("mV adc="); Serial.print((int)(g_vbat_mv * VBAT_DIV_RATIO));
    Serial.print("mV h="); Serial.print(r.height_mm, 1);
    Serial.print(" blend="); Serial.println(r.blend, 2);
}

static void hex_exec(char *p)
{
    uint16_t n = 0;
    while (*p) {
        while (*p == ' ') p++;
        if (!*p) break;
        char *end = NULL;
        long v = strtol(p, &end, 16);
        if (end == p) break;
        proto_feed((uint8_t)(v & 0xFF));
        n++;
        p = end;
    }
    Serial.print("[CMD] hex bytes fed: ");
    Serial.println(n);
}

static void line_exec(char *s)
{
    while (*s == ' ') s++;
    if (!*s) return;
    if (!strcmp(s, "help")) { print_help(); return; }
    if (!strcmp(s, "walk")) { behavior_action(ACT_WALK_FWD); Serial.println("[CMD] walk"); return; }
    if (!strcmp(s, "back")) { behavior_action(ACT_WALK_BACK); Serial.println("[CMD] back"); return; }
    if (!strcmp(s, "stand")) { behavior_action(ACT_STAND); Serial.println("[CMD] stand"); return; }
    if (!strcmp(s, "crouch")) { behavior_action(ACT_CROUCH); Serial.println("[CMD] crouch"); return; }
    if (!strcmp(s, "sleep")) { behavior_action(ACT_SLEEP); Serial.println("[CMD] sleep"); return; }
    if (!strcmp(s, "wake")) { behavior_action(ACT_WAKE); Serial.println("[CMD] wake"); return; }
    if (!strcmp(s, "wag")) { behavior_action(ACT_WAG_TAIL); Serial.println("[CMD] wag"); return; }
    if (!strcmp(s, "stretch")) { behavior_action(ACT_STRETCH); Serial.println("[CMD] stretch"); return; }
    if (!strcmp(s, "wave")) { behavior_action(ACT_WAVE); Serial.println("[CMD] wave"); return; }
    if (!strcmp(s, "dance")) { behavior_action(ACT_DANCE); Serial.println("[CMD] dance"); return; }
    if (!strcmp(s, "status")) { print_status(); behavior_send_status(); return; }
    if (!strcmp(s, "tilt")) {
        Serial.print("IMU ok="); Serial.print(g_imu_ok);
        Serial.print(" roll="); Serial.print(g_roll_deg, 2);
        Serial.print(" pitch="); Serial.println(g_pitch_deg, 2);
        return;
    }
    if (!strncmp(s, "expr ", 5)) {
        int n = atoi(s + 5);
        if (n >= 0 && n < EXPR_COUNT) {
            face_set((face_expr_t)n);
            Serial.print("[CMD] expr ");
            Serial.println(EXPR_NAME[n]);
        }
        return;
    }
    if (!strncmp(s, "act ", 4)) {
        int n = atoi(s + 4);
        if (n >= 0 && n < ACT_COUNT) {
            behavior_action((uint8_t)n);
            Serial.print("[CMD] act ");
            Serial.println(ACT_NAME[n]);
        }
        return;
    }
    if (!strncmp(s, "simv ", 5)) {
        int mv = atoi(s + 5);
        if (mv >= 6000 && mv <= 8400) {
            g_vbat_mv = (uint16_t)mv;
            Serial.print("[CMD] sim vbat = ");
            Serial.print(mv);
            Serial.println(" mV");
        }
        return;
    }
    if (!strncmp(s, "hex ", 4)) { hex_exec(s + 4); return; }
    Serial.print("[CMD] unknown: ");
    Serial.println(s);
}

static void serial_handle(void)
{
    while (Serial.available() > 0) {
        int ci = Serial.read();
        if (ci < 0) break;
        uint8_t c = (uint8_t)ci;
        proto_feed(c);
        if (c == PROTO_HEAD) { g_line_len = 0; continue; }
        if (c == '\r') continue;
        if (c == '\n') {
            if (g_line_len) {
                g_line[g_line_len] = 0;
                line_exec(g_line);
                g_line_len = 0;
            }
            continue;
        }
        if (c >= 0x20 && c < 0x7F && g_line_len < sizeof(g_line) - 1) g_line[g_line_len++] = (char)c;
        if (g_line_len >= sizeof(g_line) - 1) g_line_len = 0;
    }
}

/* ---------------- setup / loop ---------------- */
void setup()
{
    Serial.begin(115200);
    Wire.begin();
    Wire.setClock(400000);
    pinMode(PIN_LED, OUTPUT);
    digitalWrite(PIN_LED, HIGH);

    face_init();
    imu_init();

    static const int pins[4] = { SERVO_FL, SERVO_FR, SERVO_RL, SERVO_RR };
    for (int i = 0; i < 4; i++) {
        s_leg[i].attach(pins[i]);
        s_leg[i].write(90);
    }
    s_tail.attach(SERVO_TAIL);
    s_tail.write(90);

    robot_init();
    behavior_action(ACT_STAND);
    face_flush();

    g_next = millis();
    g_last_imu = millis();
    g_last_log = millis();

    Serial.println();
    Serial.println(F("=== DeskPet V5 · Wokwi 演示（STM32F103 替代 STM32F411）==="));
    Serial.println(F("I2C: OLED 0x3C + MPU6050 0x68 | Servo: PA8 PB0 PA1 PA0 PA2"));
    Serial.println(F("PCA9685 由 5 路舵机直驱替代；输入 help 查看命令"));
}

void loop()
{
    serial_handle();

    unsigned long now = millis();
    if (now - g_last_imu >= 20) {
        g_last_imu = now;
        imu_update();
    }

    if ((long)(now - g_next) >= 0) {
        g_next += 10;
        behavior_tick(0.01f);
        check_safety();
        robot_step(0.01f);
        robot_apply();
        face_flush_step();
    }

    if (now - g_last_log >= 1000) {
        g_last_log = now;
        Serial.print("T="); Serial.print(now / 1000);
        Serial.print("s "); print_status();
    }
}
