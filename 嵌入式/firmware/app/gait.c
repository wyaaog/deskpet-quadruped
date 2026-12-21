#include "gait.h"
#include "pet_params.h"

#include <math.h>

#define DEG2RAD 0.017453293f
#define RAD2DEG 57.295780f
#define TWO_PI 6.283185307f
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

static float wrap01(float v)
{
    v -= floorf(v);
    return v < 0.0f ? v + 1.0f : v;
}

static int leg_fx(int leg)   /* 前后：FL/FR = +1, RL/RR = -1 */
{
    return (leg == 0 || leg == 1) ? 1 : -1;
}

static int leg_side(int leg) /* 左右：FL/RL = +1, FR/RR = -1 */
{
    return (leg == 0 || leg == 2) ? 1 : -1;
}

void gait_foot(int leg, float t, float height, foot_t *f)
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

void gait_ik(float x, float z, float *th_deg, float *q_deg)
{
    float d = sqrtf(x * x + z * z);
    float al, be, ga, c1, c2;

    if (d > LEG_L1_MM + LEG_L2_MM - 0.5f) d = LEG_L1_MM + LEG_L2_MM - 0.5f;
    if (d < 1.0f) d = 1.0f;

    al = atan2f(z, x) * RAD2DEG;
    c1 = (d * d + LEG_L1_MM * LEG_L1_MM - LEG_L2_MM * LEG_L2_MM) / (2.0f * d * LEG_L1_MM);
    c2 = (LEG_L1_MM * LEG_L1_MM + LEG_L2_MM * LEG_L2_MM - d * d) / (2.0f * LEG_L1_MM * LEG_L2_MM);
    be = acosf(clampf(c1, -1.0f, 1.0f)) * RAD2DEG;
    ga = acosf(clampf(c2, -1.0f, 1.0f)) * RAD2DEG;

    *th_deg = al - be;      /* 膝后凸：膝在髋-足连线后方 */
    *q_deg = 180.0f - ga;
}

void gait_cmd(int leg, float x, float z, float *pitch_rad, float *knee_rad)
{
    float th, q;
    (void)leg;
    gait_ik(x, z, &th, &q);
    *pitch_rad = clampf(-(th - TH1M_DEG) * DEG2RAD, P_CMD_MIN, P_CMD_MAX);
    *knee_rad = clampf(-(q - QNM_DEG) * DEG2RAD, K_CMD_MIN, K_CMD_MAX);
}

void gait_cmd3(int leg, float x, float y, float z,
               float *roll_rad, float *pitch_rad, float *knee_rad)
{
    const float a = (float)leg_side(leg) * PITCH_DY_MM;
    const float dy = a + y;
    float r = sqrtf(dy * dy + z * z);
    float z2, roll;

    (void)leg_fx(leg);

    if (r <= fabsf(a) + 1e-6f) {
        z2 = -r;
        roll = 0.0f;
    } else {
        z2 = -sqrtf(fmaxf(r * r - a * a, 0.0f));
        roll = atan2f(z, dy) - atan2f(z2, a);
    }

    *roll_rad = clampf(roll, ROLL_CMD_MIN, ROLL_CMD_MAX);
    gait_cmd(leg, x, z2, pitch_rad, knee_rad);
}

float gait_knee_to_servo(float knee_rad)
{
    float ratio;
    int i;
    if (KNEE_RATIO_POINTS <= 1) return knee_rad * KNEE_RATIO_VAL[0];
    if (knee_rad <= KNEE_RATIO_CMD[0]) return knee_rad * KNEE_RATIO_VAL[0];
    if (knee_rad >= KNEE_RATIO_CMD[KNEE_RATIO_POINTS - 1])
        return knee_rad * KNEE_RATIO_VAL[KNEE_RATIO_POINTS - 1];
    for (i = 1; i < KNEE_RATIO_POINTS; i++) {
        if (knee_rad <= KNEE_RATIO_CMD[i]) {
            float a = KNEE_RATIO_CMD[i - 1], b = KNEE_RATIO_CMD[i];
            float u = (knee_rad - a) / (b - a);
            ratio = KNEE_RATIO_VAL[i - 1] + u * (KNEE_RATIO_VAL[i] - KNEE_RATIO_VAL[i - 1]);
            return knee_rad * ratio;
        }
    }
    return knee_rad * KNEE_RATIO_VAL[KNEE_RATIO_POINTS - 1];
}

void gait_turn_foot(int leg, float t, float height, float omega_dps,
                    float icr_mm, foot_t *f)
{
    const float f_hz = GAIT_FREQ_HZ;
    const float period = 1.0f / f_hz;
    const float cy = icr_mm * (omega_dps >= 0.0f ? 1.0f : -1.0f);
    const float hx = (float)leg_fx(leg) * BODY_HIP_X_MM;
    const float hy = (float)leg_side(leg) * BODY_HIP_Y_MM;
    float ph = wrap01(t * f_hz + GAIT_PHASE[leg]);
    float x, z, theta, px, py, bx, by, c, s;

    if (ph < GAIT_DUTY) {
        x = GAIT_STROKE_MM - 2.0f * GAIT_STROKE_MM * (ph / GAIT_DUTY);
        z = -height;
        theta = -omega_dps * period * ph;
    } else {
        float u = (ph - GAIT_DUTY) / (1.0f - GAIT_DUTY);
        float w = 0.5f - 0.5f * cosf((float)M_PI * u);
        x = -GAIT_STROKE_MM + 2.0f * GAIT_STROKE_MM * w;
        z = -height + GAIT_LIFT_MM * sinf((float)M_PI * u);
        theta = -omega_dps * period * GAIT_DUTY * (1.0f - w);
    }

    /* 机身系内绕 (0, cy) 反向旋转，支撑相净转 ωT */
    px = hx + x;
    py = hy - cy;
    c = cosf(theta * DEG2RAD);
    s = sinf(theta * DEG2RAD);
    bx = px * c - py * s;
    by = px * s + py * c + cy;

    f->x = bx - hx;
    f->y = by - hy;
    f->z = z;
}

float gait_tail(float t)
{
    return TAIL_SWEEP_RAD * sinf(TWO_PI * TAIL_FREQ_HZ * t);
}
