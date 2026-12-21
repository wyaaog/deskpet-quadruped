#include "robot.h"

#include "gait.h"
#include "hal.h"
#include "pet_params.h"

#include <math.h>
#include <string.h>

#define CROUCH_HEIGHT_MM 80.0f
#define SLEEP_HEIGHT_MM  76.0f
#define HEIGHT_SLEW_MM_S 40.0f
#define BATT_LOW_MV      6600
#define BATT_LOW_TICKS   20      /* 20 × 10 ms = 200 ms 连续欠压进入 FAULT */

static float slew(float cur, float tgt, float max_delta)
{
    float d = tgt - cur;
    if (d > max_delta) d = max_delta;
    if (d < -max_delta) d = -max_delta;
    return cur + d;
}

static int is_gait_state(robot_state_t st)
{
    return st == ST_WALK || st == ST_TURN;
}

void robot_init(robot_t *r)
{
    memset(r, 0, sizeof(*r));
    r->state = ST_STAND;
    r->height_mm = STAND_HEIGHT_MM;
    r->height_target_mm = STAND_HEIGHT_MM;
    r->blend = 0.0f;
    r->omega_dps = 0.0f;
    r->walk_dir = 1.0f;
    r->tail_wag = 0;
}

void robot_set_state(robot_t *r, robot_state_t st)
{
    if (r->state != st) {
        r->state = st;
        r->t = 0.0f;
    }
}

void robot_set_turn(robot_t *r, float omega_dps)
{
    r->omega_dps = omega_dps;
    robot_set_state(r, ST_TURN);
}

void robot_set_walk_dir(robot_t *r, float dir)
{
    r->walk_dir = (dir < 0.0f) ? -1.0f : 1.0f;
    robot_set_state(r, ST_WALK);
}

void robot_set_tail_wag(robot_t *r, int on)
{
    r->tail_wag = on ? 1 : 0;
}

void robot_step(robot_t *r, float dt)
{
    float tgt_blend = is_gait_state(r->state) ? 1.0f : 0.0f;
    float step = dt / BLEND_S;
    float target_h = r->height_target_mm;
    float b;
    int i;

    r->t += dt;
    r->t_total += dt;

    r->batt_mv = hal_adc_mv();
    if (r->batt_mv < BATT_LOW_MV) {
        if (r->low_cnt < BATT_LOW_TICKS) r->low_cnt++;
    } else if (r->low_cnt > 0) {
        r->low_cnt--;
    }
    if (r->low_cnt >= BATT_LOW_TICKS && r->state != ST_FAULT)
        robot_set_state(r, ST_FAULT);
    if (r->state == ST_FAULT) tgt_blend = 0.0f;

    if (r->state == ST_CROUCH) target_h = CROUCH_HEIGHT_MM;
    if (r->state == ST_SLEEP) target_h = SLEEP_HEIGHT_MM;
    r->height_mm = slew(r->height_mm, target_h, HEIGHT_SLEW_MM_S * dt);

    if (r->blend < tgt_blend) {
        r->blend += step;
        if (r->blend > tgt_blend) r->blend = tgt_blend;
    } else if (r->blend > tgt_blend) {
        r->blend -= step;
        if (r->blend < tgt_blend) r->blend = tgt_blend;
    }
    b = r->blend;

    for (i = 0; i < 4; i++) {
        foot_t g;
        float x, y, z, roll, p, k;

        g.x = 0.0f;
        g.y = 0.0f;
        g.z = -r->height_mm;
        if (r->state == ST_WALK) {
            gait_foot(i, r->t, r->height_mm, &g);
            g.x *= r->walk_dir;
        } else if (r->state == ST_TURN) {
            gait_turn_foot(i, r->t, r->height_mm, r->omega_dps, 0.0f, &g);
        }

        x = 0.0f + b * (g.x - 0.0f);
        y = 0.0f + b * (g.y - 0.0f);
        z = -r->height_mm + b * (g.z + r->height_mm);

        gait_cmd3(i, x, y, z, &roll, &p, &k);
        if (r->state == ST_FAULT) {
            roll = 0.0f;
            p = 0.0f;
            k = 0.0f;
        }

        r->roll[i] = slew(r->roll[i], roll, SLEW_RAD_S * dt);
        r->pitch[i] = slew(r->pitch[i], p, SLEW_RAD_S * dt);
        r->knee[i] = slew(r->knee[i], k, SLEW_RAD_S * dt);
    }
    if (r->tail_wag)
        r->tail = TAIL_SWEEP_RAD * sinf(6.283185307f * TAIL_FREQ_HZ * r->t);
    else
        r->tail = b * gait_tail(r->t);
}

void robot_apply(const robot_t *r)
{
    int i;
    for (i = 0; i < 4; i++) {
        hal_servo_write(ABDUCT_CH[i], r->roll[i]);
        hal_servo_write(PITCH_CH[i], r->pitch[i]);
        hal_servo_write(KNEE_CH[i], gait_knee_to_servo(r->knee[i]));
    }
    hal_servo_write(TAIL_CH, r->tail);
}
