#include "behavior.h"

#include "hal.h"
#include "pet_params.h"

static behavior_t *g_b;

void behavior_init(behavior_t *b, robot_t *r)
{
    b->robot = r;
    b->action = ACT_STAND;
    b->t = 0.0f;
    g_b = b;
}

void behavior_action(behavior_t *b, uint8_t id)
{
    robot_t *r = b->robot;

    if (id >= ACT_COUNT) id = ACT_STAND;
    b->action = (action_t)id;
    b->t = 0.0f;
    r->tail_wag = 0;
    if (r->state == ST_FAULT) r->low_cnt = 0;

    switch (b->action) {
    case ACT_WALK_FWD:
        robot_set_walk_dir(r, 1.0f);
        face_set(EXPR_HAPPY);
        break;
    case ACT_WALK_BACK:
        robot_set_walk_dir(r, -1.0f);
        face_set(EXPR_CURIOUS);
        break;
    case ACT_TURN_LEFT:
        robot_set_turn(r, 20.0f);
        face_set(EXPR_CURIOUS);
        break;
    case ACT_TURN_RIGHT:
        robot_set_turn(r, -20.0f);
        face_set(EXPR_CURIOUS);
        break;
    case ACT_CROUCH:
        robot_set_state(r, ST_CROUCH);
        face_set(EXPR_SLEEPY);
        break;
    case ACT_SLEEP:
        robot_set_state(r, ST_SLEEP);
        face_set(EXPR_SLEEPY);
        break;
    case ACT_WAKE:
        r->height_target_mm = STAND_HEIGHT_MM;
        robot_set_state(r, ST_STAND);
        face_set(EXPR_BLINK);
        break;
    case ACT_WAG_TAIL:
        robot_set_state(r, ST_STAND);
        r->tail_wag = 1;
        face_set(EXPR_HAPPY);
        break;
    case ACT_STRETCH:
    case ACT_WAVE:
    case ACT_DANCE:
        robot_set_state(r, ST_STAND);
        r->tail_wag = 1;
        face_set(EXPR_HAPPY);
        break;
    default:
        r->height_target_mm = STAND_HEIGHT_MM;
        robot_set_state(r, ST_STAND);
        face_set(EXPR_NEUTRAL);
        break;
    }
}

void behavior_on_cmd(uint8_t cmd, const uint8_t *payload, uint8_t len)
{
    if (!g_b) return;

    switch (cmd) {
    case CMD_ACTION:
        if (len >= 1) behavior_action(g_b, payload[0]);
        break;
    case CMD_EXPR:
        if (len >= 1) face_set((face_expr_t)payload[0]);
        break;
    case CMD_GAIT:
        /* 预留：运行期步态参数由 params 生成，当前只接受站高覆盖 */
        if (len >= 1 && payload[0] >= 70 && payload[0] <= 115)
            g_b->robot->height_target_mm = (float)payload[0];
        break;
    case CMD_ESTOP:
        g_b->action = ACT_STAND;
        g_b->t = 0.0f;
        g_b->robot->tail_wag = 0;
        robot_set_state(g_b->robot, ST_FAULT);
        face_set(EXPR_DIZZY);
        break;
    case CMD_STATUS:
        behavior_send_status();
        break;
    default:
        break;
    }
}

void behavior_tick(behavior_t *b, float dt)
{
    b->t += dt;
    face_tick(dt);

    /* 伸展/挥爪/跳舞 2.5 s 后回到站立 */
    if (b->t > 2.5f &&
        (b->action == ACT_STRETCH || b->action == ACT_WAVE || b->action == ACT_DANCE)) {
        behavior_action(b, ACT_STAND);
    }
}

void behavior_send_status(void)
{
    uint8_t p[4];
    if (!g_b) return;
    p[0] = (uint8_t)g_b->robot->state;
    p[1] = (uint8_t)face_get();
    p[2] = (uint8_t)(hal_adc_mv() / 100u);      /* 0.1 V */
    p[3] = (uint8_t)(g_b->robot->blend * 100.0f);
    proto_send(CMD_STATUS, p, 4);
}
