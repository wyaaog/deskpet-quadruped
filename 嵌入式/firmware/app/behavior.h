#ifndef BEHAVIOR_H
#define BEHAVIOR_H

#include "face.h"
#include "protocol.h"
#include "robot.h"

typedef enum {
    ACT_STAND = 0,
    ACT_WALK_FWD,
    ACT_WALK_BACK,
    ACT_TURN_LEFT,
    ACT_TURN_RIGHT,
    ACT_CROUCH,
    ACT_STRETCH,
    ACT_WAVE,
    ACT_WAG_TAIL,
    ACT_DANCE,
    ACT_SLEEP,
    ACT_WAKE,
    ACT_COUNT
} action_t;

typedef struct {
    robot_t *robot;
    action_t action;
    float t;
} behavior_t;

void behavior_init(behavior_t *b, robot_t *r);
void behavior_action(behavior_t *b, uint8_t id);
void behavior_on_cmd(uint8_t cmd, const uint8_t *payload, uint8_t len);
void behavior_tick(behavior_t *b, float dt);
void behavior_send_status(void);

#endif
