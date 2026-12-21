#ifndef ROBOT_H
#define ROBOT_H

#include <stdint.h>

typedef enum {
    ST_BOOT = 0,
    ST_STAND,
    ST_WALK,
    ST_TURN,
    ST_CROUCH,
    ST_SLEEP,
    ST_FAULT
} robot_state_t;

typedef struct {
    robot_state_t state;
    float t;              /* 状态内时间 s */
    float t_total;        /* 总运行时间 s */
    float blend;          /* 0=站立 1=步态 */
    float height_mm;      /* 当前站高 */
    float height_target_mm; /* 站立目标站高（可由协议覆盖） */
    float omega_dps;      /* 转向角速度，+左转 */
    float walk_dir;       /* +1 前进，-1 后退 */
    int tail_wag;         /* 站立时独立摆尾 */
    uint16_t batt_mv;     /* 最近一次电池电压 mV */
    uint16_t low_cnt;     /* 欠压连续计数（10 ms/次） */
    float roll[4];        /* 外展命令 rad */
    float pitch[4];       /* 俯仰命令 rad（相对中位） */
    float knee[4];        /* 膝命令 rad */
    float tail;           /* 尾命令 rad */
} robot_t;

void robot_init(robot_t *r);
void robot_set_state(robot_t *r, robot_state_t st);
void robot_set_turn(robot_t *r, float omega_dps);
void robot_set_walk_dir(robot_t *r, float dir);
void robot_set_tail_wag(robot_t *r, int on);
void robot_step(robot_t *r, float dt);
void robot_apply(const robot_t *r);

#endif
