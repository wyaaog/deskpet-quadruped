#ifndef FACE_H
#define FACE_H

typedef enum {
    EXPR_NEUTRAL = 0,
    EXPR_HAPPY,
    EXPR_BLINK,
    EXPR_CURIOUS,
    EXPR_SLEEPY,
    EXPR_ANGRY,
    EXPR_DIZZY,
    EXPR_COUNT
} face_expr_t;

void face_init(void);
void face_set(face_expr_t e);
face_expr_t face_get(void);
void face_tick(float dt);
void face_flush(void);       /* 整帧，仅上电/切表情时用 */
void face_flush_step(void);  /* 每次刷一页，主循环 10 ms 调一次 */

#endif
