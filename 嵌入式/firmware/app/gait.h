#ifndef GAIT_H
#define GAIT_H

typedef struct {
    float x; /* 前 +，相对俯仰轴 */
    float y; /* 左 +，相对腿平面 */
    float z; /* 上 +，相对髋轴 */
} foot_t;

/* leg: 0=FL 1=FR 2=RL 3=RR */
void gait_foot(int leg, float t, float height, foot_t *f);
void gait_ik(float x, float z, float *th_deg, float *q_deg);

/* 平面 2-DOF：足端相对俯仰轴 (x, z) -> 俯仰/膝命令 rad */
void gait_cmd(int leg, float x, float z, float *pitch_rad, float *knee_rad);

/* 3-DOF：x 为腿平面内前后，y 为相对腿平面的横向偏移，z 为髋轴下高度
 * 内部按 V5 外展臂 (PITCH_DX, PITCH_DY) 折算外展角，再走平面逆解 */
void gait_cmd3(int leg, float x, float y, float z,
               float *roll_rad, float *pitch_rad, float *knee_rad);
float gait_knee_to_servo(float knee_rad);

/* 转向足端：绕机身中心旋转，输出腿平面坐标 (x, y, z) */
void gait_turn_foot(int leg, float t, float height, float omega_dps,
                    float icr_mm, foot_t *f);

float gait_tail(float t);

#endif
