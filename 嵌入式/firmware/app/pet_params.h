// 自动生成：嵌入式/tools/gen_params.py，请勿手改
// 源：硬件设计/params_v4.json (v5.0)
#ifndef PET_PARAMS_H
#define PET_PARAMS_H

#define LEG_L1_MM          64.000f
#define LEG_L2_MM          64.000f
#define LEG_H0_MM          108.000f
#define TH1M_DEG           -122.4617f
#define QNM_DEG            64.9235f

#define GAIT_FREQ_HZ       1.300f
#define GAIT_DUTY          0.750f
#define GAIT_STROKE_MM     24.000f
#define GAIT_LIFT_MM       16.000f
#define GAIT_STANCE_MM     100.000f
static const float GAIT_PHASE[4] = { 0.000f, 0.500f, 0.750f, 0.250f };  // FL FR RL RR

#define BODY_HIP_X_MM      93.000f
#define BODY_HIP_Y_MM      70.000f

#define P_CMD_MIN          -0.65383f
#define P_CMD_MAX          0.56790f
#define K_CMD_MIN          -0.87400f
#define K_CMD_MAX          0.34773f
#define ROLL_CMD_MIN       -0.43633f
#define ROLL_CMD_MAX       0.43633f

/* V5 前后轴串联：外展轴在内侧，俯仰轴经外展臂外移 (PITCH_DX, PITCH_DY) */
#define ABDUCT_X_MM        42.000f
#define ABDUCT_Y_MM        42.000f
#define PITCH_DX_MM        51.000f
#define PITCH_DY_MM        28.000f

#define STAND_HEIGHT_MM    100.000f
#define HIGH_HEIGHT_MM     108.000f
#define BLEND_S            0.800f
#define SLEW_RAD_S         6.0f

#define TAIL_SWEEP_RAD     0.61087f
#define TAIL_FREQ_HZ       1.300f
#define TAIL_CH            12

/* 通道顺序：FL FR RL RR（与 PCA9685 背板一致） */
static const signed char ABDUCT_CH[4] = { 0, 1, 2, 3 };
static const signed char PITCH_CH[4]  = { 4, 5, 6, 7 };
static const signed char KNEE_CH[4]   = { 8, 9, 10, 11 };

#define SERVO_CENTER_US    1500.0f
#define SERVO_US_PER_RAD   636.62f
#define SERVO_US_MIN       500
#define SERVO_US_MAX       2500

#endif
