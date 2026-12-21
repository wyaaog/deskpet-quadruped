# -*- coding: utf-8 -*-
"""params_v4.json -> firmware/app/pet_params.h（固件只读生成文件）"""
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
CFG = json.load(open(ROOT / "硬件设计" / "params_v4.json", encoding="utf-8"))
OUT = ROOT / "嵌入式" / "firmware" / "app" / "pet_params.h"

LEG, J, G, T = CFG["leg"], CFG["joint"], CFG["gait"], CFG["tail"]
HR, SC = CFG["hip_roll"], CFG["electronics"]["servo_channels"]
L1, L2, H0 = LEG["L1_thigh"], LEG["L2_shank"], LEG["H0"]


def ik_m(x, z):
    d = min(math.hypot(x, z), L1 + L2 - 0.5)
    al = math.degrees(math.atan2(z, x))
    be = math.degrees(math.acos(max(-1, min(1, (d * d + L1 * L1 - L2 * L2) / (2 * d * L1)))))
    ga = math.degrees(math.acos(max(-1, min(1, (L1 * L1 + L2 * L2 - d * d) / (2 * L1 * L2)))))
    return al - be, 180.0 - ga


TH1M, QNM = ik_m(0.0, -H0)
P_BASE = TH1M + 90.0
P_LO, P_HI = -J["pitch_max_deg"], -J["pitch_min_deg"]
K_LO, K_HI = -J["knee_max_deg"], -J["knee_min_deg"]
p_cmd = sorted((math.radians(-(P_HI - P_BASE)), math.radians(-(P_LO - P_BASE))))
k_cmd = sorted((math.radians(-(K_HI - QNM)), math.radians(-(K_LO - QNM))))

PH = [G["phase"][k] for k in ("FL", "FR", "RL", "RR")]
AB_CH = SC["abduct"]
P_CH = SC["pitch"]
K_CH = SC["knee"]
AB_POS = HR["abduct_pos_mm"]
P_OFF = HR["pitch_offset_mm"]
ROLL_LIM = math.radians(HR["range_deg"])

KC = CFG["knee_para"].get("ratio_curve", [[k_cmd[0], 1.93], [k_cmd[1], 2.23]])
CAL = CFG["electronics"].get("servo_cal", {})


def pad16(vals, default):
    vals = list(vals or [])
    return (vals + [default] * 16)[:16]


CAL_CENTER = pad16(CAL.get("center_us"), 1500.0)
CAL_DIR = pad16(CAL.get("dir"), 1)
CAL_MIN = pad16(CAL.get("min_us"), 500)
CAL_MAX = pad16(CAL.get("max_us"), 2500)
h = f"""// 自动生成：嵌入式/tools/gen_params.py，请勿手改
// 源：硬件设计/params_v4.json (v{CFG['meta']['version']})
#ifndef PET_PARAMS_H
#define PET_PARAMS_H

#define LEG_L1_MM          {L1:.3f}f
#define LEG_L2_MM          {L2:.3f}f
#define LEG_H0_MM          {H0:.3f}f
#define TH1M_DEG           {TH1M:.4f}f
#define QNM_DEG            {QNM:.4f}f

#define GAIT_FREQ_HZ       {G['freq_hz']:.3f}f
#define GAIT_DUTY          {G['duty']:.3f}f
#define GAIT_STROKE_MM     {G['stroke_x']:.3f}f
#define GAIT_LIFT_MM       {G['lift']:.3f}f
#define GAIT_STANCE_MM     {G['stance_height_mm']:.3f}f
static const float GAIT_PHASE[4] = {{ {', '.join(f'{v:.3f}f' for v in PH)} }};  // FL FR RL RR

#define BODY_HIP_X_MM      {CFG['body']['hip_x']:.3f}f
#define BODY_HIP_Y_MM      {CFG['body']['hip_half_width']:.3f}f

#define P_CMD_MIN          {p_cmd[0]:.5f}f
#define P_CMD_MAX          {p_cmd[1]:.5f}f
#define K_CMD_MIN          {k_cmd[0]:.5f}f
#define K_CMD_MAX          {k_cmd[1]:.5f}f
#define ROLL_CMD_MIN       {-ROLL_LIM:.5f}f
#define ROLL_CMD_MAX       {ROLL_LIM:.5f}f

/* V5 前后轴串联：外展轴在内侧，俯仰轴经外展臂外移 (PITCH_DX, PITCH_DY) */
#define ABDUCT_X_MM        {AB_POS[0]:.3f}f
#define ABDUCT_Y_MM        {AB_POS[1]:.3f}f
#define PITCH_DX_MM        {P_OFF[0]:.3f}f
#define PITCH_DY_MM        {P_OFF[1]:.3f}f

#define STAND_HEIGHT_MM    {G['stance_height_mm']:.3f}f
#define HIGH_HEIGHT_MM     {H0:.3f}f
#define BLEND_S            {CFG.get('behavior', {}).get('blend_s', 0.8):.3f}f
#define SLEW_RAD_S         6.0f

#define TAIL_SWEEP_RAD     {math.radians(T['sweep_deg']):.5f}f
#define TAIL_FREQ_HZ       {T['freq_hz']:.3f}f
#define TAIL_CH            {SC['tail']}

/* 通道顺序：FL FR RL RR（与 PCA9685 背板一致） */
static const signed char ABDUCT_CH[4] = {{ {', '.join(str(v) for v in AB_CH)} }};
static const signed char PITCH_CH[4]  = {{ {', '.join(str(v) for v in P_CH)} }};
static const signed char KNEE_CH[4]   = {{ {', '.join(str(v) for v in K_CH)} }};

#define SERVO_CENTER_US    1500.0f
#define SERVO_US_PER_RAD   636.62f
#define SERVO_US_MIN       500
#define SERVO_US_MAX       2500

/* 膝 2:1 连杆映射表：关节命令(rad) -> 伺服/关节角速度比 */
#define KNEE_RATIO_POINTS  {len(KC)}
static const float KNEE_RATIO_CMD[KNEE_RATIO_POINTS] = {{ {', '.join(f'{float(a):.4f}f' for a, _ in KC)} }};
static const float KNEE_RATIO_VAL[KNEE_RATIO_POINTS] = {{ {', '.join(f'{float(b):.3f}f' for _, b in KC)} }};

/* 逐路舵机标定表（索引=PCA 通道 0..15，可由 params_v4.json 修改后重新生成） */
static const float SERVO_CENTER_US_TBL[16] = {{ {', '.join(f'{float(v):.1f}f' for v in CAL_CENTER)} }};
static const signed char SERVO_DIR_TBL[16] = {{ {', '.join(str(int(v)) for v in CAL_DIR)} }};
static const int SERVO_MIN_US_TBL[16] = {{ {', '.join(str(int(v)) for v in CAL_MIN)} }};
static const int SERVO_MAX_US_TBL[16] = {{ {', '.join(str(int(v)) for v in CAL_MAX)} }};

#endif
"""
OUT.parent.mkdir(parents=True, exist_ok=True)
OUT.write_text(h, encoding="utf-8")
print(f"生成 {OUT}")
print(f"  TH1M={TH1M:.2f}° QNM={QNM:.2f}°  P_cmd=[{p_cmd[0]:.4f},{p_cmd[1]:.4f}]  K_cmd=[{k_cmd[0]:.4f},{k_cmd[1]:.4f}]")
