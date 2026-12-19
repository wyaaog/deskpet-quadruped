# -*- coding: utf-8 -*-
"""3 自由度转向步态：在四拍爬行上叠加机身偏航

思路：支撑相把足端在机身系内绕机身中心反向旋转（-ω·t），摆动相平滑转回，
一个周期净转 ωT。足端 xy 经 hip3_target 折算成 (偏航角, 平面内 x)，再走原 2-DOF 逆解。
"""
import math

import leg_kin as LK

LEGS = LK.LEGS
GAIT = LK.GAIT


class TurnGait:
    def __init__(self, omega_dps, height=None, stride=None, lift=None, duty=None, freq=None,
                 icr_mm=0.0):
        self.omega = omega_dps
        self.height = GAIT["stance_height_mm"] if height is None else height
        self.x0 = GAIT["stroke_x"] if stride is None else stride
        self.lift = GAIT["lift"] if lift is None else lift
        self.du = GAIT["duty"] if duty is None else duty
        self.f = GAIT["freq_hz"] if freq is None else freq
        self.T = 1.0 / self.f
        # 转向瞬心横向偏移：0 = 原地转；>0 = 弧线（瞬心在转向内侧）
        self.cy = icr_mm * (1.0 if omega_dps >= 0 else -1.0)

    def targets(self, t):
        """-> {leg: (roll_deg, x_plane, z_plane)}"""
        out = {}
        for lg in LEGS:
            ph = (t * self.f + GAIT["phase"][lg]) % 1.0
            if ph < self.du:
                x = self.x0 - 2 * self.x0 * (ph / self.du)
                z = -self.height
                theta = -self.omega * self.T * ph
            else:
                u = (ph - self.du) / (1.0 - self.du)
                w = 0.5 - 0.5 * math.cos(math.pi * u)
                x = -self.x0 + 2 * self.x0 * w
                z = -self.height + self.lift * math.sin(math.pi * u)
                theta = -self.omega * self.T * self.du * (1.0 - w)
            hx, hy = LK.HIP_POS[lg]
            px, py = hx + x, hy - self.cy
            c, s = math.cos(math.radians(theta)), math.sin(math.radians(theta))
            bx = px * c - py * s
            by = px * s + py * c + self.cy
            phi, xp, zp = LK.hip3_target(lg, (bx, by), z)
            out[lg] = (phi, xp, zp)
        return out

    def tail(self, t):
        return LK.CFG["tail"]["sweep_deg"] * math.sin(2 * math.pi * LK.CFG["tail"]["freq_hz"] * t)
