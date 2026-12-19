# -*- coding: utf-8 -*-
"""生成整机可交互 3D 查看器（单文件 HTML，Three.js 内嵌，断网可用）
功能：拖动旋转 / 滚轮缩放 / Shift 拖动平移 / 零件显隐 / 爆炸 / 关节滑杆 / 步态播放
输出：sim/pet/pet_viewer.html
"""
import base64
import json
import math
import sys
from pathlib import Path

import trimesh

BASE = Path(__file__).resolve().parent.parent
SIM = Path(__file__).resolve().parent
MECH = BASE / "硬件设计"
sys.path.insert(0, str(MECH))
import leg_kin as LK  # noqa: E402
from viewer_lib import pack  # noqa: E402

OUT = SIM / "pet"
OUT.mkdir(exist_ok=True)
CFG = json.load(open(MECH / "params_v4.json", encoding="utf-8"))
LEG, BODY, GAIT, JP = CFG["leg"], CFG["body"], CFG["gait"], CFG["joint"]
TAIL = CFG["tail"]

TH1N, QN = LK.ik_m(0.0, -LEG["H0"])
P_BASE = TH1N + 90.0
P_LO = -(-JP["pitch_min_deg"] - P_BASE)
P_HI = -(-JP["pitch_max_deg"] - P_BASE)
K_LO = -(-JP["knee_min_deg"] - QN)
K_HI = -(-JP["knee_max_deg"] - QN)

A = (LEG["L1_thigh"] * math.cos(math.radians(TH1N)), 0.0,
     LEG["L1_thigh"] * math.sin(math.radians(TH1N)))

LEGS = [("FL", 1, 1, "L"), ("FR", 1, -1, "R"), ("RL", -1, 1, "L"), ("RR", -1, -1, "R")]
MESH = BASE / "硬件设计" / "v3" / "meshes"

meshes = {}
for name in ("hip", "thigh", "shank"):
    for tag in ("L", "R"):
        meshes[f"{name}_{tag}"] = pack(trimesh.load(MESH / f"{name}_{tag}.stl"), f"{name}_{tag}")

body_meshes = {}
for name in ("body_base", "body_cover", "body_hatch"):
    body_meshes[name] = pack(trimesh.load(BASE / "硬件设计" / "body" / f"{name}.stl"), name)

SRV = CFG["servo_body"]
servos = dict(
    pitch=dict(size=[SRV["MG996R"]["size"][0], SRV["MG996R"]["size"][2], SRV["MG996R"]["size"][1]],
               local=[0, 30.45, 0], mirror=True, color=0x1f4e79),
    roll=dict(size=[SRV["MG92B"]["size"][2], SRV["MG92B"]["size"][1], SRV["MG92B"]["size"][0]],
              local=[-34.0, 0.0, 0.0], mirror=False, color=0x2e7d32),
    knee=dict(size=[SRV["MG90S"]["size"][0], SRV["MG90S"]["size"][1], SRV["MG90S"]["size"][2]],
              local=[0, 15.1, -34.0], mirror=True, color=0xb06500),
)

data = dict(meshes=meshes, bodyMeshes=body_meshes, servos=servos,
            legs=[dict(n=n, fx=fx, side=side, tag=t) for n, fx, side, t in LEGS],
            A=[round(v, 3) for v in A],
            body=[BODY["length"], BODY["width"], BODY["height"]],
            body_c=[0, 0, BODY["mount_from_hip_mm"] + BODY["height"] / 2.0],
            hip=[BODY["hip_x"], BODY["hip_half_width"]],
            tail=dict(mount=[TAIL["mount_x_mm"], 0, TAIL["axis_height_mm"]], len=TAIL["length_mm"], r=6,
                      sweep=TAIL["sweep_deg"]),
            display=dict(pos=CFG["display"]["pos_mm"], module=CFG["display"]["module_mm"]),
            neutral=[round(TH1N, 3), round(QN, 3)],
            limits=dict(p=[round(P_LO, 2), round(P_HI, 2)], k=[round(K_LO, 2), round(K_HI, 2)]),
            gait=dict(f=GAIT["freq_hz"], duty=GAIT["duty"], stroke=GAIT["stroke_x"],
                      lift=GAIT["lift"], stance=GAIT["stance_height_mm"], phase=GAIT["phase"]),
            leg_len=[LEG["L1_thigh"], LEG["L2_shank"]], h0=LEG["H0"])

three = (SIM / "vendor" / "three.min.js").read_text(encoding="utf-8")
html = (Path(__file__).resolve().parent / "pet_viewer_template.html").read_text(encoding="utf-8")
html = html.replace("__THREE__", three)
html = html.replace("__DATA__", json.dumps(data, ensure_ascii=False))
(OUT / "pet_viewer.html").write_text(html, encoding="utf-8")
print(f"查看器：{OUT / 'pet_viewer.html'}（{(OUT / 'pet_viewer.html').stat().st_size / 1024:.0f} KB）")
