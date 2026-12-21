# -*- coding: utf-8 -*-
"""V5 交互式 3D 爆炸图 HTML 生成器
================================================================
装配链（前后 x 轴串联）：
  底盘托板 → 外展 MG90S（轴 x）→ 套筒臂 → 髋座（俯仰 MG996R + 膝 MG90S）→ 腿

零件 15 种 / 45 件：
  1 底盘托板  2 上层机身  3 头部  4 尾座  5 尾臂
  6 外展臂 7 髋座 8 大腿 9 小腿 10 曲柄2 11 曲柄1 12 连杆 13 推杆
  14 O2 加长轴  15 膝轴延长套

输出：../整机3D可拖动爆炸图.html（单文件，离线可开）
"""
import base64
import json
from pathlib import Path

import numpy as np
import trimesh

import hip_bracket_v3 as HV3
import hip_abduct_mount as HA
import hip_carrier as HC
import chassis_lower as CH
import body_upper as BU
import head_unit as HD
import tail_unit as TU

BASE = Path(__file__).resolve().parent
LIB = BASE / "viewer_lib"
OUT = BASE.parent / "整机3D可拖动爆炸图.html"

# ---- 整机关键尺寸 ----
LEG_X, LEG_Y, Z_HIP = 93.0, 70.0, -11.4
AB_X, AB_Y = 42.0, 42.0
PLATE_L, PLATE_W, T = 140.0, 130.0, 4.0
SHELL_H = 46.0

ORDER = ["chassis", "body", "head", "pod", "arm", "abduct", "carrier",
         "thigh", "shank", "crank2", "crank1", "coupler", "pushrod",
         "o2shaft", "kshaft"]
NUM = {k: i + 1 for i, k in enumerate(ORDER)}
NAME = {"chassis": "底盘托板", "body": "上层机身", "head": "头部总成",
        "pod": "尾座", "arm": "尾臂", "abduct": "外展臂", "carrier": "髋座",
        "thigh": "大腿", "shank": "小腿", "crank2": "曲柄 2", "crank1": "曲柄 1",
        "coupler": "连杆", "pushrod": "推杆",
        "o2shaft": "O2 加长轴", "kshaft": "膝轴延长套"}
QTY = {"chassis": 1, "body": 1, "head": 1, "pod": 1, "arm": 1,
       "abduct": 4, "carrier": 4, "thigh": 4, "shank": 4,
       "crank2": 4, "crank1": 4, "coupler": 4, "pushrod": 4,
       "o2shaft": 4, "kshaft": 4}
CFG = json.load(open(BASE / "params_v4.json", encoding="utf-8"))
COLOR = {
    "chassis": "#8fb0d0", "body": "#d8b94e", "head": "#c0392b",
    "pod": "#8d6e63", "arm": "#c0673b", "abduct": "#4f86a8",
    "carrier": "#9dbfd8", "thigh": "#1f4e79", "shank": "#2e9e57",
    "crank2": "#b03a2e", "crank1": "#7d3c98",
    "coupler": "#8e44ad", "pushrod": "#e67e22",
    "o2shaft": "#556270", "kshaft": "#6b7a8f",
}
SERVO_COLOR = "#34495e"
SERVO_INFO = [("MG996R", "髋俯仰", 4, 55.0), ("MG90S", "外展", 4, 13.4),
              ("MG90S", "膝", 4, 13.4), ("MG90S", "尾", 1, 13.4)]

LEGS = [(1, 1), (1, -1), (-1, 1), (-1, -1)]

# 腿件爆炸偏移（y 外拉 + z 抬升阶梯；四杆小件沿 x 错开避免重叠）
OFF_LEG = {"abduct": (0, 36, 20), "carrier": (0, 36, 66), "thigh": (0, 56, 114),
           "shank": (0, 76, 162), "crank2": (-30, 98, 210), "crank1": (-10, 98, 210),
           "coupler": (10, 98, 210), "pushrod": (30, 98, 210),
           "o2shaft": (0, 36, 66), "kshaft": (0, 36, 66)}


# ============================================================
# 1. 几何
# ============================================================
def xform_leg(mesh, sy):
    """腿局部 (x, y 沿腿向下, z 叠层向外) → O2 为原点的整机方向"""
    v = mesh.vertices.copy()
    out = np.column_stack([v[:, 0], sy * v[:, 2], v[:, 1]])
    f = mesh.faces if sy > 0 else mesh.faces[:, ::-1]
    mm = trimesh.Trimesh(vertices=out, faces=f, process=False)
    if mm.volume < 0:
        mm.invert()
    return mm


def mirror_axis(m, axis):
    mm = m.copy()
    v = mm.vertices.copy()
    v[:, axis] = -v[:, axis]
    mm.vertices = v
    mm.faces = mm.faces[:, ::-1]
    return mm


def build_geoms():
    g = {}
    g["chassis"] = CH.build()
    g["body"] = BU.build().mesh()
    g["head"] = HD.build().mesh()
    g["pod"] = TU.build_pod()
    g["arm"] = TU.build_arm()

    ab_f = HA.build_arm()
    ab_r = HA.mirror_x(ab_f)
    cr_f = HC.build_carrier(1)
    cr_r = HC.build_carrier(-1)
    o2_f = HC.build_o2_shaft(1)
    o2_r = HC.build_o2_shaft(-1)
    ks_f = HC.build_knee_shaft(1)
    ks_r = HC.build_knee_shaft(-1)
    for fx, tag in ((1, "F"), (-1, "R")):
        for pair in (("abduct", ab_f if fx > 0 else ab_r),
                     ("carrier", cr_f if fx > 0 else cr_r),
                     ("o2shaft", o2_f if fx > 0 else o2_r),
                     ("kshaft", ks_f if fx > 0 else ks_r)):
            base = pair[1]
            g[f"{pair[0]}_{tag}L"] = base
            g[f"{pair[0]}_{tag}R"] = mirror_axis(base, 1)

    for k in ("thigh", "shank", "crank2", "crank1", "coupler", "pushrod"):
        m = getattr(HV3, "build_" + k)().mesh()
        g[k + "_L"] = xform_leg(m, +1)
        g[k + "_R"] = xform_leg(m, -1)
    for k, m in g.items():
        if m.volume < 0:
            m.invert()
    return g


def build_scene():
    parts, servos = [], []

    def P(gid, pos, off, lb=False):
        parts.append({"g": gid, "pos": list(map(float, pos)),
                      "off": list(map(float, off)), "lb": lb})

    # ---- 主体 ----
    P("chassis", (0, 0, 0), (0, 0, 0), True)
    P("body", (0, 0, T), (0, 0, 260), True)
    P("head", (PLATE_L / 2 + 9, 0, T + 26), (PLATE_L / 2 + 66, 0, 300), True)
    P("pod", (0, 0, 0), (-55, 0, -45), True)
    P("arm", (0, 0, 0), (-50, 0, 55), True)

    # ---- 四腿 ----
    for fx, sy in LEGS:
        ftag = "F" if fx > 0 else "R"
        ltag = "L" if sy > 0 else "R"
        first = (fx == 1 and sy == 1)
        for key in ("abduct", "carrier", "o2shaft", "kshaft"):
            o = OFF_LEG[key if key in OFF_LEG else "carrier"]
            P(f"{key}_{ftag}{ltag}", (0, 0, 0), (0, sy * o[1], o[2]), first)
        for k in ("thigh", "shank", "crank2", "crank1", "coupler", "pushrod"):
            o = OFF_LEG[k]
            P(k + "_" + ltag, (fx * LEG_X, sy * LEG_Y, Z_HIP),
              (0, sy * o[1], o[2]), first)
    return parts, servos, 0


def build_servos():
    S = []
    M90 = (28.5, 12.2, 22.8)
    M996 = (40.7, 36.5, 19.7)

    def add(kind, role, pos, dims, off, lb=False):
        S.append({"k": kind, "role": role, "pos": list(map(float, pos)),
                  "dims": list(map(float, dims)),
                  "off": list(map(float, off)), "lb": lb})

    for fx, sy in LEGS:
        first = (fx == 1 and sy == 1)
        add("MG90S", "外展", (fx * AB_X, sy * AB_Y, Z_HIP), M90, (0, 0, 0), first)
        add("MG996R", "髋俯仰", (fx * LEG_X, sy * 45.4, Z_HIP), M996,
            (0, sy * 34, 96), first)
        add("MG90S", "膝", (fx * LEG_X + HC.K_DX, sy * 43.2, HC.K_Z), (22.8, 22.4, 12.2),
            (0, sy * 34, 96), first)
    add("MG90S", "尾", (-84, 0, -8), (22.8, 12.2, 28.5), (-120, 0, 40), True)
    return S


# ============================================================
# 2. HTML
# ============================================================
def read_lib(name):
    t = (LIB / name).read_text(encoding="utf-8", errors="strict")
    assert "</script" not in t.lower(), f"{name} 含 </script>"
    return t


def b64_stl(m):
    return base64.b64encode(trimesh.exchange.stl.export_stl(m)).decode("ascii")


HTML_HEAD = """<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>四足桌宠 · 3D 交互爆炸图（V5 前后轴串联）</title>
<style>
  html,body{margin:0;height:100%;overflow:hidden;background:#0e141b;
    font-family:"Microsoft YaHei","PingFang SC",Arial,sans-serif;}
  canvas{display:block;}
  #ui{position:fixed;top:14px;left:14px;width:340px;max-height:calc(100vh - 28px);
    overflow-y:auto;background:rgba(13,19,26,.88);backdrop-filter:blur(6px);
    border:1px solid #2a3644;border-radius:12px;padding:14px 16px;color:#cfd8e3;
    font-size:12px;line-height:1.5;user-select:none;z-index:10;}
  #ttl{font-size:16px;font-weight:700;color:#fff;}
  #sub{color:#7f93a8;font-size:11px;margin:2px 0 10px;}
  .row{display:flex;align-items:center;gap:8px;margin:6px 0;}
  .row input[type=range]{flex:1;accent-color:#4f86a8;}
  #tv{width:38px;text-align:right;color:#9fc2dd;font-variant-numeric:tabular-nums;}
  .btns{display:flex;flex-wrap:wrap;gap:6px;margin:8px 0 4px;}
  .btns button{background:#1c2836;color:#cfd8e3;border:1px solid #33445a;
    border-radius:7px;padding:4px 10px;font-size:12px;cursor:pointer;}
  .btns button:hover{background:#27394d;}
  .btns button.on{background:#2f6b8f;border-color:#4f86a8;color:#fff;}
  .sect{margin:10px 0 4px;font-weight:700;color:#9fc2dd;font-size:12px;
    border-top:1px solid #26313f;padding-top:8px;}
  #legend{display:grid;grid-template-columns:1fr 1fr;gap:2px 10px;}
  .li{display:flex;align-items:center;gap:5px;white-space:nowrap;}
  .dot{width:10px;height:10px;border-radius:3px;flex:0 0 10px;}
  .q{color:#6f8397;font-size:10.5px;}
  #sleg .li{margin:1px 0;}
  #sum{margin-top:10px;color:#8fa4b8;font-size:11px;border-top:1px solid #26313f;
    padding-top:8px;}
  #hint{position:fixed;bottom:12px;left:50%;transform:translateX(-50%);
    color:#64798d;font-size:11.5px;background:rgba(13,19,26,.7);
    padding:5px 14px;border-radius:14px;border:1px solid #243040;z-index:10;
    user-select:none;white-space:nowrap;}
  #err{position:fixed;inset:0;display:none;place-items:center;color:#e88;font-size:14px;}
</style>
</head>
<body>
<div id="err">WebGL 不可用，请换 Chrome / Edge 打开</div>
<div id="ui">
  <div id="ttl">四足桌宠 · 3D 交互爆炸图</div>
  <div id="sub">V5.2 前后轴串联 · 15 种打印件 + 13 舵机</div>
  <div class="row"><span>装配</span><input id="t" type="range" min="0" max="100" value="100"><span id="tv">100%</span></div>
  <div class="btns">
    <button id="b0">装配</button><button id="b1" class="on">爆炸</button>
    <button id="bRot">自动旋转</button><button id="bLab" class="on">标签</button>
    <button id="bView">重置视角</button>
  </div>
  <div class="sect">打印件 15 种 / 45 件 · 净重 __MASS_PRINT__ g</div>
  <div id="legend">__LEGEND__</div>
  <div class="sect">舵机 13 个（立方体示意）· __MASS_SERVO__ g</div>
  <div id="sleg">__SLEG__</div>
  <div id="sum">__SUM_LINE__<br>
    站距 186(x) × 140(y)　侧翻 32.5° / 纵翻 40.2°<br>
    视角：x 前 · y 左 · z 上　地面在 z = -119.4</div>
</div>
<div id="hint">左键拖动旋转 · 滚轮缩放 · 右键平移 · 滑杆调爆炸程度</div>
<script>__THREE__</script>
<script>__ORBIT__</script>
<script>__STLLOADER__</script>
<script>
var DATA = __DATA__;
</script>
<script>
__APP__
</script>
</body>
</html>
"""

APP_JS = r"""
(function(){
var CAM0=[520,-640,300], TGT0=[0,20,60];
var scene,camera,renderer,controls,partsGroup,servoGroup,labelGroup;
var labelItems=[],targetT=1,curT=1;
var slider=document.getElementById('t'),tv=document.getElementById('tv');

function geoFromB64(b64){
  var bin=atob(b64),n=bin.length,buf=new ArrayBuffer(n),u=new Uint8Array(buf);
  for(var i=0;i<n;i++)u[i]=bin.charCodeAt(i);
  return new THREE.STLLoader().parse(buf);
}
function bubbleSprite(num,color){
  var c=document.createElement('canvas');c.width=96;c.height=96;
  var g=c.getContext('2d');
  g.beginPath();g.arc(48,48,38,0,Math.PI*2);g.fillStyle=color;g.fill();
  g.lineWidth=6;g.strokeStyle='#ffffff';g.stroke();
  g.fillStyle='#ffffff';g.font='bold 44px Arial';g.textAlign='center';g.textBaseline='middle';
  g.fillText(String(num),48,51);
  var tex=new THREE.CanvasTexture(c);tex.minFilter=THREE.LinearFilter;
  var s=new THREE.Sprite(new THREE.SpriteMaterial({map:tex,depthTest:false,transparent:true}));
  s.scale.set(17,17,1);s.renderOrder=20;return s;
}
function textSprite(txt,bg){
  var c=document.createElement('canvas');c.width=320;c.height=80;
  var g=c.getContext('2d');
  g.fillStyle=bg;
  var w=30+txt.length*30;
  g.beginPath();
  var x0=(320-w)/2,y0=12,h=56,r=14;
  g.moveTo(x0+r,y0);g.arcTo(x0+w,y0,x0+w,y0+h,r);g.arcTo(x0+w,y0+h,x0,y0+h,r);
  g.arcTo(x0,y0+h,x0,y0,r);g.arcTo(x0,y0,x0+w,y0,r);g.closePath();g.fill();
  g.strokeStyle='#ffffff';g.lineWidth=4;g.stroke();
  g.fillStyle='#ffffff';g.font='bold 34px "Microsoft YaHei",Arial';
  g.textAlign='center';g.textBaseline='middle';g.fillText(txt,160,42);
  var tex=new THREE.CanvasTexture(c);tex.minFilter=THREE.LinearFilter;
  var s=new THREE.Sprite(new THREE.SpriteMaterial({map:tex,depthTest:false,transparent:true}));
  s.scale.set(w*0.115,h*0.115,1);s.renderOrder=20;return s;
}
function setPos(o,p,off,t){
  o.position.set(p[0]+off[0]*t,p[1]+off[1]*t,p[2]+off[2]*t);
}
function init(){
  try{
    renderer=new THREE.WebGLRenderer({antialias:true});
  }catch(e){document.getElementById('err').style.display='grid';return;}
  renderer.setPixelRatio(Math.min(window.devicePixelRatio||1,2));
  renderer.setSize(window.innerWidth,window.innerHeight);
  document.body.appendChild(renderer.domElement);

  scene=new THREE.Scene();
  scene.background=new THREE.Color(0x0e141b);
  scene.fog=new THREE.Fog(0x0e141b,1600,3600);

  camera=new THREE.PerspectiveCamera(42,window.innerWidth/window.innerHeight,1,7000);
  camera.up.set(0,0,1);
  camera.position.set(CAM0[0],CAM0[1],CAM0[2]);

  controls=new THREE.OrbitControls(camera,renderer.domElement);
  controls.target.set(TGT0[0],TGT0[1],TGT0[2]);
  controls.enableDamping=true;controls.dampingFactor=0.08;
  controls.autoRotateSpeed=1.0;

  scene.add(new THREE.HemisphereLight(0xffffff,0x3a4656,0.95));
  var d1=new THREE.DirectionalLight(0xffffff,0.85);d1.position.set(260,-380,460);scene.add(d1);
  var d2=new THREE.DirectionalLight(0x8fa8c8,0.35);d2.position.set(-360,300,180);scene.add(d2);

  var grid=new THREE.GridHelper(900,45,0x3a4656,0x1d2733);
  grid.rotation.x=Math.PI/2;grid.position.set(0,0,-121);scene.add(grid);

  partsGroup=new THREE.Group();servoGroup=new THREE.Group();labelGroup=new THREE.Group();
  scene.add(partsGroup);scene.add(servoGroup);scene.add(labelGroup);

  DATA.parts.forEach(function(p){
    var m=new THREE.Mesh(geoFromB64(DATA.geoms[p.g]),
      new THREE.MeshStandardMaterial({color:p.color,roughness:0.62,metalness:0.06,flatShading:true}));
    m.userData={pos:p.pos,off:p.off};
    partsGroup.add(m);
    if(p.lb){
      var s=bubbleSprite(p.num,p.color);
      labelGroup.add(s);
      labelItems.push({obj:s,base:p.pos,off:p.off,dz:24});
    }
  });
  DATA.servos.forEach(function(v){
    var m=new THREE.Mesh(new THREE.BoxGeometry(v.dims[0],v.dims[1],v.dims[2]),
      new THREE.MeshStandardMaterial({color:0x34495e,roughness:0.5,metalness:0.18,
        flatShading:true,emissive:0x0a1219}));
    m.userData={pos:v.pos,off:v.off};
    servoGroup.add(m);
    if(v.lb){
      var s=textSprite(v.k+' '+v.role,'#34495e');
      labelGroup.add(s);
      labelItems.push({obj:s,base:v.pos,off:v.off,dz:20});
    }
  });

  slider.addEventListener('input',function(){
    targetT=slider.value/100;tv.textContent=slider.value+'%';syncBtns();
  });
  document.getElementById('b0').addEventListener('click',function(){
    targetT=0;slider.value=0;tv.textContent='0%';syncBtns();});
  document.getElementById('b1').addEventListener('click',function(){
    targetT=1;slider.value=100;tv.textContent='100%';syncBtns();});
  document.getElementById('bRot').addEventListener('click',function(e){
    controls.autoRotate=!controls.autoRotate;e.target.classList.toggle('on');});
  document.getElementById('bLab').addEventListener('click',function(e){
    labelGroup.visible=!labelGroup.visible;e.target.classList.toggle('on');});
  document.getElementById('bView').addEventListener('click',resetView);

  window.addEventListener('resize',function(){
    camera.aspect=window.innerWidth/window.innerHeight;
    camera.updateProjectionMatrix();
    renderer.setSize(window.innerWidth,window.innerHeight);
  });
}
function syncBtns(){
  document.getElementById('b0').classList.toggle('on',targetT<0.5);
  document.getElementById('b1').classList.toggle('on',targetT>=0.5);
}
function resetView(){
  camera.position.set(CAM0[0],CAM0[1],CAM0[2]);
  controls.target.set(TGT0[0],TGT0[1],TGT0[2]);
}
function animate(){
  requestAnimationFrame(animate);
  curT+=(targetT-curT)*0.12;
  if(Math.abs(targetT-curT)<0.0006)curT=targetT;
  partsGroup.children.forEach(function(m){
    var u=m.userData;setPos(m,u.pos,u.off,curT);});
  servoGroup.children.forEach(function(m){
    var u=m.userData;setPos(m,u.pos,u.off,curT);});
  labelItems.forEach(function(it){
    setPos(it.obj,it.base,it.off,curT);
    it.obj.position.z+=it.dz;});
  controls.update();
  renderer.render(scene,camera);
}
init();
if(renderer)animate();
})();
"""


def main():
    print("=" * 74)
    print("V5 交互式 3D 爆炸图生成")
    print("=" * 74)

    geoms = build_geoms()
    parts, _, _ = build_scene()
    servos = build_servos()

    # 补齐色标与序号（几何 ID 前缀 → 零件键）
    for p in parts:
        gid = p["g"]
        k = next((o for o in ORDER if gid.startswith(o)), "chassis")
        p["color"] = COLOR[k]
        p["num"] = NUM[k]

    tri = 0
    data = {"geoms": {}, "parts": parts, "servos": servos}
    for gid, m in geoms.items():
        data["geoms"][gid] = b64_stl(m)
        tri += len(m.faces)
        print(f"  {gid:12s} {len(m.faces):6d} tri  {abs(float(m.volume))/1000:7.2f} cm³")
    js = json.dumps(data, ensure_ascii=False, separators=(",", ":"))
    print(f"  合计 {tri} 三角面，数据 {len(js)/1e6:.1f} MB")
    print(f"  零件实例 {len(parts)}  舵机 {len(servos)}")

    legend = "".join(
        f'<div class="li"><span class="dot" style="background:{COLOR[k]}"></span>'
        f'{NUM[k]} {NAME[k]} <span class="q">×{QTY[k]}</span></div>' for k in ORDER)
    sleg = "".join(
        f'<div class="li"><span class="dot" style="background:{SERVO_COLOR}"></span>'
        f'{k} ×{n} {role} <span class="q">{m*n:.0f}g</span></div>'
        for k, role, n, m in SERVO_INFO)

    # ---- 质量汇总：打印件按 STL 体积 × PLA 密度计算，其余取 params_v4.json ----
    rho = CFG["print"]["density_g_cm3"]
    key_of = {}
    for gid in geoms:
        k = next((o for o in ORDER if gid.startswith(o)), None)
        if k:
            key_of.setdefault(k, gid)
    mass_print = sum(abs(float(geoms[key_of[k]].volume)) / 1000.0 * rho * QTY[k] for k in ORDER)
    sb = CFG["servo_body"]
    mass_servo = 4 * sb["MG996R"]["mass_g"] + 9 * sb["MG90S"]["mass_g"]
    mass_batt = CFG["layout"]["battery"]["mass_g"]
    mass_elec = CFG["electronics"]["mass_g"]
    mass_aux = CFG["layout"]["backplane"]["mass_g"] + sum(CFG["electronics"].get("aux_mass_g", {}).values())
    mass_fast = CFG["electronics"]["fastener_g"]
    mass_total = mass_print + mass_servo + mass_batt + mass_elec + mass_aux + mass_fast
    sum_line = (f"整机 ≈ {mass_total:.1f} g（模型 0.9995 kg：打印件 {mass_print:.1f} g · "
                f"舵机 {mass_servo:.1f} g · 电池 {mass_batt:.0f} g · "
                f"电子/辅件 {mass_elec + mass_aux:.0f} g · 紧固件 {mass_fast:.1f} g）")
    print(f"  质量：打印件 {mass_print:.1f} g + 舵机 {mass_servo:.1f} g + 电池 {mass_batt:.0f} g "
          f"+ 电子/辅件 {mass_elec + mass_aux:.0f} g + 紧固件 {mass_fast:.1f} g = {mass_total:.1f} g")

    html = (HTML_HEAD
            .replace("__LEGEND__", legend)
            .replace("__SLEG__", sleg)
            .replace("__MASS_PRINT__", f"{mass_print:.1f}")
            .replace("__MASS_SERVO__", f"{mass_servo:.1f}")
            .replace("__SUM_LINE__", sum_line)
            .replace("__THREE__", read_lib("three.min.js"))
            .replace("__ORBIT__", read_lib("OrbitControls.js"))
            .replace("__STLLOADER__", read_lib("STLLoader.js"))
            .replace("__DATA__", js)
            .replace("__APP__", APP_JS))
    OUT.write_text(html, encoding="utf-8")
    print(f"\n  输出：{OUT}  ({OUT.stat().st_size/1e6:.1f} MB)")


if __name__ == "__main__":
    main()
