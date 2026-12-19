# -*- coding: utf-8 -*-
"""生成可拖动的髋座 3D 查看器（单文件 HTML，Three.js 已内嵌，断网可用）
=====================================================================
读取 hip_bracket.py 生成的装配几何，打包成压缩顶点/索引，写进 HTML。
功能：拖动旋转、滚轮缩放、自动旋转、零件显隐、爆炸视图、舵机包络。
"""
import base64
import json
import math
from pathlib import Path

import numpy as np
import trimesh

from hip_bracket import load_dims, build_fixed, build_swing, build_sector, build_pinion

BASE = Path(__file__).resolve().parent
SIM = BASE.parent / "sim"
OUT = BASE / "hip_viewer.html"


def pack(mesh, name):
    m = mesh.copy()
    m.merge_vertices()
    v = m.vertices.astype("<f4")
    f = m.faces.astype("<u4")
    if len(v) <= 65535:
        idx = f.astype("<u2")
        dtype = "u16"
    else:
        idx = f.astype("<u4")
        dtype = "u32"
    d = dict(name=name, nv=int(len(v)), ni=int(f.size), dtype=dtype,
             pos=base64.b64encode(v.tobytes()).decode(),
             idx=base64.b64encode(idx.tobytes()).decode())
    return d


def main():
    d = load_dims()
    m_fixed = build_fixed(d).mesh()
    m_swing = build_swing(d).mesh()
    _, gear_print = build_sector(d)
    _, pin_print = build_pinion(d)

    # 齿轮装配位姿：打印坐标 (u,v,w) -> 设计坐标 (x=w+gx0, y=v, z=-u)
    T = np.array([[0, 0, 1, d["gx"][0]],
                  [0, 1, 0, 0.0],
                  [-1, 0, 0, 0.0],
                  [0, 0, 0, 1]], float)
    m_gear = gear_print.copy()
    m_gear.apply_transform(T)
    m_pin = pin_print.copy()
    m_pin.apply_transform(T)
    c = m_pin.bounds.mean(axis=0)
    m_pin.apply_translation((0, -c[1], d["pin"][1] - c[2]))

    parts = [pack(m_fixed, "fixed"), pack(m_swing, "swing"),
             pack(m_gear, "gear"), pack(m_pin, "pinion")]
    three_js = (SIM / "vendor" / "three.min.js").read_text(encoding="utf-8")

    meta = dict(
        leg=d["cfg"]["leg"],
        gt=d["gt"],
        hb=d["hb"],
        o2=d["O2"], d=d["D"], q=d["Q"],
        mass=dict(fixed=float(m_fixed.volume) * 1.24e-3,
                  swing=float(m_swing.volume) * 1.24e-3,
                  gear=float(m_gear.volume) * 1.24e-3,
                  pinion=float(m_pin.volume) * 1.24e-3),
    )

    html = TEMPLATE.replace("__THREE__", three_js)
    html = html.replace("__PARTS__", json.dumps(parts, ensure_ascii=False))
    html = html.replace("__META__", json.dumps(meta, ensure_ascii=False))
    OUT.write_text(html, encoding="utf-8")
    kb = OUT.stat().st_size / 1024
    print(f"3D 查看器已生成：{OUT}（{kb:.0f} KB）")
    print(f"  顶点/面：{sum(p['nv'] for p in parts)} / {sum(p['ni'] for p in parts)//3}")


TEMPLATE = r"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>髋座 3D 装配 · 拖动查看</title>
<style>
  :root{--ink:#16222f;--sub:#5d6d7e;--line:#dde5ee;--blue:#1f4e79}
  *{box-sizing:border-box}
  html,body{margin:0;height:100%;overflow:hidden}
  body{font-family:"Microsoft YaHei","Segoe UI",system-ui,sans-serif;color:var(--ink);
       background:radial-gradient(1100px 700px at 60% 10%,#ffffff 0%,#eef3f9 45%,#dfe8f2 100%)}
  #app{display:grid;grid-template-columns:1fr 292px;height:100%}
  #stage{position:relative;min-width:0}
  canvas{display:block;width:100%;height:100%;cursor:grab}
  canvas:active{cursor:grabbing}
  #hud{position:absolute;left:22px;top:18px;pointer-events:none}
  #hud h1{margin:0;font-size:19px;letter-spacing:.4px}
  #hud h1 span{color:var(--blue)}
  #hud p{margin:6px 0 0;font-size:12px;color:var(--sub);line-height:1.7}
  #hint{position:absolute;left:22px;bottom:16px;font-size:11.5px;color:#7b8b9c}
  .tag{position:absolute;transform:translate(-50%,-50%);font-size:11px;color:#2b4a6b;
       background:rgba(255,255,255,.86);border:1px solid #dbe4ee;border-radius:6px;
       padding:2px 6px;white-space:nowrap;pointer-events:none;box-shadow:0 1px 3px rgba(30,50,80,.08)}
  aside{padding:20px 18px;border-left:1px solid var(--line);background:rgba(255,255,255,.72);
        overflow:auto}
  aside h2{font-size:12px;letter-spacing:.12em;color:#7b8b9c;margin:2px 0 10px;font-weight:600}
  .row{display:flex;align-items:center;gap:9px;padding:6px 0;font-size:13px}
  .sw{width:13px;height:13px;border-radius:4px;flex:none;box-shadow:inset 0 0 0 1px rgba(0,0,0,.12)}
  .row input[type=checkbox]{accent-color:#1f4e79}
  .row small{color:#8b9aaa;margin-left:auto;font-size:11px}
  hr{border:0;border-top:1px solid #e8eef5;margin:14px 0}
  input[type=range]{width:100%;accent-color:#1f4e79}
  button{width:100%;border:1px solid #cfd9e5;background:#fff;border-radius:9px;padding:7px 10px;
         font-size:12.5px;color:#25405c;cursor:pointer;margin-top:8px}
  button:hover{background:#f3f7fc}
  .kv{font-size:12px;color:#44586d;line-height:1.95;font-variant-numeric:tabular-nums}
  .kv b{color:var(--ink)}
  .note{font-size:11px;color:#8b9aaa;line-height:1.7;margin-top:10px}
  @media (max-width:860px){#app{grid-template-columns:1fr}aside{display:none}}
</style>
</head>
<body>
<div id="app">
  <div id="stage">
    <div id="hud">
      <h1>髋座装配 · <span>3D</span></h1>
      <p>MG90S 外展（2:1 扇形齿） + MG996R 俯仰；688ZZ 轴承支承外展轴</p>
    </div>
    <div id="hint">拖动旋转 · 滚轮缩放 · 右键/双指平移</div>
  </div>
  <aside>
    <h2>零件</h2>
    <div class="row"><span class="sw" style="background:#8fb3d9"></span>
      <label><input type="checkbox" data-part="fixed" checked> 固定座</label><small id="m_fixed"></small></div>
    <div class="row"><span class="sw" style="background:#f0b27a"></span>
      <label><input type="checkbox" data-part="swing" checked> 摆动座</label><small id="m_swing"></small></div>
    <div class="row"><span class="sw" style="background:#c0392b"></span>
      <label><input type="checkbox" data-part="gear" checked> 扇形齿轮</label><small id="m_gear"></small></div>
    <div class="row"><span class="sw" style="background:#7d3c98"></span>
      <label><input type="checkbox" data-part="pinion" checked> 小齿轮</label><small id="m_pinion"></small></div>
    <div class="row"><span class="sw" style="background:#e8a87c"></span>
      <label><input type="checkbox" id="ckServo" checked> 舵机包络</label></div>
    <div class="row"><span class="sw" style="background:#6b8fb3"></span>
      <label><input type="checkbox" id="ckLink" checked> 相邻杆件</label></div>
    <hr>
    <h2>爆炸视图</h2>
    <input type="range" id="explode" min="0" max="100" value="0">
    <div class="note" id="expLabel">0 mm</div>
    <hr>
    <h2>视角</h2>
    <button id="btnAuto">自动旋转：开</button>
    <button id="btnReset">重置视角</button>
    <hr>
    <h2>关键接口</h2>
    <div class="kv" id="kv"></div>
    <div class="note">数据来自 params.json 与同一套几何脚本；STL/STEP 见同目录。</div>
  </aside>
</div>
<script>__THREE__</script>
<script>
const PARTS = __PARTS__;
const META = __META__;

/* ---------- 基础 ---------- */
const stage = document.getElementById('stage');
const renderer = new THREE.WebGLRenderer({antialias:true, alpha:true});
renderer.setPixelRatio(Math.min(2, window.devicePixelRatio||1));
if ('outputColorSpace' in renderer) renderer.outputColorSpace = THREE.SRGBColorSpace;
else renderer.outputEncoding = THREE.sRGBEncoding;
stage.appendChild(renderer.domElement);

const scene = new THREE.Scene();
const camera = new THREE.PerspectiveCamera(36, 1, 1, 6000);
const target = new THREE.Vector3(18, -2, 10);
let yaw = 0.72, pitch = 0.33, dist = 320, autoRot = true;

scene.add(new THREE.HemisphereLight(0xffffff, 0x94a6b8, 0.95));
const key = new THREE.DirectionalLight(0xffffff, 1.15); key.position.set(160, 210, 190); scene.add(key);
const fill = new THREE.DirectionalLight(0xdfe9ff, 0.5); fill.position.set(-180, 90, -150); scene.add(fill);
const rim = new THREE.DirectionalLight(0xffffff, 0.35); rim.position.set(0, -160, 40); scene.add(rim);

const grid = new THREE.GridHelper(340, 34, 0xcfdaea, 0xe7edf5);
grid.position.y = -30; scene.add(grid);
const axes = new THREE.AxesHelper(22); axes.position.set(0, -29, 0); scene.add(axes);

/* ---------- 网格 ---------- */
function b64(s){const bin=atob(s);const u=new Uint8Array(bin.length);
  for(let i=0;i<bin.length;i++)u[i]=bin.charCodeAt(i);return u.buffer;}
const COLORS = {fixed:0x8fb3d9, swing:0xf0b27a, gear:0xc0392b, pinion:0x7d3c98};
const EXPLODE = {fixed:[0,0,-1], swing:[0,0,1], gear:[-1,0,0], pinion:[0,-1,0]};
const groups = {};
const edgesOf = [];

for (const p of PARTS){
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.BufferAttribute(new Float32Array(b64(p.pos)), 3));
  g.setIndex(new THREE.BufferAttribute(p.dtype==='u16' ? new Uint16Array(b64(p.idx))
                                                       : new Uint32Array(b64(p.idx)), 1));
  g.computeBoundingSphere();
  const mat = new THREE.MeshStandardMaterial({
    color: COLORS[p.name], metalness: 0.18, roughness: 0.62,
    flatShading: true, side: THREE.DoubleSide
  });
  const mesh = new THREE.Mesh(g, mat);
  mesh.name = p.name;
  const grp = new THREE.Group(); grp.add(mesh);
  // 轮廓线，增强机械感
  const eg = new THREE.EdgesGeometry(g, 28);
  const line = new THREE.LineSegments(eg, new THREE.LineBasicMaterial({
    color: 0x22364a, transparent: true, opacity: 0.16}));
  grp.add(line);
  scene.add(grp);
  groups[p.name] = grp;
}

/* ---------- 舵机包络 ---------- */
const servoMeshes = [];
function boxWire(w,h,d,color,opacity){
  const g = new THREE.BoxGeometry(w,h,d);
  const m = new THREE.MeshPhongMaterial({color, transparent:true, opacity,
    depthWrite:false, side:THREE.DoubleSide});
  const mesh = new THREE.Mesh(g,m);
  const e = new THREE.LineSegments(new THREE.EdgesGeometry(g),
    new THREE.LineBasicMaterial({color:0x9a5b3a, transparent:true, opacity:0.55}));
  mesh.add(e); servoMeshes.push(mesh); return mesh;
}
// MG996R：轴在 (20,0,22)，体沿 -z；40.7 × 19.7 × 42.9
const mg996 = boxWire(40.7, 19.7, 42.9, 0xf2a37c, 0.20);
mg996.position.set(30.35, 0, 0.55); groups.swing.add(mg996);
// MG90S：轴在 (y0,z-15) 沿 +x；体 x -38.5..-10
const mg90 = boxWire(28.5, 12.2, 22.5, 0xf7b26b, 0.22);
mg90.position.set(-24.25, 0, -15); groups.fixed.add(mg90);

/* ---------- 相邻杆件 ---------- */
const linkGroup = new THREE.Group(); scene.add(linkGroup);
function boxLink(w,h,d,color,pos,op){
  const g = new THREE.BoxGeometry(w,h,d);
  const m = new THREE.MeshPhongMaterial({color, transparent:true, opacity:op,
    depthWrite:false, side:THREE.DoubleSide});
  const mesh = new THREE.Mesh(g,m);
  const e = new THREE.LineSegments(new THREE.EdgesGeometry(g),
    new THREE.LineBasicMaterial({color:0x33506e, transparent:true, opacity:0.5}));
  mesh.add(e); mesh.position.set(...pos); return mesh;
}
// 大腿：O2(20,0,29) 向下 64；16 宽(x) × 6 厚(z)
linkGroup.add(boxLink(16, 64, 6, 0x5b86b5, [20, -32, 29], 0.5));
// 连杆：D(0,-16) -> C(0.4,-68)，z=41.2
linkGroup.add(boxLink(9, 52, 4, 0xc0605a, [0.2, -42, 41.2], 0.55));

/* ---------- 标签 ---------- */
const labels = [];
function addLabel(text, pos, follow, dx, dy){
  const el = document.createElement('div');
  el.className = 'tag'; el.textContent = text;
  stage.appendChild(el);
  labels.push({el, pos:new THREE.Vector3(...pos), follow, dx:dx||0, dy:dy||0});
}
addLabel('Q 外展轴', [0, 0, 0], null, -42, 0);
addLabel('O2 俯仰轴', [20, 0, 22], 'swing', -46, -14);
addLabel('D 连杆点', [0, -16, 39], 'swing', -50, 26);
addLabel('MG996R', [30.35, 0, 1], 'swing', 52, -20);
addLabel('MG90S', [-24.25, 0, -15], 'fixed', 44, 6);

/* ---------- 交互 ---------- */
let drag = null, lastX=0, lastY=0;
const cv = renderer.domElement;
cv.addEventListener('pointerdown', e=>{drag = (e.button===2||e.shiftKey)?'pan':'rot';
  lastX=e.clientX; lastY=e.clientY; cv.setPointerCapture(e.pointerId);});
cv.addEventListener('pointermove', e=>{
  if(!drag) return;
  const dx=e.clientX-lastX, dy=e.clientY-lastY; lastX=e.clientX; lastY=e.clientY;
  if(drag==='rot'){
    yaw -= dx*0.0075;
    pitch = Math.max(-0.15, Math.min(1.30, pitch + dy*0.0065));
  } else {
    const s = dist*0.0016;
    target.x -= dx*s*Math.cos(yaw); target.z += dx*s*Math.sin(yaw);
    target.y += dy*s;
  }
});
cv.addEventListener('pointerup', ()=>drag=null);
cv.addEventListener('pointercancel', ()=>drag=null);
cv.addEventListener('contextmenu', e=>e.preventDefault());
cv.addEventListener('wheel', e=>{e.preventDefault();
  dist = Math.max(90, Math.min(900, dist*Math.exp(e.deltaY*0.0011)));}, {passive:false});

document.getElementById('btnAuto').addEventListener('click', e=>{
  autoRot = !autoRot; e.target.textContent = '自动旋转：' + (autoRot?'开':'关');});
document.getElementById('btnReset').addEventListener('click', ()=>{
  yaw=0.72; pitch=0.33; dist=285; target.set(15,-1,9);});

const ckServo = document.getElementById('ckServo');
ckServo.addEventListener('change', ()=>servoMeshes.forEach(m=>m.visible = ckServo.checked));
const ckLink = document.getElementById('ckLink');
ckLink.addEventListener('change', ()=>linkGroup.visible = ckLink.checked);
document.querySelectorAll('input[data-part]').forEach(ck=>{
  ck.addEventListener('change', ()=>{ groups[ck.dataset.part].visible = ck.checked; });
});
const expEl = document.getElementById('explode');
expEl.addEventListener('input', ()=>{
  const amt = parseFloat(expEl.value) * 0.75;
  document.getElementById('expLabel').textContent = amt.toFixed(0) + ' mm';
  for(const k in groups){
    const v = EXPLODE[k];
    groups[k].position.set(v[0]*amt, v[1]*amt, v[2]*amt);
  }
});

/* ---------- 侧栏 ---------- */
const M = META;
document.getElementById('m_fixed').textContent = M.mass.fixed.toFixed(1)+' g';
document.getElementById('m_swing').textContent = M.mass.swing.toFixed(1)+' g';
document.getElementById('m_gear').textContent = M.mass.gear.toFixed(1)+' g';
document.getElementById('m_pinion').textContent = M.mass.pinion.toFixed(1)+' g';
document.getElementById('kv').innerHTML = `
  外展轴 Q：<b>(${M.q[0]}, ${M.q[1]})</b> 沿 x<br>
  俯仰轴 O2：<b>(${M.o2[0]}, ${M.o2[1]}, ${M.hb.pitch_axis_z})</b><br>
  D 点：<b>(${M.d[0]}, ${M.d[1]})</b><br>
  齿轮中心距：<b>${(M.gt.module_mm*(M.gt.z_sector+M.gt.z_pinion)/2).toFixed(1)} mm</b><br>
  扇形齿：<b>${M.gt.sector_teeth_used} 齿 / ${M.gt.sector_span_deg}°</b><br>
  688ZZ：<b>8×16×5</b>`;

/* ---------- 渲染 ---------- */
function resize(){
  const w = stage.clientWidth, h = stage.clientHeight;
  renderer.setSize(w, h, false);
  camera.aspect = w/h; camera.updateProjectionMatrix();
}
window.addEventListener('resize', resize);
resize();

const clock = new THREE.Clock();
function project(v){
  const p = v.clone().project(camera);
  return {x:(p.x*0.5+0.5)*stage.clientWidth, y:(-p.y*0.5+0.5)*stage.clientHeight,
          ok: p.z < 1};
}
function animate(){
  requestAnimationFrame(animate);
  const dt = clock.getDelta();
  if(autoRot && !drag) yaw += dt*0.28;
  camera.position.set(
    target.x + dist*Math.cos(pitch)*Math.sin(yaw),
    target.y + dist*Math.sin(pitch),
    target.z + dist*Math.cos(pitch)*Math.cos(yaw));
  camera.lookAt(target);
  for(const L of labels){
    if(!L.el) continue;
    const v = L.pos.clone();
    if(L.follow && groups[L.follow]) v.add(groups[L.follow].position);
    const p = project(v);
    L.el.style.display = p.ok?'block':'none';
    L.el.style.left = (p.x + L.dx)+'px'; L.el.style.top = (p.y + L.dy)+'px';
  }
  renderer.render(scene, camera);
}
animate();
</script>
</body>
</html>
"""


if __name__ == "__main__":
    main()
