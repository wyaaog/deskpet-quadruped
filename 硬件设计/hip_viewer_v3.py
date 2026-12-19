# -*- coding: utf-8 -*-
"""V3 3D 查看器（单文件 HTML，Three.js 内嵌，断网可用）
输出：v3/hip_viewer_v3.html
"""
import json
from pathlib import Path
import trimesh
from viewer_lib import pack
from hip_bracket_v3 import (build_hip, build_thigh, build_shank, build_crank2,
                            build_crank1, build_coupler, build_pushrod)

BASE = Path(__file__).resolve().parent
SIM = BASE.parent / "sim"
V3 = BASE / "v3"
V3.mkdir(exist_ok=True)

PARTS = [("hip_v3", build_hip(), "#9fb8d4", 0.55),
         ("thigh_v3", build_thigh(), "#1f4e79", 1.0),
         ("shank_v3", build_shank(), "#2e7d32", 1.0),
         ("crank2_v3", build_crank2(), "#c0392b", 0.95),
         ("crank1_v3", build_crank1(), "#7d3c98", 0.95),
         ("coupler_v3", build_coupler(), "#8e44ad", 0.95),
         ("pushrod_v3", build_pushrod(), "#e67e22", 0.95)]


def main():
    packed = []
    for name, part, col, op in PARTS:
        d = pack(part.mesh(), name); d["color"] = col; d["opacity"] = op
        d["label"] = {"hip_v3": "髋座", "thigh_v3": "大腿", "shank_v3": "小腿+膝摇杆",
                      "crank2_v3": "双头曲柄2", "crank1_v3": "曲柄1",
                      "coupler_v3": "连杆", "pushrod_v3": "推杆"}[name]
        packed.append(d)
    three = (SIM / "vendor" / "three.min.js").read_text(encoding="utf-8")
    html = TEMPLATE.replace("__THREE__", three)
    html = html.replace("__PARTS__", json.dumps(packed, ensure_ascii=False))
    out = V3 / "hip_viewer_v3.html"
    out.write_text(html, encoding="utf-8")
    print(f"V3 查看器：{out}（{out.stat().st_size/1024:.0f} KB）")


TEMPLATE = r"""<!DOCTYPE html>
<html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>V3 · 同轴平行四边形解耦</title>
<style>
 *{box-sizing:border-box}html,body{margin:0;height:100%;overflow:hidden}
 body{font-family:"Microsoft YaHei","Segoe UI",sans-serif;color:#16222f;
   background:radial-gradient(1100px 700px at 60% 10%,#fff,#eef3f9 45%,#dfe8f2)}
 #app{display:grid;grid-template-columns:1fr 250px;height:100%}
 #stage{position:relative;min-width:0}canvas{display:block;width:100%;height:100%;cursor:grab}
 #stage:active canvas{cursor:grabbing}
 #hud{position:absolute;left:20px;top:16px;pointer-events:none}
 #hud h1{margin:0;font-size:18px}#hud h1 span{color:#c0392b}
 #hud p{margin:6px 0 0;font-size:12px;color:#5d6d7e}
 #hint{position:absolute;left:20px;bottom:14px;font-size:11.5px;color:#7b8b9c}
 aside{padding:18px 16px;border-left:1px solid #dde5ee;background:rgba(255,255,255,.72);overflow:auto}
 aside h2{font-size:12px;letter-spacing:.1em;color:#7b8b9c;margin:4px 0 10px;font-weight:600}
 .row{display:flex;align-items:center;gap:9px;padding:5px 0;font-size:13px}
 .sw{width:13px;height:13px;border-radius:4px;flex:none;box-shadow:inset 0 0 0 1px rgba(0,0,0,.12)}
 input[type=range]{width:100%;accent-color:#1f4e79}
 button{width:100%;border:1px solid #cfd9e5;background:#fff;border-radius:9px;padding:7px 10px;font-size:12.5px;color:#25405c;cursor:pointer;margin-top:8px}
 button:hover{background:#f3f7fc}
 .note{font-size:11px;color:#8b9aaa;line-height:1.7;margin-top:10px}
</style></head><body>
<div id="app"><div id="stage">
  <div id="hud"><h1>V3 · <span>同轴平行四边形解耦</span></h1>
  <p>MG996R 直驱大腿；MG90S(下方)→曲柄1→连杆→双头曲柄2(过O2)→推杆(外侧)→膝摇杆</p></div>
  <div id="hint">拖动旋转 · 滚轮缩放 · Shift+拖动平移</div>
</div>
<aside>
  <h2>零件显隐</h2><div id="toggles"></div>
  <hr><h2>爆炸</h2><input type="range" id="explode" min="0" max="100" value="0"><div class="note" id="exl">0 mm</div>
  <hr><h2>视角</h2><button id="btnAuto">自动旋转：开</button><button id="btnReset">重置视角</button>
  <div class="note">θ2 = β，膝/髋解耦；STL/STEP 见 v3/ 目录。</div>
</aside></div>
<script>__THREE__</script>
<script>
const PARTS=__PARTS__;
const stage=document.getElementById('stage');
const renderer=new THREE.WebGLRenderer({antialias:true,alpha:true});
renderer.setPixelRatio(Math.min(2,devicePixelRatio||1));
if('outputColorSpace' in renderer)renderer.outputColorSpace=THREE.SRGBColorSpace;
stage.appendChild(renderer.domElement);
const scene=new THREE.Scene(),camera=new THREE.PerspectiveCamera(36,1,1,6000);
const target=new THREE.Vector3(0,-38,8);
let yaw=0.6,pitch=0.18,dist=330,autoRot=true;
scene.add(new THREE.HemisphereLight(0xffffff,0x94a6b8,0.95));
const key=new THREE.DirectionalLight(0xffffff,1.15);key.position.set(160,220,190);scene.add(key);
const fill=new THREE.DirectionalLight(0xdfe9ff,0.5);fill.position.set(-180,90,-150);scene.add(fill);
const grid=new THREE.GridHelper(360,36,0xcfdaea,0xe7edf5);grid.position.y=-120;scene.add(grid);
const groups={};
function b64(s){const b=atob(s),u=new Uint8Array(b.length);for(let i=0;i<b.length;i++)u[i]=b.charCodeAt(i);return u.buffer;}
for(const p of PARTS){
  const g=new THREE.BufferGeometry();
  g.setAttribute('position',new THREE.BufferAttribute(new Float32Array(b64(p.pos)),3));
  g.setIndex(new THREE.BufferAttribute(p.dtype==='u16'?new Uint16Array(b64(p.idx)):new Uint32Array(b64(p.idx)),1));
  g.computeVertexNormals();g.computeBoundingSphere();
  const mat=new THREE.MeshStandardMaterial({color:new THREE.Color(p.color),metalness:0.15,roughness:0.62,
    flatShading:true,transparent:p.opacity<1,opacity:p.opacity,depthWrite:p.opacity>=1,side:THREE.DoubleSide});
  const mesh=new THREE.Mesh(g,mat);
  const grp=new THREE.Group();grp.add(mesh);
  grp.add(new THREE.LineSegments(new THREE.EdgesGeometry(g,30),
    new THREE.LineBasicMaterial({color:0x22364a,transparent:true,opacity:0.12})));
  scene.add(grp);groups[p.name]=grp;
}
// 侧栏
const tg=document.getElementById('toggles');
for(const p of PARTS){
  const d=document.createElement('div');d.className='row';
  d.innerHTML=`<span class="sw" style="background:${p.color}"></span><label><input type="checkbox" checked data-p="${p.name}"> ${p.label}</label>`;
  tg.appendChild(d);
}
tg.querySelectorAll('input').forEach(c=>c.onchange=()=>groups[c.dataset.p].visible=c.checked);
// 交互
let drag=null,lx=0,ly=0;const cv=renderer.domElement;
cv.addEventListener('pointerdown',e=>{drag=(e.button===2||e.shiftKey)?'pan':'rot';lx=e.clientX;ly=e.clientY;cv.setPointerCapture(e.pointerId);});
cv.addEventListener('pointermove',e=>{if(!drag)return;const dx=e.clientX-lx,dy=e.clientY-ly;lx=e.clientX;ly=e.clientY;
  if(drag==='rot'){yaw-=dx*0.0075;pitch=Math.max(-0.2,Math.min(1.35,pitch+dy*0.0065));}
  else{const s=dist*0.0016;target.x-=dx*s*Math.cos(yaw);target.z+=dx*s*Math.sin(yaw);target.y+=dy*s;}});
cv.addEventListener('pointerup',()=>drag=null);cv.addEventListener('pointercancel',()=>drag=null);
cv.addEventListener('contextmenu',e=>e.preventDefault());
cv.addEventListener('wheel',e=>{e.preventDefault();dist=Math.max(100,Math.min(900,dist*Math.exp(e.deltaY*0.0011)));},{passive:false});
document.getElementById('btnAuto').onclick=e=>{autoRot=!autoRot;e.target.textContent='自动旋转：'+(autoRot?'开':'关');};
document.getElementById('btnReset').onclick=()=>{yaw=0.6;pitch=0.18;dist=330;target.set(0,-38,8);};
const ex=document.getElementById('explode');
ex.oninput=()=>{const a=parseFloat(ex.value)*0.9;document.getElementById('exl').textContent=a.toFixed(0)+' mm';
  const dirs={hip_v3:[-1,0.2,0],thigh_v3:[0.4,0.2,0],shank_v3:[0.4,-0.4,0],crank2_v3:[-0.2,0.4,0.3],
    crank1_v3:[-0.3,-0.2,-0.2],coupler_v3:[-0.4,-0.2,-0.3],pushrod_v3:[0.5,0.1,0.3]};
  for(const k in groups){const v=dirs[k]||[0,0,0];groups[k].position.set(v[0]*a,v[1]*a,v[2]*a);}};
function resize(){const w=stage.clientWidth,h=stage.clientHeight;renderer.setSize(w,h,false);camera.aspect=w/h;camera.updateProjectionMatrix();}
addEventListener('resize',resize);resize();
const clock=new THREE.Clock();
function tick(){requestAnimationFrame(tick);const dt=clock.getDelta();
  if(autoRot&&!drag)yaw+=dt*0.3;
  camera.position.set(target.x+dist*Math.cos(pitch)*Math.sin(yaw),target.y+dist*Math.sin(pitch),target.z+dist*Math.cos(pitch)*Math.cos(yaw));
  camera.lookAt(target);renderer.render(scene,camera);}
tick();
</script></body></html>
"""

if __name__ == "__main__":
    main()
