# -*- coding: utf-8 -*-
"""V2.1 髋座/推杆膝 3D 查看器（单文件 HTML，Three.js 内嵌）
==========================================================
拖动旋转、滚轮缩放、零件显隐、爆炸、舵机包络、推杆。
两舵机同层上下叠置；推杆走大腿后侧。
输出：v2/hip_viewer_v2.html
"""
import json
import math
from pathlib import Path

from hip_bracket_v2 import (placed_parts, TH1, QN, KN, MN, C0, LEG, PUSH)
from viewer_lib import pack

BASE = Path(__file__).resolve().parent
SIM = BASE.parent / "sim"
V2 = BASE / "v2"
V2.mkdir(exist_ok=True)


def main():
    hip, thigh, shank, crank, rod = placed_parts()
    parts = [pack(hip, "hip"), pack(thigh, "thigh"), pack(shank, "shank"),
             pack(crank, "crank"), pack(rod, "rod")]
    three = (SIM / "vendor" / "three.min.js").read_text(encoding="utf-8")
    meta = dict(th1=float(TH1), q=float(QN), c0=[float(v) for v in C0],
                k=[float(v) for v in KN], m=[float(v) for v in MN],
                f=[0.0, -float(LEG["H0"])], l1=LEG["L1_thigh"],
                l2=LEG["L2_shank"], rc=PUSH["crank_r"], lp=PUSH["rod_len"])
    html = TEMPLATE.replace("__THREE__", three)
    html = html.replace("__PARTS__", json.dumps(parts, ensure_ascii=False))
    html = html.replace("__META__", json.dumps(meta, ensure_ascii=False))
    out = V2 / "hip_viewer_v2.html"
    out.write_text(html, encoding="utf-8")
    print(f"V2.1 查看器：{out}（{out.stat().st_size/1024:.0f} KB）")


TEMPLATE = r"""<!DOCTYPE html>
<html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>V2 髋座 · 推杆主动膝</title>
<style>
 :root{--ink:#16222f;--sub:#5d6d7e;--line:#dde5ee;--blue:#1f4e79}
 *{box-sizing:border-box}html,body{margin:0;height:100%;overflow:hidden}
 body{font-family:"Microsoft YaHei","Segoe UI",sans-serif;color:var(--ink);
   background:radial-gradient(1100px 700px at 60% 10%,#fff,#eef3f9 45%,#dfe8f2)}
 #app{display:grid;grid-template-columns:1fr 280px;height:100%}
 #stage{position:relative;min-width:0}canvas{display:block;width:100%;height:100%;cursor:grab}
 #stage:active canvas{cursor:grabbing}
 #hud{position:absolute;left:22px;top:18px;pointer-events:none}
 #hud h1{margin:0;font-size:19px}#hud h1 span{color:var(--blue)}
 #hud p{margin:6px 0 0;font-size:12px;color:var(--sub);line-height:1.7}
 #hint{position:absolute;left:22px;bottom:16px;font-size:11.5px;color:#7b8b9c}
 .tag{position:absolute;transform:translate(-50%,-50%);font-size:11px;color:#2b4a6b;
   background:rgba(255,255,255,.86);border:1px solid #dbe4ee;border-radius:6px;
   padding:2px 6px;white-space:nowrap;pointer-events:none}
 aside{padding:20px 18px;border-left:1px solid var(--line);background:rgba(255,255,255,.72);overflow:auto}
 aside h2{font-size:12px;letter-spacing:.12em;color:#7b8b9c;margin:2px 0 10px;font-weight:600}
 .row{display:flex;align-items:center;gap:9px;padding:6px 0;font-size:13px}
 .sw{width:13px;height:13px;border-radius:4px;flex:none;box-shadow:inset 0 0 0 1px rgba(0,0,0,.12)}
 .row input{accent-color:#1f4e79}.row small{color:#8b9aaa;margin-left:auto;font-size:11px}
 hr{border:0;border-top:1px solid #e8eef5;margin:14px 0}
 input[type=range]{width:100%;accent-color:#1f4e79}
 button{width:100%;border:1px solid #cfd9e5;background:#fff;border-radius:9px;padding:7px 10px;
   font-size:12.5px;color:#25405c;cursor:pointer;margin-top:8px}
 button:hover{background:#f3f7fc}
 .kv{font-size:12px;color:#44586d;line-height:1.95}.kv b{color:var(--ink)}
 .note{font-size:11px;color:#8b9aaa;line-height:1.7;margin-top:10px}
 @media(max-width:860px){#app{grid-template-columns:1fr}aside{display:none}}
</style></head><body>
<div id="app">
 <div id="stage">
  <div id="hud"><h1>V2.1 髋座 · <span>推杆主动膝</span></h1>
   <p>两舵机同层上下叠置：MG996R 直驱大腿 + MG90S 曲柄 r16 → 推杆 104 → 膝下 10mm 销 K（走大腿后侧）</p></div>
  <div id="hint">拖动旋转 · 滚轮缩放 · Shift+拖动平移</div>
 </div>
 <aside>
  <h2>零件</h2>
  <div class="row"><span class="sw" style="background:#8fb3d9"></span>
   <label><input type="checkbox" data-part="hip" checked> 髋座</label></div>
  <div class="row"><span class="sw" style="background:#1f4e79"></span>
   <label><input type="checkbox" data-part="thigh" checked> 大腿</label></div>
  <div class="row"><span class="sw" style="background:#2e7d32"></span>
   <label><input type="checkbox" data-part="shank" checked> 小腿</label></div>
  <div class="row"><span class="sw" style="background:#7d3c98"></span>
   <label><input type="checkbox" data-part="crank" checked> 曲柄</label></div>
  <div class="row"><span class="sw" style="background:#e67e22"></span>
   <label><input type="checkbox" data-part="rod" checked> 推杆</label></div>
  <div class="row"><span class="sw" style="background:#e8a87c"></span>
   <label><input type="checkbox" id="ckServo" checked> 舵机包络</label></div>
  <hr><h2>爆炸视图</h2>
  <input type="range" id="explode" min="0" max="100" value="0">
  <div class="note" id="expLabel">0 mm</div>
  <hr><h2>视角</h2>
  <button id="btnAuto">自动旋转：开</button><button id="btnReset">重置视角</button>
  <hr><h2>关键尺寸</h2><div class="kv" id="kv"></div>
  <div class="note">STL/STEP 见 v2/ 目录；曲柄舵机行程约 12~30°。</div>
 </aside>
</div>
<script>__THREE__</script>
<script>
const PARTS=__PARTS__, M=__META__;
const stage=document.getElementById('stage');
const renderer=new THREE.WebGLRenderer({antialias:true,alpha:true});
renderer.setPixelRatio(Math.min(2,devicePixelRatio||1));
if('outputColorSpace' in renderer) renderer.outputColorSpace=THREE.SRGBColorSpace;
else renderer.outputEncoding=THREE.sRGBEncoding;
stage.appendChild(renderer.domElement);
const scene=new THREE.Scene(), camera=new THREE.PerspectiveCamera(36,1,1,6000);
const target=new THREE.Vector3(0,-35,15);
let yaw=0.55,pitch=0.22,dist=300,autoRot=true;
scene.add(new THREE.HemisphereLight(0xffffff,0x94a6b8,0.95));
const key=new THREE.DirectionalLight(0xffffff,1.15);key.position.set(160,210,190);scene.add(key);
const fill=new THREE.DirectionalLight(0xdfe9ff,0.5);fill.position.set(-180,90,-150);scene.add(fill);
const grid=new THREE.GridHelper(360,36,0xcfdaea,0xe7edf5);grid.position.y=-125;scene.add(grid);
const COLORS={hip:0x8fb3d9,thigh:0x1f4e79,shank:0x2e7d32,crank:0x7d3c98,rod:0xe67e22};
const OPACITY={hip:0.62,thigh:1,shank:1,crank:1,rod:1};
const EXPLODE={hip:[-1,0,0],thigh:[0,1,0],shank:[0,1,1.4],crank:[0,1.6,0.4],rod:[0,1.2,1.2]};
const groups={};
function b64(s){const b=atob(s),u=new Uint8Array(b.length);
 for(let i=0;i<b.length;i++)u[i]=b.charCodeAt(i);return u.buffer;}
for(const p of PARTS){
 const g=new THREE.BufferGeometry();
 g.setAttribute('position',new THREE.BufferAttribute(new Float32Array(b64(p.pos)),3));
 g.setIndex(new THREE.BufferAttribute(p.dtype==='u16'?new Uint16Array(b64(p.idx)):
   new Uint32Array(b64(p.idx)),1));g.computeBoundingSphere();
 const mat=new THREE.MeshStandardMaterial({color:COLORS[p.name],metalness:0.15,roughness:0.62,
   flatShading:true,transparent:OPACITY[p.name]<1,opacity:OPACITY[p.name],
   depthWrite:OPACITY[p.name]>=1,side:THREE.DoubleSide});
 const mesh=new THREE.Mesh(g,mat);
 const grp=new THREE.Group();grp.add(mesh);
 const eg=new THREE.EdgesGeometry(g,30);
 grp.add(new THREE.LineSegments(eg,new THREE.LineBasicMaterial({color:0x22364a,
   transparent:true,opacity:0.14})));
 scene.add(grp);groups[p.name]=grp;
}
const servoMeshes=[];
function boxWire(w,h,d,col,op,pos){
 const g=new THREE.BoxGeometry(w,h,d);
 const m=new THREE.MeshPhongMaterial({color:col,transparent:true,opacity:op,
   depthWrite:false,side:THREE.DoubleSide});
 const mesh=new THREE.Mesh(g,m);
 mesh.add(new THREE.LineSegments(new THREE.EdgesGeometry(g),
   new THREE.LineBasicMaterial({color:0x9a5b3a,transparent:true,opacity:0.55})));
 mesh.position.set(...pos);servoMeshes.push(mesh);return mesh;
}
groups.hip.add(boxWire(40.7,19.7,42.9,0xf2a37c,0.20,[-10.35,0,4.45]));
groups.hip.add(boxWire(22.8,12.2,28.5,0xf7b26b,0.22,[-34,26,11.75]));
const labels=[];
function addLabel(t,pos,follow,dx,dy){const el=document.createElement('div');el.className='tag';
 el.textContent=t;stage.appendChild(el);
 labels.push({el,p:new THREE.Vector3(...pos),follow,dx:dx||0,dy:dy||0});}
addLabel('O2 俯仰轴',[0,0,30],'thigh',-50,-12);
addLabel('MG90S 曲柄',[-34,26,37.5],'crank',-66,16);
addLabel('膝销 K',[M.k[0],M.k[1],42],'shank',50,10);
addLabel('足端',[0,-108,35],'shank',26,-6);
let drag=null,lx=0,ly=0;const cv=renderer.domElement;
cv.addEventListener('pointerdown',e=>{drag=(e.button===2||e.shiftKey)?'pan':'rot';
 lx=e.clientX;ly=e.clientY;cv.setPointerCapture(e.pointerId);});
cv.addEventListener('pointermove',e=>{if(!drag)return;const dx=e.clientX-lx,dy=e.clientY-ly;
 lx=e.clientX;ly=e.clientY;
 if(drag==='rot'){yaw-=dx*0.0075;pitch=Math.max(-0.2,Math.min(1.35,pitch+dy*0.0065));}
 else{const s=dist*0.0016;target.x-=dx*s*Math.cos(yaw);target.z+=dx*s*Math.sin(yaw);
   target.y+=dy*s;}});
cv.addEventListener('pointerup',()=>drag=null);cv.addEventListener('pointercancel',()=>drag=null);
cv.addEventListener('contextmenu',e=>e.preventDefault());
cv.addEventListener('wheel',e=>{e.preventDefault();
 dist=Math.max(90,Math.min(900,dist*Math.exp(e.deltaY*0.0011)));},{passive:false});
document.getElementById('btnAuto').onclick=e=>{autoRot=!autoRot;
 e.target.textContent='自动旋转：'+(autoRot?'开':'关');};
document.getElementById('btnReset').onclick=()=>{yaw=0.55;pitch=0.22;dist=300;
 target.set(0,-35,15);};
const ck=document.getElementById('ckServo');
ck.onchange=()=>servoMeshes.forEach(m=>m.visible=ck.checked);
document.querySelectorAll('input[data-part]').forEach(c=>{
 c.onchange=()=>groups[c.dataset.part].visible=c.checked;});
const ex=document.getElementById('explode');
ex.oninput=()=>{const a=parseFloat(ex.value)*0.8;
 document.getElementById('expLabel').textContent=a.toFixed(0)+' mm';
 for(const k in groups){const v=EXPLODE[k];groups[k].position.set(v[0]*a,v[1]*a,v[2]*a);}};
document.getElementById('kv').innerHTML=`
 大腿 L1 <b>${M.l1}</b>，小腿 L2 <b>${M.l2}</b><br>
 曲柄 r <b>${M.rc}</b>，推杆 <b>${M.lp}</b> mm<br>
 膝销 K <b>(${M.k[0].toFixed(1)}, ${M.k[1].toFixed(1)})</b><br>
 髋俯仰 <b>${M.th1.toFixed(1)}°</b>，膝 <b>${M.q.toFixed(1)}°</b>`;
function resize(){const w=stage.clientWidth,h=stage.clientHeight;
 renderer.setSize(w,h,false);camera.aspect=w/h;camera.updateProjectionMatrix();}
addEventListener('resize',resize);resize();
const clock=new THREE.Clock();
function project(v){const p=v.clone().project(camera);
 return {x:(p.x*.5+.5)*stage.clientWidth,y:(-p.y*.5+.5)*stage.clientHeight,ok:p.z<1};}
function tick(){requestAnimationFrame(tick);const dt=clock.getDelta();
 if(autoRot&&!drag)yaw+=dt*0.28;
 camera.position.set(target.x+dist*Math.cos(pitch)*Math.sin(yaw),
   target.y+dist*Math.sin(pitch),target.z+dist*Math.cos(pitch)*Math.cos(yaw));
 camera.lookAt(target);
 for(const L of labels){const v=L.p.clone();
  if(L.follow&&groups[L.follow])v.add(groups[L.follow].position);
  const p=project(v);L.el.style.display=p.ok?'block':'none';
  L.el.style.left=(p.x+L.dx)+'px';L.el.style.top=(p.y+L.dy)+'px';}
 renderer.render(scene,camera);}
tick();
</script></body></html>
"""


if __name__ == "__main__":
    main()
