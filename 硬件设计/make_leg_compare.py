# -*- coding: utf-8 -*-
"""生成"三方案自由拖拽对比"单文件 HTML（纯 Canvas，无外部依赖）
A 当前浮动二力杆 V2.1
B 滑套推杆（推杆沿大腿平移 + 曲柄连杆 + 膝滑槽）
C 同轴平行四边形解耦（曲柄与 MG996R 同轴 O2；推杆=大腿长、膝摇杆=曲柄长）
输出：v2/leg_compare.html
"""
from pathlib import Path

BASE = Path(__file__).resolve().parent
OUT = BASE / "v2" / "leg_compare.html"
OUT.parent.mkdir(exist_ok=True)

HTML = r"""<!DOCTYPE html>
<html lang="zh-CN"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>髋-膝连杆三方案拖拽对比</title>
<style>
 :root{--ink:#16222f;--sub:#5d6d7e;--line:#dde5ee;--blue:#1f4e79}
 *{box-sizing:border-box}html,body{margin:0}
 body{font-family:"Microsoft YaHei","Segoe UI",sans-serif;color:var(--ink);
   background:linear-gradient(180deg,#f7fafd,#e9f0f7 70%,#dfe8f2);min-height:100vh}
 header{padding:14px 22px 4px}
 h1{margin:0;font-size:18px}h1 b{color:var(--blue)}
 .hint{font-size:12.5px;color:var(--sub);margin-top:5px;line-height:1.7}
 .bar{display:flex;gap:10px;align-items:center;padding:8px 22px 6px;flex-wrap:wrap}
 button{border:1px solid #cfd9e5;background:#fff;border-radius:9px;padding:7px 13px;
   font-size:12.5px;color:#25405c;cursor:pointer}
 button:hover{background:#f3f7fc}
 button.on{background:#1f4e79;color:#fff;border-color:#1f4e79}
 .wrap{display:flex;gap:14px;padding:6px 18px 22px;flex-wrap:wrap;justify-content:center}
 .panel{background:rgba(255,255,255,.85);border:1px solid var(--line);border-radius:14px;
   padding:9px 10px 11px;box-shadow:0 6px 18px rgba(30,60,90,.06)}
 .ptitle{font-size:13px;font-weight:700;margin:2px 0 1px}
 .ptitle span{font-weight:400;color:var(--sub);font-size:11.5px}
 canvas{display:block;border-radius:8px;background:#fff;cursor:grab;touch-action:none}
 canvas:active{cursor:grabbing}
 .ro{font-size:11.5px;color:#33475b;line-height:1.65;margin-top:6px;
   font-variant-numeric:tabular-nums}
 .ro b{color:#0f2a44}
 .warn{color:#c0392b;font-weight:700}
</style></head><body>
<header>
 <h1>髋-膝连杆 <b>三方案拖拽对比</b></h1>
 <div class="hint">拖动 <b>大腿</b> 改髋角；拖动 <b>曲柄销</b>（紫色端头）改膝/小腿。右下小图看 <b>小腿绝对角 θ2 随髋角 θ1</b>：
  轨迹<b>倾斜</b>=小腿姿态会被髋拖动（耦合）；轨迹<b>水平</b>=解耦。三方案共用同一组舵机轴位。</div>
</header>
<div class="bar">
 <button id="sync" class="on">同步髋角：开</button>
 <button id="auto">自动摆动：关</button>
 <button id="reset">重置</button>
 <button id="trail" class="on">足端轨迹：开</button>
</div>
<div class="wrap">
 <div class="panel">
  <div class="ptitle">A · 浮动二力杆 <span>（当前 V2.1：MG90S 在髋后上方 → 推杆 → 膝销）</span></div>
  <canvas id="cvA" width="400" height="560"></canvas><div class="ro" id="roA"></div>
 </div>
 <div class="panel">
  <div class="ptitle">B · 滑套推杆 <span>（推杆沿大腿平移 + 曲柄连杆 + 膝滑槽）</span></div>
  <canvas id="cvB" width="400" height="560"></canvas><div class="ro" id="roB"></div>
 </div>
 <div class="panel">
  <div class="ptitle">C · 同轴平行四边形 <span>（曲柄2=过O2双头臂；推杆在外侧；θ2=β 解耦）</span></div>
  <canvas id="cvC" width="400" height="560"></canvas><div class="ro" id="roC"></div>
 </div>
</div>
<script>
"use strict";
const D2R=Math.PI/180, R2D=180/Math.PI;
const L1=64,L2=64, C0x=-34,C0y=26, RC=16, RK=10, LROD=104;
const TH1N=-57.54*D2R, QN=-64.92*D2R, PHIN=14.76*D2R, TH2N=TH1N+QN;
// 方案 B 轨迹参数
const GO=-9.057, LC=104.001, SN=68.24;
// 方案 C：曲柄2 为过 O2 的双头臂（r2=30 接推杆，r1=16 接驱动）；MG90S 在下方 Cs
const CSY=-34.0, R1C=16.0, R2C=30.0, BETA_N=30*D2R;
const DELTA_C=TH2N-BETA_N;   // 膝摇杆相对曲柄2固定偏置：θ2 = β + DELTA_C

const WR={xmin:-66,xmax:96,ymin:-132,ymax:50};
function norm(a){while(a>Math.PI)a-=2*Math.PI;while(a<-Math.PI)a+=2*Math.PI;return a;}
function clamp(v,a,b){return v<a?a:(v>b?b:v);}

function solveA(th1,phi,prevTh2){
  const Ax=L1*Math.cos(th1), Ay=L1*Math.sin(th1);
  const Mx=C0x+RC*Math.cos(phi), My=C0y+RC*Math.sin(phi);
  const dx=Ax-Mx, dy=Ay-My, dl=Math.hypot(dx,dy);
  let c=(LROD*LROD-RK*RK-dl*dl)/(2*RK*dl);
  if(c<-1||c>1) return null;
  const al=Math.atan2(dy,dx), ac=Math.acos(c), t2a=al+ac, t2b=al-ac;
  let th2 = (prevTh2!=null)
    ? (Math.abs(norm(t2a-prevTh2))<Math.abs(norm(t2b-prevTh2))?t2a:t2b)
    : (Math.abs(norm(t2a-TH2N))<Math.abs(norm(t2b-TH2N))?t2a:t2b);
  const Kx=Ax+RK*Math.cos(th2), Ky=Ay+RK*Math.sin(th2);
  const Fx=Ax+L2*Math.cos(th2), Fy=Ay+L2*Math.sin(th2);
  return {th1,phi,q:th2-th1,th2,A:{x:Ax,y:Ay},pin:{x:Mx,y:My},pinC:{x:C0x,y:C0y},
          K:{x:Kx,y:Ky},F:{x:Fx,y:Fy}};
}
function solveB(th1,phi){
  const ux=Math.cos(th1), uy=Math.sin(th1), nx=-Math.sin(th1), ny=Math.cos(th1);
  const Ax=L1*ux, Ay=L1*uy;
  const Mx=C0x+RC*Math.cos(phi), My=C0y+RC*Math.sin(phi);
  const P0x=GO*nx, P0y=GO*ny, Qx=P0x-Mx, Qy=P0y-My;
  const b=2*(Qx*ux+Qy*uy), c=Qx*Qx+Qy*Qy-LC*LC, disc=b*b-4*c;
  if(disc<0) return null;
  const r1=(-b+Math.sqrt(disc))/2, r2=(-b-Math.sqrt(disc))/2;
  let s=Math.abs(r1-SN)<Math.abs(r2-SN)?r1:r2;
  if(s<6||s>86) s=Math.max(r1,r2);
  if(s<6||s>86) return null;
  const Sx=P0x+s*ux, Sy=P0y+s*uy;
  const th2=Math.atan2(Sy-Ay,Sx-Ax), t=Math.hypot(Sx-Ax,Sy-Ay);
  const Fx=Ax+L2*Math.cos(th2), Fy=Ay+L2*Math.sin(th2);
  return {th1,phi,q:th2-th1,th2,A:{x:Ax,y:Ay},pin:{x:Mx,y:My},pinC:{x:C0x,y:C0y},
          S:{x:Sx,y:Sy},F:{x:Fx,y:Fy},t,s};
}
function solveC(th1,phi){
  const Ax=L1*Math.cos(th1), Ay=L1*Math.sin(th1);
  const Qx=R2C*Math.cos(phi), Qy=R2C*Math.sin(phi);      // 曲柄2 上端（接推杆）
  const Ex=-R1C*Math.cos(phi), Ey=-R1C*Math.sin(phi);    // 曲柄2 下端（接驱动）
  const Kx=Ax+Qx, Ky=Ay+Qy;                               // 平行四边形 AK=O2Q
  const th2=phi+DELTA_C;                                  // 小腿绝对角（与 θ1 无关）
  const Fx=Ax+L2*Math.cos(th2), Fy=Ay+L2*Math.sin(th2);
  const P1x=Ex, P1y=Ey+CSY;                               // P1 = E + (Cs-O2)
  return {th1,phi,q:th2-th1,th2,A:{x:Ax,y:Ay},Q:{x:Qx,y:Qy},E:{x:Ex,y:Ey},
          K:{x:Kx,y:Ky},F:{x:Fx,y:Fy},P1:{x:P1x,y:P1y},pin:{x:Qx,y:Qy},pinC:{x:0,y:0}};
}

// ---------- 画布 ----------
function mkPanel(cv){
  const ctx=cv.getContext('2d'), W=cv.width, H=cv.height, pad=13;
  const sc=Math.min((W-2*pad)/(WR.xmax-WR.xmin),(H-2*pad)/(WR.ymax-WR.ymin));
  const ox=pad+((W-2*pad)-(WR.xmax-WR.xmin)*sc)/2;
  const oy=pad+((H-2*pad)-(WR.ymax-WR.ymin)*sc)/2;
  const p={ctx,W,H,sc,ox,oy};
  p.SX=x=>ox+(x-WR.xmin)*sc; p.SY=y=>oy+(WR.ymax-y)*sc;
  return p;
}
function line(p,a,b,w,col,alpha){
  const {ctx,SX,SY}=p; ctx.save(); ctx.globalAlpha=alpha==null?1:alpha;
  ctx.strokeStyle=col; ctx.lineWidth=w*p.sc; ctx.lineCap='round'; ctx.lineJoin='round';
  ctx.beginPath(); ctx.moveTo(SX(a.x),SY(a.y)); ctx.lineTo(SX(b.x),SY(b.y)); ctx.stroke();
  ctx.restore();
}
function dot(p,c,r,fill,ring){
  const {ctx,SX,SY}=p; ctx.beginPath(); ctx.arc(SX(c.x),SY(c.y),r,0,7);
  ctx.fillStyle=fill||'#fff'; ctx.fill(); ctx.lineWidth=2; ctx.strokeStyle=ring||'#1f2d3a'; ctx.stroke();
}
function rectW(p,x0,x1,y0,y1,fill,stroke){
  const {ctx,SX,SY}=p; const X0=SX(x0),X1=SX(x1),Y0=SY(y1),Y1=SY(y0);
  ctx.beginPath(); ctx.roundRect(Math.min(X0,X1),Math.min(Y0,Y1),Math.abs(X1-X0),Math.abs(Y1-Y0),6);
  if(fill){ctx.fillStyle=fill;ctx.fill();} if(stroke){ctx.lineWidth=1.2;ctx.strokeStyle=stroke;ctx.stroke();}
}
function drawBase(p,isC){
  const {ctx,W,H}=p; ctx.clearRect(0,0,W,H);
  const gy=-114;
  ctx.save(); ctx.strokeStyle='#c7d3e0'; ctx.setLineDash([6,5]); ctx.lineWidth=1.2;
  ctx.beginPath(); ctx.moveTo(0,p.SY(gy)); ctx.lineTo(W,p.SY(gy)); ctx.stroke(); ctx.restore();
  rectW(p,-48,14,-13,38,'#eef4fb','#c4d3e2');
  rectW(p,-48,14,34,38,'#dbe7f3','#b9c9da');
  rectW(p,-30.7,10,-9.85,9.85,'#f6d7c4','#e0a481');   // MG996R
  ctx.save(); ctx.fillStyle='#a0522d'; ctx.font='9px sans-serif';
  ctx.fillText('MG996R',p.SX(-24),p.SY(-1)); ctx.restore();
  if(isC){
    // MG90S 位于 MG996R 下方
    rectW(p,-12,12,-42,-28,'#fbe0bd','#e8b06a');
    ctx.save(); ctx.fillStyle='#a0601d'; ctx.font='8px sans-serif';
    ctx.fillText('MG90S(下)',p.SX(-12),p.SY(-33)); ctx.restore();
  }else{
    rectW(p,-45.4,-22.6,19.9,32.1,'#fbe0bd','#e8b06a');
    ctx.save(); ctx.fillStyle='#a0601d'; ctx.font='9px sans-serif';
    ctx.fillText('MG90S',p.SX(-42),p.SY(25)); ctx.restore();
  }
}
function drawFootTrail(p,foot,on){
  if(!on||foot.length<2)return; const {ctx,SX,SY}=p;
  ctx.save(); ctx.beginPath();
  for(let i=0;i<foot.length;i++){const f=foot[i]; if(i===0)ctx.moveTo(SX(f.x),SY(f.y)); else ctx.lineTo(SX(f.x),SY(f.y));}
  ctx.strokeStyle='rgba(46,125,50,.28)'; ctx.lineWidth=1.4; ctx.stroke(); ctx.restore();
}
// 右下角 (θ1, θ2) 小图
function drawInset(p,trail,cur){
  const {ctx,W,H}=p; const w=190,h=118,ml=34,mb=20;
  const x0=W-w-10,y0=H-h-10;
  ctx.save(); ctx.fillStyle='rgba(255,255,255,.92)'; ctx.strokeStyle='#d5e0ec'; ctx.lineWidth=1;
  ctx.beginPath(); ctx.roundRect(x0,y0,w,h,8); ctx.fill(); ctx.stroke();
  const gx0=x0+ml, gy0=y0+10, gw=w-ml-12, gh=h-mb-10;
  const X=t=>gx0+(t+95)/70*gw;          // θ1: -95..-25
  const Y=q=>gy0+(q+160)/80*gh;         // θ2: -160..-80
  ctx.strokeStyle='#c8d4e0'; ctx.lineWidth=1; ctx.beginPath();
  ctx.moveTo(gx0,gy0); ctx.lineTo(gx0,gy0+gh); ctx.lineTo(gx0+gw,gy0+gh); ctx.stroke();
  ctx.fillStyle='#7b8b9c'; ctx.font='8.5px sans-serif';
  ctx.fillText('-95',gx0-8,gy0+gh+12); ctx.fillText('-25',gx0+gw-10,gy0+gh+12);
  ctx.save(); ctx.translate(x0+9,gy0+gh); ctx.rotate(-Math.PI/2); ctx.fillText('θ2 小腿绝对角',-58,0); ctx.restore();
  if(trail.length>1){
    ctx.beginPath();
    for(let i=0;i<trail.length;i++){const t=trail[i]; const x=X(t.th1*R2D),y=Y(t.th2*R2D);
      if(i===0)ctx.moveTo(x,y);else ctx.lineTo(x,y);}
    ctx.strokeStyle='rgba(31,78,121,.5)'; ctx.lineWidth=1.6; ctx.stroke();
  }
  if(cur){const x=X(cur.th1*R2D),y=Y(cur.th2*R2D);
    ctx.beginPath(); ctx.arc(x,y,4,0,7); ctx.fillStyle='#c0392b'; ctx.fill();
    ctx.strokeStyle='#fff'; ctx.lineWidth=1.4; ctx.stroke();}
  ctx.restore();
}

// ---------- 状态 ----------
const TH1_MIN=-96*D2R, TH1_MAX=-8*D2R;
const S={
  A:{th1:TH1N,phi:PHIN,phiMin:-6*D2R,phiMax:58*D2R,prevTh2:TH2N,trail:[],foot:[],last:null},
  B:{th1:TH1N,phi:PHIN,phiMin:-6*D2R,phiMax:58*D2R,trail:[],foot:[],last:null},
  C:{th1:TH1N,phi:BETA_N,phiMin:-15*D2R,phiMax:80*D2R,prevTh2:TH2N,trail:[],foot:[],last:null},
};
let syncOn=true, autoOn=false, trailOn=true, t0=performance.now();
const P={A:mkPanel(document.getElementById('cvA')),B:mkPanel(document.getElementById('cvB')),C:mkPanel(document.getElementById('cvC'))};

function pushTrail(st,r){
  const last=st.trail[st.trail.length-1];
  if(!last||Math.abs(r.th1-last.th1)>0.8*D2R||Math.abs(r.th2-last.th2)>0.8*D2R){
    st.trail.push({th1:r.th1,th2:r.th2}); if(st.trail.length>900)st.trail.shift();
  }
}
function upd(k,push){
  const st=S[k]; let r;
  if(k==='A') r=solveA(st.th1,st.phi,st.prevTh2);
  else if(k==='B') r=solveB(st.th1,st.phi);
  else r=solveC(st.th1,st.phi);
  st.bad=!r;
  if(!r) return false;
  if(k==='A') st.prevTh2=r.th2;
  st.last=r;
  if(push){pushTrail(st,r); st.foot.push(r.F); if(st.foot.length>260)st.foot.shift();}
  return true;
}

function renderA(){
  const p=P.A, st=S.A; drawBase(p,false); drawFootTrail(p,st.foot,trailOn); const r=st.last; if(!r)return;
  line(p,r.pin,r.K,3.2,'#e67e22',.95);
  line(p,{x:0,y:0},r.A,16,'#1f4e79',1);
  line(p,r.A,r.F,14,'#2e7d32',1);
  line(p,{x:C0x,y:C0y},r.pin,7,'#7d3c98',1);
  dot(p,{x:0,y:0},6,'#fff','#233'); dot(p,r.A,6,'#fff','#233');
  dot(p,r.K,5,'#e67e22','#7a3f10'); dot(p,{x:C0x,y:C0y},5,'#7d3c98','#4b2160');
  dot(p,r.pin,6,'#7d3c98','#4b2160'); dot(p,r.F,6,'#123','#0c2a12');
  drawInset(p,st.trail,r);
}
function renderB(){
  const p=P.B, st=S.B; drawBase(p,false); drawFootTrail(p,st.foot,trailOn); const r=st.last; if(!r)return;
  line(p,{x:0,y:0},r.A,16,'#1f4e79',1);
  const ux=Math.cos(r.th1),uy=Math.sin(r.th1),nx=-Math.sin(r.th1),ny=Math.cos(r.th1),hw=4.2;
  line(p,{x:GO*nx+8*ux+hw*nx,y:GO*ny+8*uy+hw*ny},{x:GO*nx+80*ux+hw*nx,y:GO*ny+80*uy+hw*ny},1.6,'#8aa3bd',1);
  line(p,{x:GO*nx+8*ux-hw*nx,y:GO*ny+8*uy-hw*ny},{x:GO*nx+80*ux-hw*nx,y:GO*ny+80*uy-hw*ny},1.6,'#8aa3bd',1);
  line(p,r.A,r.F,14,'#2e7d32',1);
  {const sdx=Math.cos(r.th2),sdy=Math.sin(r.th2); const {ctx}=p;
   ctx.save();ctx.strokeStyle='#9fce9f';ctx.lineWidth=5*p.sc;ctx.lineCap='round';
   ctx.beginPath();ctx.moveTo(p.SX(r.A.x+3*sdx),p.SY(r.A.y+3*sdy));
   ctx.lineTo(p.SX(r.A.x+34*sdx),p.SY(r.A.y+34*sdy));ctx.stroke();ctx.restore();}
  line(p,r.pin,r.S,3.0,'#c0421c',.95);
  line(p,{x:C0x,y:C0y},r.pin,7,'#7d3c98',1);
  dot(p,{x:0,y:0},6,'#fff','#233'); dot(p,r.A,6,'#fff','#233');
  dot(p,r.S,6,'#e67e22','#7a3f10'); dot(p,{x:C0x,y:C0y},5,'#7d3c98','#4b2160');
  dot(p,r.pin,6,'#7d3c98','#4b2160'); dot(p,r.F,6,'#123','#0c2a12');
  drawInset(p,st.trail,r);
}
function renderC(){
  const p=P.C, st=S.C; drawBase(p,true); drawFootTrail(p,st.foot,trailOn); const r=st.last; if(!r)return;
  line(p,r.E,r.Q,5,'#c0392b',1);              // 曲柄2 双头臂（过 O2）
  line(p,r.K,r.Q,4.5,'#e67e22',.95);          // 推杆（大腿外侧）
  line(p,{x:0,y:0},r.A,16,'#1f4e79',1);       // 大腿
  line(p,r.A,r.F,14,'#2e7d32',1);             // 小腿
  line(p,r.A,r.K,6,'#27ae60',1);              // 膝摇杆
  line(p,{x:0,y:CSY},r.P1,4,'#7d3c98',1);     // 曲柄1
  line(p,r.P1,r.E,3,'#8e44ad',1);             // 连杆
  dot(p,{x:0,y:0},7,'#fff','#233'); dot(p,{x:0,y:CSY},5,'#fff','#806020');
  dot(p,r.A,6,'#fff','#233'); dot(p,r.K,5,'#27ae60','#145a2e');
  dot(p,r.Q,6,'#c0392b','#7a1f10'); dot(p,r.E,5,'#c0392b','#7a1f10');
  dot(p,r.P1,5,'#7d3c98','#4b2160'); dot(p,r.F,6,'#123','#0c2a12');
  drawInset(p,st.trail,r);
}
const RENDER={A:renderA,B:renderB,C:renderC};

function readout(el,k){
  const st=S[k];
  if(st.bad){el.innerHTML='<span class="warn">超出该方案可达域（此处解不出，属物理限位）</span>';return;}
  if(!st.last){el.innerHTML='<span class="warn">不可达</span>';return;}
  const r=st.last, hip=r.th1*R2D+90;
  el.innerHTML=`髋角 <b>${hip.toFixed(1)}°</b> ｜ 膝 q <b>${(-r.q*R2D).toFixed(1)}°</b> ｜
   小腿绝对 θ2 <b>${(r.th2*R2D).toFixed(1)}°</b> ｜ 曲柄 <b>${(r.phi*R2D).toFixed(1)}°</b>`;
}
function redraw(){for(const k of ['A','B','C']){RENDER[k]();readout(document.getElementById('ro'+k),k);}}

function worldOf(p,ev){
  const rc=ev.target.getBoundingClientRect();
  const px=(ev.clientX-rc.left)*(p.W/rc.width), py=(ev.clientY-rc.top)*(p.H/rc.height);
  return {x:(px-p.ox)/p.sc+WR.xmin, y:WR.ymax-(py-p.oy)/p.sc};
}
function hit(p,r,ev){
  const w=worldOf(p,ev);
  if(Math.hypot(w.x-r.pin.x,w.y-r.pin.y)<14) return 'crank';
  const ax=0,ay=0,bx=r.A.x,by=r.A.y;
  const t=clamp(((w.x-ax)*(bx-ax)+(w.y-ay)*(by-ay))/((bx*bx+by*by)||1),0,1);
  if(Math.hypot(w.x-(ax+t*bx),w.y-(ay+t*by))<14) return 'thigh';
  if(Math.hypot(w.x-r.A.x,w.y-r.A.y)<18) return 'thigh';
  return null;
}
function bind(k){
  const cv=document.getElementById('cv'+k), p=P[k]; let drag=null;
  cv.addEventListener('pointerdown',ev=>{
    ev.preventDefault(); autoOn=false;
    const ab=document.getElementById('auto'); ab.classList.remove('on'); ab.textContent='自动摆动：关';
    const st=S[k]; if(!st.last)return; drag=hit(p,st.last,ev);
    if(drag){cv.setPointerCapture(ev.pointerId); applyDrag(k,drag,ev);}
  });
  cv.addEventListener('pointermove',ev=>{if(drag){ev.preventDefault();applyDrag(k,drag,ev);}});
  cv.addEventListener('pointerup',()=>drag=null);
  cv.addEventListener('pointercancel',()=>drag=null);
}
function applyDrag(k,drag,ev){
  const p=P[k], st=S[k], w=worldOf(p,ev);
  if(drag==='crank'){
    let phi=Math.atan2(w.y-st.last.pinC.y, w.x-st.last.pinC.x);
    while(phi<st.phiMin)phi+=2*Math.PI; while(phi>st.phiMax)phi-=2*Math.PI;
    st.phi=clamp(phi,st.phiMin,st.phiMax);
    upd(k,true);
  }else{
    const th1=clamp(Math.atan2(w.y,w.x),TH1_MIN,TH1_MAX);
    if(syncOn){for(const kk of ['A','B','C']){S[kk].th1=th1; upd(kk,true);}}
    else{st.th1=th1; upd(k,true);}
  }
  redraw();
}

document.getElementById('sync').onclick=e=>{syncOn=!syncOn;e.target.classList.toggle('on',syncOn);
  e.target.textContent='同步髋角：'+(syncOn?'开':'关');};
document.getElementById('trail').onclick=e=>{trailOn=!trailOn;e.target.classList.toggle('on',trailOn);
  e.target.textContent='足端轨迹：'+(trailOn?'开':'关');};
document.getElementById('auto').onclick=e=>{autoOn=!autoOn;e.target.classList.toggle('on',autoOn);
  e.target.textContent='自动摆动：'+(autoOn?'开':'关');t0=performance.now();};
document.getElementById('reset').onclick=()=>{
  for(const k of ['A','B','C']){const st=S[k];st.th1=TH1N;st.phi=(k==='C'?BETA_N:PHIN);
    st.trail=[];st.foot=[];if(k==='A')st.prevTh2=TH2N;}
  upd('A',false);upd('B',false);upd('C',false);redraw();};

bind('A');bind('B');bind('C');
upd('A',false);upd('B',false);upd('C',false);redraw();

function loop(now){
  if(autoOn){
    const t=(now-t0)/1000;
    const th1=clamp((-57+26*Math.sin(t*0.9))*D2R,TH1_MIN,TH1_MAX);
    for(const k of ['A','B','C']){S[k].th1=th1; upd(k,true);}
    redraw();
  }
  requestAnimationFrame(loop);
}
requestAnimationFrame(loop);
</script></body></html>
"""

OUT.write_text(HTML, encoding="utf-8")
print("written", OUT, f"{OUT.stat().st_size/1024:.0f} KB")
