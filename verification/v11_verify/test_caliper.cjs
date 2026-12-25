'use strict';
const assert=require('node:assert/strict');
const c=require('../../software/host_pc/geometry_v11/caliper.js');
const A={x:255,y:200},B={x:375,y:261};
const cam={fx:609,fy:617,cx:319.2,cy:242.5,baseline_mm:30.399,d_cx:-.24};
const bytes=new Uint8Array(640*480*7);
function put(x,y,q,flag){
  const i=(y*640+x)*7;
  bytes[i+4]=q&255;bytes[i+5]=q>>8;bytes[i+6]=flag;
}
const XYZ=(p,q)=>[p.x-cam.cx,(p.y-cam.cy)*cam.fx/cam.fy,cam.fx].map(
    v=>64*cam.baseline_mm*v/(q-64*cam.d_cx));
const length=(a,b)=>Math.hypot(...b.map((v,i)=>v-a[i]));
for(let z of [500,1000,2000,3000]){
  const q=Math.round(64*(cam.fx*cam.baseline_mm/z+cam.d_cx));
  for(const p of [A,B]){
    for(let y=-12;y<=12;y++)for(let x=-12;x<=12;x++)
      put(p.x+x,p.y+y,q+(p===B?36:0)+x-y,0xc3);
  }
  const v=c.measure(bytes,cam,A,B),dist=length(XYZ(A,q),XYZ(B,q+36));
  assert(Math.abs(dist-v.length)<1e-8);
  assert(Math.abs(dist-v.fitted.length)<1e-8);
  assert(v.first.step>0&&v.second.step>0&&v.fitted.second.support===24);
  put(A.x,A.y,q+9,0xc3);
  const off=c.measure(bytes,cam,A,B);
  assert(Math.abs(dist-off.length)>.001&&Math.abs(dist-off.fitted.length)<1.e-7);
  put(A.x,A.y,q+64,0xc3);
  const jump=c.measure(bytes,cam,A,B);
  assert(jump?.length>0&&!jump.fitted);
  for(const code of [0,1,63,257,6111,6143,6144,65535])for(let i=0;i<256;i++){
    put(A.x,A.y,code,i);
    assert.equal(!!c.sample(bytes,cam,A.x,A.y),code>0&&code<6144&&!!(i&2)&&!(i&16));
  }
  put(A.x,A.y,q,0x13);
  assert.equal(c.measure(bytes,cam,A,B),null);
  put(A.x,A.y,q,3);
  assert(!c.measure(bytes,cam,A,B).fitted);
  assert.equal(c.measure(bytes,cam,A,A),null);
  assert.equal(c.measure(bytes,cam,B,{...A,x:-1}),null);
  assert.equal(c.measure(bytes,cam,{...B,y:480},A),null);
  assert.equal(c.measure(bytes,{...cam,fx:0},A,B),null);
  assert.equal(c.measure(bytes,{...cam,d_cx:q/64},A,B),null);
}
console.log("PASS Q6 endpoints, sloping patches, no forged depth, 8192 confidence cases");
// A verified planar face may support a projection, even when a picked
// point has no native code. Invalid raw measurements must remain absent.
const z=800,px=(x,y)=>[(x-cam.cx)*z/cam.fx,(y-cam.cy)*z/cam.fy,z];
const face={thickness_observed:false,n:1000,xyz:px(320,240),normal:[0,0,-1],sigma_px:.07,
    corners:[px(220,143),px(410,143),px(410,297),px(220,297)]};
for(let y=140;y<300;y++)for(let x=218;x<415;x++)put(x,y,Math.round(64*(cam.fx*cam.baseline_mm/z+cam.d_cx)),195);
put(A.x,A.y,65535,0);put(B.x,B.y,0,0);
const under=c.faceLine(bytes,cam,face,A,B);
assert(under&&under.support>500&&c.measure(bytes,cam,A,B)===null);
assert(Math.abs(under.length-length(px(A.x,A.y),px(B.x,B.y)))<1.e-8);
assert(!c.faceLine(bytes,cam,face,{x:220,y:177},B));
assert(!c.faceLine(bytes,cam,{...face,n:0},A,B));
assert(!c.faceLine(bytes,cam,{...face,normal:[.1,0,-1]},A,B));
assert(!c.faceLine(bytes,cam,{...face,xyz:px(320,240).map(v=>v*.9)},A,B));
assert(!c.faceLine(bytes,cam,null,A,B));
for(let y=185;y<275;y++)for(let x=298;x<329;x++)put(x,y,3450,195);
assert(!c.faceLine(bytes,cam,face,A,B));
assert(!c.faceLine(new Uint8Array(bytes.length),cam,face,A,B));
console.log('PASS inside polygon, endpoints missing, wrong plane, partial occlusion, no data');
