'use strict';
const {viewGuide}=require('../../software/host_pc/geometry_v11/viewguide.js');
const assert=require('node:assert/strict');
const cam={fx:600,fy:610,cx:319,cy:240,d_cx:-.3,baseline_mm:30};
const pixels=new Uint8Array(640*480*7);
for(let j=0;j<pixels.length;j+=7){
  pixels[j+1]=pixels[j+2]=pixels[j+4]=255;pixels[j+3]=90;
}
const front={corners:[[-45,10,610],[75,10,610],[75,80,610],[-45,80,610]]};
const g=viewGuide(front,cam,pixels);
assert(Math.abs(g.top.sweep-(10-10*610/620))<1e-8);
assert(g.best.dir==='上'&&g.margin>100);
assert.deepEqual(g.top.bright,[100,0]);
assert.equal(g.range,Math.hypot(45,610));
assert.deepEqual(viewGuide(front,cam,null).top.bright,[null,null]);
assert.deepEqual(viewGuide({corners:[...front.corners].reverse()},cam,pixels).top,g.top);
const center={corners:front.corners.map(([x,y,z])=>[x,y-50,z])};
assert.equal(viewGuide(center,cam,pixels).best.sweep,0);
const rightEdge={corners:front.corners.map(([x,y,z])=>[x+250,y,z])};
assert(viewGuide(rightEdge,cam,pixels).margin<11);
const grazing={corners:[[-40,10,600],[40,10,600],[40,90,640],[-40,90,640]]};
const inclined=viewGuide(grazing,cam,null);
assert(inclined.top.sweep>4);
assert.equal(viewGuide({corners:front.corners.map(r=>r.map(()=>0))},cam,null),null);
assert.equal(viewGuide(null,cam,pixels),null);
console.log('PASS binocular geometry / direction / clipping / no stale exposure');
