// Pure geometry. Sweep all sizes against a different oracle (sorted lengths).
'use strict';
const assert=require('node:assert/strict');
global.window={};
require('../../software/host_pc/geometry_v11/studio/packing.js');
const {read,trial}=window.PackBench;
const calc=(d,b,p,t,u)=>trial(d,{pad:p,reserve:t,upright:u,bins:b});
let state=122609;
const rnd=max=>{state=(Math.imul(state,1664525)+1013904223)>>>0;return 1+state%max};
const sort=(a,u)=>u?[Math.min(a[0],a[1]),Math.max(a[0],a[1]),a[2]]:[...a].sort((a,b)=>a-b);
for(let i=0;i<20000;i++){
  const three=()=>[rnd(500),rnd(500),rnd(500)];
  const d=three(),b=[three(),three(),three()],p=rnd(16)-1,t=rnd(12)-1,u=!!(i%2);
  const ans=calc(d,b,p,t,u);
  const choices=[];
  b.forEach((q,j)=>{
    const z=sort(q,u);
    const fits=rate=>sort(d,u).every((n,k)=>100*z[k]>=(100+rate)*n+200*p);
    const score=fits(t)?2:fits(0)?1:0;
    if(score===2)choices.push(q[0]*q[1]*q[2]/1e6);
    const r=ans.rows[j];
    assert.equal(r.status,score);
    assert.equal(new Set(r.map).size,3);
    if(u)assert.equal(r.map[2],2);
    for(let k=0;k<3;k++)
      assert(Math.abs(r.clear[k]-(q[k]-d[r.map[k]]*(1+t/100)-2*p))<1e-6);
  });
  assert.equal(ans.winner?.volume,choices.length?Math.min(...choices):undefined);
}
const source={origin:'hardware',frame:{id:7,crc:322},live:true};
const body={dims:[100,80,65],volume_cm3:520,fresh:true};
const scene={...source,solid:{state:'live',frame:7,crc:322,box:body}};
Object.defineProperty(scene,'ruler',{get(){throw Error('answer requested')}});
Object.defineProperty(scene,'compare',{get(){throw Error('answer requested')}});
const snap=read(scene,body);
assert.deepEqual(snap.dims,body.dims);
assert.equal(read({...scene,frame:{id:8,crc:322}},body),null);
assert.equal(read({...scene,frame:{id:7,crc:3}},body),null);
assert.equal(read(scene,{...body}),null);
assert(!read(source,null,{observed:[12,15]}).dims);
body.dims[0]=150;
assert.equal(snap.dims[0],100);
assert(!read(scene,body));
const bins=[[100,120,150],[100,300,200],[200,300,200]];
assert.throws(()=>calc([NaN,1,2],bins,5,2,true));
assert.throws(()=>calc([1,1,1],bins,-1,1,false));
assert.throws(()=>calc([30,1],bins,0,1,false));
assert.equal(calc([100,120,150],bins,0,0,true).winner.index,0);
assert.equal(calc([100,120,150],bins,0,4,true).rows[0].status,1);
assert.equal(calc([100,120,150],bins,1,0,true).rows[0].status,0);
console.log("PASS 20,000 parcels / 60,000 bins, rounded clearance, identity, withholding and label isolation");
