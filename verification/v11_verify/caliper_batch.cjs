// This CLI accepts simulated inputs only. Compute the same lengths as the UI.
'use strict';
const cal=require('../../software/host_pc/geometry_v11/caliper.js');
const fs=require('node:fs'),crypto=require('node:crypto'),path=require('node:path');
const assert=require('node:assert/strict');
const root=path.resolve(__dirname,'../../.sim_out/v11');
const queries=[];
for(const x of [224,272,320,368,416])for(const y of [171,209,247,285,323]){
  for(const [u,v] of [[64,0],[0,48],[16,0]])queries.push([{x:x-u/2,y:y-v/2},{x:x+u/2,y:y+v/2}]);
}
const rows=[];
for(const request of JSON.parse(fs.readFileSync(0,'utf8'))){
  const {series,k,idx,sha,cam}=request;
  assert(['Range1','Move1','Hazard1','Burst1'].includes(series));
  assert(Number.isInteger(k)&&k>=0&&k<48&&Number.isInteger(idx)&&idx>=0);
  const d=path.join(root,'generated_'+series,'group_'+String(k).padStart(2,'0'));
  const metadata=JSON.parse(fs.readFileSync(path.join(d,'summary.json'),'utf8'));
  assert(metadata.inputs.generated_in_memory&&!metadata.inputs.physically_captured);
  const r=metadata.frames[idx];
  assert(r.hash===sha&&/^synthetic_[a-z0-9_.-]+$/i.test(r.pixels));
  const file=path.join(d,r.pixels);
  assert.equal(fs.realpathSync(file),file);
  const frame=fs.readFileSync(file);
  assert.equal(frame.length,640*480*7);
  assert.equal(crypto.createHash('sha256').update(frame).digest('hex'),sha);
  const values=queries.map(([a,b])=>{
    const r=cal.measure(frame,cam,a,b);
    return [r?.length??null,r?.fitted?.length??null];
  });
  rows.push({k,idx,sha,values});
}
console.log(JSON.stringify({queries,rows}));
