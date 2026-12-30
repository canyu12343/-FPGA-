'use strict';
// Called by test_handoff.py. Process only solver metadata from generated poses.
const path=require('node:path'),fs=require('node:fs'),assert=require('node:assert/strict');
const root=path.resolve(__dirname,'../../../software/host_pc/geometry_v11/studio');
global.window=global;
require(path.join(root,'packing.js'));
const rules=require(path.join(root,'parcel-desk.js'));
const {pair,series,receipt}=JSON.parse(fs.readFileSync(0,'utf8'));
const context={owner:7,physical:true,stationary:true};
function proof(m){
  // Real geometry alone cannot prove that acquisition followed a trigger.
  const missing={...m};delete missing.acquisition;
  assert.equal(rules.fromFrame({owner:7,m:missing,box:m.box},context,PackBench.read),null);
  missing.acquisition={...m.acquisition,post_trigger:false};
  assert.equal(rules.fromFrame({owner:7,m:missing,box:m.box},context,PackBench.read),null);
  const ans=rules.fromFrame({owner:7,m,box:m.box},context,PackBench.read);
  assert.ok(ans,JSON.stringify({mode:m.mode,frame:m.frame,route:m.evidence.route,
    src:m.evidence.source,solver:m.evidence.solver,motion:m.motion,vis:m.evidence.visibility}));
  return ans;
}
const one=rules.fromPair(...pair.map(proof)), sources=series.map(proof);
const three=rules.fromSeries({...receipt,compareRequested:true},sources);
assert.ok(one&&one.keys.length===16);
assert.ok(three&&three.keys.length===24);
assert.deepEqual(three.dims,receipt.summary.median_mm);
assert.deepEqual(one.dims,pair[1].box.dims);
for(const p of [one,three]){
  const book=rules.ledger(), proposal=rules.plan(p,rules.defaults());
  assert.equal(proposal.kind,'B');
  assert.equal(book.add(p,rules.defaults()).kind,'B');
  assert.throws(()=>book.add(p,rules.defaults()));
  assert.throws(()=>book.add(sources[0],rules.defaults()));
}
console.log('PASS E99 synthetic receipt handoff · two matching windows + printed three-stop median + no reused first burst');
