'use strict';
// Three overlapping E99 synthetic envelopes and a corrupted XYZ tail.
// The production body reader, BYOB transfers, XYZ and both CRCs run normally.
const assert=require('node:assert/strict');
const {fixture,flush}=require('./fixture.cjs');
const {synthetic,frame,response}=require('../../v19_verify/browser_fast_test.cjs');
const plane=synthetic(73);
function envelope(id){
  const p=frame(plane,id);
  // Synthetic session tags as present in the live metadata. The generated
  // Q6 and XYZ portions and their checksums are left untouched.
  p.meta.rx_generation=7;
  Object.assign(p.meta.frame,{cal:1,generation:2,tick:String(id*20)});
  const json=Buffer.from(JSON.stringify(p.meta));
  const limit=new DataView(p.data.buffer).getUint32(0,true);
  assert(json.length<=limit);
  p.data.fill(32,4,4+limit);p.data.set(json,4);
  return p;
}
const headers={'X-OmniStereo-Slab':'fixed-v1'};
const send=p=>response(p,{headers,chunk:p.data.length});
async function main(){
  const f=fixture('1',{slab:true}),r=f.requests;
  const a=envelope(1);
  let unlock;
  const stream=new ReadableStream({type:'bytes',start(c){
    unlock=()=>{c.enqueue(a.data);c.close()};
  }});
  r[0].post(new Response(stream,{headers:{...headers,'Content-Type':'application/octet-stream',
    'X-OmniStereo-Frame':a.key,'Content-Length':String(a.data.length)}}));
  await flush();
  r[1].post(send(envelope(2)));await flush();
  assert.equal(f.state().slab.pending,1);
  assert.equal(f.state().seen,0);
  assert.equal(r.length,2);
  unlock();await flush();
  assert.deepEqual(f.painted,[1]);
  assert.equal(r.length,3);
  r[2].post(send(envelope(3)));await flush();
  assert.equal(f.state().slab.high,3);
  assert.equal(r.length,3);
  assert.equal(await f.refresh(16),1);
  assert.equal(r.length,4);
  assert.equal(await f.refresh(33),2);
  assert.equal(await f.refresh(50),3);
  const status=f.state();
  assert.equal(status.stats.launched,2);
  assert.equal(status.slab.claims,3);
  assert.equal(status.slab.visible,1);
  assert.equal(status.verifyFailures,0);
  const broken=envelope(4);
  broken.data[broken.data.length-1]^=1;
  r[3].post(send(broken));await flush();
  assert.equal(f.state().verifyFailures,1);
  assert.equal(f.state().slab.pending,0);
  assert.equal(f.state().slab.busy,1);
  assert.equal(f.state().slab.full,0);
  assert.deepEqual(f.painted,[1,2,3]);
  assert(r[4].signal.aborted);
  f.stop();await flush();
  console.log('PASS production BYOB, three-slot bound, E99+XYZ checks, corrupt tail rejected, successor aborted');
}
main().catch(error=>{console.error(error);process.exitCode=1});
