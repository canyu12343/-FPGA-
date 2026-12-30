'use strict';
// Public, sealed E97 predictions only. No paths or parcels supplied at runtime.
const fs = require('node:fs');
const path = require('node:path');
const crypto = require('node:crypto');
const assert = require('node:assert/strict');
const root = path.resolve(__dirname,'../../..');
const station=path.join(root,'software/host_pc/geometry_v11/studio');
const sha=b=>crypto.createHash('sha256').update(b).digest('hex');
const sources=()=>Object.fromEntries(['packing.js','parcel-desk.js','parcel-rules.js'].map(
  name=>[name,sha(fs.readFileSync(path.join(station,name)))]));
const stress=process.argv.length===3 && process.argv[2]==='--stress';
assert.ok(stress||process.argv.length===2);
const code=sources();
const data=fs.readFileSync(path.join(root,'.sim_out/v19/duel_a_pred_20261227_125726_761841.json'));
const pred=sha(data);
assert.equal(pred,'3e96a18a32d0d0be49e369f4fe63d024552122fc3b5bde1e2893f2c5ec843545');
const doc=JSON.parse(data);
assert.ok(doc.type==='duel_e97_v1' && doc.development_only===true &&
          doc.blind===false && doc.accuracy_verified===false);
global.window=global;
require(path.join(station,'packing.js'));
const desk=require(path.join(station,'parcel-desk.js'));
const settings=desk.defaults();
const ctx={owner:9,archive:true,fit:'v19'};
const log=desk.ledger();
const predictions={};
for (const [i,[uid,row]] of Object.entries(doc.rows).entries()){
  assert.match(uid,/^[0-9a-f]{64}$/);
  const b=row.refine;
  const shot={owner:9,m:{origin:'development',live:false,sample:{ref:'archived',index:i},v19:b},box:b};
  const v=desk.fromFrame(shot,ctx,PackBench.read);
  assert.equal(!!v,Array.isArray(b.dims));
  if(!v){predictions[uid]=null;continue;}
  assert.equal(v.source,'replay');
  assert.throws(()=>log.add(v,settings));
  const plans={};
  for(let size=stress?70:100;size<=100;size++)
  for (const upright of [false,true]) for (const guard of [true,false]){
    const bins=settings.bins.map(b=>({id:b.id,inner:b.inner.map(n=>n*size/100)}));
    const p=desk.plan(v,{...settings,bins,upright,margin:guard?settings.margin:0});
    const chosen=p.kind.length===1;
    assert.ok(!chosen || p.hi.best.id===p.kind);
    const key=(stress?size+'/':'')+(upright?'upright':'turn')+(guard?'Guard':'Bare');
    plans[key]={kind:p.kind,vertical:p.vertical,
      oriented:chosen?p.hi.best.oriented:null,
      slack:chosen?p.hi.best.slack:null};
  }
  predictions[uid]={dims:v.dims,plans};
}
assert.equal(Object.keys(predictions).length,27);
assert.equal(log.list().length,0);
assert.deepEqual(sources(),code);
process.stdout.write(JSON.stringify({pred,code,settings,predictions,development_only:true,
                                     registered:0,physical:false,accuracy_verified:false}));
