'use strict';
const path=require('node:path'),assert=require('node:assert/strict');
const fs=require('node:fs'),crypto=require('node:crypto');
const project=path.resolve(__dirname,'../../..');
const dir=path.join(project,'software/host_pc/geometry_v11/studio');
global.window=global;
require(path.join(dir,'packing.js'));
const desk=require(path.join(dir,'parcel-desk.js'));
const read=PackBench.read, settings=desk.defaults(), log=desk.ledger();
const mode={owner:13,physical:true,stationary:true};
function vol(v){return v[0]*v[1]*v[2]/1000}
function sample(id=1,dims=[230,160,90],type='measure'){
  const frames=Array.from({length:8},(_,i)=>({id:(id+i)>>>0,cal:42,epoch:99,crc:((id+i)*7)>>>0,
    generation:41,capture_class:42,tick:String(2n**60n+BigInt(id+i)*642512n)}));
  const box={dims,volume_cm3:vol(dims),accuracy_verified:false};
  const m={origin:'inspection',live:false,mode:type,capture_class:42,motion:.3,box,
    frames,frame:{...frames.at(-1)},acquisition:{post_trigger:true},outcome:'solid',accuracy_verified:false,
    evidence:{motion:.3,route:'review',solver:'v19_refine',used_reference:false,combined:'ok',visibility:'checked',
      source:'measured_floor',floor_observed:true,top:'ok',support_policy:'whole_frame',perimeter:{clear:true}}};
  return {owner:13,m,box};
}
const proof=(...args)=>desk.fromFrame(sample(...args),mode,read);
const static1=proof(), d=static1.dims;
assert.deepEqual(d,[230,160,90]);
assert(Object.isFrozen(d));
assert.equal(proof(0xfffffffc).source,'static');
for(const change of [q=>q.owner++,q=>q.m.frame.tick='',q=>q.m.frame.crc++,
  q=>q.m.frame.epoch=97,q=>q.m.frames[1].cal++,q=>q.m.frames[2].tick='1',
  q=>q.m.frames[2].crc=q.m.frames[1].crc,q=>q.m.frames.pop(),q=>q.m.frames[3].id++,
  q=>q.m.evidence.floor_observed=false,q=>q.m.evidence.used_reference=true,
  q=>q.m.evidence.perimeter.clear=false,q=>q.m.motion=9,q=>q.m.frames[2].capture_class=30,
  q=>q.box.volume_cm3++,q=>q.poorLight=true,q=>q.m.outcome='surface',q=>q.box.dims[1]=null,
  q=>q.m.mode='adjacent',q=>q.m.box={...q.box},q=>q.m.evidence.visibility='not_confirmed']){
  const q=sample();change(q);assert.equal(desk.fromFrame(q,mode,read),null,String(change));
}
const live=sample();
Object.assign(live.m,{origin:'hardware',live:true,solid:{state:'live',frame:live.m.frame.id,
  crc:live.m.frame.crc,box:live.box}});delete live.m.box;live.box.fresh=true;live.spatialKind='cuboid';
assert.equal(desk.fromFrame(live,mode,read),null);
const snap=desk.fromFrame(live,{...mode,current:true},read);
assert.equal(snap.source,'preview');assert.throws(()=>log.add(snap,settings));
live.m.solid.crc++;assert.equal(desk.fromFrame(live,{...mode,current:true},read),null);
assert.throws(()=>desk.plan({...snap},settings));
const p=desk.plan(static1,settings);
assert.equal(p.kind,'A');assert.equal(p.nom.volumeL,3.312);assert.equal(p.nom.volumeKg,.552);
for(const [x,expected] of [[290,'review'],[350,'B'],[460,'C'],[598,'review'],[650,'oversize']])
  assert.equal(desk.plan(proof(700,[x,150,100]),settings).kind,expected);
assert.equal(desk.plan(proof(700,[595,150,100]),{...settings,margin:0}).kind,'unfit');
assert.equal(desk.plan(proof(700,[90,160,230]),settings).kind,'A');
const tall=proof(730,[170,120,225]);
const tilt=desk.plan(tall,settings), upright=desk.plan(tall,{...settings,upright:true});
assert.equal(tilt.kind,'A');
assert.equal(tilt.vertical,1);
assert.equal(upright.kind,'B');
assert.equal(upright.vertical,2);
assert.equal(upright.hi.best.oriented[2],225*1.03);
assert.throws(()=>desk.plan(tall,{...settings,upright:1}));
assert.throws(()=>desk.plan(static1,{...settings,margin:-1}));
assert.throws(()=>desk.plan(static1,{...settings,divisor:0}));
const one=proof(500,d,'target');
assert.throws(()=>log.add(one,settings));
assert.equal(desk.fromPair(one,one),null);
assert.equal(desk.fromPair(one,proof(501,d,'target')),null);
const retimed=sample(560,d,'target');
for(const f of retimed.m.frames)f.tick=String(BigInt(f.tick)-60n*642512n);
retimed.m.frame={...retimed.m.frames[7]};
const early=desk.fromFrame(retimed,mode,read);
assert.ok(early);
assert.equal(desk.fromPair(one,early),null);
assert.equal(desk.fromPair(one,proof(550,[242,160,90],'target')),null);
const pair=desk.fromPair(one,proof(560,[232,160,91],'target'));
assert.equal(pair.source,'pair');assert.equal(pair.keys.length,16);assert.equal(pair.dims[0],232);
const series=[proof(11,d),proof(101,[231,165,91]),proof(211,[229,155,89])];
const rec={phase:'recorded',total:3,guided:true,feedback:true,repeat_only:true,accuracy_verified:false,
  frames:[18,108,218],mm:series.map(p=>p.dims),roofViews:[null,null,null],
  summary:{ok:true,show_model:true,median_mm:d,median_volume_cm3:vol(d),
    projection:{compatible:true,movement_px:[2,.5,4]}}};
const three=desk.fromSeries(rec,series);
assert.equal(three.source,'series');assert.equal(three.keys.length,24);
const reversed=[...series].reverse();
assert.equal(desk.fromSeries({...rec,frames:[...rec.frames].reverse(),
  mm:reversed.map(p=>p.dims)},reversed),null);
const reordered=sample(101,series[1].dims);
reordered.m.frames[2].crc=11*7;
const duplicate=desk.fromFrame(reordered,mode,read);
assert.ok(duplicate);
assert.equal(desk.fromSeries(rec,[series[0],duplicate,series[2]]),null);
for(const change of [s=>s.roofViews[1]='roof_weak',s=>s.summary.median_mm[1]+=1,s=>s.summary.projection.movement_px[1]=4.01,
  s=>s.summary.median_volume_cm3=0,s=>s.compareRequested=true,s=>s.frames[1]++,
  s=>s.accuracy_verified=true,s=>s.summary.show_model=false,s=>s.mm[0][1]++]){
  const r=structuredClone(rec);change(r);assert.equal(desk.fromSeries(r,series),null,String(change));
}
log.add(three,settings);log.add(pair,settings);
assert.throws(()=>log.add(three,settings));assert.throws(()=>log.add(proof(7),settings));
assert.equal(log.list().length,2);assert.equal(log.csv().split('\r\n').length,4);
assert(!/raw_left|raw_right|data:image|actual|true_mm/.test(log.csv()));
console.log('PASS immutable receipts, registration gates, packet rollover, missing/bad frames, offsets, split views, duplicate holds and CSV');

if(process.argv.includes('--e97')){
  // Frozen automatic single-view developer estimates only. No label file,
  // test photos, workstation archive or selectable source path.
  const bytes=fs.readFileSync(path.join(project,'.sim_out/v19/duel_a_pred_20261227_125726_761841.json'));
  assert.equal(crypto.createHash('sha256').update(bytes).digest('hex'),
    '3e96a18a32d0d0be49e369f4fe63d024552122fc3b5bde1e2893f2c5ec843545');
  const r=JSON.parse(bytes);
  assert(r.type==='duel_e97_v1'&&r.development_only===true&&r.blind===false&&r.accuracy_verified===false);
  const rows=Object.values(r.rows);
  const count={};
  for(const [i,row] of rows.entries()){
    const b=row.refine?.dims?row.refine:null;
    const shot={owner:7,m:{origin:'development',live:false,sample:{ref:'archived',index:i},v19:b},box:b};
    const v=desk.fromFrame(shot,{owner:7,archive:true,fit:'v19'},read);
    assert.equal(Boolean(b),Boolean(v));
    if(v)assert.throws(()=>log.add(v,settings));
    const k=v?desk.plan(v,settings).kind:'withheld';
    count[k]=(count[k]||0)+1;
  }
  assert.equal(rows.length,27);assert.equal(count.withheld,8);
  assert.equal(log.list().length,2);
  console.log('E97 developer dry-run only, no shipment records',count);
}
