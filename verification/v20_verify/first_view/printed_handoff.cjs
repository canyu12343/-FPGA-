// Run the shipped browser controller with actual /first-view payloads.
// No camera, user desktop, USB, filesystem samples or network requests.
'use strict';
const fs=require('node:fs'), path=require('node:path'), vm=require('node:vm');
const assert=require('node:assert/strict');
const source=fs.readFileSync(path.join(__dirname,'../../../software/host_pc/geometry_v11/studio/studio.js'),'utf8');
const code=source.slice(source.indexOf(' // BEGIN guided-turn'),source.indexOf(' async function keepVisit'));
const [direct,setup,thin]=JSON.parse(fs.readFileSync(0,'utf8'));
const noop=()=>{}, dom={open:false,classList:{toggle:noop}};
const tick=()=>new Promise(r=>setImmediate(r));
async function probe(row,kind){
  let now=5,id=150,fired=0,asked=0,release,notes=[];
  function frame(item=row){
    const m=structuredClone(item.start);
    m.frame.id=++id;m.frame.crc=500+id;m.frame.tick=String(642512*id);
    return {m,spatialKind:'cuboid',box:m.solid.box};
  }
  const s=vm.createContext({
    document:{addEventListener:noop,hidden:false},$:()=>dom,set:noop,client:{printed_entry:true},
    shown:frame(),generation:7,trial:null,cloud:false,busy:false,lastOK:1,withdrawAt:210,
    age:()=>1,currentLive:()=>true,repeatState:null,lock:noop,write:x=>notes.push(x),
    when:()=>now,wait:tick,why:x=>x,request:async(url,options)=>{
      if(url==='/do/compare'){
        fired++;assert.equal(options.headers['X-Front'],'aimed');
        return new Promise(noop);
      }
      assert.equal(url,'/first-view');asked++;
      assert.equal(options.headers['X-Printed'],'same-walls');
      const m=structuredClone(row.rotation);
      m.frame.id=id;m.frame.crc=id+500;m.frame.tick=String(642512*id);
      if(kind==='overlap'||kind==='expired'){
        m.age_ms=135;m.planning_ms=110;now+=kind==='overlap'?120:195;
      }
      if(kind==='badTiming')m.planning_ms=m.age_ms+1;
      if(kind==='absent')m.printed_start='absent';
      if(['move','badMove','noMove','reposition'].includes(kind)){
        assert.equal(options.headers['X-Placement'],asked===1?'floor':undefined);
        if(asked===1){
          m.printed_start='absent';
          m.placement={direction:'nearer',move_mm:100,simulated:true,diagnostic_only:true,
            first_unrecorded:true,check_clear_path:kind!=='badMove',recheck_required:true,
            metric_authorized:false,accuracy_verified:false};
        }else m.anchor.corners.forEach(p=>p[2]-=100);
      }
      if(kind==='mixed')m.printed_start='setup';
      if(kind==='stale')m.frame.epoch=98;
      if(kind==='drift')await new Promise(r=>{release=r});
      if(kind==='lost')delete m.printed_start;
      return {m};
    }
  });
  vm.runInContext(code,s);
  async function feed(n=1,item=row){
    for(let j=0;j<n;j++){s.shown=frame(item);now+=26;s.onTurnFrame();await tick()}
  }
  s.startTurns(true);
  await feed(10);assert.equal(asked,0);assert.equal(fired,0);
  await feed(1);assert.equal(asked,1);assert.equal(fired,0);
  if(kind==='drift'){await feed(1,thin);await feed();release();await tick()}
  if(kind==='reposition'){
    const moved=structuredClone(row);
    moved.start.solid.box.corners.forEach(p=>p[2]-=100);
    await feed(30,moved);
    assert.equal(asked,2);assert.equal(fired,1);return;
  }
  if(kind==='noMove'){
    now+=30010;
    await feed();
    assert.equal(fired,0);assert.equal(vm.runInContext('turning',s),null);return;
  }
  if(kind==='changed'){await feed(1,thin);await feed(6)}
  else await feed(12);
  const session=vm.runInContext('turning',s);
  assert.equal(fired,['direct','overlap'].includes(kind)?1:0,kind+' '+notes.at(-1));
  assert.equal(s.repeatState,null);
  assert.equal(!!session?.setup,kind==='setup');
  assert.equal(!!session,kind!=='absent');
  if(kind==='move')assert.equal(session.move.h.move_mm,100);
  else assert.equal(!!session?.move,false);
  if(session)assert.equal(session.prior.length,0);
}
(async()=>{
  for(const mode of ['direct','mixed','absent','stale','lost','drift','changed','move','badMove','noMove','reposition','overlap','expired','badTiming'])await probe(direct,mode);
  for(const row of [thin,setup])await probe(row,'setup');
  console.log('PASS printed route preflight · direct, both setup cases, unavailable, changed track and invalid receipts');
})().catch(e=>{console.error(e);process.exitCode=1});
