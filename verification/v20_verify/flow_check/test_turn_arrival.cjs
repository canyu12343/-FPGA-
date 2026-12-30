'use strict';
// Reuse the real controller, coach, live cuboids, buttons and synthetic
// receipts. Stop at the request under test, before any solver can reply.
const fs=require('node:fs'),path=require('node:path'),vm=require('node:vm');
const assert=require('node:assert/strict');
const fixture=path.resolve(__dirname,'../logistics/test_turn_dispatch.cjs');
const code=fs.readFileSync(fixture,'utf8'),end=code.lastIndexOf('(async()=>{');
assert.ok(end>0);
const create=vm.compileFunction(code.slice(0,end)+`
  if(wrap){
    const plain=frame;
    frame=id=>{
      const f=plain(id);
      f.tick=String(BigInt.asUintN(64,BigInt(id-1007)*642512n));
      return f;
    };
  }
  reset('settle');$('repeatView').click();
  press(printed?'印刷纸箱':'确认同一只箱');
  return {s,$,feed,turning,live,faults,
    push(p,dt,delay){
      now+=dt;age=delay;s.lastOK=now;s.shown=p;
      assert.ok(age<s.withdrawAt);
      s.parcelFrame();s.onTurnFrame();
    }};
`,['require','__dirname','printed','wrap'],{filename:fixture});
const step=642512n,ms=t=>Number(t)/27000;
const errors=[];
async function check(stage,kind){
  const printed=stage==='plan',i=printed?0:stage-1;
  const p=create(require,path.dirname(fixture),printed,kind==='wrap');
  const {s,$,turning,live}=p;
  for(let prior=0;prior<i;prior++)await p.feed(prior,34);
  assert.equal(turning()?.prior.length,i);
  assert.deepEqual(p.faults,[]);
  const expected=printed?'/first-view':'/do/measure',calls=[];
  s.request=url=>{calls.push(url);return new Promise(()=>{})};
  const delayed=kind==='queued',dt=delayed?38:24;
  const good=['fresh','wrap','queued'].includes(kind);
  let first,early=false;
  for(let k=0;k<12&&!calls.length&&turning();k++){
    const shot=live(i),f=shot.m.frame;
    first??=BigInt(f.tick);
    if(kind==='frozen')f.tick=String(first);
    if(kind==='rollback'&&k===7)f.tick=String(first+5n*step);
    if(kind==='two-crcs')f.crc=shot.m.solid.crc=12100+(k%2);
    // Even the last queued frame is younger than the station's 215 ms limit.
    const sensor=ms(BigInt.asUintN(64,BigInt(f.tick)-first));
    if(kind==='missing')delete f.tick;
    if(kind==='overflow')f.tick=String(1n<<64n);
    if(kind==='future')f.tick=String(first+BigInt(k)*5n*step);
    if(kind==='reused'&&k===6)f.crc=shot.m.solid.crc=100000+f.id-4;
    p.push(shot,dt,delayed?k*dt-sensor:0);
    if(!good||sensor<250){
      const root=$('turnCoach'),complete=root.querySelector('.tc-progress')?.value===1;
      if(!early&&(calls.length||complete)){
        early=true;
        errors.push([stage,kind,k+1+' callbacks',k*dt+' ms UI',sensor.toFixed(2)+' ms sensor',
          calls[0]||'meter full',root.querySelector('.tc-readout')?.textContent].join(' / '));
      }
    }
  }
  if(good)assert.deepEqual(calls,[expected],stage+' '+kind+' should release once fully settled');
  if(!early)console.log('PASS',stage,kind,calls[0]||'withheld');
}
(async()=>{
  for(const stage of [1,2,3,'plan']){
    for(const kind of ['fresh','queued','frozen','rollback','missing','overflow','future','reused'])
      await check(stage,kind);
  }
  await check(1,'wrap');
  for(const stage of [1,'plan'])await check(stage,'two-crcs');
  assert.equal(errors.length,0,errors.join('\n'));
})().catch(e=>{console.error(e);process.exitCode=1});
