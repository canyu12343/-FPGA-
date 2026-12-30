'use strict';
// Synthetic E99 observations only. Run the real guided controller, report,
// receiving panel and ledger in the existing single-page station fixture.
const fs=require('node:fs'),path=require('node:path'),vm=require('node:vm');
const assert=require('node:assert/strict');
const fixture=path.resolve(__dirname,'../logistics/test_turn_dispatch.cjs');
const code=fs.readFileSync(fixture,'utf8'),end=code.lastIndexOf('(async()=>{');
assert.ok(end>0);
const start=vm.compileFunction(code.slice(0,end)+`
  seq=first;
  const original=frame;
  frame=id=>{
    const f=original(id);f.id>>>=0;f.crc>>>=0;
    if(first>0xffff0000)f.tick=String(BigInt.asUintN(64,BigInt(id-0x100000000)*642512n));
    return f;
  };
  return {s,$,press,tick,book,faults,triad,currentPanel,live,reviewStart,action,turning,
    show(frame,notify){
      now+=24;s.lastOK=now;s.shown=frame;
      if(notify)s.parcelFrame();
    }};
`,['require','__dirname','first'],{filename:fixture});
const issues=[];
let used=0;
async function run(name){
  const first=name==='wrap'?0xfffffffe-used:1000;
  const {s,$,press,tick,book,faults,triad,currentPanel,live,show}=start(require,path.dirname(fixture),first);
  await triad('lag');
  const memo=s.repeatState,stop=memo.parcelEnd.frame;
  assert.equal(memo.total,3);
  used=stop.id-first;
  if(name==='wrap')assert.equal(stop.id,0xfffffffe);
  const open=()=>press('按复测值分拣');
  const save=()=>currentPanel().querySelector('.go');
  if(name!=='in-report'){
    open();
    assert.equal(save().disabled,true,'the stream has not caught up yet');
  }
  // Ticks advance across uint32 frame rollover. A second look at the same
  // exposure (e.g. a button click) must be allowed if all fields match.
  const publish=(p,notify=true)=>{
    const f=p.m.frame;
    p.m.solid.frame=f.id;p.m.solid.crc=f.crc;
    p.m.key=[f.id.toString(16).padStart(8,'0'),BigInt(f.tick).toString(16).padStart(16,'0'),
      f.crc.toString(16).padStart(8,'0')].join('-');
    show(p,notify);
  };
  const atStop=live(2,true);
  assert.equal(atStop.m.frame.id,stop.id);
  publish(atStop);
  const one=live(2),two=live(2);
  publish(one);publish(two);
  assert.ok(s.parcelAfter(two.m.frame,one.m.frame));
  if(name==='wrap')assert.deepEqual([two.m.frame.id,two.m.frame.tick],[0,'0']);
  if(name==='forward'||name==='wrap'){
    s.parcelFrame();currentPanel().recheck();
    assert.equal(save().disabled,false);
    save().click();
    assert.equal(book.list().length,1);
    assert.equal(save().disabled,true);
    assert.deepEqual(faults,[]);
    console.log('PASS',name,stop.id,one.m.frame.id,two.m.frame.id);
    return;
  }
  const bad=live(2),f=bad.m.frame;
  if(name==='clock')f.tick=one.m.frame.tick;
  else if(name==='stalled-clock')f.tick=two.m.frame.tick;
  else if(name==='crc-only'){f.id=two.m.frame.id;f.tick=two.m.frame.tick}
  else if(name==='same-number')f.id=two.m.frame.id;
  else if(name==='return-to-stop')Object.assign(f,atStop.m.frame);
  else Object.assign(f,one.m.frame);
  // Every packet is internally bound. All except return-to-stop are newer
  // than the endpoint, but none is newer than the last live exposure.
  if(name!=='return-to-stop')assert.ok(s.parcelAfter(f,stop));
  assert.ok(!s.parcelAfter(f,two.m.frame));
  publish(bad,name!=='at-click');
  if(name==='in-report')open();
  if(name==='after-return')publish(live(2));
  if(!save().disabled)save().click();
  if(book.list().length)issues.push(name+' registered after '+[stop.id,one.m.frame.id,two.m.frame.id,f.id].join(' -> '));
  else{
    assert.ok(save().disabled,name+' still has a button');
    publish(live(2));
    assert.ok(save().disabled,name+' restored by a similar carton');
    $('sheet').close();await tick();$('repeatView').click();open();
    assert.ok(save().disabled,name+' restored on reopening');
    console.log('PASS',name,'ticket withdrawn and report retained');
  }
  assert.deepEqual(faults,[]);
}
// A second seam exists before pose A. After the operator is offered a
// confirmation, do not let a previous matching live image start the turn.
async function beforeTurn(name){
  const {s,$,tick,reviewStart,live,show,action,turning}=start(require,path.dirname(fixture),1000);
  await reviewStart();
  const confirm=action('确认同一只箱');
  const a=live(),b=live();
  show(a,true);show(b,true);
  if(name==='steady')show(live(0,true),true);
  else if(name==='click')show(a,false);
  else if(name==='mutate'){
    Object.assign(b.m.frame,a.m.frame);
    b.m.solid.frame=b.m.frame.id;b.m.solid.crc=b.m.frame.crc;
  }else if(name==='regression'){
    show(a,true);show(live(),true);
  }else throw new Error(name);
  confirm.click();await tick();
  if(name==='steady')assert.ok(turning());
  else if(turning()||s.repeatState||$('sheet').open)issues.push('stale turn '+name);
  else console.log('PASS booking-to-turn',name);
}
(async()=>{
  for(const name of ['steady','click','regression','mutate'])await beforeTurn(name);
  for(const name of ['forward','wrap','replay','clock','stalled-clock','same-number','crc-only',
                     'return-to-stop','in-report','at-click','after-return'])
    await run(name);
  assert.equal(issues.length,0,issues.join('\n'));
})().catch(error=>{console.error(error);process.exitCode=1});
