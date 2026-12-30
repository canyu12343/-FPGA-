'use strict';
const assert=require('node:assert/strict');
const {fixture,flush,key,hex}=require('./fixture.cjs');
const {source}=require('./patch_check.cjs');
const {summarize}=require('./summary.cjs');

async function scenario(mode,cost){
  // The second header precedes admission of 70. Both client modes receive
  // the exact same IDs. The third GET takes 60 virtual ms from its issue.
  const f=fixture(mode,{cost}),r=f.requests;
  r[0].header(70);await flush();
  await f.at(2);r[1].header(71);await flush();
  assert.equal(r.length,2);
  await f.at(6);r[0].send(70);await flush();
  assert.equal(r.length,mode==='1'?3:2);
  if(cost===4)for(const ms of [16,33,50])assert.equal(await f.refresh(ms),70);
  await f.at(66);
  if(mode==='1')r[2].send(72);
  assert.equal(await f.refresh(66),70);
  await f.at(70);r[1].send(71);await flush();
  const sample=f.state().stats?.sample;
  if(mode==='1')assert.deepEqual(sample,[71,4000,1000*cost,0,64000,0]);
  if(mode==='watch')assert.deepEqual(sample,[71,4000,1000*cost,64000,0,0]);
  assert.equal(await f.refresh(83),71);
  await f.refresh(100);await f.refresh(116);
  await f.at(130);
  if(mode!=='1')r[2].send(72);
  await f.refresh(133);
  assert.deepEqual(f.painted,[70,71,72]);
  assert.equal(f.state().accepted,3);
  assert.equal(f.state().verifyFailures,0);
  assert.equal(f.state().seen,3);
  assert.equal(r[2].at,mode==='1'?6:70);
  assert.equal(f.seen.at(-1).ms,mode==='1'?100:133);
  f.stop();await flush();
  assert.equal(f.state().pending,0);
  return {mode,cost,thirdGET:r[2].at,observations:f.seen,sample};
}

async function waiting(options){
  const f=fixture('1',options),r=f.requests;
  r[0].header(100);await flush();
  r[1].header(101);await flush();
  assert.equal(r.length,2);
  r[0].send(100);await flush();
  assert.equal(r.length,3);
  assert(r[2].url.includes('after='+key(101)));
  return f;
}

async function publicationLimited(mode){
  // A long poll cannot deliver an exposure before the producer publishes it.
  const f=fixture(mode,{cost:4}),r=f.requests;
  r[0].header(70);await flush();
  await f.at(24);r[1].header(71);await flush();
  await f.at(30);r[0].send(70);await flush();
  assert.equal(await f.refresh(35),70);
  await f.at(40);r[1].send(71);await flush();
  assert.equal(r[2].at,mode==='1'?30:40);
  assert.equal(await f.refresh(50),71);
  await f.at(54);r[2].send(72);await flush();
  assert.equal(await f.refresh(67),72);
  f.stop();await flush();
  return f.seen;
}

async function order(){
  const f=await waiting(),r=f.requests;
  r[2].send(102);await flush();
  assert.deepEqual(f.painted,[100]);
  assert.equal(r.length,3,'an unarmed response cannot launch another GET');
  r[1].send(101);await flush();
  assert.equal(r.length,3);
  assert.equal(f.state().blocked,true);
  assert.equal(await f.refresh(16),100);
  assert.equal(r.length,4);
  assert.deepEqual(f.painted,[100,101]);
  assert.equal(await f.refresh(33),101);
  assert.equal(await f.refresh(50),102);
  assert.deepEqual(f.painted,[100,101,102]);
  assert.equal(f.state().stats.launched,2);
  f.stop();await flush();
}

async function withdrawn(){
  for(const why of ['pause','reset','mismatch','failed','expired','clock','paint']){
    const f=await waiting({fail:why==='paint'?100:-1}),r=f.requests;
    if(why==='pause')f.stop();
    if(why==='reset')r[2].reset();
    if(why==='mismatch')r[1].send(111);
    if(why==='failed')r[1].send(101,{bad:true});
    if(why==='expired'){await f.at(9);r[1].send(101,{age_ms:215})}
    if(why==='clock'){r[1].send(101);await f.at(219)}
    await flush();
    if(why==='paint')assert.deepEqual(f.painted,[]);
    else assert.deepEqual(f.painted,[100]);
    if(why==='reset')assert.equal(f.state().shown,undefined);
    else assert(r[2].signal.aborted,'abandoned speculative read '+why);
    if(why==='expired')assert.equal(f.transport.discarded,1);
    if(['mismatch','failed','paint'].includes(why))assert.equal(f.state().verifyFailures,1);
    r[2].send(102);r[1].send(101);await f.refresh(240);
    assert(!f.painted.includes(101)&&!f.painted.includes(102));
    f.stop();await flush();
  }
}

async function rejectedChild(){
  for(const [id,extra] of [[99,{}],[102,{rx_generation:9}],[102,{rx_generation:undefined}]]){
    const f=await waiting(),r=f.requests;
    r[2].send(id,extra);await flush();
    r[1].send(101);await flush();
    await f.refresh(16);
    assert.deepEqual(f.painted,[100,101]);
    assert.equal(f.state().shown,undefined);
    assert.equal(f.state().verifyFailures,1);
    assert.equal(f.state().stats.blocked,1);
    f.stop();await flush();
  }
}

async function ordinary(){
  for(const mode of ['0','watch','1']){
    const f=fixture(mode),r=f.requests;
    r[0].send(4);await flush();await f.refresh(16);
    r[1].send(5);await flush();await f.refresh(33);
    assert.deepEqual(f.painted,[4,5]);
    assert.equal(f.state().stats?.eligible??0,0);
    assert.equal(r.length,3);
    f.stop();await flush();
  }
  const f=fixture('1',{lead:false});
  f.requests[0].send(3);await flush();
  assert.equal(f.state().stats,undefined);f.stop();await flush();
}

async function alreadyRejected(){
  const f=fixture('1'),r=f.requests;
  r[0].header(20);await flush();
  r[1].header(21);r[1].send(22);await flush();
  r[0].send(20);await flush();
  assert.equal(f.state().verifyFailures,1);
  assert.equal(f.state().stats.launched,0);
  assert.equal(r.length,2);
  f.stop();await flush();
}

function checkStats(run){
  const begin={mode:run.mode,earlyHeaders:0,eligible:0,launched:0,completed:0,blocked:0};
  const end={...begin,earlyHeaders:1,eligible:1,launched:Number(run.mode==='1'),completed:1};
  const trace={duration:200,ids:run.observations.map(r=>r.id),times:run.observations.map(r=>r.ms),
    drawRelay:{begin,end,samples:[[1,...run.sample]]}};
  const report=summarize(trace,83000000,100000000);
  assert.equal(report.observed,1);
  assert.equal(report.matched,1);
  assert.equal(report.beforePreviousDrawEnded,end.launched);
  assert.equal(report.beforeVerified,end.launched);
  assert.equal(report.us.promotionToGET.p50,run.mode==='1'?0:64000);
  trace.drawRelay.samples[0][1]=70;
  assert.throws(()=>summarize(trace),/wrong relay stamp/);
}

function oneShot(){
  const relay=new Function(source('draw-relay.js')+';return DrawRelay;')();
  assert.throws(()=>relay.create('invalid',Date.now));
  function attempt(hint,change={},time=10){
    const r=relay.create('1',()=>time);
    const item={start:0,after:'ffffffff-fffffffffffffffe-0000002a',owner:9,armed:false,lead:true};
    let sent=0;
    r.remember(item,hint,()=>{sent++;item.next={owner:9,after:hint,armed:false}});
    Object.assign(item,{armed:true},change);
    r.promote(item,9,'ffffffff-fffffffffffffffe-0000002a',216);
    r.promote(item,9,'ffffffff-fffffffffffffffe-0000002a',216);
    return sent;
  }
  const wrap=hex(0,8)+'-0000000000000001-0000002b';
  assert.equal(attempt(wrap),1);
  for(const state of [{owner:0},{after:key(5)},{abandoned:true},{armed:false},{next:{}}])
    assert.equal(attempt(wrap,state),0);
  assert.equal(attempt(wrap,{},220),0);
  assert.equal(attempt(key(2)),0);
  assert.equal(attempt('00000000-fffffffffffffffc-0000002b'),0);
  assert.equal(attempt('invalid'),0);
}

(async()=>{
  oneShot();await ordinary();await order();await withdrawn();await rejectedChild();await alreadyRejected();
  assert.deepEqual(await publicationLimited('1'),await publicationLimited('watch'));
  for(const cost of [4,58]){
    const baseline=await scenario('0',cost);
    const watched=await scenario('watch',cost);
    const earlier=await scenario('1',cost);
    assert.deepEqual(watched.observations,baseline.observations);
    checkStats(watched);checkStats(earlier);
    console.log(JSON.stringify([baseline,watched,earlier]));
  }
  console.log('PASS scheduling, one-use hint, physical ordering, reset, pause, age, checks, default route');
})().catch(error=>{console.error(error);process.exitCode=1});
