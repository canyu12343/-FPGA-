'use strict';
const assert=require('node:assert/strict'),os=require('node:os');
assert(process.execArgv.includes('--max-old-space-size=48')&&process.execArgv.includes('--single-threaded'));
os.setPriority(os.constants.priority.PRIORITY_LOW);
assert(os.freemem()>1.7*2**30,'postpone_low_ram');
const {source,packet,decode}=require('./scene.cjs');
const {experiment}=require('./interlock.cjs');
const {overlaps}=require('./overlaps.cjs');
const frames=[1,2,3].map(packet);
assert.equal(new Set(frames.map(p=>p.crc)).size,3);
const flush=()=>new Promise(resolve=>setImmediate(resolve));

function load(trial) {
  const original=source('studio.js').replaceAll('client?.physical','client?.simulated');
  const js=trial?experiment(original):original;
  function part(from,to) {
    const a=js.indexOf(from), b=js.indexOf(to,a+1);
    assert(a>=0&&b>a,from);
    return js.slice(a,b);
  }
  return new Function('env',[
    '"use strict";',
    'const {performance,config,fetch,setTimeout,clearTimeout,requestAnimationFrame,cancelAnimationFrame,MessageChannel,FramePacket}=env;',
    'const canvas={classList:{contains:()=>false}},Space={revokeInk(){}},stationXYZ=true;',
    'const document={hidden:false}, client={simulated:true}, $=()=>({open:false});',
    'let archive=false,cloud=false,frozen=false,snapshot=false,shown=null,last="",turning=null,repeatState=null,missingCloud=false;',
    'function status(){} function set(){} function canRotate(){return false} function clear(){shown=null}',
    source('draw-relay.js'),
    part('let generation=','const canvas='),
    part('const headers=','const colors='),
    part('function requireCloud(','function applyFirstView('),
    part('function show(pkt){','const support=archive?'),
    'env.paint(pkt);shown=pkt;}',
    part('function offline(','function freeze('),
    part('function currentLive(','setInterval(()=>'),
    'if(env.relay)drawRelay=DrawRelay.create("1",when);',
    'return {tick,transport,stop(){frozen=true;newContext()},',
    'state:()=>({frame:shown?.m.frame.id,seen,verifyFailures,generation,busy:ctrl.size})};'
  ].join('\n'));
}
const arms=[load(false),load(true)];

// A late first body, then two overlapping GETs. Deadlines below are virtual.
// If JS is busy, deliver rAF as soon as possible, without assuming a full lost refresh.
async function run(trial,{third=49.25,verify=3,paint=4,fault='',relay=false}={}) {
  let now=0,serial=0;
  const timers=new Map(),raf=new Map(),messages=[],reads=[],checks=[],painted=[],observed=[];
  const api=arms[Number(trial)]({
    config:new URLSearchParams('pipeline=1&lead=1&view=depth-xyz'),relay,
    performance:{now:()=>1000+now},
    setTimeout(fn,ms,...args){timers.set(++serial,{at:now+ms,fn,args});return serial},
    clearTimeout:id=>timers.delete(id),
    requestAnimationFrame(fn){raf.set(++serial,fn);return serial},
    cancelAnimationFrame:id=>raf.delete(id),
    MessageChannel:class {
      constructor(){
        this.port1={close(){}};
        this.port2={close(){},postMessage:()=>messages.push(this.port1.onmessage)};
      }
    },
    fetch(url,{signal}) {
      const i=reads.length;
      let header,body;
      const reply=new Promise(ok=>header=ok),bytes=new Promise(ok=>body=ok);
      reads.push({at:now,signal,
        head(){assert(url.includes('after='+(i?frames[i-1].key:'')));
          header({ok:true,status:200,headers:{get:k=>k==='content-type'?'application/octet-stream':frames[i].key},
            arrayBuffer:()=>bytes})},
        send(){body(frames[i].data)},
        reset(){header({ok:true,status:200,headers:{get:()=> 'application/json'},json:async()=>({live:false})})}});
      return reply;
    },
    FramePacket:{decode(buf,advance){
      const id=frames.findIndex(f=>f.data===buf)+1;
      checks.push([id,now]);
      return decode(buf,m=>{
        advance?.(m);
        // In FramePacket the metadata callback precedes the XYZ + CRC work.
        now+=id===3?verify:2;
      });
    }},
    paint(p){
      assert.equal(p.m.origin,'generated');
      assert.equal(p.xyz.supported,1599*8);
      assert.equal(p.m.solid.frame,p.xyz.frame);
      assert.equal(p.m.solid.crc,frames[p.xyz.frame-1].crc);
      now+=paint;
      painted.push([p.m.frame.id,now]);
    }
  });
  async function at(ms,fn) {
    for(let i=0;i<20;i++){
      await flush();
      const nxt=[...timers].sort((a,b)=>a[1].at-b[1].at)[0];
      if(!nxt||nxt[1].at>Math.max(now,ms)){now=Math.max(now,ms);fn?.();await flush();return}
      const [id,t]=nxt;timers.delete(id);now=Math.max(now,t.at);t.fn(...t.args);
    }
    throw Error('timer loop');
  }
  async function refresh(ms) {
    await at(ms);
    const cbs=[...raf.values()]; raf.clear();
    for(const fn of cbs){fn(now);await flush()}
    const id=api.state().frame;
    if(id&&id!==observed.at(-1)?.[0])observed.push([id,now]);
    while(messages.length){messages.shift()();await flush()}
  }
  void api.tick();
  try{
    await at(0,()=>reads[0].head());
    await at(1000/42,()=>reads[1].head());
    await at(34,()=>reads[0].send());
    await at(40,()=>reads[1].send());
    await at(2000/42,()=>fault==='reset'?reads[2].reset():reads[2].head());
    if(third>=50)await refresh(50);
    if(fault!=='reset')await at(third,()=>reads[2].send());
    if(fault==='stop')api.stop();
    if(fault==='timeout')await at(228);
    if(third<50)await refresh(50);
    await refresh(200/3);await refresh(250/3);
    if(fault==='crc')assert(reads.length===3||reads[3].signal.aborted,'unretired successor');
    return {...api.state(),checks,painted,observed,requests:reads.map(r=>r.at),
      discarded:api.transport.discarded,withdrawn:api.transport.withdrawn};
  }finally{api.stop();await flush();assert.equal(api.state().busy,0)}
}

async function test(){
  for(const [name,opts] of Object.entries({
    overlap:{}, relay:{relay:true}, late:{third:55}, heavy:{verify:12,paint:8}
  })){
    const a=await run(false,opts),b=await run(true,opts);
    for(const r of [a,b]){
      assert.deepEqual(r.observed.map(([id])=>id),[1,2,3]);
      assert.deepEqual(r.painted.map(([id])=>id),[1,2,3]);
      assert.deepEqual(r.checks.map(([id])=>id),[1,2,3]);
      assert.equal(r.verifyFailures,0);assert.equal(r.seen,3);
    }
    if(name==='late')assert.deepEqual(a,b);
    else {
      assert(a.checks[2][1]<a.observed[0][1]);
      assert(b.checks[2][1]>=b.painted[1][1]);
      assert(b.observed[0][1]<a.observed[0][1]);
      assert(b.requests[3]<a.requests[3]);
    }
    const crc=id=>frames[id-1].crc;
    const log={
      decode:a.checks.map(([i,t])=>[i,crc(i),(i-1)*1000/42,t,t+(i===3?opts.verify??3:2)]),
      frames:a.observed.map(([i,t])=>[t,i,crc(i)]),
      paint:a.painted.map(([i,t])=>[i,crc(i),t-(opts.paint??4),t])
    };
    assert.equal(overlaps(log).coincident,name==='late'?0:1);
    assert.equal(overlaps(log,0,a.observed[0][1]).comparable,0);
    assert.equal(overlaps({...log,decode:[...log.decode,log.decode[2]]}).comparable,0);
    console.log(name,JSON.stringify({original:a,trial:b}));
  }
  for(const trial of [false,true]){
    const reset=await run(trial,{fault:'reset'});
    assert.equal(reset.frame,undefined);
    assert.deepEqual(reset.painted.map(x=>x[0]),[1]);
    const stop=await run(trial,{fault:'stop'});
    assert.equal(stop.seen,1);
    const timeout=await run(trial,{fault:'timeout'});
    assert.equal(timeout.frame,undefined);
    assert.equal(timeout.seen,1);
    if(trial){assert.equal(stop.checks.length,2);assert.equal(timeout.checks.length,2)}
    const bytes=new Uint8Array(frames[2].data);
    bytes[bytes.length-1]^=1;
    try{
      const rejected=await run(trial,{fault:'crc',relay:true});
      assert.equal(rejected.verifyFailures,1);assert.equal(rejected.seen,2);
      assert.deepEqual(rejected.observed.map(x=>x[0]),[1,2]);
    }finally{bytes[bytes.length-1]^=1}
  }
  console.log('PASS generated only, virtual time, reset / stop / expiry / corrupt XYZ',
              'peak KiB',process.resourceUsage().maxRSS);
}
test().catch(e=>{console.error(e);process.exitCode=1});
