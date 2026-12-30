// Evaluate the production reader and scheduler in memory.
// No real clock claims, DOM engine, browser, network calls or camera data.
'use strict';
const assert=require('node:assert/strict');
const {RAW,synthetic,frame,response,decoder,turn,gc}=require('./browser_fast_test.cjs');
const fs=require('node:fs'),path=require('node:path');
const app=path.resolve(__dirname,'../../software/host_pc/geometry_v11/studio');
const source=name=>fs.readFileSync(path.join(app,name),'utf8').replaceAll('\r\n','\n');
const src=source('studio.js');
const body=new Function(source('browser-fast.js')+'\nreturn BrowserFastBody;')();
const FramePacket={decode:decoder()};
const first=synthetic(61),second=synthetic(171,true);
function section(start,end){
  const i=src.indexOf(start),j=src.indexOf(end,i+1);
  assert(i>=0&&j>i,'scheduler source missing '+start);
  return src.slice(i,j);
}
// Use the exact production scheduler functions. Replace only UI side effects.
// The keep() calls at the presentation boundary follow the same source.
const factory=new Function('BrowserFastBody','FramePacket','fetch','config','performance',
  'setTimeout','clearTimeout','requestAnimationFrame','cancelAnimationFrame','MessageChannel',
  'present',[
    "'use strict';",
    "let archive=false,cloud=false,frozen=false,snapshot=false,last='',shown=null,client={physical:true};",
    "let turning=null,repeatState=null; function canRotate(){return true}",
    "const document={hidden:false,body:{classList:{toggle(){}}}},canvas={classList:{contains:()=>false}};",
    "const Space={revokeInk(){}}, $=()=>({open:false});",
    "function set(){} function status(){} function draw(){} function write(){} function clearProbe(){}",
    section('let generation=', 'const canvas='),
    section('const headers=', 'const colors='),
    section('function offline(', 'function back('),
    section('function currentLive(', 'setInterval(()=>'),
    "function show(pkt){if(pkt.m.frame.id===998)throw Error('paint refused');shown={...pkt};present(pkt);",
    section('slabs?.keep(shown.raw);','   applyFirstView();'),'}',
    'function clear(){shown=null;',section('slabs?.keep(null);',"   document.body.dataset.source=''"),'}',
    'return {tick,freeze,newContext,transport,get raw(){return shown?.raw},',
    '  state:()=>({id:shown?.m.frame.id,seen,last,generation,verifyFailures,',
    '    pending:ctrl.size,headerReads,stats:slabs?.stats()})};'
  ].join('\n'));

const flush=async()=>{await turn();await turn()};
function fixture(query='pipeline=1&lead=1&slab=1'){
  const requests=[],display=[],jobs=new Map();
  let now=1000,seq=0;
  function later(fn,delay,...args){jobs.set(++seq,{time:now+delay,fn,args});return seq}
  async function advance(ms=0){
    const end=now+ms;
    for(let k=0;k<128;k++){
      await flush();
      const next=[...jobs].sort((a,b)=>a[1].time-b[1].time)[0];
      if(!next||next[1].time>end){now=end;return}
      const [id,j]=next;
      jobs.delete(id);now=Math.max(now,j.time);j.fn(...j.args);
    }
    throw Error('timer loop');
  }
  function fetch(url,opts){
    assert(url.startsWith('/live?after='));
    return new Promise(resolve=>requests.push({url,signal:opts.signal,resolve}));
  }
  class Channel{
    constructor(){
      this.port1={onmessage:null,close(){this.onmessage=null}};
      this.port2={postMessage:()=>later(()=>this.port1.onmessage?.(),0),close(){}};
    }
  }
  const api=factory(body,FramePacket,fetch,new URLSearchParams(query),{now:()=>now},
    later,id=>jobs.delete(id),fn=>later(fn,16),id=>jobs.delete(id),Channel,pkt=>{
      assert.equal(pkt.raw[0],(pkt.m.frame.id%2?first:second).raw[0]);
      display.push(pkt.m.frame.id);
    });
  const reset=i=>requests[i].resolve(new Response('{"live":false,"origin":"hardware"}',
    {headers:{'Content-Type':'application/json'}}));
  function feed(i,id,options={}){
    const f=frame(id%2?first:second,id,options.legacy?'resize':'fixed');
    const headers=options.legacy?{}:{'X-OmniStereo-Slab':'fixed-v1'};
    if(options.version)headers['X-OmniStereo-Slab']=options.version;
    if(options.bad)f.data[f.data.length-1]^=1;
    const r=response(f,{headers,body:options.short?f.data.subarray(0,-1):f.data});
    if(options.hang){
      requests[i].resolve(new Response(new ReadableStream({type:'bytes',pull(){}}),{headers:r.headers}));
    }else if(options.noBYOB){
      requests[i].resolve(new Response(new ReadableStream({start(c){c.enqueue(f.data);c.close()}}),
                                      {headers:r.headers}));
    }else requests[i].resolve(r);
  }
  void api.tick();
  return {api,requests,display,feed,advance,reset,warp:ms=>{now+=ms}};
}

async function frozen(){
  const {api,requests,display,feed,advance}=fixture();
  assert.match(requests[0].url,/&lead=1&slab=1$/);
  feed(0,1);await flush();
  assert.deepEqual(display,[1]);
  const held=api.raw;
  feed(1,2);await flush();
  feed(2,3);await flush();
  assert.deepEqual(display,[1]); // do not present in the same paint turn
  assert.equal(requests.length,3);
  assert.equal(api.state().stats.busy,3);
  api.freeze(true);await flush();
  assert.equal(api.state().stats.busy,1);
  assert.equal(api.state().stats.pending,0);
  assert.equal(api.raw,held);assert.equal(held[0],61);
  assert.equal(held.byteLength,RAW);
  await advance(420);
  assert.equal(held[0],61);
  api.freeze(false);
  assert.equal(held.byteLength,0);
  await advance(130);
  feed(3,4);await flush();
  assert.deepEqual(display,[1,4]);
  assert.equal(api.state().stats.full,0);
  api.freeze(true);api.freeze(false);
}
async function paint(){
  const {api,requests,display,feed,advance}=fixture();
  feed(0,1);await flush();
  const old=api.raw;
  feed(1,2);await flush();
  feed(2,3);await flush();
  assert.equal(requests.length,3);
  assert.equal(old[0],61);
  await advance(17);
  assert.deepEqual(display,[1,2]);
  assert.equal(old.byteLength,0);
  assert.equal(api.raw[0],171);
  await advance(17);
  assert.deepEqual(display,[1,2,3]);
  assert.equal(api.state().stats.busy,1);
  assert.equal(api.state().verifyFailures,0);
  const latest=api.raw;
  await advance(220);
  assert.equal(api.transport.withdrawn,1);
  assert.equal(latest.byteLength,0);
  assert.equal(api.state().stats.busy,0);
}
async function resetBeforeBody(){
  const {api,display,feed,reset,advance}=fixture();
  feed(0,1,{hang:true});await flush();
  reset(1);await flush();
  assert.equal(api.state().stats.busy,0);
  assert.deepEqual(display,[]);
  await advance(10);
  feed(2,3);await flush();
  assert.deepEqual(display,[3]);
  api.freeze(true);api.freeze(false);
}
async function deadline(){
  const {api,display,feed,advance}=fixture();
  feed(0,1,{hang:true});await flush();
  feed(1,2);await flush();
  assert.equal(api.state().stats.busy,2);
  await advance(218);
  assert.deepEqual(display,[]);
  assert.equal(api.transport.bodyTimeouts,1);
  assert.equal(api.state().stats.busy,0);
  feed(2,3);await flush();
  assert.deepEqual(display,[3]);
  api.freeze(true);api.freeze(false);
}
async function rejectShow(){
  const {api,display,feed,advance,requests}=fixture();
  for(let i=0;i<4;i++){
    feed(requests.length-1,998);
    await flush();
    assert.equal(api.state().stats.busy,0);
    assert.equal(api.state().verifyFailures,i+1);
    await advance(90);
  }
  feed(requests.length-1,1);await flush();
  assert.deepEqual(display,[1]);
  assert.equal(api.state().stats.full,0);
  api.freeze(true);api.freeze(false);
}
async function suspended(){
  const {api,display,feed,advance,requests,warp}=fixture();
  feed(0,1);await flush();
  feed(1,2);await flush();
  feed(2,3);await flush();
  assert.equal(api.state().stats.busy,3);
  const prior=api.raw;
  // Simulate the effect of delayed callbacks, not a claim that memory
  // pressure or a particular OS process caused the observed pause.
  warp(7630);
  await advance(15);
  assert.deepEqual(display,[1]);
  assert.equal(prior.byteLength,0);
  assert.equal(api.state().stats.busy,0);
  feed(requests.length-1,4);await flush();
  assert.deepEqual(display,[1,4]);
  api.freeze(true);api.freeze(false);
}
async function rejected(options){
  const {api,display,feed,advance,requests}=fixture();
  feed(0,1,options);await flush();
  assert.deepEqual(display,[]);
  assert.equal(api.state().stats.busy,0);
  assert.equal(api.state().verifyFailures,1);
  if(requests[1])assert(requests[1].signal.aborted);
  await advance(85);
  const i=requests.length-1;
  assert.match(requests[i].url,/&slab=1$/);
  feed(i,3);await flush();
  assert.deepEqual(display,[3]);
  api.freeze(true);api.freeze(false);
}
async function fallback(options,query){
  const {api,display,feed,requests}=fixture(query);
  feed(0,1,options);await flush();
  assert.deepEqual(display,[1]);
  assert(!requests[1].url.includes('slab='));
  assert.equal(api.state().verifyFailures,0);
  assert.equal(api.state().stats?.busy??0,0);
  api.freeze(true);api.freeze(false);
}
async function main(){
  const runs=[frozen,paint,resetBeforeBody,deadline,rejectShow,suspended,
    ()=>rejected({bad:true}),()=>rejected({short:true}),()=>rejected({version:'wrong'}),
    ()=>fallback({legacy:true}),()=>fallback({noBYOB:true}),
    ()=>fallback({legacy:true},'pipeline=1&lead=1'),()=>fallback({legacy:true},'pipeline=1')];
  for(const run of runs){await run();gc()}
  console.log('PASS',runs.length,'in-memory scheduler fixtures, simulated responses and repaint callbacks');
}
const timeout=setTimeout(()=>{console.error('synthetic scheduler timeout');process.exit(2)},12000);
main().then(()=>clearTimeout(timeout),error=>{clearTimeout(timeout);console.error(error);process.exitCode=1});
