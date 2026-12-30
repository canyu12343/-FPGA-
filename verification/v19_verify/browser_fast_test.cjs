// Node 24 synthetic BYOB A/B. No sockets, display, archive or sensor inputs.
// node --expose-gc browser_fast_test.cjs [--bench]
'use strict';
const fs=require('node:fs'),path=require('node:path'),assert=require('node:assert/strict');
const {crc32}=require('node:zlib');
const {performance,PerformanceObserver}=require('node:perf_hooks');
const app=path.resolve(__dirname,'../../software/host_pc/geometry_v11/studio');
// Export private helpers in this isolated harness only. The browser's public
// API remains a single factory. Every response is checked by production code.
const library=fs.readFileSync(path.join(app,'browser-fast.js'),'utf8');
const marker='return Object.freeze({live});';
assert.equal(library.split(marker).length,2);
const {create,RAW,XYZ,PREFIX,LIMIT,TIERS}=new Function(
  library.replace(marker,'return {live,create,RAW,XYZ,PREFIX,LIMIT,TIERS};')+
  '\nreturn BrowserFastBody;')();
function decoder(){
  const w={},js=f=>fs.readFileSync(path.join(app,f),'utf8');
  new Function('window',js('location-proof.js'))(w);
  new Function('window','LocatorProof',js('xyz.js'))(w,w.LocatorProof);
  new Function('window','XYZSlots',js('frame-packet.js'))(w,w.XYZSlots);
  return w.FramePacket.decode;
}
const decode=decoder();
const hex=i=>i.toString(16).padStart(8,'0');

// Build consistent E99 wire records from scratch. Never emit or send them.
function synthetic(tone,empty=false){
  const raw=new Uint8Array(RAW),xyz=new Uint8Array(XYZ),d=new DataView(xyz.buffer);
  const cam={fx:600,fy:600,cx:320,cy:240,d_cx:0,baseline_mm:30};
  for(let k=0;k<RAW;k+=7){
    raw[k]=tone;raw[k+1]=k&255;raw[k+2]=tone;raw[k+3]=(k+1)&255;
  }
  for(let j=0;j<XYZ/8;j++){
    const t=8*j;
    if(empty){xyz[t]=255;continue}
    const i=j*24+9,x=i%640,y=Math.floor(i/640);
    raw[i*7+5]=4;raw[i*7+6]=195;
    xyz[t]=i%192;xyz[t+1]=195;
    d.setInt16(t+2,Math.round((x-cam.cx)*7.5));
    d.setInt16(t+4,Math.round((y-cam.cy)*7.5));
    d.setUint16(t+6,cam.fx*7.5);
  }
  return {cam,raw,xyz,count:empty?0:XYZ/8,crc:crc32(raw),side:crc32(xyz)};
}
function frame(src,id=1,layout='fixed',size=1536+id%3072){
  const key=hex(id)+'-00000000'+hex(20*id)+'-'+hex(src.crc);
  const meta={live:true,origin:'hardware',age_ms:4,held_ms:0,key,accuracy_verified:false,
    tracking:{stable:false},
    cam:src.cam,frame:{epoch:99,id,crc:src.crc},surface:{available:false,elapsed_ms:1},
    xyz8:{frame:id,version:1,slots:XYZ/8,valid:src.count,raw_crc:src.crc,crc:src.side}};
  const json=Buffer.from(JSON.stringify(meta),'utf8');
  assert(size>=json.length&&size<=LIMIT);
  const n=layout==='fixed'?TIERS.find(v=>v>=size):size;
  const data=new Uint8Array(PREFIX+n);
  new DataView(data.buffer).setUint32(0,n,true);
  data.fill(32,4,n+4);data.set(json,4);
  data.set(src.raw,n+4);data.set(src.xyz,n+4+RAW);
  return {data,key,meta};
}
function response(f,{chunk=65536,queued=false,headers={},body=f.data}={}){
  let i=0;
  const stream=new ReadableStream({type:'bytes',pull(controller){
    const target=queued?null:controller.byobRequest;
    const n=Math.min(body.length-i,chunk,target?.view.byteLength??Infinity);
    if(!n){controller.close();target?.respond(0);return}
    const bytes=body.subarray(i,i+n);
    i+=n;
    if(target){target.view.set(bytes);target.respond(n)}
    else controller.enqueue(bytes.slice());
    if(i===body.length){
      controller.close();
      // Close an incomplete outstanding minimum read explicitly. The live
      // owner still aborts unresponsive peers on its existing transport timer.
      controller.byobRequest?.respond(0);
    }
  }});
  return new Response(stream,{headers:{'Content-Type':'application/octet-stream',
    'X-OmniStereo-Frame':f.key,'Content-Length':String(f.data.length),...headers}});
}
const read=(pool,f,opts={},signal=new AbortController().signal)=>
  pool.read(response(f,opts),{signal});
const gc=()=>global.gc?.();
const turn=()=>new Promise(resolve=>setImmediate(resolve));
function same(packet,f){
  assert.deepEqual(packet.m,f.meta);
  const bytes=new Uint8Array(packet.raw.buffer);
  assert.equal(packet.xyz.v.buffer,bytes.buffer);
  assert.equal(bytes.byteLength,f.data.length);
  assert.equal(Buffer.compare(bytes,f.data),0);
}

async function envelope(a,b,layout){
  const pool=create(decode);
  for(const [size,chunk,queued,src] of [[950,65536,false,a],[7864,49051,true,b],
                                      [8193,65501,false,a],[LIMIT,131071,false,b]]){
    const f=frame(src,size,layout,size);
    const ticket=await read(pool,f,{chunk,queued});
    same(ticket.packet,f);
    const l=ticket.claim();
    same(l.packet,f);
    const raw=l.packet.raw,v=l.packet.xyz.v;
    assert(l.release());
    assert.equal(raw.byteLength,0);
    assert.throws(()=>v.getUint8(0),TypeError);
    assert.throws(()=>l.packet,/released/);
    assert.throws(()=>ticket.claim(),/withdrawn/);
  }
  assert.equal(pool.stats().busy,0);
  assert.equal(pool.stats().offers,4);
}
async function fencing(a,b){
  const pool=create(decode),f=frame(a),g=frame(b,2),h=frame(a,3);
  const c1=new AbortController(),c2=new AbortController(),c3=new AbortController();
  const open=await read(pool,f,{},c1.signal);
  const screen=open.claim(),probe=screen.retain(),old=probe.packet.raw;
  c1.abort(); // A released request does not own the displayed exposure.
  assert.equal(screen.packet.raw[0],a.raw[0]);
  const future=await read(pool,g,{},c2.signal),late=await read(pool,h,{},c3.signal);
  const newBody=future.packet.raw,dead=late.packet.raw;
  assert.equal(pool.stats().busy,3);
  await assert.rejects(read(pool,f),/free slot/);
  assert.equal(pool.stats().allocations,3);
  same(screen.packet,f);
  const newer=future.claim();
  // Simulate a successful swap. The held point reader keeps its own lease.
  assert(screen.release());
  assert(!screen.release());
  same(probe.packet,f);same(newer.packet,g);
  assert.equal(old.byteLength,RAW);
  assert.equal(newBody[0],b.raw[0]);
  c3.abort();
  assert.equal(dead.byteLength,0);
  assert.throws(()=>late.packet,/withdrawn/);
  assert.throws(()=>late.claim(),/withdrawn/);
  assert(!late.discard());
  const reused=await read(pool,g);
  same(probe.packet,f);
  assert.equal(dead.byteLength,0);
  assert(probe.release());
  assert.equal(old.byteLength,0);
  assert(reused.discard());
  assert(newer.release());
  assert.equal(pool.stats().busy,0);
  assert.equal(pool.stats().high,3);
  assert.equal(pool.stats().allocations,3);
  assert.equal(pool.stats().full,1);
}
async function reject(a){
  const pool=create(decode),f=frame(a);
  for(const n of ['0','2147483648','9999999','12345','1e6','2,3',String(PREFIX+1),
                  String(PREFIX+LIMIT+1),String(PREFIX+444)]){
    await assert.rejects(read(pool,f,{headers:{'Content-Length':n}}));
  }
  await assert.rejects(read(pool,f,{headers:{'Content-Encoding':'gzip'}}));
  await assert.rejects(read(pool,f,{headers:{'X-OmniStereo-Frame':'not-a-key'}}));
  await assert.rejects(pool.read(response(f),{signal:new AbortController().signal,after:f.key}));
  assert.equal(pool.stats().allocations,0);
  const short=f.data.subarray(0,f.data.length-1);
  await assert.rejects(read(pool,f,{body:short}));
  const more=new Uint8Array(f.data.length+1);more.set(f.data);
  await assert.rejects(read(pool,f,{body:more}),/trailing/);
  for(const offset of [0,f.data.length-XYZ-1,f.data.length-1]){
    const bad=f.data.slice();bad[offset]^=1;
    await assert.rejects(read(pool,f,{body:bad}));
  }
  await assert.rejects(read(pool,f,{headers:{'X-OmniStereo-Frame':frame(a,7).key}}),
                       /binding/);
  assert.equal(pool.stats().busy,0);
  assert.equal(pool.stats().offers,0);
  const c=new AbortController(),r=response(f);
  let called=false;
  const pending=pool.read({status:r.status,headers:r.headers,
    body:new ReadableStream({type:'bytes',pull(){called=true}})},{signal:c.signal});
  await turn();assert(called);
  c.abort();
  await assert.rejects(pending,{name:'AbortError'});
  assert.equal(pool.stats().busy,0);
  const live=await read(pool,f);
  same(live.packet,f);live.discard();
}
const pct=(values,q)=>+values.slice().sort((a,b)=>a-b)[Math.ceil(values.length*q)-1].toFixed(3);

async function bench(a,layout,queued,n){
  // Local allocation and CPU probes only. Fixed mode uses the same wire
  // size classes as a proposed padded-JSON sender. Never infer browser FPS.
  const frames=[1,2,3,4].map(i=>frame(a,i,layout));
  const pool=layout==='legacy'?null:create(decode);
  let screen=null,buffer=null;
  const body=[],verify=[],all=[],events=[];
  const observer=new PerformanceObserver(list=>events.push(...list.getEntries()));
  observer.observe({entryTypes:['gc']});
  const step=async (j,record)=>{
    const f=frames[j&3];
    const r=response(f,{queued}),a0=performance.now();
    let b0=0;
    if(pool){
      const token=await pool.read(r,{signal:new AbortController().signal,
        bodyReady:()=>{b0=performance.now()}});
      const lease=token.claim();
      assert.equal(lease.packet.m.frame.id,f.meta.frame.id);
      screen?.release();screen=lease;
    }else{
      buffer=await r.arrayBuffer();
      b0=performance.now();
      const pkt=decode(buffer);
      assert.equal(pkt.m.frame.id,f.meta.frame.id);
    }
    const t=performance.now();
    if(record){body.push(b0-a0);verify.push(t-b0);all.push(t-a0)}
  };
  for(let i=0;i<4;i++)await step(i,false);
  gc();await turn();
  const before=pool?.stats(),start=performance.now();
  for(let i=0;i<n;i++){
    await step(i,true);
    if(i%4===3)await turn();
  }
  const finish=performance.now(),stats=pool?.stats();
  await turn();await turn();
  const pauses=events.filter(x=>x.startTime>=start&&x.startTime<finish);
  observer.disconnect();screen?.release();buffer=null;
  const pair=xs=>[pct(xs,.5),pct(xs,.95)];
  console.log(JSON.stringify({node:process.version,layout,
    input:!pool?'Response.arrayBuffer':queued?'BYOB+enqueue':'BYOB+direct',
    frames:n,ms_p50_p95:{read:pair(body),check:pair(verify),total:pair(all)},
    trackedFinalBufferAllocations:pool?stats.allocations-before.allocations:n,
    nodeGcCount:pauses.length,nodeGcMs:+pauses.reduce((s,e)=>s+e.duration,0).toFixed(3)}));
}
async function paired(a,b){
  // Same complete response bytes every round, independent decoders, all six
  // scheduling orders, and the same single outstanding old frame in each arm.
  const n=48,orders=[[0,1,2],[1,2,0],[2,0,1],[2,1,0],[1,0,2],[0,2,1]];
  const inputs=[1,2,3,4].map(i=>frame(i%3?a:b,i));
  const names=['legacy','fixed+direct','fixed+enqueue'];
  const checks=names.map(()=>decoder());
  const pools=[null,create(checks[1]),create(checks[2])];
  const times=names.map(()=>[[],[],[]]),screens=[null,null,null];
  let before;
  for(let cycle=0;cycle<n+12;cycle++){
    if(cycle%12===0){await turn();gc()}
    if(cycle===12)before=pools.map(p=>p?.stats().allocations);
    const f=inputs[cycle%inputs.length];
    for(const i of orders[cycle%orders.length]){
      const r=response(f,{queued:i!==1}),start=performance.now();
      let body,next;
      if(i===0){
        const bytes=await r.arrayBuffer();
        body=performance.now();
        next={packet:checks[i](bytes)};
      }else{
        const offer=await pools[i].read(r,{after:screens[i]?.packet.m.key??'',
          signal:new AbortController().signal,bodyReady:()=>{body=performance.now()}});
        next=offer.claim();
      }
      assert.equal(next.packet.m.frame.id,f.meta.frame.id);
      screens[i]?.release?.();
      screens[i]=next;
      const end=performance.now();
      if(cycle>=12){
        times[i][0].push(body-start);
        times[i][1].push(end-body);
        times[i][2].push(end-start);
      }
    }
    for(const screen of screens)same(screen.packet,f);
  }
  for(const screen of screens)screen?.release?.();
  for(const [i,name] of names.entries()){
    const allocated=i?pools[i].stats().allocations-before[i]:n;
    assert.equal(allocated,i?0:n);
    console.log(JSON.stringify({paired:name,rounds:n,bytes:inputs[0].data.length,
      ms_p50_p95_read_check_total:times[i].map(xs=>[pct(xs,.5),pct(xs,.95)]),
      trackedFinalBufferAllocations:allocated}));
  }
}
async function main(){
  const a=synthetic(43),b=synthetic(99,true);
  await envelope(a,b,'fixed');gc();
  await fencing(a,b);gc();
  await reject(a);gc();
  console.log('PASS E99 synthetic body, fixed, CRC, slots, stale pins, boundary lengths, abort');
  if(process.argv.includes('--paired'))await paired(a,b);
  if(process.argv.includes('--bench')){
    for(const [layout,queued] of [['legacy',true],['fixed',false],['fixed',true]]){
      gc();await bench(a,layout,queued,24);gc();
    }
  }
}
if(require.main===module){
  const timeout=setTimeout(()=>{console.error('synthetic bench timeout');process.exit(2)},12000);
  main().then(()=>clearTimeout(timeout),error=>{clearTimeout(timeout);console.error(error);process.exitCode=1});
}
module.exports={RAW,synthetic,frame,response,decoder,turn,gc};
