// Opt-in, one isolated headless Edge. Only an ephemeral IPv4 loopback server,
// generated E99 frames and the four production browser scripts are used.
// No station, board, camera, saved frames, screen or user browser session.
// node browser_fast_edge.cjs --run [pairs]       (24..240, multiple of four)
'use strict';
const assert=require('node:assert/strict');
const fs=require('node:fs'),path=require('node:path'),http=require('node:http');
const {crc32}=require('node:zlib');
const {createHash,randomUUID}=require('node:crypto');
const {channel}=require('node:diagnostics_channel');
const studio=path.resolve(__dirname,'../../software/host_pc/geometry_v11/studio');
const files=['location-proof.js','xyz.js','frame-packet.js','browser-fast.js'];
const warm=8;
const sha=bytes=>createHash('sha256').update(bytes).digest('hex');
const hex=i=>i.toString(16).padStart(8,'0');

function fixture(pairs){
  const {synthetic,frame}=require('./browser_fast_test.cjs');
  // Reuse the immutable dense/XYZ payloads. A fresh identity and JSON
  // header per pair catch stale replies without allocating a full raster
  // for each HTTP request. Neither arm receives an advantage from caching.
  const templates=[31,86,155,224].map((tone,i)=>{
    const src=synthetic(tone,i===1),f=frame(src,i+1,'fixed',1536+i);
    const raw=Buffer.from(src.raw.buffer,src.raw.byteOffset,src.raw.byteLength);
    const xyz=Buffer.from(src.xyz.buffer,src.xyz.byteOffset,src.xyz.byteLength);
    assert.equal(raw.length,640*480*7);
    assert.equal(xyz.length,1599*64);
    assert.equal(crc32(raw),f.meta.frame.crc);
    assert.equal(crc32(xyz),f.meta.xyz8.crc);
    assert.equal(f.data.length,8196+raw.length+xyz.length);
    assert.equal(Buffer.compare(raw,f.data.subarray(8196,8196+raw.length)),0);
    assert.equal(Buffer.compare(xyz,f.data.subarray(8196+raw.length)),0);
    return {meta:f.meta,raw,xyz};
  });
  const map=new Map(),trials=[],negative={};
  function add(id,kind='pair',size=8192){
    const source=templates[(id-1)%templates.length];
    const m=source.meta,key=hex(id)+'-00000000'+hex(20*id)+'-'+hex(m.frame.crc);
    const meta={...m,key,frame:{...m.frame,id},xyz8:{...m.xyz8,frame:id}};
    const data=Buffer.from(JSON.stringify(meta),'utf8');
    assert(data.length<=size);
    const head=Buffer.alloc(4+size,32);
    head.writeUInt32LE(size);
    data.copy(head,4);
    const expected={key,id,length:head.length+source.raw.length+source.xyz.length,
      header:crc32(head),raw:m.frame.crc,xyz:m.xyz8.crc,count:m.xyz8.valid};
    let {raw,xyz}=source;
    if(kind==='badRaw'){raw=Buffer.from(raw);raw[0]^=1}
    if(kind==='badXYZ'){xyz=Buffer.from(xyz);xyz[xyz.length-1]^=1}
    const wireKey=kind==='wrongKey'?hex(id+1000)+key.slice(8):key;
    map.set('sample/'+id,{expected,kind,head,raw,xyz,wireKey,count:0});
    return expected;
  }
  for(let i=1;i<=warm+pairs;i++)trials.push(add(i));
  for(const [i,kind] of ['badRaw','badXYZ','wrongKey','short','truncated','oldServer',
      'one','two','three','overflow','thaw','fresh','wide'].entries()){
    negative[kind]=add(1001+i,kind,kind==='wide'?128000:8192);
  }
  return {map,config:{trials,negative,warm}};
}

function host(rows){
  const base='/'+randomUUID()+'/';
  const assets=new Map(files.map(f=>[f,fs.readFileSync(path.join(studio,f))]));
  const hashes=Object.fromEntries(Array.from(assets,([name,data])=>[name,sha(data)]));
  const html=Buffer.from('<!doctype html><meta charset="utf-8"><title>Local synthetic E99</title>'+
    files.map(f=>'<script src="'+f+'" defer></script>').join(''));
  let address='',errors=0;
  const server=http.createServer((req,res)=>{
    const fail=code=>{res.writeHead(code,{'Content-Length':'0'});res.end()};
    if(req.socket.remoteAddress!=='127.0.0.1'||req.headers.host!==address||
       req.method!=='GET'||!req.url.startsWith(base))return fail(404);
    const route=req.url.slice(base.length);
    res.setHeader('Content-Security-Policy',"default-src 'none'; script-src 'self'; "+
      "connect-src 'self'; frame-ancestors 'none'; base-uri 'none'; form-action 'none'");
    res.setHeader('Cross-Origin-Resource-Policy','same-origin');
    res.setHeader('Cache-Control','no-store');
    res.setHeader('X-Content-Type-Options','nosniff');
    if(!route||assets.has(route)){
      const data=route?assets.get(route):html;
      res.writeHead(200,{'Content-Type':route?'text/javascript':'text/html',
                         'Content-Length':String(data.length)});
      return res.end(data);
    }
    if(!rows.has(route)||req.headers['x-omnistereo']!=='studio-v11'||
       req.headers['sec-fetch-site']!=='same-origin')return fail(403);
    const r=rows.get(route),cut=r.kind==='truncated'||r.kind==='short';
    r.count++;
    res.on('error',()=>{if(r.kind==='pair')errors++});
    res.setHeader('Content-Type','application/octet-stream');
    res.setHeader('Content-Length',String(r.expected.length-Number(r.kind==='short')));
    res.setHeader('X-OmniStereo-Frame',r.wireKey);
    if(r.kind!=='oldServer')res.setHeader('X-OmniStereo-Slab','fixed-v1');
    if(cut)res.setHeader('Connection','close');
    // Exactly the deployed split order. "short" declares the shortened
    // envelope correctly, "truncated" terminates a byte before its claim.
    res.write(r.head);
    res.write(r.raw);
    res.end(cut?r.xyz.subarray(0,-1):r.xyz);
  });
  return {
    hashes,
    async start(){
      await new Promise((ok,fail)=>{
        server.once('error',fail);
        server.listen({port:0,host:'127.0.0.1',exclusive:true},ok);
      });
      address='127.0.0.1:'+server.address().port;
      return 'http://'+address+base;
    },
    check(){
      assert.equal(errors,0,'loopback write error');
      for(const row of rows.values())if(row.kind==='pair')assert.equal(row.count,2,'unpaired HTTP traffic');
      for(const [name,hash] of Object.entries(hashes))
        assert.equal(sha(fs.readFileSync(path.join(studio,name))),hash,'browser validator changed');
    },
    close(){
      return new Promise(resolve=>{
        server.close(()=>resolve());
        server.closeAllConnections();
      });
    }
  };
}

// Runs in the new Playwright page. Only numbers, aggregate checks and timing
// statistics leave it. This is a serial Fetch experiment, not an FPS witness.
async function compare({trials,negative:q,warm}){
  const ensure=(condition,reason)=>{if(!condition)throw Error(reason)};
  const now=()=>performance.now();
  const make=()=>BrowserFastBody.live(FramePacket.decode);
  const gate=make();
  ensure(gate.enabled,'BYOB unavailable in this Edge');
  const crc=LocatorProof.checksum,rawSize=640*480*7,xyzSize=1599*64;
  function verify(result,w){
    // Additional CRC and byte equality checks run outside timed sections.
    const {raw,xyz,m}=result.packet,v=xyz.v;
    ensure(m.frame.id===w.id&&m.frame.crc===w.raw&&m.key===w.key&&m.frame.epoch===99&&
      xyz.count===w.count&&xyz.frame===w.id&&xyz.crc===w.xyz,'fixture identity');
    ensure(raw.buffer.byteLength===w.length&&raw.byteLength===rawSize&&v.byteLength===xyzSize&&
      raw.buffer===v.buffer&&raw.byteOffset+rawSize===v.byteOffset&&
      v.byteOffset+xyzSize===w.length,'fixture span');
    ensure(crc(new Uint8Array(raw.buffer,0,raw.byteOffset))===w.header&&crc(raw)===w.raw&&
      crc(new Uint8Array(v.buffer,v.byteOffset,v.byteLength))===w.xyz,'fixture CRC');
  }
  function equal(left,right){
    const a=new Uint32Array(left.packet.raw.buffer),b=new Uint32Array(right.packet.raw.buffer);
    ensure(a.length>0&&a.length===b.length,'paired lengths');
    for(let i=0;i<a.length;i++)if(a[i]!==b[i])throw Error('paired bytes differ');
  }
  function detached(result){
    const {raw,xyz}=result.packet;
    ensure(!raw.byteLength&&!raw.buffer.byteLength&&!xyz.v.buffer.byteLength,'old exposure retained');
    let revoked=false;
    try{xyz.v.getUint8(0)}catch(e){revoked=e instanceof TypeError}
    ensure(revoked,'old XYZ view still readable');
  }
  async function read(w,pool,{after='',park=false,legacy=false,trial=false}={}){
    const controller=new AbortController(),signal=controller.signal;
    const read={slab:!!pool,after};
    let phase='header',ready,pooled=false;
    let timer=setTimeout(()=>controller.abort(),trial?302:2000);
    const start=now();
    try{
      const r=await fetch('sample/'+w.id,{headers:{'X-OmniStereo':'studio-v11'},
        mode:'same-origin',redirect:'error',cache:'no-store',credentials:'omit',signal});
      const head=now();
      clearTimeout(timer);
      timer=setTimeout(()=>controller.abort(),trial?217:2000);
      ensure(r.ok&&r.status===200&&r.headers.get('Content-Type')==='application/octet-stream',
             'unexpected HTTP status or type');
      phase='negotiate';
      pooled=pool?pool.negotiate(r,read):false;
      ensure(pooled===(!!pool&&!legacy),'Fetch BYOB unavailable or unexpected downgrade');
      const hint=r.headers.get('X-OmniStereo-Frame');
      ensure(/^[0-9a-f]{8}-[0-9a-f]{16}-[0-9a-f]{8}$/.test(hint)&&hint!==after,'invalid hint');
      phase='body';
      function arrived(){ready=now();phase='verify'}
      let packet;
      if(pooled)packet=await pool.receive(r,read,signal,arrived);
      else{
        const buf=await r.arrayBuffer();
        arrived();
        packet=FramePacket.decode(buf);
      }
      ensure(packet.m.key===hint&&packet.m.frame.id===parseInt(hint.slice(0,8),16)&&
        packet.m.frame.crc===parseInt(hint.slice(-8),16),'hint mismatch');
      phase='ownership';
      if(pooled&&!park){pool.admit(read,packet);pool.keep(packet.raw)}
      const end=now();
      ensure(!signal.aborted&&Number.isFinite(ready),'expired response');
      return {read,packet,pooled,ms:[head-start,ready-head,end-ready,end-start]};
    }catch(e){
      pool?.drop(read);
      const stage=signal.aborted?'timeout':phase;
      throw Object.assign(Error(w.id+' '+stage+' '+e.name+' '+e.message),{stage,reason:e.name});
    }finally{clearTimeout(timer)}
  }
  const refusals=[];
  async function refuse(name,pool,allowed,why){
    let caught;
    try{await read(q[name],pool)}catch(e){caught=e}
    ensure(caught&&allowed.includes(caught.stage)&&(!why||caught.reason===why),
      name+' invalid refusal '+(caught?.message||'accepted'));
    refusals.push([name,pool?'byob':'array',caught.stage,caught.reason]);
  }
  const control=make();
  // Probe a real browser Fetch stream before interpreting negative results.
  const a=await read(q.one,control);verify(a,q.one);
  const b=await read(q.two,control,{park:true});
  const c=await read(q.three,control,{park:true});
  verify(b,q.two);verify(c,q.three);
  ensure(control.stats().busy===3&&control.stats().pending===2,'three slots were not occupied');
  await refuse('overflow',control,['body'],'Error');
  ensure(control.stats().full===1&&control.stats().allocations===3,'overflow stole a slot');
  verify(a,q.one);verify(b,q.two);verify(c,q.three);
  control.retire(); // generation change at freeze, keep the actual displayed frame
  verify(a,q.one);detached(b);detached(c);
  ensure(control.stats().visible===1&&control.stats().busy===1,'freeze ownership');
  control.keep(null);
  detached(a);
  const next=await read(q.thaw,control);
  verify(next,q.thaw);detached(a);detached(b);detached(c);
  ensure(control.stats().allocations===3,'failed to reuse a released bank');
  control.keep(null);detached(next);
  for(const p of [null,control]){
    for(const name of ['badRaw','badXYZ','wrongKey'])await refuse(name,p,['verify']);
    await refuse('short',p,p?['negotiate']:['verify']);
    await refuse('truncated',p,['body']);
  }
  ensure(control.stats().busy===0&&control.stats().pending===0&&control.enabled,
         'failed exposure retained or disabled validation');
  const recovered=await read(q.fresh,control);verify(recovered,q.fresh);
  const large=await read(q.wide,control);verify(large,q.wide);detached(recovered);
  control.keep(null);detached(large);
  const older=make(),oldHost=await read(q.oldServer,older,{legacy:true});
  verify(oldHost,q.oldServer);
  ensure(!older.enabled&&older.stats().allocations===0,'old host did not negotiate early');
  const latency=[[],[]],before=()=>gate.stats(),order=[0,1,1,0];
  let prev=null,lastKey='',initial,octets=0;
  for(let i=0;i<trials.length;i++){
    if(i===warm)initial=before();
    const w=trials[i],first=order[i%4],pair=[];
    for(const arm of [first,1-first]){
      pair[arm]=await read(w,arm?gate:null,{after:lastKey,trial:i>=warm});
      if(i>=warm)latency[arm].push(pair[arm].ms);
    }
    verify(pair[0],w);verify(pair[1],w);equal(pair[0],pair[1]);
    if(prev)detached(prev[1]);
    prev=pair;lastKey=w.key;
    if(i>=warm)octets+=w.length;
  }
  gate.keep(null);
  detached(prev[1]);
  const end=before(),n=trials.length-warm;
  ensure(end.reads===trials.length&&end.claims===trials.length&&end.busy===0&&
    end.high===2&&!end.pending&&!end.visible&&!end.failures&&!end.aborts&&!end.full&&
    end.receivedBytes-initial.receivedBytes===octets&&end.allocations===initial.allocations,
    'unbalanced pooled ownership or allocations');
  function quantiles(values){
    const a=values.slice().sort((l,r)=>l-r);
    return [.5,.95,1].map(q=>+a[Math.ceil(a.length*q)-1].toFixed(3));
  }
  const summarize=rows=>Object.fromEntries(['header','body','verifyAndSwap','total'].map(
    (name,k)=>[name,quantiles(rows.map(row=>row[k]))]));
  return {paired:n,warmup:warm,verifiedResponses:2*trials.length,measuredBytesPerArm:octets,
    pairOrder:'AB BA BA AB',units:'ms [p50,p95,max]',
    arrayBuffer:summarize(latency[0]),fetchBYOB:summarize(latency[1]),
    pairedSavingMs:quantiles(latency[0].map((row,i)=>row[3]-latency[1][i][3])),
    finalBufferAllocations:{arrayBuffer:n,fetchBYOB:end.allocations-initial.allocations},
    bodyReadCompletions:end.chunks-initial.chunks,pool:end,control:control.stats(),
    refusals,freezeOwnership:true,oldViewsDetached:true,recovered:true,legacyNegotiated:true};
}

async function run(pairs){
  const {chromium}=require('playwright');
  const {map,config}=fixture(pairs),server=host(map);
  const entry=await server.start();
  const launches=channel('child_process'),roots=[];
  const observe=({process:child})=>child.once('spawn',()=>{
    if(!/(?:^|[\\/])msedge\.exe$/i.test(child.spawnfile)||
       !child.spawnargs.includes('--remote-debugging-pipe'))return;
    roots.push(new Promise(resolve=>child.once('close',(code,sig)=>
      resolve(code===0&&sig===null&&!child.killed))));
  });
  let browser,page,report,version,taskTimer,scriptErrors=0,foreign=0;
  try{
    launches.subscribe(observe);
    try{
      browser=await chromium.launch({channel:'msedge',headless:true,
        args:['--disable-background-networking','--disable-component-update','--no-first-run',
              '--disable-background-mode','--no-default-browser-check']});
    }finally{launches.unsubscribe(observe)}
    assert.equal(roots.length,1,'unexpected headless process count');
    version=browser.version();
    page=await browser.newPage({viewport:{width:1536,height:900},deviceScaleFactor:1,
      locale:'zh-CN',acceptDownloads:false,serviceWorkers:'block',permissions:[]});
    page.on('pageerror',()=>scriptErrors++);
    page.on('request',r=>{if(new URL(r.url()).origin!==new URL(entry).origin)foreign++});
    const navigation=await page.goto(entry,{waitUntil:'load',timeout:15000});
    assert.equal(navigation?.status(),200);
    report=await Promise.race([page.evaluate(compare,config),
      new Promise((_,reject)=>{taskTimer=setTimeout(()=>reject(Error('isolated trial timeout')),90000)})]);
    server.check();
    assert.equal(scriptErrors,0);
    assert.equal(foreign,0);
  }finally{
    clearTimeout(taskTimer);
    try{await page?.close({runBeforeUnload:false})}
    finally{try{await browser?.close()}finally{await server.close()}}
  }
  let cleanup;
  try{
    assert(await Promise.race([roots[0],new Promise(resolve=>{
      cleanup=setTimeout(()=>resolve(false),8000);
    })]),'Edge process did not exit cleanly');
  }finally{clearTimeout(cleanup)}
  return {mode:'isolated-edge-synthetic-local-fetch',hardware:false,camera:false,displayFPS:null,
    scope:'serial Fetch + production validators + ownership, no paint or station throughput',
    node:process.version,edge:version,sources:server.hashes,scriptErrors,foreign,cleanExit:true,...report};
}

if(require.main===module){
  const pairs=Number(process.argv[3]??48);
  if(process.argv[2]!=='--run'||process.argv.length>4||!Number.isInteger(pairs)||
     pairs<24||pairs>240||pairs%4!==0){
    console.error('Usage: node browser_fast_edge.cjs --run [24..240 pairs, multiple of 4]');
    process.exitCode=2;
  }else run(pairs).then(report=>console.log(JSON.stringify(report,null,2)),error=>{
    console.error('REJECTED synthetic Fetch:',String(error.message).split('\n')[0].slice(0,260));
    process.exitCode=1;
  });
}
