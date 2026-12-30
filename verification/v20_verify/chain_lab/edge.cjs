// Isolated, generated-only page. No CDP attachment, screenshots, video or tracing.
'use strict';
const assert=require('node:assert/strict');
const readline=require('node:readline');
const lines=readline.createInterface({input:process.stdin,crlfDelay:Infinity});
const receive=()=>new Promise(resolve=>lines.once('line',resolve));

function instrument(probes){
  const chain=window.__chain={decode:[],paint:[],error:null,blit(m,raw,pixels,lut){
    // Called just after putImageData. Recheck actual inputs to the depth
    // canvas and their LUT output, without any canvas readback or pixel log.
    const words=[0,0];
    if(m.origin!=='generated'||m.confidence_layout!=='axes_r4_q6_v11')chain.error='source';
    for(let j=0;j<probes.length;j++){
      const [i,base]=probes[j], k=i*7, q=raw[k+4]+raw[k+5]*256;
      if(q!==base&&q!==base+4||(raw[k+6]&0x53)!==0x43||pixels[i]!==lut[q])
        chain.error='depth';
      if(q!==base)words[j>>>5]|=1<<(j&31);
    }
    chain.depth=[m.frame.id,m.frame.crc,words[0]>>>0,words[1]>>>0];
  }};
}

async function observe({relay,slab}){
  const lab=window.__chain;
  const ensure=(ok,code)=>{if(!ok)throw Error(code)};
  const clock=async()=>{
    const samples=[];
    for(let i=0;i<8;i++){
      const a=performance.now();
      const r=await fetch('/bench-clock',{cache:'no-store',signal:AbortSignal.timeout(2000),
        headers:{'X-OmniStereo':'studio-v11'}});
      ensure(r.ok,'clock');
      const {qpc,session}=await r.json();
      samples.push([a,performance.now(),qpc,session]);
    }
    return samples;
  };
  const out={before:await clock(),raf:[],frames:[],missing:[],relaySamples:[],sizes:[]};
  let last=0,ticket,prior;
  function sample(){
    const t=performance.now(),s=window.studioStatus();
    out.raf.push(t);
    ensure(!lab.error&&s.prefetch&&s.lead&&!s.threaded&&!s.verifyFailures&&
      !s.archive&&!s.hidden&&!s.frozen&&!s.snapshot&&!s.cloudOnly,'pipeline');
    ensure((s.drawRelay?.mode??'0')===relay&&!!s.slab===slab&&(!slab||s.slab.enabled),'mode');
    if(s.id===undefined){
      ensure(s.source===undefined&&!s.cube&&s.pose===undefined&&s.renderID===undefined,'residue');
      out.missing.push([t,'empty']);return;
    }
    ensure(s.source==='generated'&&s.epoch===99&&s.id===s.chipFrame&&s.view==='depth'&&
      s.mode==='xyz'&&s.chipFilter&&s.renderID===s.id&&s.renderCRC===s.crc&&
      s.id===lab.depth?.[0]&&s.crc===lab.depth[1]&&s.chipMax<=.14&&
      Number.isInteger(s.chipCRC)&&Number.isInteger(s.points)&&s.points>0&&s.points<=s.chipSupport&&
      s.chipSupport<=s.chipCount&&s.chipCount>0,'observation');
    const ink=s.spatialInk;
    if(ink)ensure(ink.id===s.id&&ink.key===s.keys&&ink.crc===s.crc&&ink.xyzCRC===s.chipCRC&&
      ink.epoch===99&&ink.cal===s.cal&&ink.generation===s.generation&&
      ink.rxGeneration===s.rxGeneration&&ink.points===s.points,'spatial');
    if(s.pose!==undefined)ensure(s.pose===s.id&&s.poseCRC===s.crc&&!s.cube,'pose');
    if(s.facetsFrame!==null)ensure(s.facetsFrame===s.id&&!s.cube,'facets');
    if(!(s.age>=0&&s.age<250)){out.missing.push([t,'stale']);return}
    if(s.id===last){
      ensure(s.keys===prior.keys&&s.chipCRC===prior.chipCRC&&s.crc===prior.crc&&
        s.cal===prior.cal&&s.generation===prior.generation&&s.rxGeneration===prior.rxGeneration,
        'changed identity');
      return;
    }
    ensure(Number.isInteger(s.id)&&s.id>last,'reversed');
    last=s.id;prior=s;
    const xyz=document.getElementById('space'),image=document.getElementById('sensorImage');
    ensure(image.width===640&&image.height===480&&xyz.width>1&&xyz.height>1,'canvas');
    const prev=out.sizes.at(-1);
    if(!prev||prev[1]!==xyz.width||prev[2]!==xyz.height)out.sizes.push([t,xyz.width,xyz.height]);
    out.frames.push([t,s.id,s.crc,s.keys,s.chipCRC,s.cal,s.generation,s.rxGeneration,
      s.chipCount,lab.depth[2],lab.depth[3],s.points,s.age]);
    if(s.drawRelay?.sample){
      ensure(s.drawRelay.sample[0]===s.id,'relay');
      out.relaySamples.push(s.drawRelay.sample);
    }
  }
  function next(){
    try{sample();ticket=requestAnimationFrame(next)}
    catch(e){lab.error=String(e.message)}
  }
  ticket=requestAnimationFrame(next);
  window.finishLab=async()=>{
    // A gap after the final generated exposure must really withdraw it.
    await new Promise(resolve=>setTimeout(resolve,550));
    cancelAnimationFrame(ticket);
    const s=window.studioStatus();
    ensure(!lab.error,lab.error);
    ensure(s.id===undefined&&!s.cube&&s.renderID===undefined&&!s.verifyFailures,'withdrawal');
    ensure(s.headerReads>0&&out.frames.length&&s.seen===lab.paint.length,'no live lead paints');
    if(slab)ensure(s.slab?.enabled&&s.slab.claims>0&&!s.slab.failures,'slab');
    return {...out,after:await clock(),paint:lab.paint,decode:lab.decode,
      transport:s.transport,headerReads:s.headerReads,relay:s.drawRelay,slab:s.slab};
  };
}

async function run(){
  const cfg=JSON.parse(await receive());
  assert(Number.isInteger(cfg.port)&&cfg.port>1024&&cfg.port<=65535);
  assert(/^[0-9a-f]{48}$/.test(cfg.nonce)&&cfg.probes.length===64);
  assert(['0','watch','1'].includes(cfg.relay)&&typeof cfg.slab==='boolean');
  const origin='http://127.0.0.1:'+cfg.port;
  const {chromium}=require('playwright');
  const browser=await chromium.launch({channel:'msedge',headless:true,timeout:25000,
    args:['--disable-background-networking','--disable-component-update','--no-first-run',
          '--disable-background-mode','--no-default-browser-check',
          '--host-resolver-rules=MAP * ~NOTFOUND, EXCLUDE 127.0.0.1']});
  try{
    const headers={'X-Generated-Only':cfg.nonce};
    const page=await browser.newPage({viewport:{width:1536,height:900},deviceScaleFactor:1,
      locale:'zh-CN',serviceWorkers:'block',extraHTTPHeaders:headers});
    let errors=0;
    page.on('pageerror',()=>{errors++});
    const r=await page.request.get(origin+'/about',{headers:{...headers,'X-OmniStereo':'studio-v11'},
      timeout:3000,maxRedirects:0});
    const about=await r.json();
    assert(r.ok()&&about.name==='Synthetic-Motion-Test'&&about.simulated===true&&
      about.physical===false&&about.catalog===false&&about.draw_relay===cfg.relay);
    await page.addInitScript(instrument,cfg.probes);
    const url=origin+'/?pipeline=1&lead=1&view=depth-xyz'+(cfg.slab?'&slab=1':'');
    await page.goto(url,{waitUntil:'load',timeout:15000});
    assert.equal(page.url(),url);
    await page.waitForFunction(mode=>{
      const s=window.studioStatus?.();
      return s?.prefetch&&s.lead&&s.transport.requests>0&&(s.drawRelay?.mode??'0')===mode;
    },cfg.relay,{timeout:5000});
    await page.evaluate(observe,{relay:cfg.relay,slab:cfg.slab});
    const done=receive();
    process.stdout.write('READY\n');
    assert.equal(await done,'DONE');
    const data=await page.evaluate(()=>window.finishLab());
    assert.equal(errors,0);
    await page.close();
    return data;
  }finally{await browser.close()}
}
run().then(data=>process.stdout.write(JSON.stringify(data)+'\n')).catch(error=>{
  console.error('isolated Edge failed:',String(error.message).split('\n')[0].slice(0,160));
  process.exitCode=1;
}).finally(()=>lines.close());
