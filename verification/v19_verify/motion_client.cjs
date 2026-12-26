// Strictly isolated analytic motion. Does not accept a hardware station or capturable browser.
'use strict';
const assert=require('node:assert/strict');
const {chromium}=require('playwright');
const fs=require('node:fs');
const input=JSON.parse(fs.readFileSync(0,'utf8'));
assert(Number.isInteger(input.port)&&input.port>1024&&input.port<=65535);
const origin='http://127.0.0.1:'+input.port;
(async()=>{
  const browser=await chromium.launch({channel:'msedge',headless:true,
    args:['--disable-background-networking','--disable-component-update','--no-first-run']});
  try{
    const page=await browser.newPage({viewport:{width:1536,height:900},locale:'zh-CN',
      extraHTTPHeaders:{'X-Generated-Only':input.nonce}});
    let errors=0;
    page.on('pageerror',()=>errors++);
    const meta=await page.request.get(origin+'/about',{headers:{'X-OmniStereo':'studio-v11',
       'X-Generated-Only':input.nonce}});
    const m=await meta.json();
    assert(m.name==='Synthetic-Motion-Test'&&m.simulated&&!m.physical&&!m.catalog);
    await page.goto(origin+'/?pipeline=1',{waitUntil:'load'});
    await page.waitForFunction(()=>window.studioStatus?.().prefetch);
    await page.evaluate(async()=>{
      window.syncQPC=async()=>{
        const samples=[];
        for(let j=0;j<6;j++){
          const t=performance.now();
          const a=await fetch('/bench-clock',{cache:'no-store',headers:{'X-OmniStereo':'studio-v11'}});
          if(!a.ok)throw Error('not a test receiver');
          const {qpc}=await a.json();
          samples.push([t,performance.now(),qpc]);
        }
        return samples;
      };
      window.q0=await window.syncQPC();
      const records=window.seenFrames=[];
      let last,hasShape=false,hasPose=false;
      const faults=window.faults={};
      function fail(name){faults[name]=(faults[name]||0)+1}
      window.startSamples=performance.now();
      function watch(){
        const s=window.studioStatus(),t=performance.now();
        if(s.archive||s.snapshot||s.frozen||s.hidden)fail('not_live');
        if(s.verifyFailures)fail('verify');
        if(s.source==='generated'){
          if(s.epoch!==99||s.chipFrame!==s.id)fail('identity');
          if(s.age>=250)fail(s.cube?'late_box':'late_scene');
          const pose=s.pose!==undefined;
          if(pose&&(s.pose!==s.id||s.poseCRC!==s.crc||s.cube||s.plane||
              ['va','vb','vc','vd','range','position'].some(k=>document.getElementById(k).textContent!=='—')))
            fail('pose_identity_or_dimensions');
          if(s.id!==last||s.cube!==hasShape||pose!==hasPose){
            records.push([t,s.id,s.keys,s.cube,pose]);
            last=s.id;hasShape=s.cube;hasPose=pose;
          }
        }else if(s.cube||s.pose!==undefined||s.source==='hardware')fail('source');
        else if(hasShape||hasPose){
          records.push([t,null,null,false,false]);hasShape=hasPose=false;
        }
        requestAnimationFrame(watch);
      }
      requestAnimationFrame(watch);
    });
    console.log('READY');
    const report=await page.evaluate(async(duration)=>{
      const next=()=>new Promise(done=>requestAnimationFrame(()=>done(performance.now())));
      while(!window.seenFrames.length&&performance.now()-window.startSamples<6000)await next();
      if(!window.seenFrames.length)throw Error('no generated input');
      // The source can overrun on a loaded PC. Observe the *actual* last
      // input, then give the expiry path another 500 ms to withdraw it.
      while(performance.now()-window.startSamples<duration-400)await next();
      for(;;){
        const res=await fetch('/source-done',{cache:'no-store',headers:{'X-OmniStereo':'studio-v11'}});
        if(!res.ok)throw Error('test fixture stopped');
        if((await res.json()).done)break;
        if(performance.now()-window.startSamples>duration+30000)throw Error('generator overrun');
        await new Promise(done=>setTimeout(done,100));
      }
      const end=performance.now();
      while(performance.now()-end<500)await next();
      const after=await window.syncQPC(), s=window.studioStatus();
      return {frames:window.seenFrames,before:window.q0,after,faults:window.faults,errors:s.verifyFailures,
              retained:s.cube||s.pose!==undefined,decoded:s.seen,draws:s.rendered};
    },input.duration);
    assert.equal(errors,0);
    console.log(JSON.stringify(report));
  }finally{await browser.close()}
})().catch(e=>{console.error(e.stack.slice(0,560));process.exitCode=1});
