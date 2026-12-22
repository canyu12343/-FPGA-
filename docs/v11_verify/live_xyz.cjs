// Read the application's own counters and text in a separate, headless context.
// Never take screenshots, record traffic payloads, save images or open the desktop.
'use strict';
const assert=require('node:assert/strict');
const {chromium}=require('playwright');
const port=Number(process.argv[2]||18615);
const N=Number(process.argv[3]||20);
assert(Number.isInteger(port)&&port>1023&&port<65536&&N>0&&N<=300);
const origin='http://127.0.0.1:'+port;
(async()=>{
 const b=await chromium.launch({channel:'msedge',headless:true});
 const errors=[];
 let disconnected=false;
 try{
  const ctx=await b.newContext({viewport:{width:1440,height:900}});
  await ctx.route('**/*',r=>{
    const url=new URL(r.request().url());
    if(url.origin!==origin)return r.abort();
    if(disconnected&&url.pathname==='/live')return r.fulfill({status:204});
    return r.continue();
  });
  const pg=await ctx.newPage();
  pg.setDefaultTimeout(16000);
  pg.on('pageerror',e=>errors.push(e.name));
  const worker=process.argv.includes('--worker');
  await pg.goto(origin+'/?'+(process.argv[4]==="cloud"?'cloud=1&':'')+
    'verify='+(worker?'worker':'main'),{waitUntil:'domcontentloaded'});
  await pg.waitForFunction(()=>window.studioStatus?.().source==='hardware');
  assert.equal((await pg.evaluate(()=>studioStatus().epoch)),99);
  assert.equal(await pg.evaluate(()=>studioStatus().threaded),worker);
  await pg.click('[data-scene="xyz"]');
  await pg.waitForFunction(()=>studioStatus().mode==='xyz'&&studioStatus().points>0);
  const stats=await pg.evaluate(sec=>new Promise(resolve=>{
    const begin=performance.now(),a=studioStatus();
    let prev=null,t=begin,gap=0,missing=0,wrong=0,total=0,raw=0,seen=0,unique=0,stale=0;
    let maxDiff=0,oldCRC=null,same=0,min=1e9,max=0,supported=0;
    const modes={}, faults={frame:0,selection:0,pointCount:0,sequence:0};
    const samples=[];
    function sample(){
      const now=performance.now(),p=studioStatus();
      if(!p.source)stale++;
      else if(p.id!==prev){
        modes[p.mode]=(modes[p.mode]||0)+1;
        const bad=p.source!=='hardware'||p.epoch!==99||p.chipFrame!==p.id||
           !Number.isInteger(p.chipCRC)||!Number.isFinite(p.chipMax)||p.chipMax>.14;
        const selection=p.mode!=='xyz'||!p.chipFilter;
        const count=!(p.points>=0&&p.chipSupport>=p.points&&p.chipCount>=p.chipSupport&&p.chipCount<=12792);
        if(bad||selection||count){
          wrong++;
          faults.frame+=+bad;faults.selection+=+selection;faults.pointCount+=+count;
          if(samples.length<3)samples.push([p.id,p.mode,p.points,p.chipCount,p.chipSupport,p.chipFrame]);
        }
        if(prev!==null){
          const dt=(p.id-prev)>>>0;
          if(dt>0x7fffffff){wrong++;faults.sequence++;}else missing+=dt-1;
          if(oldCRC===p.chipCRC)same++;
        }
        gap=Math.max(gap,now-t);t=now;
        prev=p.id;oldCRC=p.chipCRC;
        maxDiff=Math.max(maxDiff,p.chipMax);
        raw+=p.chipCount;supported+=p.chipSupport;total+=p.points;seen++;unique+=+(p.points>0);
        min=Math.min(min,p.chipCount);max=Math.max(max,p.chipCount);
      }
      if(now-begin<1000*sec)return requestAnimationFrame(sample);
      const seconds=(now-begin)/1e3;
      resolve({seconds,distinct:seen,nonempty:unique,raw,supported,rendered:total,perFrame:[min,raw/seen,max],
        refreshHz:seen/seconds,acceptedHz:(p.seen-a.seen)/seconds,
        missedBetween:missing,gap,stale,wrong,repeatedCRC:same,maxDiff,modes,faults,samples});
    }
    requestAnimationFrame(sample);
  }),N);
  console.log("XYZ8",JSON.stringify(stats));
  assert(stats.wrong===0&&stats.distinct>=3&&stats.raw>0&&stats.rendered>0);
  if(process.argv.includes('--gap')){
    // Withhold this browser's /live response only. No changes to the
    // cable, hardware, Windows adapters, other viewers or source data.
    const before=await pg.evaluate(()=>studioStatus().id);
    disconnected=true;
    await pg.waitForFunction(()=>!studioStatus().source);
    const gone=await pg.evaluate(()=>studioStatus());
    assert(!gone.id&&!gone.chipCount&&!gone.chipFrame&&gone.points===0);
    disconnected=false;
    await pg.waitForFunction(id=>studioStatus().id>id,before);
    const back=await pg.evaluate(()=>studioStatus());
    console.log('RESUME',before,back.id,back.mode,back.points,back.chipSupport);
    assert.equal(back.mode,'xyz');
    assert(back.chipFilter&&back.chipFrame===back.id&&back.chipSupport>=back.points&&back.points>0);
  }
  if(process.argv[4]!=='cloud'){
    await pg.click('#hold');
    await pg.waitForFunction(()=>studioStatus().frozen);
    const a=await pg.evaluate(()=>studioStatus());
    assert(a.chipFilter&&a.chipSupport>=a.points);
    await pg.uncheck('#chipAxes');
    const z=await pg.evaluate(()=>studioStatus());
    assert(!z.chipFilter&&z.points>=a.points&&z.points<=a.chipCount&&z.chipCount===a.chipCount);
    await pg.check('#chipAxes');
    const d=await pg.evaluate(()=>studioStatus());
    assert(d.points===a.points&&d.chipFilter);
    for(const key of ['id','crc','chipCRC','chipCount','chipSupport','chipFrame','chipMax']){
      assert(a[key]===z[key]&&a[key]===d[key],key);
    }
    console.log('SAME',JSON.stringify({frame:a.id,native:a.chipCount,supported:a.chipSupport,
      projectedAll:z.points,projectedSupported:a.points}));
    await pg.click('[data-scene="full"]');
    assert(!await pg.isVisible('#chipFilter'));
    await pg.click('#hold');
    await pg.waitForFunction(id=>studioStatus().id>id,a.id);
  }
  assert.deepEqual(errors,[]);
  assert.equal(await pg.evaluate(()=>studioStatus().verifyFailures),0);
  console.log('PASS visible hardware coordinates');
 }finally{await b.close()}
})().catch(e=>{console.error(e);process.exitCode=1});
