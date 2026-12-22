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
 try{
  const ctx=await b.newContext({viewport:{width:1440,height:900}});
  await ctx.route('**/*',r=>new URL(r.request().url()).origin===origin?r.continue():r.abort());
  const pg=await ctx.newPage();
  pg.setDefaultTimeout(16000);
  pg.on('pageerror',e=>errors.push(e.name));
  await pg.goto(origin+(process.argv[4]==="cloud"?"/?cloud=1":""),{waitUntil:'domcontentloaded'});
  await pg.waitForFunction(()=>window.studioStatus?.().source==='hardware');
  assert.equal((await pg.evaluate(()=>studioStatus().epoch)),99);
  await pg.click('[data-scene="xyz"]');
  await pg.waitForFunction(()=>studioStatus().mode==='xyz'&&studioStatus().points>0);
  const stats=await pg.evaluate(sec=>new Promise(resolve=>{
    const begin=performance.now(),a=studioStatus();
    let prev=null,t=begin,gap=0,missing=0,wrong=0,total=0,raw=0,seen=0,unique=0,stale=0;
    let maxDiff=0,oldCRC=null,same=0,min=1e9,max=0;
    function sample(){
      const now=performance.now(),p=studioStatus();
      if(!p.source)stale++;
      else if(p.id!==prev){
        if(p.source!=='hardware'||p.epoch!==99||p.mode!=='xyz'||p.chipFrame!==p.id||
            !Number.isInteger(p.chipCRC)||!Number.isFinite(p.chipMax)||p.chipMax>.14||
            !(p.points>=0&&p.chipCount>=p.points&&p.chipCount<=12792))wrong++;
        if(prev!==null){
          const dt=(p.id-prev)>>>0;
          if(dt>0x7fffffff)wrong++;else missing+=dt-1;
          if(oldCRC===p.chipCRC)same++;
        }
        gap=Math.max(gap,now-t);t=now;
        prev=p.id;oldCRC=p.chipCRC;
        maxDiff=Math.max(maxDiff,p.chipMax);
        raw+=p.chipCount;total+=p.points;seen++;unique+=+(p.points>0);
        min=Math.min(min,p.chipCount);max=Math.max(max,p.chipCount);
      }
      if(now-begin<1000*sec)return requestAnimationFrame(sample);
      const seconds=(now-begin)/1e3;
      resolve({seconds,distinct:seen,nonempty:unique,raw,rendered:total,perFrame:[min,raw/seen,max],
        refreshHz:seen/seconds,acceptedHz:(p.seen-a.seen)/seconds,
        missedBetween:missing,gap,stale,wrong,repeatedCRC:same,maxDiff});
    }
    requestAnimationFrame(sample);
  }),N);
  console.log("XYZ8",JSON.stringify(stats));
  assert(stats.wrong===0&&stats.distinct>=3&&stats.raw>0&&stats.rendered>0);
  assert.deepEqual(errors,[]);
  console.log('PASS visible hardware coordinates');
 }finally{await b.close()}
})().catch(e=>{console.error(e);process.exitCode=1});
