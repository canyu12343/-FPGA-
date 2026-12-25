'use strict';
// Local browser test. No screenshots, tracing, recorders or outbound requests.
const assert=require('node:assert/strict'),{chromium}=require('playwright');
const url='http://127.0.0.1:'+Number(process.argv[2]), errors=[];
const secs=Number(process.argv[3]||12);
assert(Number.isInteger(secs)&&secs>=2&&secs<=180);
async function rate(page,where){
 const out=await page.evaluate(ms=>new Promise(ok=>{
   let t0=performance.now(), t=t0, first=studioStatus(), n=0, markers=0, wrong=0,
       lost=0, painted=0, gap=0, prev=null, clip=0, points=0, boxes=0, planes=0, rims=0;
   const count=()=>{
     const d=studioStatus(), when=performance.now(), ink=document.getElementById('space').dataset.mark;
     if(!d.source)lost++;
     if(d.source&&prev!==d.id){
       n++;
       if(d.source!=='hardware'||d.epoch!==99||d.chipFrame!==d.id||d.chipMax>.14)wrong++;
       if(d.metricRim){
         rims++;
         if(!['top','bottom'].includes(d.metricRim)||d.metricSource!=='patch'||
             !d.hasMetric||d.cube||d.plane)wrong++;
       }
       if(d.hasMetric){
         markers++;
         if(d.metricFrame!==d.id||!(d.metricOrdinal>=0&&d.metricOrdinal<12792))wrong++;
       }
       if(ink){
         if(d.mode!=='xyz'||!d.hasMetric||Number(ink)!==d.id)wrong++;
         painted++;
       }
       if(d.cube)boxes++;
       if(d.plane)planes++;
       clip+=+d.metricClip;points+=d.points;
       gap=Math.max(gap,when-t);prev=d.id;t=when;
     }
     if(when-t0<ms)return requestAnimationFrame(count);
     ok({n,markers,rims,painted,clip,wrong,boxes,planes,lost,points:Math.round(points/(n||1)),
       gap_ms:+gap.toFixed(2),seconds:+((when-t0)/1000).toFixed(3),
       hz:+(1000*n/(when-t0)).toFixed(3),checks:d.verifyFailures-first.verifyFailures});
   };requestAnimationFrame(count);
  }),secs*1000);
 console.log(where,JSON.stringify(out));
 assert(out.n>1&&out.wrong===0&&out.checks===0);
 return out;
}
async function check(page,decoder){
 await page.goto(url+'/?verify='+decoder);
 await page.waitForFunction(()=>window.studioStatus&&studioStatus().chipCount>0,null,{timeout:35000});
 const a=await rate(page,decoder+'_direct');
 if(!a.markers){
   console.log('NO_MARK: no eligible live target');
   return false;
 }
 await page.click('[data-scene="xyz"]');
 // Read, open and verify one exposure in the same JS task even if the next
 // exposure has no eligible point.
 const ticket=await page.waitForFunction(()=>{
   if(document.getElementById('chipFocus').disabled)return false;
   const click=s=>document.getElementById(s).click();
   const a=studioStatus();
   if(!a.hasMetric)return null;
   click('chipFocus');
   const t=studioStatus(),canvas=document.getElementById('space');
   click('chipCompare');
   const p=document.querySelector('.locationProof');
   const result={mode:t.mode,epoch:t.epoch,id:a.id,same:+p?.dataset.exposure===t.id,
     anchor:t.metricClip,visible:+canvas.dataset.mark===t.id,ordinal:+p?.dataset.ordinal===t.metricOrdinal,
     row:!!p?.querySelector('.proofRow.metric'),source:t.metricSource,
     images:p?.querySelectorAll('canvas').length,threaded:a.threaded,
     takes:p?.textContent.includes('原始 Q6')};
   click('dismiss');return result;
 },null,{timeout:30000});
 const check=await ticket.jsonValue();
 await ticket.dispose();
 console.log('PROOF',JSON.stringify(check));
 assert(check&&check.mode==='xyz'&&check.epoch===99&&check.same&&check.anchor&&check.visible&&
        check.ordinal&&check.row&&check.images===2&&check.takes&&check.threaded===(decoder==='worker'));
 const b=await rate(page,decoder+'_near');
 assert(b.clip>0&&b.painted>0&&b.points>0);
 const c=await page.evaluate(()=>{
    const button=id=>document.getElementById(id);
    const start=studioStatus();
    if(start.metricClip)button('chipFocus').click();
    const ok=!studioStatus().metricClip;
    button('chipAxes').click();
    const open=!studioStatus().chipFilter;
    button('chipAxes').click();
    if(studioStatus().hasMetric)button('chipFocus').click();
    button('reset').click();
    return ok&&open&&studioStatus().chipFilter&&!studioStatus().metricClip;
 });
 assert(c);
 const d=await rate(page,decoder+'_xyz');
 assert(d.clip===0);
 return true;
}
(async()=>{
 const browser=await chromium.launch({channel:'msedge',headless:true,args:['--disable-background-networking']});
 try{
   const ctx=await browser.newContext({viewport:{width:1440,height:900},serviceWorkers:'block'});
   await ctx.route('**/*',r=>new URL(r.request().url()).origin===url?r.continue():r.abort());
   if(process.argv[4]==='--preflight'){
     const warm=await ctx.newPage();
     await warm.evaluate(()=>document.createElement('canvas').getContext('2d').clearRect(0,0,1,1));
     await warm.close();
     const cue=new Promise((resolve,reject)=>{
       process.stdin.once('data',x=>resolve(x.toString().trim()));
       process.stdin.once('end',()=>reject(new Error('No station')));
       process.stdin.once('error',reject);
     });
     console.log('LOCAL_CHECK_READY');
     assert.equal(await cue,'start');
     process.stdin.destroy();
   }
   const operator=process.argv.includes('--operator');
   const routine=operator?((p,d)=>require('./test_ruler_live.cjs')(p,url,d,rate)):check;
   let verified=0;
   for(const decoder of ['main','worker']){
     const page=await ctx.newPage();
     page.on('pageerror',e=>errors.push(String(e).slice(0,80)));
     try{verified+=Number(await routine(page,decoder))}finally{await page.close()}
   }
   assert.deepEqual(errors,[]);
   console.log('LIVE_CHECK',verified,verified===2?'PASS':'INCOMPLETE');
   if(verified!==2)process.exitCode=2;
 }finally{await browser.close()}
})().catch(e=>{console.error(e);process.exitCode=1});
