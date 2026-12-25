// Read the actual page state in two independent local Edge windows.
// No screenshots, network traces or scene content are recorded.
'use strict';
const {chromium}=require('playwright'), assert=require('node:assert/strict');
const origin='http://127.0.0.1:18613';
const duration=Number(process.argv[2]||60);
assert(Number.isInteger(duration)&&duration>=5&&duration<=900);
async function watch(page,view){
  await page.goto(origin+view);
  await page.waitForFunction(()=>online&&!document.body.dataset.test&&shown.m.source==='live');
  await page.waitForTimeout(900);
  assert.equal(await page.evaluate(()=>viewMode),view.includes('cloud')?6:4);
  return page.evaluate((ms)=>new Promise(resolve=>{
    let n=0,bound=0,accepted=0,frameFault=0,proposal=0,last='',first=0,id=0,samples=0;
    let complete=0,seen=0,missing=0,previous=0,gaps=[],dropped=0;
    let t0=performance.now(),at=t0,lat=[];
    function probe(){
      const now=performance.now();samples++;
      if(!online||!shown){missing++;}else{
        const m=shown.m;
        if(m.key!==last){
          const shot=m.shots.fast;
          if(n){
            gaps.push(now-at);
            const gap=(m.frame.id-id)>>>0;
            if(!gap||gap>0x7fffffff)frameFault++;
            else dropped+=gap-1;
          }else{first=m.frame.id;previous=now;seen=m.counts.complete;}
          complete=m.counts.complete;
          n++;last=m.key;id=m.frame.id;at=now;
          if(m.hw_visible)proposal++;
          if(shot?.key===m.key){
            bound++;lat.push(shot.host_ms);
          }
          const visible=surfaceNow(m);
          if(visible){
            accepted++;
            if(visible.key!==m.key||!visible.plane||visible.frame.id!==id||visible.frame.cal!==m.frame.cal)frameFault++;
          }
          if(m.exact_surface!==!!visible || Object.keys(m.errors).length)frameFault++;
        }
      }
      if(now-t0<ms){requestAnimationFrame(probe);return;}
      const report=z=>{
        z.sort((a,b)=>a-b);
        return z.length?[.5,.95,1].map(p=>Number(z[Math.floor((z.length-1)*p)].toFixed(2))):null;
      };
      resolve({viewMode,n,paintPollHz:+(1000*(n-1)/(at-previous)).toFixed(3),
          first,lastId:id,hardwareFrames:id-first+1,receiverFrames:complete-seen+1,
          framesNotSampled:dropped,bound,accepted,proposal,samples,missing,frameFault,
          gapMs:report(gaps),hostMs:report(lat)});
    }
    requestAnimationFrame(probe);
  }),duration*1000);
}

(async()=>{
  const browser=await chromium.launch({channel:'msedge',headless:true,
    args:['--disable-background-networking','--disable-extensions','--disable-sync']});
  try{
    const pages=await Promise.all([1540,1280].map(width=>browser.newPage({viewport:{width,height:900}})));
    const errors=[];pages.forEach(p=>p.on('pageerror',e=>errors.push(e.message)));
    const m=await Promise.all(pages.map((p,i)=>watch(p,i?'/?cloud':'/')));
    console.log(JSON.stringify(m));
    assert.deepEqual(errors,[]);
    for(const r of m)assert(!r.frameFault&&r.n>0);
  }finally{await browser.close();}
})().catch(e=>{console.error(e.stack);process.exitCode=1;});
