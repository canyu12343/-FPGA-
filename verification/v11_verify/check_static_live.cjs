// Physical operator path only. Emits numerical checks, no images or recordings.
'use strict';
const {chromium}=require('playwright'),assert=require('node:assert/strict');
const origin='http://127.0.0.1:18613';
assert(process.argv.length===3&&process.argv[2]==='--physical');
(async()=>{
  const browser=await chromium.launch({channel:'msedge',headless:true,
    args:['--disable-background-networking','--disable-extensions','--disable-sync']});
  try{
    const page=await browser.newPage({viewport:{width:1512,height:912}});
    const errors=[];
    page.on('pageerror',e=>errors.push(e.message));
    await page.goto(origin);
    const wait=()=>page.waitForFunction(()=>online&&!pending&&!paused&&!document.body.dataset.test&&
           $('live').textContent==='硬件在线'&&shown.m.source==='live'&&!$('static8').disabled,
           undefined,{timeout:12000});
    await wait();
    const source=await page.evaluate(()=>shown.m.frame);
    let previous=-1,published=0;
    for(let i=0;i<6;i++){
      await wait();
      await page.waitForTimeout(470);
      const done=page.waitForResponse(r=>r.url()===origin+'/static8'&&r.request().method()==='POST',{timeout:16000});
      const start=performance.now();
      await page.click('#static8');
      const response=await done;
      assert.equal(response.status(),200);
      const ms=Math.round(performance.now()-start);
      await page.waitForFunction(()=>!pending);
      const summary=await page.evaluate(()=>({
          paused,frame:shown.m.frame,ui:$('staticNote').textContent,
          q6:shown.m.shots.rigid?.consensus?.retained,
          binding:shown.m.shots.rigid?.key===shown.m.key,
          proof:shown.m.shots.rigid?.depth_proof?.cells,
          checked:shown.m.shots.rigid?.accuracy_verified===false,
          shots:shown.m.shots.rigid?.consensus?.samples.length
      }));
      const f=summary.frame;
      assert.equal(f.epoch,source.epoch);assert.equal(f.cal,source.cal);
      assert.notEqual(f.id,previous);previous=f.id;
      if(!summary.paused){
        assert(response.headers()['content-type'].startsWith('application/json'));
        const reason=await response.json();
        assert.equal(reason.ok,false);assert(reason.why&&summary.ui.length);
        console.log(JSON.stringify({attempt:i+1,ms,epoch:f.epoch,live:f.id,reason:reason.why}));
      }else{
        assert.equal(summary.shots,8);assert(summary.binding&&summary.checked&&summary.proof>=4);
        console.log(JSON.stringify({attempt:i+1,ms,epoch:f.epoch,capture:f.id,q6:summary.q6,proof:summary.proof}));
        published++;
        await page.click('#freeze');
      }
    }
    assert.deepEqual(errors,[]);
    console.log('PASS static operation, models',published,'of 6, unscored');
  }finally{await browser.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
