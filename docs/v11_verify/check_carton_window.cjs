// An isolated synthetic station only. Do not operate a connected user's tab.
'use strict';
const {chromium}=require('playwright'),assert=require('node:assert/strict');
const origin=process.argv[2];
assert.match(origin,/^http:\/\/127\.0\.0\.1:\d{4,5}$/);
assert(new URL(origin).port!=='18613'&&process.argv[3]==='--synthetic');
(async()=>{
  const browser=await chromium.launch({channel:'msedge',headless:true,
   args:['--disable-background-networking','--disable-sync','--disable-extensions']});
  try{
    const p=await browser.newPage({viewport:{width:1366,height:860}});
    const errors=[];
    p.on('pageerror',err=>errors.push(err.message));
    await p.goto(origin);
    await p.waitForFunction(()=>document.body.dataset.test==='static'&&online&&
      shown.m.shots.carton?.box&&!$('field').hidden);
    await p.locator('#field summary').click();
    await p.waitForFunction(()=>!$('fieldStart').disabled);
    await p.locator('#fieldStart').click();
    await p.waitForFunction(()=>$('fieldResult').textContent.includes('纸盒同帧建模'));
    // A second reader sharing the same exposure cannot increment the meter.
    await p.evaluate(()=>{
      let end=performance.now()+1800;
      async function readAgain(){
        if(performance.now()>=end)return;
        await fetch('/live?carton=1',{headers:{'X-OmniStereo':'osc9-v11'}})
          .then(r=>r.arrayBuffer()).catch(()=>null);
        setTimeout(readAgain,17);
      }
      readAgain();
    });
    await p.waitForFunction(()=>$('fieldResult').textContent.includes('纸盒求解'),null,{timeout:24000});
    const content=await p.locator('#fieldResult').textContent();
    assert.match(content,/收到 450 帧.*未求解/);
    assert.deepEqual(errors,[]);
    console.log('PASS isolated UI',content);
  }finally{await browser.close();}
})().catch(err=>{console.error(err.stack);process.exitCode=1;});
