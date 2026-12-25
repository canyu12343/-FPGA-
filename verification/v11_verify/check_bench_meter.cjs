'use strict';
// No camera. TTL and renderer checks on an ephemeral test server only.
const {chromium}=require('playwright'),assert=require('node:assert/strict');
const origin=process.argv[2];
assert.match(origin,/^http:\/\/127\.0\.0\.1:\d{4,5}$/);
assert.notEqual(new URL(origin).port,'18613');
(async()=>{
  const browser=await chromium.launch({channel:'msedge',headless:true,
    args:['--disable-background-networking','--disable-sync','--disable-extensions']});
  try {
    const page=await browser.newPage({viewport:{width:1440,height:900}});
    const errors=[];
    page.on('pageerror',e=>errors.push(e.message));
    await page.goto(origin);
    await page.waitForFunction(()=>online&&document.body.dataset.test==='tracker');
    assert.equal(await page.evaluate(()=>$('tracker').hidden),true);
    const invalid=await page.evaluate(async()=>{
      const a=await fetch('/follow',{method:'POST',headers:{'X-Observation':'no'}});
      const b=await fetch('/follow',{method:'POST',headers:{'X-OmniStereo':'osc9-v11','X-Observation':'no'}});
      const c=await fetch('/follow',{method:'POST',headers:{'X-OmniStereo':'osc9-v11'},body:'{"dimensions":[]}'});
      return [a.status,(await b.json()).ok,c.status];
    });
    assert.deepEqual(invalid,[403,false,403]);
    await page.click('#bench summary');
    await page.click('#empty');
    await page.waitForFunction(()=>!pending&&benchKey.length>0);
    await page.waitForTimeout(410);
    await page.click('#parcel');
    await page.waitForFunction(()=>!pending);
    const initial=await page.evaluate(()=>({offer:!!shown?.m.track_offer,id:shown?.m.frame.id,
        reason:shown?.m.cannot_follow,paused,bench:$('benchNote').textContent,
        dims:['len','wid','hei'].map(k=>$(k).textContent)}));
    console.log('initial',initial);
    assert(initial.offer&&initial.paused);
    assert(await page.locator('#remeasure').isVisible());
    assert(await page.evaluate(()=>shown.m.can_remeasure));
    await page.click('#remeasure');
    await page.waitForFunction(()=>!paused&&!!shown?.m.shots.track,{},{timeout:4000});
    await page.click('#field summary');
    await page.click('#fieldStart');
    await page.waitForFunction(()=>$('fieldResult').textContent.includes('剩余'),undefined,{timeout:5000});
    await page.waitForFunction(()=>$('fieldResult').textContent.includes('收到'),undefined,{timeout:28000});
    console.log(await page.textContent('#fieldResult'));
    assert((await page.textContent('#fieldResult')).includes('逐帧重测'));
    assert.deepEqual(errors,[]);
  }finally{await browser.close()}
})().catch(e=>{console.error(e.stack);process.exitCode=1});
