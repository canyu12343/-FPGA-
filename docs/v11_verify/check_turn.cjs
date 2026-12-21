'use strict';
// No production endpoint. This request always targets the in-memory analytic fixture.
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
    await page.waitForFunction(()=>online&&document.body.dataset.test==='linked');
    await page.click('#turn summary');
    await page.click('#front');
    await page.waitForFunction(()=>!pending&&firstFace.length>0&&online&&shown?.m.frame.id===407);
    await page.waitForTimeout(1250);
    await page.click('#front');
    await page.waitForFunction(()=>!pending&&paused&&shown?.m?.shots?.rigid?.observations);
    const result=await page.evaluate(()=>({
      ids:shown.m.shots.rigid.observations.map(v=>v.frame.id),frame:shown.m.frame.id,
      dims:['len','wid','hei'].map(k=>Number($(k).textContent)),state:$('fitState').textContent,
      vol:$('vol').textContent,focus,viewMode,printed:$('modelId').textContent
    }));
    assert.deepEqual(result.ids,[107,407]);assert.equal(result.frame,407);
    assert.equal(result.state,'双面估计');assert.equal(result.viewMode,6);assert(result.focus);
    assert.deepEqual(result.dims,[146,72,88]);assert(Math.abs(Number(result.vol)-.925)<.002);
    assert(result.printed.includes('107')&&result.printed.includes('407'));
    await page.click('#freeze');
    await page.waitForFunction(()=>online&&!paused&&$('vol').textContent==='—');
    assert.deepEqual(errors,[]);
    console.log('PASS two-view UI and clear-on-resume',result);
  } finally {await browser.close();}
})().catch(err=>{console.error(err.stack);process.exitCode=1;});
