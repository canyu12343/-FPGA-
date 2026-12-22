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
    const answer=page.waitForResponse(r=>r.request().method()==='POST'&&r.url()===origin+'/front');
    await page.click('#front');
    const one=await (await answer).json();
    assert(one.ok&&one.frame>=107&&one.n===8);
    await page.waitForFunction(id=>!pending&&firstFace.length>0&&online&&shown?.m.frame.id>=Math.max(407,id+8),one.frame);
    const liveId=await page.evaluate(()=>shown.m.frame.id);
    await page.waitForTimeout(1250);
    await page.waitForFunction(id=>online&&!paused&&shown.m.frame.id>id,liveId);
    const next=page.waitForResponse(r=>r.request().method()==='POST'&&r.url()===origin+'/adjacent');
    await page.click('#front');
    const payload=await (await next).body();
    const n=payload.readUInt32LE();
    assert.equal(payload.length,4+n+7*640*480);
    const two=JSON.parse(payload.toString('utf8',4,4+n));
    assert(two.ok&&two.frame.id>liveId&&two.shots.rigid.frame.id===two.frame.id);
    await page.waitForFunction(()=>!pending&&paused&&shown?.m?.shots?.rigid?.observations);
    const result=await page.evaluate(()=>({
      ids:shown.m.shots.rigid.observations.map(v=>v.frame.id),frame:shown.m.frame.id,
      dims:['len','wid','hei'].map(k=>Number($(k).textContent)),state:$('fitState').textContent,
      vol:$('vol').textContent,focus,viewMode,printed:$('modelId').textContent
    }));
    assert.deepEqual(result.ids,[one.frame,two.frame.id]);assert.equal(result.frame,two.frame.id);
    assert.equal(result.state,'双面估计');assert.equal(result.viewMode,6);assert(result.focus);
    assert.deepEqual(result.dims,[146,72,88]);assert(Math.abs(Number(result.vol)-.925)<.002);
    assert(result.printed.includes(String(one.frame))&&result.printed.includes(String(two.frame.id)));
    await page.click('#freeze');
    await page.waitForFunction(()=>online&&!paused&&$('vol').textContent==='—');
    assert.deepEqual(errors,[]);
    console.log('PASS two-view UI and clear-on-resume',result);
  } finally {await browser.close();}
})().catch(err=>{console.error(err.stack);process.exitCode=1;});
