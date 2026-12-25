'use strict';
// No production endpoint. This request always targets the in-memory analytic fixture.
const {chromium}=require('playwright'),assert=require('node:assert/strict');
const origin=process.argv[2],weak=process.argv[3]==='pending';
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
    await page.waitForFunction(()=>online&&document.body.dataset.test==='tripod');
    await page.click('#bench summary');
    await page.click('#empty');
    await page.waitForFunction(()=>!pending&&benchKey.length>0&&online&&shown?.m.frame.id===208);
    for(const [key,id,expected] of [['parcel',208,1],['recheck',308,2]]){
      await page.click('#'+key);
      await page.waitForFunction(()=>!pending);
      const text=await page.locator('#benchNote').textContent();
      console.log(key,text);
      const result=await page.evaluate(()=>({
        ids:shown.m.shots?.rigid?.views?.map(v=>v.id),frame:shown.m.frame.id,
        dims:['len','wid','hei'].map(k=>Number($(k).textContent)),state:$('fitState').textContent,
        vol:$('vol').textContent,focus,viewMode,paused,printed:$('modelId').textContent
      }));
      if(weak&&key==='parcel'){
        assert(!result.paused&&!result.ids&&result.vol==='—');
        assert(text.includes('未收敛')&&text.includes('未报尺寸'));
        assert(await page.evaluate(()=>canRotate));
        await page.waitForFunction(()=>online&&shown?.m.frame.id===308);
        console.log('PASS tentative pose hidden');
        continue;
      }
      assert(result.paused&&result.focus&&result.viewMode===6&&result.frame===id);
      assert.equal(result.ids.length,expected);
      const target=weak?[170,83,92]:[154,88,91];
      assert(result.dims.every((v,i)=>Math.abs(v/target[i]-1)<(weak ? .02 : .01)));
      assert(result.printed.includes('108')&&result.printed.includes(String(id)));
      console.log('PASS registered reference',result);
      await page.click('#freeze');
      await page.waitForFunction(()=>online&&!paused&&$('vol').textContent==='—');
    }
    assert.deepEqual(errors,[]);
    console.log('PASS reference removal, original frame checks, two independent angles');
  } finally {await browser.close();}
})().catch(err=>{console.error(err.stack);process.exitCode=1;});
