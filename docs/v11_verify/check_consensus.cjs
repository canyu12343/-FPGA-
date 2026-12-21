'use strict';
const {chromium}=require('playwright'),assert=require('node:assert/strict');
const origin=process.argv[2],bad=process.argv[3]==='changed';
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
    await page.waitForFunction(()=>online&&document.body.dataset.test==='static');
    const codes=await page.evaluate(async()=>{
      const send=opts=>fetch('/static8',{method:'POST',cache:'no-store',...opts}).then(r=>r.status);
      const headers={'X-OmniStereo':'osc9-v11'};
      return [await send({}),await send({headers,body:'abc'}),await send({headers:{...headers,'X-Observation':'wrong'}})];
    });
    assert.deepEqual(codes,[403,403,400]);
    const anchor=await page.evaluate(()=>shown.m.frame);
    await page.click('#static8');
    await page.waitForFunction(()=>!pending&&$('staticNote').textContent.length>0);
    const result=await page.evaluate(()=>({
      paused,id:shown.m.frame,mode:viewMode,key:shown.m.key,source:shown.m.shots.rigid?.key,
      disabled:$('static8').disabled,note:$('staticNote').textContent,header:$('modelId').textContent,
      state:$('fitState').textContent,table:$('vol').textContent,
      count:shown.m.shots.rigid?.consensus?.samples?.length,
      canRefit:!!shown.m.can_remeasure,proof:shown.m.shots.rigid?.depth_proof?.cells
    }));
    console.log(result);
    assert.deepEqual(anchor,result.id);
    assert.equal(result.paused,!bad);assert.equal(result.disabled,!bad);assert.equal(result.canRefit,false);
    if(bad){
      assert.match(result.note,/静|移动|移开/);assert.equal(result.table,'—');
      assert.equal(result.source,undefined);
    }else{
      assert.equal(result.mode,6);assert.equal(result.count,8);assert.ok(result.proof>=4);
      assert.equal(result.key,result.source);assert.match(result.state,/8 帧/);
      assert.match(result.header,/末帧点读/);assert.match(result.note,/一致点/);
      assert.ok(Number(result.table)>0);
      await page.click('#freeze');
      await page.waitForFunction(()=>!paused&&online&&!$('static8').disabled);
      assert.equal(await page.locator('#staticNote').textContent(),'');
    }
    assert.deepEqual(errors,[]);
    console.log('PASS static capture',bad?'change rejected':'exposure, provenance and release');
  }finally{await browser.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
