'use strict';
// Restricted to the synthetic, ephemeral test server.
const {chromium}=require('playwright'),assert=require('node:assert/strict');
const origin=process.argv[2];
assert.match(origin,/^http:\/\/127\.0\.0\.1:\d{4,5}$/);
assert.notEqual(new URL(origin).port,'18613');
(async()=>{
  const browser=await chromium.launch({channel:'msedge',headless:true,
    args:['--disable-background-networking','--disable-sync','--disable-extensions']});
  try{
    const page=await browser.newPage({viewport:{width:1440,height:900}});
    const errors=[];
    page.on('pageerror',e=>errors.push(e.message));
    await page.goto(origin,{waitUntil:'domcontentloaded'});
    await page.waitForFunction(()=>document.body.dataset.test==='bench-loop'&&online);
    await page.click('#bench summary');
    await page.click('#deskAuto');
    await page.waitForFunction(()=>!pending);
    await page.waitForTimeout(500);
    const why=await page.locator('#deskNote').textContent();
    console.log('mode',why);
    await page.waitForFunction(()=>shown?.m.desk?.phase==='on'&&shown?.m.shots.rigid?.box);
    assert(await page.isDisabled('#empty'));
    assert(await page.isDisabled('#static8'));
    assert.equal(await page.locator('#fitState').textContent(),'工位自动');
    const denied=await page.evaluate(async()=>{
      const res=await fetch('/static8',{method:'POST',headers:{'X-OmniStereo':'osc9-v11'}});
      return (await res.json()).why;
    });
    assert.equal(denied,'desk_active');
    await page.click('#inspect');
    await page.waitForFunction(()=>paused&&shown?.m.source==='rigid');
    const a=await page.evaluate(()=>({
       fit:shown.m.shots.rigid,frame:shown.m.frame,anchor:shown.m.desk.empty,
       offer:shown.m.track_offer,mode:viewMode,
       label:$('modelId').textContent,vol:$('vol').textContent,
       dims:['len','wid','hei'].map(k=>Number($(k).textContent))
    }));
    assert(a.mode===6&&a.fit.depth_proof.cells>=4);
    if(await page.evaluate(()=>document.body.dataset.confirmed==='1')){
      assert(['outline','rich'].includes(a.fit.fit)&&a.fit.associated);
      assert.equal(a.fit.desk_engine,'desk_verified_v2');
      assert.notEqual(a.fit.frame.id,a.fit.associated_frame.id);
      assert.match(a.label,/原生 Q6|有纹理的 Q6|分区比较/);
    }else assert.equal(a.fit.fit,'outline');
    assert(!a.offer&&!a.fit.inherited_dimensions&&!a.fit.accuracy_verified&&a.vol!=='—');
    assert.deepEqual(a.fit.frame,a.frame);
    assert.deepEqual(a.fit.empty,a.anchor);
    assert(a.dims.every((v,i)=>Math.abs(v-a.fit.box.dims[i])<1.));
    console.log('PASS locked identity and geometry',a.label);
    await page.keyboard.press('Space');
    await page.waitForFunction(()=>!paused&&online);
    await page.click('#field summary');
    await page.click('#fieldStart');
    await page.waitForFunction(()=>$('fieldResult').textContent.includes('空桌自动测量'));
    await page.waitForFunction(()=>!shown.m.shots?.rigid?.box&&$('vol').textContent==='—');
    console.log('PASS withdrawal');
    await page.waitForFunction(()=>$('fieldResult').textContent.includes('记录 trial_'));
    console.log('trial',await page.locator('#fieldResult').textContent());
    await page.click('#deskAuto');
    await page.waitForFunction(()=>shown?.m.desk?.phase==='off'&&!pending);
    assert(!(await page.isDisabled('#empty')));
    assert(!await page.evaluate(()=>shown?.m.shots?.rigid?.desk_revision));
    assert.deepEqual(errors,[]);
    console.log('PASS automatic workbench');
  }finally{await browser.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
