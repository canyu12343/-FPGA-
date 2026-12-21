// Local ephemeral test server only. Production sessions use no synthetic loader.
'use strict';
const {chromium}=require('playwright'), assert=require('node:assert/strict');
const url=process.argv[2], synthetic=process.argv[3]==='--synthetic';
assert.match(url,/^http:\/\/127\.0\.0\.1:\d{4,5}$/);
assert(synthetic?new URL(url).port!=='18613':url==='http://127.0.0.1:18613');
(async()=>{
  const browser=await chromium.launch({channel:'msedge',headless:true,
    args:['--disable-background-networking','--disable-sync','--disable-extensions']});
  try{
    const page=await browser.newPage({viewport:{width:1540,height:900}});
    const problems=[];
    page.on('pageerror',e=>problems.push(e.message));
    await page.goto(url,{waitUntil:'domcontentloaded'});
    await page.waitForFunction(w=>document.querySelector('#live').textContent===w,synthetic?'合成测试':'硬件在线',{timeout:18000});
    if(synthetic){
      await page.waitForFunction(()=>document.querySelector('#len').textContent!=='—');
      assert.equal(await page.locator('#len').textContent(),'168.0');
      if(process.env.CHECK_TEST_LAYOUT==='1'){
        const a=await page.evaluate(()=>[shown.m.frame.cal,shown.m.frame.crc,shown.m.frame.tick]);
        assert.deepEqual(a,[2669364899,727374064,'4321']);
        await page.screenshot({path:'.sim_out/v11/synthetic_test.png',fullPage:true});
      }
    }else{
      // Numeric DOM assertions only. Never screenshot, trace, record, or export the camera feed.
      await page.waitForTimeout(3100);
    }
    const fields=await page.evaluate(()=>['seq','fps','hz','skew','invalid','trust','alertTime','locTime'].map(k=>document.getElementById(k).textContent));
    assert(fields[0].startsWith('#'));
    console.log('dashboard fields',JSON.stringify(fields));
    const rect=await page.locator('#main').boundingBox();
    const x=rect.x+rect.width*.501,y=rect.y+rect.height*.501;
    await page.mouse.click(x,y);
    assert.equal(await page.locator('#live').textContent(),'已定格');
    const q=await page.evaluate(()=>{
      const s=selected,k=7*(s.y*640+s.x);
      return s.q===(shown.p[k+4]|shown.p[k+5]<<8)&&document.querySelector('#pixel').textContent.includes('#'+shown.m.frame.id)
        && (!s.xyz || Math.abs(s.xyz[2]-shown.m.cam.fx*shown.m.cam.baseline_mm/(s.q/64-shown.m.cam.d_cx))<1.e-8);
    });
    assert(q);
    await page.locator('#palette').click();
    await page.locator('nav [data-view="6"]').click();
    await page.mouse.move(x,y);await page.mouse.down();await page.mouse.move(x-34,y-56);await page.mouse.up();
    await page.mouse.wheel(0,-120);
    await page.waitForFunction(()=>spinY!==.18&&zoom>1);
    await page.click('#reset');
    if(synthetic){
      await page.click('#freeze');
      await page.waitForFunction(()=>!document.querySelector('#inspect').disabled);
      await page.click('#inspect');
      await page.waitForFunction(()=>paused&&shown.m.source==='rigid'&&shown.m.shots.rigid.key===shown.m.key);
      await page.locator('nav [data-view="6"]').click();
      await page.click('#isolate');
      assert(await page.evaluate(()=>focus===true));
      await page.click('#freeze');
    }else{
      await page.click('#freeze');
      await page.waitForFunction(()=>!paused&&online);
      const side=await browser.newPage({viewport:{width:1280,height:900}});
      side.on('pageerror',e=>problems.push(e.message));
      await side.goto(url+'/?cloud',{waitUntil:'domcontentloaded'});
      await side.waitForFunction(()=>online&&viewMode===6);
      await page.waitForTimeout(4000);
      console.log('two window updates',await page.textContent('#hz'),await side.textContent('#hz'));
      await side.close();
    }
    await page.setViewportSize({width:1280,height:768});
    assert(await page.evaluate(()=>document.documentElement.scrollWidth<=innerWidth+1));
    assert.deepEqual(problems,[]);
    console.log('PASS same-frame click / palette / cloud rotation, zoom, reset / snapshot / layout');
  }finally{await browser.close();}
})().catch(e=>{console.error(e.stack);process.exitCode=1;});
