// Validate only the generated local HTML in a disposable headless profile.
'use strict';
const fs=require('node:fs');
const path=require('node:path');
const {pathToFileURL}=require('node:url');
const assert=require('node:assert/strict');
const {chromium}=require('playwright');
const mode=process.argv[2]||'direct';
assert(['direct','routed'].includes(mode));
const base=path.resolve(__dirname,'../../.sim_out/v11/display_ui');
const file=path.join(base,'PG200_20261223_'+mode+'.html');
const target=pathToFileURL(file).href;
assert.equal(fs.realpathSync(file).toLowerCase(),file.toLowerCase());
(async()=>{
  const browser=await chromium.launch({channel:'msedge',headless:true,args:[
    '--disable-background-networking','--disable-extensions','--disable-sync','--no-first-run',
    '--disable-component-update','--disable-default-apps'
  ]});
  try{
    const page=await browser.newPage({offline:true,viewport:{width:1440,height:950}});
    const errors=[];
    await page.route('**/*',request=>{
      if(request.request().url()===target)return request.continue();
      errors.push(request.request().url().slice(0,50));
      return request.abort();
    });
    page.on('pageerror',e=>errors.push(e.message));
    page.on('console',m=>{if(m.type()==='error')errors.push(m.text().slice(0,100))});
    await page.goto(target,{waitUntil:'load'});
    async function ready(){
      const shape=await page.locator('#preview').evaluate(async e=>{
        await e.decode();
        return [e.naturalWidth,e.naturalHeight,e.src.startsWith('data:image/png;base64,')];
      });
      assert.deepEqual(shape,[1280,720,true]);
    }
    await ready();
    assert.equal(await page.locator('#fps').textContent(),'42.03');
    assert.equal(await page.locator('#scan').textContent(),'60 Hz');
    assert.equal(await page.locator('#ok').textContent(),'481 / 481');
    assert.equal(await page.locator('#plot rect').count(),240);
    assert.equal(await page.locator('#case option').count(),8);
    if(mode==='routed')assert.equal(await page.locator('#routeMark').textContent(),'内部时序通过');
    for(const w of [1440,1100,901,860,635,390,320]){
      await page.setViewportSize({width:w,height:w>900?960:840});
      const shape=await page.evaluate(()=>({
        width:document.documentElement.scrollWidth,
        bad:[...document.querySelectorAll('.card,.row,.hero,.switch,.metrics,.plot,.path,.controls,.ctr,.source,.brand')].
          filter(e=>e.clientWidth && e.scrollWidth-e.clientWidth>2).map(e=>e.className)
      }));
      const rect=await page.locator('#preview').boundingBox();
      assert(Math.abs(rect.height-rect.width*9/16)<1,'distorted raster at '+w);
      assert(shape.width<=w+1,JSON.stringify({w,shape}));
      assert.deepEqual(shape.bad,[],'overflow '+w+' '+shape.bad);
      if(process.argv[3]==='--sample' && (w===1440||w===390))
        await page.screenshot({path:path.join(base,'report_'+mode+'_'+w+'.png'),fullPage:true});
    }
    await page.setViewportSize({width:1280,height:820});
    for(let index=0;index<34;index++){
      assert.equal(await page.locator('#count').textContent(),String(index+1).padStart(2,'0')+' / 34');
      await ready();
      if(index!==33)await page.click('#next');
    }
    assert(await page.locator('#next').isDisabled());
    await page.click('#prev');
    assert.equal(await page.locator('#count').textContent(),'33 / 34');
    await page.selectOption('#case','4');
    assert.match(await page.locator('#desc').textContent(),/帧号 9/);
    await page.click('#duo');
    await ready();
    assert(await page.locator('#ctrl').isHidden());
    assert.match(await page.locator('#desc').textContent(),/合成/);
    await page.click('#depth');
    assert(await page.locator('#ctrl').isVisible());
    await page.locator('#scrub').press('Home');
    assert.equal(await page.locator('#count').textContent(),'01 / 34');
    await page.click('#next');
    assert.match(await page.locator('#desc').textContent(),/已清空/);
    for(const detail of await page.locator('summary').all())await detail.click();
    assert.equal(await page.locator('details[open]').count(),3);
    assert.equal(page.url(),target);
    assert.deepEqual(errors,[]);
    console.log('PASS offline',mode,'7 widths, 34 frames, switch, counter, 240 bins, details, 0 external requests');
  }finally{await browser.close();}
})().catch(e=>{console.error(e);process.exitCode=1});
