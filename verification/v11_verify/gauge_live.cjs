// Local live negative control. The scene should contain no complete checkerboard.
// No frame leaves the page. Do not clear an operator's calibration session.
'use strict';
const {chromium}=require('playwright'),assert=require('node:assert/strict');
async function test(port){
  assert(Number.isInteger(port)&&port>=1024&&port<=65535);
  const browser=await chromium.launch({channel:'msedge',headless:true});
  try{
    const page=await browser.newPage({viewport:{width:1440,height:900}});
    const errors=[];
    page.on('pageerror',e=>errors.push(e.message));
    page.setDefaultTimeout(12000);
    const origin='http://127.0.0.1:'+port;
    await page.goto(origin,{waitUntil:'domcontentloaded'});
    await page.waitForFunction(()=>/[0-9]/.test(document.getElementById('skew').textContent));
    const stamp=()=>page.locator('.fieldStamp').textContent();
    const open=async()=>{
      await page.click('#alignment');
      await page.click('#dialogActions button');
      await page.waitForFunction(()=>document.querySelector('.fieldStamp')?.textContent.includes('#')&&
        document.querySelector('[data-grid="probe"]')?.disabled===false);
      assert.equal(await page.locator('.fieldMap b').count(),9);
      const a=await stamp();
      await page.waitForFunction(last=>{
        const text=document.querySelector('.fieldStamp')?.textContent;
        return text?.includes('#')&&text!==last;
      },a);
    };
    await open();
    const start=await stamp();
    assert(await page.locator('[data-grid="fit"]').isDisabled());
    for(const mm of ['24','18']){
      await page.selectOption('.fieldOptions select',mm);
      const answer=page.waitForResponse(r=>r.url()===origin+'/target/probe/'+mm);
      await page.click('[data-grid="probe"]');
      const note=await (await answer).json();
      assert.equal(note.phase,'rejected');
      assert.match(note.reason,/^(grid_missing_\w+|moved_surface|missing_frames|poor_signal)$/);
      await page.waitForSelector('.fieldNotice.warn');
      assert.equal(await page.locator('.fieldMap .used').count(),0);
      assert(await page.locator('[data-grid="fit"]').isDisabled());
      console.log('probe',mm,note.reason,await page.locator('.fieldNotice').textContent());
    }
    const faults=await page.evaluate(async()=>{
      const probe=(path,obj={})=>fetch('/target/'+path,{method:'POST',headers:{'X-OmniStereo':'studio-v11'},...obj}).then(r=>r.status);
      return [await probe('probe/19'),await probe('add/24',{body:'[]'}),
        await probe('read',{headers:{}}),await probe('fit/18'),
        await probe('read').then(s=>s)];
    });
    assert.deepEqual(faults,[404,403,403,404,200]);
    for(const width of [900,390,1440]){
      await page.setViewportSize({width,height:790});
      const v=await page.evaluate(()=>{
        const p=document.querySelector('.fieldGauge');
        return [p.scrollWidth-p.clientWidth,p.getBoundingClientRect().width,
          document.querySelector('#sheet').getBoundingClientRect().width];
      });
      assert(v[0]<=2&&v[1]>185&&v[2]<=width,JSON.stringify({width,v}));
    }
    await page.click('#dismiss');
    await page.waitForSelector('#sheet',{state:'hidden'});
    await open();
    const finish=await stamp();
    assert.notEqual(start,finish);
    await page.click('#dismiss');
    assert.deepEqual(errors,[]);
    console.log('PASS two live openings, fresh IDs, no accepted boards, layout, controls, request guards',start,finish);
  }finally{await browser.close()}
}
test(Number(process.argv[2])).catch(e=>{console.error(e);process.exitCode=1});
