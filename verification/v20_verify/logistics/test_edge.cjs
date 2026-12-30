'use strict';
// Started by test_edge.py after the public E97 catalogue is verified. The
// ephemeral context is restricted to the test server. No image or trace export.
const {chromium}=require('playwright');
const assert=require('node:assert/strict');
const [origin,first,empty]=process.argv.slice(2);
assert.match(origin,/^http:\/\/127\.0\.0\.1:\d+$/);
assert.ok([first,empty].every(v=>/^\d+$/.test(v)&&+v<27)&&first!==empty);
(async()=>{
  const browser=await chromium.launch({channel:'msedge',headless:true,
    args:['--disable-background-networking','--disable-component-update','--no-first-run',
          '--disable-extensions','--disable-gpu','--no-default-browser-check']});
  try{
    const ctx=await browser.newContext({viewport:{width:1430,height:910},acceptDownloads:false,
      serviceWorkers:'block'});
    const problems=[];
    await ctx.route('**/*',route=>{
      const url=new URL(route.request().url());
      if(url.origin!==origin||route.request().method()!=='GET'||url.pathname.startsWith('/live')){
        problems.push('unexpected request');return route.abort();
      }
      return route.continue();
    });
    const page=await ctx.newPage();
    page.setDefaultTimeout(13000);
    page.on('pageerror',e=>problems.push(String(e.message).slice(0,160)));
    try{
      for(const which of [first,empty]){
        await page.goto(origin+'/?n='+which);
        await page.locator('#v19Fit:visible:enabled').waitFor();
        const walk=page.locator('#parcelWalk:visible');
        await walk.waitFor();
        const steps=await walk.locator('li b').allTextContents();
        assert.equal(steps.length,4);
        assert.equal(steps[1],'本组未采集');
        assert.equal(await walk.locator('button,input,a').count(),0);
        assert.ok(await walk.evaluate(el=>el.scrollWidth<=el.clientWidth+2));
        if(which===empty){
          assert.match(steps[0],/拒测/);
          assert.equal(steps[2],'无有效三边');
          assert.equal(steps[3],'不分道');
        }else{
          assert.match(steps[0],/开发回放/);
          assert.match(steps[2],/^\d+\.\d × \d+\.\d × \d+\.\d$/);
          assert.notEqual(steps[3],'不分道');
        }
        await page.locator('#dispatch').click();
        const desk=page.locator('#sheet .parcelDesk');
        await desk.waitFor();
        assert.equal(await desk.locator('.pd-actions .go').isEnabled(),false);
        assert.equal(await desk.getByText('导出 CSV').isEnabled(),false);
        assert.equal(await page.locator('#dialogActions button').count(),0);
        const route=await desk.getAttribute('data-route');
        if(which===first){
          assert.match(route,/^(A|B|C|review|oversize|unfit)$/);
          assert.equal(await desk.locator('.pd-tiles .pd-metric').count(),3);
          if(route.length===1){
            assert.equal(await desk.locator('.pd-axis').count(),3);
            assert.ok(await desk.locator('.pd-tight').count()>0);
          }
          assert.match(await desk.locator('.pd-bind b').textContent(),/开发实拍/);
          await desk.getByRole('checkbox').check();
          await desk.locator('summary').click();
          const margin=desk.getByLabel('边长浮动 %');
          await margin.fill('-1');
          assert.equal(await desk.getAttribute('data-route'),'hold');
          assert.equal(await desk.locator('.pd-fit').count(),0);
          await desk.getByText('恢复示例条件').click();
          assert.equal(await desk.getAttribute('data-route'),route);
          await page.setViewportSize({width:1024,height:720});
          assert.ok(await desk.evaluate(e=>e.scrollWidth<=e.clientWidth+2));
        }else{
          assert.equal(route,'hold');
          assert.equal(await desk.locator('.pd-metric').count(),0);
        }
        await page.locator('#dismiss').click();
        await page.locator('#sheet .parcelDesk').waitFor({state:'detached'});
      }
    }catch(e){
      console.error('offline station errors',problems);
      throw e;
    }
    assert.deepEqual(problems,[]);
    console.log('PASS headless station E97 read-only walkthrough, no turn claim, parcel, empty, orientation, invalid setting, layout and rollback');
  }finally{await browser.close()}
})().catch(e=>{console.error(e);process.exitCode=1});
