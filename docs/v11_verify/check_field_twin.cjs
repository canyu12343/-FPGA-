// All checks use a new offline profile. No camera, loopback server or saved images.
'use strict';
const path=require('node:path');
const fs=require('node:fs');
const {pathToFileURL}=require('node:url');
const {chromium}=require('playwright');
const assert=require('node:assert/strict');
const input=path.resolve(__dirname,'../../.sim_out/v11/display_ui/PG200_corridor_3D.html');
assert.equal(input.toLowerCase(),fs.realpathSync(input).toLowerCase());
const url=pathToFileURL(input).href;
(async()=>{
  const browser=await chromium.launch({channel:'msedge',headless:true,args:[
    '--disable-background-networking','--disable-extensions','--disable-sync','--no-first-run',
    '--disable-component-update','--disable-default-apps'
  ]});
  try{
    const p=await browser.newPage({offline:true,viewport:{width:1280,height:850}});
    const errors=[];
    p.setDefaultTimeout(7000);
    p.on('pageerror',e=>errors.push(e.message));
    p.on('console',m=>{if(m.type()==='error')errors.push(m.text().slice(0,160))});
    await p.route('**/*',route=>{
      if(route.request().url()===url)return route.continue();
      errors.push('external request');return route.abort();
    });
    await p.goto(url);
    const ready=async i=>p.waitForFunction(n=>+document.querySelector('#plot').dataset.ready===n,i);
    const render=async()=>p.evaluate(()=>new Promise(r=>requestAnimationFrame(()=>requestAnimationFrame(()=>r(1)))));
    const tab=async k=>{await p.click('[data-tab="'+k+'"]');await render();assert.equal(await p.getAttribute('#plot','data-tab'),k)};
    const get=s=>p.locator(s).textContent();
    async function digest(){
      return p.evaluate(()=>{
        const c=document.querySelector('#plot'),a=c.getContext('2d').getImageData(0,0,c.width,c.height).data;
        let k=77;for(let j=0;j<a.length;j+=64)k=Math.imul(k^a[j],16777619);
        return k;
      });
    }
    await ready(8);
    assert.equal(await p.locator('#case option').count(),27);
    assert.equal(await p.locator('.tiles button').count(),27);
    assert.equal(await p.locator('.tiles .pass').count(),4);
    assert.equal(await p.locator('.tiles .no').count(),8);
    assert.match(await get('#message'),/长、体积、中心距/);
    assert.equal(await p.getAttribute('#plot','data-model'),'true');
    assert(+(await p.getAttribute('#plot','data-drawn'))>10);
    if(process.argv.includes('--proof')){
      const bytes=await p.screenshot({type:'jpeg',quality:69});
      console.log('data:image/jpeg;base64,'+bytes.toString('base64'));
    }
    const report=await get('#report');
    const original=await digest();
    await p.locator('#plot').press('ArrowRight');await render();
    assert.notEqual(original,await digest());
    await p.click('#home');await render();
    assert.equal(original,await digest());
    await p.click('#points');await render();
    assert.equal(+await p.getAttribute('#plot','data-drawn'),0);
    await tab('cloud');
    assert.equal(await p.getAttribute('#plot','data-model'),'false');
    assert(+(await p.getAttribute('#plot','data-drawn'))>10);
    await tab('height');
    const raised=await digest();
    assert.match(await get('#scale'),/400 mm/);
    assert.equal(await p.getAttribute('#plot','data-model'),'false');
    await tab('native');
    assert.notEqual(await digest(),raised);
    const native=await digest();await p.click('#color');await render();
    const enhanced=await digest();assert.notEqual(native,enhanced);
    await p.click('#held');await render();
    assert.notEqual(enhanced,await digest());assert(await p.locator('#color').isDisabled());
    assert.match(await get('#caption'),/从未通过显示检查/);
    assert.equal(report,await get('#report'));
    await p.click('#held');await render();
    assert.equal(enhanced,await digest());assert(await p.locator('#color').isEnabled());
    await p.click('#zoom');await render();assert.equal(await p.getAttribute('#plot','data-zoom'),'2.2500');
    await tab('compare');
    await p.locator('#cut').press('Home');await render();const right=await digest();
    await p.click('#candidate');await render();
    assert.notEqual(right,await digest());assert.match(await get('#meter'),/→ 0/);
    assert.equal(await get('#rhs'),'新版候选');assert.equal(report,await get('#report'));
    await p.click('#candidate');await render();assert.equal(right,await digest());
    await p.locator('#cut').press('End');await render();assert.notEqual(right,await digest());
    assert.equal(report,await get('#report'));
    await p.locator('#cut').press('Home');
    const step=await p.locator('#plot').boundingBox();
    await p.mouse.move(step.x+step.width*.3,step.y+step.height*.5);
    await p.mouse.down();await p.mouse.move(step.x+step.width*.55,step.y+step.height*.5);await p.mouse.up();
    const cut=Number(await p.locator('#cut').inputValue());
    assert(cut>50&&cut<77,'drag '+cut);
    await tab('model');
    let models=0,rejects=0,empty=0;
    for(let i=0;i<27;i++){
      await p.selectOption('#case',String(i));await ready(i+1);
      const t=await get('#status');
      if(t==='拒测'||t==='空地未报箱体'){
        if(t==='拒测')rejects++;else empty++;
        assert(await p.locator('[data-tab="model"]').isDisabled());
        assert(await p.locator('[data-tab="height"]').isDisabled());
        assert(await p.locator('[data-tab="surface"]').isDisabled());
        assert.equal(await p.getAttribute('#plot','data-model'),'false');
        assert.equal(await get('#volume'),'—');assert.equal(await get('#distance'),'—');
        assert.equal((await get('#report')).match(/—/g).length,15);
      }else{
        models++;
        const readings=await get('#report');
        await tab('surface');
        assert.match(await get('#pin'),/箱面核对/);
        assert.match(await get('#scale'),/绿点占可信读数/);
        assert.match(await get('#caption'),/缺少可信视差/);
        assert.match(await get('#meter'),/个有可信读数/);
        assert.equal(readings,await get('#report'));
        await tab('height');
        assert.match(await get('#pin'),/相对箱底高度/);
        await tab('model');
        assert.equal(await p.getAttribute('#plot','data-model'),'true');
        assert(+(await p.getAttribute('#plot','data-drawn'))>0,'missing native points '+i);
        assert.notEqual(await get('#volume'),'—');
      }
    }
    assert.deepEqual([models,rejects,empty],[19,2,6]);
    await p.click('[data-index="9"]');await ready(10);
    assert.equal(await get('#status'),'三边达标');assert.match(await get('#report'),/5.33%/);
    await p.click('#prev');await ready(9);await p.click('#next');await ready(10);
    await p.click('summary');
    for(const width of [1536,1280,1024,890,831,730,640,390,320]){
      await p.setViewportSize({width,height:860});
      for(const mode of ['model','compare','native','surface','height']){
        await tab(mode);
        const result=await p.evaluate(()=>({
          scroll:document.documentElement.scrollWidth,
          bad:[...document.querySelectorAll('.card,.tabs,.row,.top,.nums,.tiles,table,.stack,.stage,#readouts,.sidebar')].
            filter(e=>e.clientWidth&&e.scrollWidth>e.clientWidth+2).map(e=>e.className||e.id||e.tagName)
        }));
        assert(result.scroll<=width+1,JSON.stringify({width,result}));
        assert.deepEqual(result.bad,[],'overflow '+width+' '+result.bad);
      }
    }
    assert.equal(p.url(),url);assert.deepEqual(errors,[]);
    console.log('PASS private offline corridor viewer: 27 groups, 19 models, 2 rejects, 6 empty, 6 views, all projected ray checks, V16/V17 comparison, 8-frame coverage, zoom, orbit, split, 9 widths, no external requests');
  }finally{await browser.close()}
})().catch(e=>{console.error(e);process.exitCode=1});
