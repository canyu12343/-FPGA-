// Headless application test. Only loopback development review. No image files.
'use strict';
const assert=require('node:assert/strict');
const {chromium}=require('playwright');
const base='http://127.0.0.1:'+Number(process.argv[2]||18616);
const sizes=[[1440,900],[1920,1080],[1280,720],[1024,768],[981,780],[900,700],[520,720],[430,840],[360,750],[320,680]];
async function run(){
  const browser=await chromium.launch({channel:'msedge',headless:true,args:['--disable-background-networking']});
  const errors=[];
  try{
    const c=await browser.newContext({viewport:{width:1440,height:900}});
    await c.route('**/*',route=>{
      const u=new URL(route.request().url());
      if(u.origin===base && route.request().method()==='GET' && !/^\/(live|measure|record)\b/.test(u.pathname))return route.continue();
      errors.push(u.pathname); return route.abort();
    });
    const p=await c.newPage();
    p.setDefaultTimeout(7000);
    p.on('pageerror',e=>errors.push(e.message.slice(0,100)));
    const start=Date.now();
    await p.goto(base+'/?review=1&demo=1&fit=review&n=8');
    await p.waitForFunction(()=>window.studioStatus?.().source==='development'&&document.body.classList.contains('exhibit'),null,{timeout:45000});
    console.log('initial page ms',Date.now()-start);
    const check=async()=>p.evaluate(()=>{
      const a=studioStatus(),el=id=>document.getElementById(id);
      const box=el('space').getBoundingClientRect();
      return {index:a.caseIndex,mode:a.mode,source:a.source,cube:a.cube,fit:a.method,
        xform:el('sensorImage').style.transform,text:el('caseStatus').textContent,screen:document.body.classList.contains('exhibit'),
        dims:['va','vb','vc','vd','range'].map(n=>el(n).textContent),
        errs:el('rangeError').textContent,hint:el('cloudLabel').textContent,probe:el('probe').textContent,
        fits:document.documentElement.scrollWidth<=innerWidth+1,points:a.points,
        space:Math.round(box.height),chart:el('live').disabled,labels:!el('algorithms').offsetWidth,
        overflow:[...document.querySelectorAll('header,.bar,#workspace,#reviewBar,.scopeFoot,#numbers,.coords,.action,.data')]
          .filter(x=>x.offsetWidth&&x.scrollWidth>x.clientWidth+2).map(x=>x.id||x.className)};
    });
    const before=await check();
    assert.equal(before.index,8);assert.equal(before.fit,'review');assert.equal(before.mode,'shape');assert(before.chart&&before.labels);
    assert.match(before.text,/体积、箱心距未达标/);
    assert.match(before.errs,/2\.76%/);assert.match(before.xform,/scale/);
    for(const [width,height] of sizes){
      await p.setViewportSize({width,height});
      await p.evaluate(()=>new Promise(ok=>requestAnimationFrame(()=>requestAnimationFrame(()=>ok()))));
      const x=await check();
      console.log(width,x.space,x.fits,x.overflow);
      assert(x.space>215&&x.fits&&x.chart&&x.labels);assert.deepEqual(x.overflow,[]);
    }
    await p.setViewportSize({width:1440,height:900});
    // A shrunken overview cannot reach every native pixel on an integer
    // screen. Select an actual mouse position there, then aim at the centre
    // of that *same* native pixel in the enlarged viewport.
    const clickPixel=async([i,j])=>{
      await p.locator('.imagePane').scrollIntoViewIfNeeded();
      const b=await p.locator('#sensorImage').boundingBox();
      const scale=Math.min(b.width/640,b.height/480);
      const cx=b.x+b.width/2,cy=b.y+b.height/2;
      const x=Math.round(cx+(i+.5-320)*scale),y=Math.round(cy+(j+.5-240)*scale);
      const uv=[Math.floor((x-cx)/scale+320),Math.floor((y-cy)/scale+240)];
      await p.mouse.click(x,y);
      const {probe}=await check();
      assert(probe.includes('('+uv.join(', ')+')'));
      return {uv,probe};
    };
    await p.click('#region');assert.equal((await check()).xform,'');
    const origin=await clickPixel([396,202]);
    await p.click('#region');
    assert.deepEqual(await clickPixel(origin.uv),origin);
    await p.click('#exhibit');
    let item=await check();
    assert(!item.screen&&!item.labels&&!item.xform);assert.deepEqual(item.dims,before.dims);
    await p.click('#exhibit');
    await p.click('[data-scene=focus]');
    await p.click('[data-view=depth]');
    assert((await check()).points>0);
    await p.click('[data-scene=photo]');
    assert.match((await check()).hint,/贴图.*采样不足/);
    await p.click('[data-view=raw]');assert.equal((await check()).xform,'');
    await p.click('[data-view=left]');
    assert.deepEqual((await check()).dims,before.dims);
    await p.click('[data-tier="0"]');
    await p.waitForFunction(()=>studioStatus().caseIndex>=21);
    item=await check();
    assert(!item.cube&&!item.xform&&!item.points);assert(item.dims.every(v=>v==='—'));
    assert.match(item.text,/无三边误报/);
    const seen=new Set();
    let solids=0,refused=0,empty=0;
    for(const tier of [500,1000,2000,3000,0]){
      await p.click('[data-tier="'+tier+'"]');
      await p.waitForFunction(()=>!document.getElementById('tour').disabled);
      const size=await p.locator('#caseList option').count();
      for(let k=0;k<size;k++){
        if(k){
          await p.click('#nextCase');
          await p.waitForFunction(()=>!document.getElementById('tour').disabled);
        }
        item=await check();
        assert(item.screen&&item.source==='development'&&item.fit==='review');
        assert(!seen.has(item.index));seen.add(item.index);
        if(item.cube){
          assert(tier&&item.dims.every(v=>v!=='—'));solids++;
        }else{
          assert(!item.xform&&!item.points&&item.dims.every(v=>v==='—'));
          if(tier){assert.match(item.text,/拒测/);refused++}else empty++;
        }
      }
    }
    assert.deepEqual([seen.size,solids,refused,empty],[27,19,2,6]);
    assert.deepEqual(errors,[]);
    console.log('PASS 10 layouts, zoom pixel identity, unchanged measurements, texture and 27 cases');
  }finally{await browser.close()}
}
run().catch(e=>{console.error(e);process.exitCode=1});
