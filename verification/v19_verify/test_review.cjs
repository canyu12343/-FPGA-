// Test the local, isolated development archive in a fresh headless browser.
// Do not persist any frame, screenshot, point, ground truth or model.
'use strict';
const now=performance.now.bind(performance),start=now();
const {chromium}=require('playwright');
const assert=require('node:assert/strict');
const port=Number(process.argv[2]);
assert(Number.isInteger(port)&&1024<=port&&port<=65535);
const root='http://127.0.0.1:'+port;
(async()=>{
  const browser=await chromium.launch({channel:'msedge',headless:true,
    args:['--disable-background-networking','--disable-component-update','--no-first-run']});
  try{
    const page=await browser.newPage({viewport:{width:1536,height:900},locale:'zh-CN'});
    let errors=0, hardware=0;
    page.on('pageerror',e=>{errors++;console.error(e.name,e.message.slice(0,90))});
    page.on('request',r=>{if(r.url().startsWith(root+'/live'))hardware++});
    await page.goto(root+'/?review=1',{waitUntil:'domcontentloaded'});
    await page.waitForFunction(()=>window.studioStatus?.().method==='v19'&&
          window.studioStatus().source==='development',null,{timeout:110000});
    const first_ms=Math.round(now()-start);
    const index=await page.evaluate(async()=>{
      const opts={headers:{'X-OmniStereo':'studio-v11'},cache:'no-store'};
      const r=await (await fetch('/archive',opts)).json();
      return {items:r.items.map(t=>[t.index,t.tier,t.partition]),
              identity:r.v19_digest,ready:r.phase==='ready'&&!r.live};
    });
    assert(index.ready&&index.items.length===27&&/^[\da-f]{12}$/.test(index.identity));
    const entries={},times=[];
    let active=-1,k=0,absent=0;
    for(const [i,tier,role] of index.items.slice().sort((a,b)=>a[1]-b[1]||a[0]-b[0])){
      const a=now();
      if(tier!==active){
        k=0;active=tier;
        await page.locator('#roster button[data-tier="'+tier+'"]').click();
      }else{
        ++k;await page.locator('#caseList').selectOption(String(k));
      }
      await page.waitForFunction(i=>{
        const s=window.studioStatus();
        return s.caseIndex===i&&s.source==='development'&&s.method==='v19'&&
          !document.querySelector('#v19Fit').disabled;
      },i,{timeout:8000});
      times.push(now()-a);
      const state=await page.evaluate(()=>window.studioStatus());
      assert(!state.frozen&&!state.snapshot&&state.archive);
      entries[i]=state.cube;
      if(role==='empty'){absent++;assert(!state.cube)}
      if(k===0){
        for(const [button,view] of [['#sixFit','review'],['#new','auto'],['#v19Fit','v19']]){
          await page.locator(button).click();
          const s=await page.evaluate(()=>window.studioStatus());
          assert.equal(s.method,view);
          assert.equal(s.caseIndex,i);
          if(view==='v19')assert.equal(s.cube,entries[i]);
        }
      }
    }
    assert.equal(absent,6);
    await page.locator('#compare').click();
    const summary=await page.locator('#sheetText').innerText();
    assert(summary.includes('五项同时达标')&&summary.includes(index.identity)&&summary.includes('V19 自动建模'));
    assert.equal(errors+hardware,0);
    console.log(JSON.stringify({entries,identity:index.identity,first_ms,
        p95_ms:Math.round(times.sort((a,b)=>a-b)[Math.ceil(.95*times.length)-1])}));
  }finally{await browser.close()}
})().catch(e=>{console.error(e.stack.slice(0,540));process.exitCode=1});
