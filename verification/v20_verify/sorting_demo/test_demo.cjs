'use strict';
// Dedicated offline browser. Only the example page and its local dependencies.
const {chromium}=require('playwright');
const path=require('node:path');
const assert=require('node:assert/strict');
const {pathToFileURL}=require('node:url');
const root=path.resolve(__dirname,'../../..');
const html=pathToFileURL(path.join(root,'software/sorting_demo/index.html')).href;
const dir=path.join(root,'.sim_out/v20');
const screen=process.argv[2]==='--preview';
if(screen)require('node:fs').mkdirSync(dir,{recursive:true});
(async()=>{
  const browser=await chromium.launch({channel:'msedge',headless:true,args:[
    '--disable-extensions','--disable-background-networking','--disable-component-update',
    '--no-first-run','--no-default-browser-check','--disable-gpu','--renderer-process-limit=1']});
  try{
    const ctx=await browser.newContext({viewport:{width:1400,height:870},acceptDownloads:false,
      reducedMotion:'no-preference',serviceWorkers:'block',offline:true});
    const bad=[];
    await ctx.route('**/*',route=>{
      if(route.request().url().startsWith('file:///'))return route.continue();
      bad.push('external request');return route.abort();
    });
    const p=await ctx.newPage();
    p.setDefaultTimeout(4500);
    p.on('pageerror',e=>bad.push(String(e)));
    p.on('console',m=>{if(m.type()==='error')bad.push(m.text())});
    await p.goto(html);
    assert.deepEqual(bad,[]);
    const read=id=>p.locator('#'+id).innerText();
    const shown=async text=>assert.equal(await read('lane'),text);
    const settle=()=>p.waitForFunction(()=>!document.getElementById('run').disabled);
    const click=id=>p.locator('#'+id).click();
    const choose=i=>p.locator('#presets button').nth(i).click();
    const noOverflow=async()=>assert.ok(await p.evaluate(()=>document.documentElement.scrollWidth<=innerWidth));
    const shot=async tag=>{
      if(screen)await p.screenshot({path:path.join(dir,'demo_'+tag+'.png'),fullPage:true});
    };
    await noOverflow();await shown('A 道');
    assert.ok((await read('reason')).includes('底宽'));
    await shot('start');
    await click('run');await settle();assert.equal(await read('count-A'),'1');
    await shot('landed');
    await click('upright');await shown('B 道');
    await click('run');await settle();assert.equal(await read('count-B'),'1');
    await click('flip');await choose(2);await shown('C 道');
    await choose(3);await shown('临界 · 请复量');
    await choose(4);await shown('超限 · 人工处理');
    await p.locator('#length').fill('');
    assert.ok(await p.locator('#run').isDisabled());
    assert.equal(await p.locator('#parcel > *').count(),0);
    for(const value of ['0','10000','42.22']){
      await p.locator('#length').fill(value);
      assert.ok(await p.locator('#run').isDisabled());
    }
    await p.locator('#length').fill('9708.7');
    await shown('超限 · 人工处理');
    await p.locator('#length').fill('289');
    await p.locator('#width').fill('180');
    await p.locator('#height').fill('120');
    await shown('临界 · 请复量');
    await click('reset');await click('queue');await click('queue');
    assert.equal(await read('count-all'),'0');
    await p.emulateMedia({reducedMotion:'reduce'});
    await click('queue');
    await p.waitForFunction(()=>!document.getElementById('run').disabled,null,{timeout:11500});
    assert.deepEqual(await Promise.all(['all','A','B','C','R'].map(k=>read('count-'+k))),['5','1','1','1','2']);
    await shot('finish');
    const locked=await p.evaluate(()=>{
      const d=window.OmniDispatch,g=d.ledger(),c=d.defaults(),v=d.preview([260,120,180],c);
      let refused=0;
      try{d.plan(v,c)}catch{refused++}
      try{g.add(v,c)}catch{refused++}
      return [refused,g.list().length];
    });
    assert.deepEqual(locked,[2,0]);
    await p.setViewportSize({width:390,height:844});await noOverflow();await click('reset');
    await shot('small');
    await p.emulateMedia({media:'print'});
    assert.equal(await p.locator('#printpage article:visible').count(),4);
    assert.ok(!await p.locator('main').isVisible());
    const pdf=await p.pdf({preferCSSPageSize:true,printBackground:true});
    assert.equal((pdf.toString('latin1').match(/\/Type\s*\/Page\b/g)||[]).length,1);
    if(screen)require('node:fs').writeFileSync(path.join(dir,'sorting_cards.pdf'),pdf);
    assert.deepEqual(bad,[]);
    console.log('PASS: A to B when upright; queue A B C review oversize; invalid, abort, isolated ledger, mobile, one A4 page.');
  } finally {await browser.close()}
})().catch(e=>{console.error(e);process.exitCode=1});
