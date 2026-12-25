// Hardware only. A real window, no synthetic server, no image capture.
'use strict';
const {chromium}=require('playwright'),assert=require('node:assert/strict');
const port=18613, origin='http://127.0.0.1:'+port;
assert(process.argv.length===3&&process.argv[2]==='--physical');
(async()=>{
  const browser=await chromium.launch({channel:'msedge',headless:true,
    args:['--disable-background-networking','--disable-extensions','--disable-sync']});
  try{
    const page=await browser.newPage({viewport:{width:1512,height:912}});
    const problems=[];
    page.on('pageerror',e=>problems.push(e.message));
    await page.goto(origin,{waitUntil:'domcontentloaded'});
    await page.waitForFunction(()=>document.getElementById('live').textContent==='硬件在线'&&
         !document.getElementById('field').hidden,undefined,{timeout:15000});
    const trial=()=>page.evaluate(async()=>{
      const response=await fetch('/trial',{headers:{'X-OmniStereo':'osc9-v11'},cache:'no-store'});
      if(!response.ok)throw Error('trial request');
      return response.json();
    });
    const initial=await trial();
    assert(['idle','done'].includes(initial.status),'trial already running');
    const key=await page.evaluate(()=>shown.m.frame);
    await page.locator('#field summary').click();
    await page.locator('#fieldStart').click({timeout:5000});
    await page.waitForFunction(()=>document.getElementById('fieldResult').textContent.includes('剩余'),
                                  undefined,{timeout:5000});
    const active=await trial();
    assert.equal(active.status,'active');
    assert(await page.locator('#fieldStart').isDisabled());
    await page.waitForFunction(()=>document.getElementById('fieldResult').textContent.includes('自动建模'),
                                  undefined,{timeout:31000});
    const receipt=await trial();
    assert.equal(receipt.status,'done');
    assert.equal(receipt.name,active.name);
    assert(receipt.summary.n>120&&receipt.summary.solvers.rigid.attempts>=1);
    assert.equal((await page.evaluate(()=>shown.m.frame)).cal,key.cal);
    assert.equal(problems.length,0);
    assert(await page.locator('#fieldStart').isEnabled());
    console.log(JSON.stringify({hardware:true,epoch:key.epoch,station:receipt.station,
           name:receipt.name,sha:receipt.sha,summary:receipt.summary}));
  }finally{await browser.close();}
})().catch(err=>{console.error(err);process.exitCode=1;});
