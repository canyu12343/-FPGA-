'use strict';
const fs=require('node:fs');
const path=require('node:path');
const assert=require('node:assert/strict');
const {pathToFileURL}=require('node:url');
const {chromium}=require('playwright');
const target=path.resolve(__dirname,'../../output/pdf/OmniStereo_PG200_20261223');
(async()=>{
 const browser=await chromium.launch({channel:'msedge',headless:true});
 try{
  const p=await browser.newPage({viewport:{width:1240,height:880},serviceWorkers:'block'});
  p.setDefaultTimeout(22000);
  let errors=[];
  p.on('pageerror',e=>errors.push(String(e)));
  await p.goto(pathToFileURL(target+'.html').href);
  await p.evaluate(()=>document.fonts.ready);
  assert.deepEqual(errors,[]);
  assert.equal(await p.locator('#samples option').count(),21);
  assert.equal(await p.locator('.matrix tr[data-n]').count(),10);
  assert.match(await p.innerText('#results'),/436.7/);
  assert.match(await p.innerText('#verdict'),/5.33%/);
  await p.emulateMedia({media:'print'});
  const spacing=await p.evaluate(()=>Array.from(document.querySelectorAll('article'),a=>{
    let foot=a.querySelector('footer'),last=foot.previousElementSibling;
    return foot.getBoundingClientRect().top-last.getBoundingClientRect().bottom
  }));
  console.log('Print clearance',spacing);
  assert.ok(spacing.every(d=>d>4),'print overflow');
  await p.pdf({path:target+'.pdf',printBackground:true,preferCSSPageSize:true,tagged:true});
  await p.emulateMedia({media:'screen'});
  await p.click('button[data-method=initial]');
  assert.match(await p.innerText('#verdict'),/3.16%/);
  await p.selectOption('#samples','20');
  assert.match(await p.innerText('#verdict'),/无法确认/);
  await p.locator('tr[data-n="8"] button').click();
  assert.match(await p.innerText('#verdict'),/1.83%/);
  for(const width of [1440,1024,850,720,420,390,360]){
   await p.setViewportSize({width,height:820});
   const n=await p.evaluate(()=>document.documentElement.scrollWidth-innerWidth);
   console.log(width,n);assert.ok(n<2,'horizontal overflow')
  }
  assert.deepEqual(errors,[]);
  console.log('PASS',fs.statSync(target+'.pdf').size);
 }finally{await browser.close()}
})().catch(e=>{console.error(e);process.exitCode=1});
