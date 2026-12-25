// Playwright audit of the bound, read-only gallery. No screenshots or tracing.
'use strict';
const assert=require('node:assert/strict');
const {chromium}=require('playwright');
(async()=>{
 const browser=await chromium.launch({channel:'msedge',headless:true});
 try{
   const p=await browser.newPage({viewport:{width:1330,height:768}});
   const site='http://127.0.0.1:'+Number(process.argv[2]||18616);
   const errors=[],forbidden=[];
   p.on('pageerror',e=>errors.push(e.message));
   p.on('request',r=>{const u=new URL(r.url());if(u.origin!==site||r.method()!=='GET'||
         ['/live','/state','/observation'].includes(u.pathname))forbidden.push(u.pathname)});
   p.setDefaultTimeout(16000);
   await p.goto(site+'/?review=1');
   await p.waitForFunction(()=>studioStatus().source==='development',null,{timeout:85000});
   const seen=new Set(),methods={},changes=new Set();
   let solids=0,passed=0;
   for (const b of await p.locator('#roster button').all()){
     await b.click();
     await p.waitForFunction(()=>studioStatus().source==='development'&&!document.querySelector('#extraFit').disabled);
     for(const label of await p.locator('#caseList option').allTextContents()){
       await p.selectOption('#caseList',{label});
       await p.waitForFunction(()=>studioStatus().source==='development'&&!document.querySelector('#extraFit').disabled);
       await p.click('#sixFit');
       const a=await p.evaluate(()=>studioStatus());
       await p.click('#extraFit');
       const x=await p.evaluate(()=>({s:studioStatus(),status:document.querySelector('#caseStatus').textContent,
         caption:document.querySelector('#modelTitle').textContent,
         width:document.documentElement.scrollWidth-innerWidth}));
       assert.equal(a.method,'review');assert.equal(x.s.method,'support');
       assert.equal(x.s.caseIndex,a.caseIndex);assert.equal(a.cube,x.s.cube);
       assert(!seen.has(x.s.caseIndex));seen.add(x.s.caseIndex);
       if(x.s.cube)solids++;
       if(x.s.hasExtra)changes.add(x.s.caseIndex);
       if(x.status==='三边达到内部目标')passed++;
       assert(x.width<3);
       methods[x.caption]=(methods[x.caption]||0)+1;
       assert(!await p.isVisible('#repeatView'));
     }
   }
   console.log('READ',seen.size,changes.size,solids,passed,methods,errors,forbidden);
   assert.equal(seen.size,27);assert.equal(changes.size,13);assert.equal(solids,19);
   assert.equal(passed,6);assert.deepEqual(errors,[]);assert.deepEqual(forbidden,[]);
   await p.click('#compare');
   assert((await p.locator('#sheetText').textContent()).includes('双面与接地'));
   console.log('PASS static wall and support comparison');
 }finally{await browser.close()}
})().catch(e=>{console.error(e);process.exitCode=1});
