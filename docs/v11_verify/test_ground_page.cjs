// Local sealed replay only. Never send camera bytes to Node or take a screenshot.
'use strict';
const assert=require('node:assert/strict');
const {chromium}=require('playwright');
async function verify(){
 const site='http://127.0.0.1:'+Number(process.argv[2]);
 const browser=await chromium.launch({channel:'msedge',headless:true});
 try{
  const ctx=await browser.newContext({viewport:{width:1380,height:840},serviceWorkers:'block'});
  let errors=[],unexpected=[];
  await ctx.route('**/*',route=>{
    const r=route.request(),u=new URL(r.url());
    if(u.origin===site&&r.method()==='GET'&&!['/live','/observation','/state'].includes(u.pathname))
      return route.continue();
    unexpected.push(u.pathname);
    return route.abort();
  });
  const p=await ctx.newPage();
  p.setDefaultTimeout(30000);
  p.on('pageerror',e=>errors.push(e.message));
  await p.goto(site+'/?review=1');
  const ready=()=>p.waitForFunction(()=>studioStatus().source==='development'&&
    !document.querySelector('#registeredFit').disabled&&studioStatus().hasGround);
  await ready();
  const seen=new Set();
  let changed=0,reports=0,passed=0,located=0,bad=0,first=true;
  for(const b of await p.locator('#roster button').all()){
    const empty=(await b.getAttribute('data-tier'))==='0';
    await b.click();
    await ready();
    const n=await p.locator('#caseList option').count();
    for(let j=0;j<n;j++){
     if(j)await p.selectOption('#caseList',String(j));
     await ready();
     await p.click('#sixFit');
     const old=await p.evaluate(()=>studioStatus());
     await p.click('#registeredFit');
     const data=await p.evaluate(()=>({s:studioStatus(),text:document.querySelector('#caseStatus').textContent,
        method:document.querySelector('#modelTitle').textContent,drift:document.documentElement.scrollWidth-innerWidth}));
     const a=data.s;
     assert.equal(a.method,'registered');assert.equal(a.cube,old.cube);
     assert.equal(a.caseIndex,old.caseIndex);
     assert(!seen.has(a.caseIndex));seen.add(a.caseIndex);
     assert.equal(a.archive,true);assert(data.drift<3);
     if(a.cube)reports++;
     if(a.registeredFit){changed++;assert.equal(data.method,'空场校边')}
     if(data.text==='三边达到内部目标')passed++;
     if(a.groundPoint){located++;if(empty)bad++}
     await p.click('#groundProof');
     const dialog=p.locator('.groundPanel');
     await dialog.waitFor();
     assert.equal(await dialog.locator('canvas').count(),2);
     assert.equal(await dialog.locator('.seed').count(),Number(a.groundPoint));
     assert((await dialog.textContent()).includes('CRC32 一致'));
     if(a.groundPoint&&first){
        first=false;
        for(const [width,height] of [[1440,900],[970,768],[800,780],[390,844],[360,780]]){
          await p.setViewportSize({width,height});
          const size=await p.evaluate(()=>{
            const q=s=>document.querySelector(s);
            const excess=u=>Math.ceil(u.scrollWidth-u.clientWidth);
            return [document.documentElement.scrollWidth-innerWidth,excess(q('#sheetText')),
                excess(q('.groundPanel')),q('#sheet').getBoundingClientRect().width-innerWidth];
          });
          console.log('width',width,'overflows',size);
          assert(Math.max(...size)<3);
        }
        await p.setViewportSize({width:1380,height:840});
        const checks=await p.evaluate(async idx=>{
          const req=await fetch('/sample?n='+idx,{headers:{'X-OmniStereo':'studio-v11'}});
          const q=FramePacket.decode(await req.arrayBuffer());
          const validate=x=>{try{LocatorProof.groundCheck(x);return 1}catch{return 0}};
          const tests=[validate(q)];
          for(const fn of [
             v=>v.ground.point.q6++,v=>v.ground.point.frame_index--,v=>v.ground.point.uv[0]++,
             v=>v.ground.point.right[0]++,v=>v.ground.point.xyz_mm[2]+=5,v=>v.live=true,
             v=>v.ground.point.half_counts=[4,0],v=>v.ground.registered=false,
             v=>v.ground.depth_remapped=true,v=>v.ground.terminal_crc++
          ]){
             const m=structuredClone(q.m);fn(m);tests.push(validate({m,raw:q.raw}));
          }
          const c=q.m.sensor_crc,frame={id:38,crc:c},observed={...q.m,frame,origin:'inspection',
             mode:'measure',frames:Array.from({length:8},(_,i)=>({id:i+31,crc:c}))};
          tests.push(validate({m:observed,raw:q.raw}));
          observed.frames[7].id--;
          tests.push(validate({m:observed,raw:q.raw}));
          const clone=q.raw.slice();clone[100]^=1;
          tests.push(validate({m:q.m,raw:clone}));
          return tests;
        },a.caseIndex);
        assert.deepEqual(checks,[1,...Array(10).fill(0),1,0,0]);
     }
     await p.click('#dismiss');
     await p.waitForFunction(()=>!document.querySelector('.groundPanel'));
     assert.equal((await p.evaluate(()=>studioStatus())).caseIndex,a.caseIndex);
    }
  }
  await p.click('#compare');
  const explanation=await p.locator('#sheetText').textContent();
  assert(explanation.includes('空场校边')&&explanation.includes('空地报点 0/6'));
  const totals=[seen.size,changed,reports,passed,located,bad];
  console.log('audited',totals,'errors',errors,'unexpected',unexpected);
  assert.deepEqual(totals,[27,6,19,5,14,0]);
  assert.deepEqual(errors,[]);assert.deepEqual(unexpected,[]);
  console.log('PASS all development entries, endpoint pixels, time and CRC mismatch checks');
 }finally{await browser.close()}
}
verify().catch(e=>{console.error(e);process.exitCode=1});
