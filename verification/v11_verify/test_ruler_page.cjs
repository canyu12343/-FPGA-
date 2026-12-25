// Development interactions only. No screenshots and no sensor bytes returned to Node.
'use strict';
const {chromium}=require('playwright');
const assert=require('node:assert/strict');
const site='http://127.0.0.1:'+Number(process.argv[2]);
async function verify(){
 const browser=await chromium.launch({channel:'msedge',headless:true});
 try{
   const ctx=await browser.newContext({viewport:{width:1420,height:900},serviceWorkers:'block'});
   let errors=[],external=[];
   await ctx.route('**/*',route=>{
     const r=route.request(),u=new URL(r.url());
     if(u.origin===site&&(r.method()==='GET'&&!['/live','/state','/observation'].includes(u.pathname)
        ||r.method()==='POST'&&u.pathname.startsWith('/ruler/')))return route.continue();
     external.push(u.pathname);return route.abort();
   });
   const p=await ctx.newPage();
   p.setDefaultTimeout(42000);
   p.on('pageerror',e=>errors.push(e.message.slice(0,100)));
   await p.addInitScript(()=>{
     const orig=window.fetch;
     window.fetch=async function(url,opt){
       const r=await orig.call(this,url,opt);
       if(!String(url).startsWith('/ruler/')||!window.changeEnvelope)return r;
       if(!String(r.headers.get('content-type')).includes('application/json'))return r;
       const m=await r.json();
       if(m.phase==='suggested'||m.phase==='measured'){
         if(window.changeEnvelope==='clock')m.sensor_crc=(m.sensor_crc+1)>>>0;
         if(window.changeEnvelope==='key')m.token='!'.repeat(32);
         if(window.changeEnvelope==='mislabel')m.live=true;
         if(window.changeEnvelope==='wrong-mode')m.action='unknown';
         if(window.changeEnvelope==='different')m.marks[0][0]+=1;
         if(window.changeEnvelope==='incomplete')m.result.corners.pop();
         if(window.changeEnvelope==='thickness')m.result.thickness_observed=true;
         if(window.changeEnvelope==='proof')m.result.proof={};
       }
       return Response.json(m);
     };
   });
   const sel=id=>p.locator('#'+id);
   const value=id=>sel(id).textContent();
   const idle=()=>p.waitForFunction(()=>document.getElementById('ruler').open&&
       !document.getElementById('ruNew').disabled);
   async function activity(id,change=''){
     await p.evaluate(change=>{window.changeEnvelope=change},change);
     const rx=p.waitForResponse(r=>r.url().startsWith(site+'/ruler/'+(id==='ruHint'?'hint-':''))&&
         !r.url().endsWith('/release'));
     await sel(id).click();await rx;await idle();
     await p.evaluate(()=>{window.changeEnvelope=''});
   }
   const sizes=[[1440,900],[1280,720],[1024,768],[820,670],[768,1024],[390,844],[360,800],[1420,900]];
   async function geometry(){
     for(const [width,height] of sizes){
       await p.setViewportSize({width,height});
       const report=await p.evaluate(()=>{
         const c=id=>document.getElementById(id),a=c('ruImage').getBoundingClientRect();
         const s=c('ruImage').parentElement.getBoundingClientRect(),d=c('ruler');
         const view=[d,c('ruValue'),...d.querySelectorAll('.ruCard,.ruHead,.ruMain,.ruStrip')];
         return [d.getBoundingClientRect().width<=innerWidth+.1,a.width>220,
             a.left>=s.left&&a.right<=s.right,Math.abs(a.width*.75-a.height)<1,
             ...view.map(v=>v.scrollWidth-v.clientWidth)];
       });
       assert(report.slice(0,4).every(Boolean)&&Math.max(...report.slice(4))<3,
              'layout '+width+' '+report.join('/'));
     }
   }
   for(const [i,mode] of ['corner','face','empty'].entries()){
     const id=Number(process.argv[i+3]);
     await p.goto(site+'/?review=1&n='+id);
     await p.waitForFunction(n=>studioStatus().source==='development'&&studioStatus().caseIndex===n,id);
     const initial=await p.evaluate(()=>studioStatus());
     await sel('assisted').click();await idle();
     assert.equal(await value('ruFlag'),'待核对',await value('ruPrompt'));
     assert.match(await value('ruSource'),/开发实拍/);
     assert.match(await value('ruSource'),/E97/);
     if(mode!=='empty')await p.click('[data-ruler="'+mode+'"]');
     if(!i){
       await geometry();
       const r=await sel('ruImage').boundingBox();
       for(const [x,y] of [[.4,.4],[.6,.45],[.32,.49],[.41,.66]]){
         await p.mouse.click(r.x+x*r.width,r.y+y*r.height);
       }
       assert.equal(await value('ruStep'),'4 / 4');
       await p.mouse.move(r.x+.4*r.width,r.y+.4*r.height);
       await p.mouse.down();await p.mouse.move(r.x+.36*r.width,r.y+.34*r.height,{steps:4});await p.mouse.up();
       await sel('ruUndo').click();assert.equal(await value('ruStep'),'3 / 4');
       assert(await sel('ruMeasure').isDisabled());
       await sel('ruClear').click();assert.equal(await value('ruStep'),'0 / 4');
       for(const spoof of ['key','clock','mislabel','wrong-mode']){
         await activity('ruHint',spoof);
         assert.equal(await value('ruStep'),'0 / 4');
         assert.equal(await value('ruValue'),'');
       }
     }
     await activity('ruHint');
     if(mode==='empty'){
       assert.equal(await value('ruValue'),'');
       // Even a rejected suggestion must not be counted as a measurement.
       if(!await sel('ruMeasure').isDisabled())await activity('ruMeasure');
       assert.equal(await value('ruValue'),'');
     }else{
       assert.equal(await value('ruStep'),'4 / 4',await value('ruPrompt'));
       assert.equal(await value('ruValue'),'');
       for(const bad of ['different','incomplete',mode==='corner'?'proof':'thickness']){
         await activity('ruMeasure',bad);assert.equal(await value('ruValue'),'');
         assert(await sel('ruToggle').isHidden());
       }
       await activity('ruMeasure');
       assert.equal(await value('ruFlag'),'辅助结果',await value('ruPrompt'));
       const result=await value('ruValue');
       if(mode==='face'){
         assert.match(result,/面心/);assert(!/体积|箱心|宽 mm/.test(result));
       }else{
         assert.match(result,/体积/);assert.match(result,/箱心/);assert.match(result,/高 mm/);
       }
       await geometry();
       const pos=await sel('ruShape').boundingBox();
       await p.mouse.move(pos.x+.4*pos.width,pos.y+.5*pos.height);
       await p.mouse.down();await p.mouse.move(pos.x+.7*pos.width,pos.y+.45*pos.height,{steps:7});
       await p.mouse.up();
       await sel('ruToggle').click();
       assert.match(await value('ruCoord'),/右目/);
       for(const name of ['ruMeasure','ruUndo','ruHint','ruClear'])assert(await sel(name).isDisabled());
       await sel('ruToggle').click();
       assert.equal(await value('ruValue'),result);
       await p.locator('#ruTags button').first().click();
       await p.keyboard.press('ArrowDown');
       assert.equal(await value('ruValue'),'');
       await p.keyboard.press('ArrowUp');await activity('ruMeasure');
       assert.equal(await value('ruValue'),result);
       await sel('ruClear').click();assert.equal(await value('ruValue'),'');
       await activity('ruNew');
       assert.equal(await value('ruStep'),'0 / 4');assert.equal(await value('ruFlag'),'待核对');
     }
     const released=p.waitForResponse(r=>r.url().endsWith('/ruler/release'));
     if(!i)await p.keyboard.press('Escape');else await sel('ruClose').click();
     await released;await sel('ruler').waitFor({state:'hidden'});
     const end=await p.evaluate(()=>studioStatus());
     for(const key of ['source','method','caseIndex','archive','cube','keys'])
       assert.deepEqual(end[key],initial[key]);
     console.log('verified',mode,id,'source retained',end.source);
   }
   assert.deepEqual(external,[]);assert.deepEqual(errors,[]);
   console.log('PASS 8 viewports, 2 measurement modes, empty room, damaged replies, no camera, no score changes');
 }finally{await browser.close()}
}
verify().catch(e=>{console.error(e.message,String(e.stack).split('\n').filter(v=>v.includes('test_ruler')).join(' '));process.exitCode=1});
