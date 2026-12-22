// Assert the photograph-free report works offline, without recording any screenshots.
'use strict';
const {chromium}=require('playwright'),path=require('node:path');
const {pathToFileURL}=require('node:url');
const assert=require('node:assert/strict');
const name=process.argv[2];
assert.match(name,/^review_board_\d{8}_\d{6}_\d{6}$/);
const file=pathToFileURL(path.resolve(__dirname,'../../board_test_kit/results_v11',name,'index.html')).href;
(async()=>{
 const browser=await chromium.launch({channel:'msedge',headless:true});
 try{
   for(const width of [1440,970,800,390,360]){
     const ctx=await browser.newContext({viewport:{width,height:920},colorScheme:width===970?'dark':'light'});
     const pg=await ctx.newPage(),errors=[],external=[];
     pg.setDefaultTimeout(9000);
     pg.on('pageerror',e=>errors.push(e.message));
     pg.on('request',r=>{if(r.url()!==file)external.push(r.resourceType())});
     await pg.goto(file);
     assert.deepEqual(errors,[]);
     const check=()=>pg.evaluate(()=>({
       overflow:document.documentElement.scrollWidth>innerWidth+1,
       invalid:/NaN|undefined|Infinity|\[object Object\]/.test(document.body.innerText),
       mesh:document.querySelectorAll('#wire polygon').length,
       bad:Array.from(document.querySelectorAll('#wire svg text')).some(el=>{
         const r=el.getBoundingClientRect(),p=el.closest('#wire').getBoundingClientRect();
         return r.left<p.left-2||r.top<p.top-2||r.right>p.right+2||r.bottom>p.bottom+2;
       })
     }));
     const validate=async n=>{
       const q=await check();
       assert.deepEqual(q,{overflow:false,invalid:false,mesh:n,bad:false},width+' '+JSON.stringify(q));
     };
     assert.equal(await pg.locator('#ledger article').count(),4);
     assert.equal(await pg.locator('#clockBody tr').count(),5);
     assert.equal(await pg.locator('#flow tr').count(),8);
     assert.equal(await pg.locator('#clockHead th').count(),1+await pg.evaluate(()=>data.seeds.length));
     await validate(3);
     for(const [code,total] of [['measured',10],['earlier',11]]){
       await pg.click('[data-set='+code+']');
       assert.equal(await pg.locator('.band button').count(),total);
       for(const m of ['first','review','walls','support']){
         await pg.click('[data-method='+m+']');
         const ids=width===1440||width===360?Array.from({length:total},(_,i)=>i):[0,total-1];
         for(const i of ids){
           const r=await pg.evaluate(i=>{
             const b=document.querySelectorAll('.band button')[i];b.click();
             return [current[algorithm]!=null,current[algorithm]?.pass3,document.querySelector('#verdict').textContent];
           },i);
           await validate(r[0]?3:0);
           assert.equal(r[2],!r[0]?'本组拒测':r[1]?'三边均达标':'三边未全达标');
         }
       }
     }
     await pg.click('[data-set=desk]');
     await validate(1);
     assert.equal(await pg.locator('#summary tbody tr').count(),5);
     assert(!await pg.isVisible('#fit'));
     for(const k of ['measured','earlier']){
       await pg.selectOption('#scoreAt',k);
       assert.equal(await pg.locator('#matrix tr').count(),4);
       await pg.click('[data-study=support]');
       assert.equal(await pg.evaluate(()=>phase),k);await validate(3);
     }
     const sweep=await pg.evaluate(all=>{
       const ans={accepted:0,refused:0,total:0,caption:0};
       const cases=all?Object.keys(rec.lookup).map(k=>k.split('.').map(Number)):rec.examples;
       for(const ids of cases){
         selectTriple(ids.slice().reverse());
         const state=rec.lookup[ids.join('.')].state;
         const visible=document.querySelectorAll('#single tr').length===4;
         if(state==='accepted'&&visible)ans.accepted++;
         else if(state!=='accepted'&&!visible)ans.refused++;
         if(document.getElementById('consensus').textContent===(visible?'可汇总三边':'三次尺寸不一致')||state==='similar_pose')ans.caption++;
         ans.total++;
       }
       return ans;
     },width===1440);
     assert.equal(sweep.accepted,34);
     assert.equal(sweep.total,width===1440?969:34);
     assert.equal(sweep.total,sweep.accepted+sweep.refused);
     assert.equal(sweep.caption,sweep.total);
     await pg.evaluate(()=>selectTriple([0,1,21]));
     assert.equal(await pg.locator('#consensus').textContent(),'含空场');
     await pg.evaluate(()=>selectTriple([0,1,1]));
     assert.equal(await pg.locator('#consensus').textContent(),'观测重复');
     assert.equal(await pg.locator('#single tr').count(),3);
     await pg.click('#testDeny');await validate(3);
     await pg.click('#tourCase');await validate(3);
     assert.equal(await pg.locator('#single tr').count(),4);
     await pg.locator('[data-visit]').first().click();
     assert.equal(await pg.evaluate(()=>algorithm),'review');
     await validate(3);
     await pg.click('[data-set=desk]');
     await pg.click('details summary');
     await validate(1);
     const stressReport=await pg.evaluate(()=>{
       const all=[...document.querySelectorAll('[data-run]')];
       const report={n:all.length,repaired:0,ok:0,miss:0,order:true};
       for (const [i,item] of all.entries()){
         item.click();
         if(!document.querySelector('#stressId').textContent.startsWith('#'+String(i).padStart(2,'0'))||
            document.querySelectorAll('[data-run][aria-pressed=true]').length!==1||
            item.getAttribute('aria-pressed')!=='true'||
            document.querySelectorAll('#stressCells tbody tr').length!==(i<40?6:2)||
            /NaN|undefined|Infinity|\[object Object\]/.test(document.querySelector('.stressWrap').innerText)||
            document.documentElement.scrollWidth>innerWidth+1)report.order=false;
         report.repaired+=Number(item.classList.contains('repair'));
         report.ok+=Number(item.classList.contains('pass'));
         report.miss+=Number(item.classList.contains('off'));
       }
       return report;
     });
     assert.deepEqual(stressReport,{n:64,repaired:2,ok:15,miss:7,order:true});
     await pg.click('[data-run="44"]');
     assert((await pg.locator('#stressCause').textContent()).includes('已撤回'));
     await validate(1);
     assert.deepEqual(errors,[]);assert.deepEqual(external,[]);
     console.log('OK',width,'E99 offline');
     await ctx.close();
   }
 }finally{await browser.close()}
})().catch(e=>{console.error(e);process.exitCode=1})
