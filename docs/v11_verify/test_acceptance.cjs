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
       for(const m of ['first','review']){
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
     await pg.click('details summary');
     await validate(1);
     assert.deepEqual(errors,[]);assert.deepEqual(external,[]);
     console.log('OK',width,'E99 offline');
     await ctx.close();
   }
 }finally{await browser.close()}
})().catch(e=>{console.error(e);process.exitCode=1})
