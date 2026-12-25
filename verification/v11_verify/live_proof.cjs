// Read the application's own counters and text in a separate, headless context.
// Never take screenshots, record traffic payloads, save images or open the desktop.
'use strict';
const assert=require('node:assert/strict');
const {chromium}=require('playwright');
const port=Number(process.argv[2]||18615);
const N=Number(process.argv[3]||20);
assert(Number.isInteger(port)&&port>1023&&port<65536&&N>0&&N<=300);
const origin='http://127.0.0.1:'+port;
(async()=>{
 const b=await chromium.launch({channel:'msedge',headless:true});
 const errors=[];
 try{
  const ctx=await b.newContext({viewport:{width:1440,height:900}});
  await ctx.route('**/*',r=>new URL(r.request().url()).origin===origin?r.continue():r.abort());
  const pg=await ctx.newPage();
  pg.setDefaultTimeout(6000);
  pg.on('pageerror',e=>errors.push(e.name));
  await pg.goto(origin,{waitUntil:'domcontentloaded'});
  await pg.waitForFunction(()=>window.studioStatus?.().source==='hardware');
  let n=0,twin=0,without=0;
  for(let i=0;i<N;i++){
   const r=await pg.evaluate(()=>{
     const p=window.studioStatus();
     if(p.source!=='hardware')return null;
     document.querySelector('#chipCompare').click();
     const d=document.querySelector('.locationProof');
     return {id:p.id,exposure:Number(d?.dataset.exposure),crc:p.crc.toString(16).toUpperCase().padStart(8,'0'),
      hash:d?.querySelector('.checksum')?.innerText,views:d?.querySelectorAll('canvas').length,
      hit:d?.querySelector('p').innerText.includes('橙点在两眼的面内'),plane:p.plane};
   });
   if(!r){without++;await pg.waitForTimeout(120);continue}
   assert.equal(r.id,r.exposure);
   assert(r.hash.endsWith(r.crc)&&r.views===2);
   if(r.hit)twin++;
   n++;
   await pg.waitForTimeout(190);
   assert.equal(await pg.evaluate(()=>Number(document.querySelector('.locationProof').dataset.exposure)),r.id);
   await pg.evaluate(()=>document.getElementById('dismiss').click());
   await pg.waitForFunction(()=>!document.querySelector('.locationProof'));
   await pg.waitForFunction(id=>window.studioStatus().id!==id,r.id);
  }
  assert.deepEqual(errors,[]);
  assert(n>0);
  console.log('PASS same-exposure CRC + stereo review',JSON.stringify({n,twin,without}));
 }finally{await b.close()}
})().catch(e=>{console.error(e);process.exitCode=1});
