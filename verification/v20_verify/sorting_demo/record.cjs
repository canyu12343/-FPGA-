'use strict';
// Capture only the synthetic offline examples. No desktop capture, server or hardware.
const {chromium}=require('playwright');
const sharp=require('sharp');
const assert=require('node:assert/strict');
const path=require('node:path');
const fs=require('node:fs');
const {pathToFileURL}=require('node:url');
const root=path.resolve(__dirname,'../../..');
const dir=path.join(root,'.sim_out/v20');
const html=pathToFileURL(path.join(root,'software/sorting_demo/index.html')).href;
const dest=path.join(dir,'sort-five.gif');
const counts=['all','A','B','C','R'];
const expected=[[1,1,0,0,0],[2,1,1,0,0],[3,1,1,1,0],[4,1,1,1,1],[5,1,1,1,2]];
(async()=>{
  sharp.concurrency(1);sharp.cache(false);
  fs.mkdirSync(dir,{recursive:true});
  const browser=await chromium.launch({channel:'msedge',headless:true,args:[
    '--disable-extensions','--disable-background-networking','--disable-component-update',
    '--disable-gpu','--no-first-run','--no-default-browser-check','--renderer-process-limit=1']});
  const delay=[],shots=[];
  try{
    const ctx=await browser.newContext({viewport:{width:1400,height:870},deviceScaleFactor:.7,
      reducedMotion:'no-preference',offline:true,serviceWorkers:'block',acceptDownloads:false});
    const p=await ctx.newPage();
    await p.clock.install({time:new Date('2026-12-30T00:00:00Z')});
    await p.clock.pauseAt(new Date('2026-12-30T00:00:05Z'));
    await p.goto(html);
    await p.evaluate(()=>document.getElementById('queue').click());
    let last=0;
    for(let i=0;i<5;i++){
      for(const [ms,hold] of [[32,430],[400,140],[650,120],[870,160],[1160,130],
                               [1400,120],[1700,120],[1900,110],[2070,100],[2300,740]]){
        const t=2960*i+ms;
        await p.clock.runFor(t-last);last=t;
        shots.push(await p.screenshot({type:'png',timeout:4000}));
        delay.push(hold);
      }
      const v=await p.evaluate(keys=>keys.map(k=>Number(document.getElementById('count-'+k).textContent)),counts);
      assert.deepEqual(v,expected[i]);
    }
  }finally{await browser.close()}
  delay[delay.length-1]=1650;
  const {width:w,height:h}=await sharp(shots[0]).metadata();
  const n=shots.length;
  const pixels=Buffer.allocUnsafe(w*h*4*n);
  for(let j=0;j<n;j++){
    const frame=await sharp(shots[j]).ensureAlpha().raw().toBuffer();
    assert.equal(frame.length,w*h*4);
    frame.copy(pixels,j*frame.length);
  }
  await sharp(pixels,{raw:{width:w,height:h*n,channels:4,pageHeight:h}})
    .gif({loop:0,delay,effort:3,dither:0,colours:112,keepDuplicateFrames:true,interFrameMaxError:6}).toFile(dest);
  const info=await sharp(dest,{animated:true}).metadata();
  assert.equal(info.pages,n);assert.equal(info.pageHeight,h);
  console.log('PASS',w,h,n,'frames',fs.statSync(dest).size,'bytes',dest);
})().catch(e=>{console.error(e);process.exitCode=1});
