'use strict';
// No camera. TTL and renderer checks on an ephemeral test server only.
const {chromium}=require('playwright'),assert=require('node:assert/strict');
const origin=process.argv[2];
assert.match(origin,/^http:\/\/127\.0\.0\.1:\d{4,5}$/);
assert.notEqual(new URL(origin).port,'18613');
(async()=>{
  const browser=await chromium.launch({channel:'msedge',headless:true,
    args:['--disable-background-networking','--disable-sync','--disable-extensions']});
  try {
    const page=await browser.newPage({viewport:{width:1440,height:900}});
    const errors=[];
    page.on('pageerror',e=>errors.push(e.message));
    await page.goto(origin);
    await page.waitForFunction(()=>online&&document.body.dataset.test==='tracker');
    assert.equal(await page.evaluate(()=>$('tracker').hidden),true);
    const invalid=await page.evaluate(async()=>{
      const a=await fetch('/follow',{method:'POST',headers:{'X-Observation':'no'}});
      const b=await fetch('/follow',{method:'POST',headers:{'X-OmniStereo':'osc9-v11','X-Observation':'no'}});
      const c=await fetch('/follow',{method:'POST',headers:{'X-OmniStereo':'osc9-v11'},body:'{"dimensions":[]}'});
      return [a.status,(await b.json()).ok,c.status];
    });
    assert.deepEqual(invalid,[403,false,403]);
    await page.click('#bench summary');
    await page.click('#empty');
    await page.waitForFunction(()=>!pending&&benchKey.length>0);
    await page.waitForTimeout(410);
    await page.click('#parcel');
    await page.waitForFunction(()=>!pending);
    const initial=await page.evaluate(()=>({offer:!!shown?.m.track_offer,id:shown?.m.frame.id,
        reason:shown?.m.cannot_follow,paused,bench:$('benchNote').textContent,
        dims:['len','wid','hei'].map(k=>$(k).textContent)}));
    console.log('initial',initial);
    assert(initial.offer&&initial.paused);
    assert(await page.locator('#remeasure').isVisible());
    assert(await page.evaluate(()=>shown.m.can_remeasure));
    await page.click('#remeasure');
    await page.waitForFunction(()=>!paused&&!!shown?.m.shots.track,{},{timeout:4000});
    const track=await page.evaluate(async()=>{
      const begin=performance.now(),detected=new Map();
      let failed=0,stale=0,unbound=0;
      while(performance.now()-begin<4100){
        if(shown?.m.tracking?.phase==='lost')break;
        if(shown){
          const m=shown.m,b=m.shots.track;
          if(b){
            detected.set(m.key,{key:m.key,aligned:m.frame.id===b.frame.id&&m.key===b.key&&
                b.frame.crc===m.frame.crc&&b.frame.tick===m.frame.tick,source:b.source_frame.id,
                dims:['len','wid','hei'].map(k=>$(k).textContent),x:b.box.xyz[0],
                note:$('fitState').textContent,age:b.host_ms,reference:b.inherited_dimensions,mode:b.label,proof:b.depth_proof?.cells,full:b.box.dims});
            try{followNow({...m,key:'unrelated'});failed++}catch(e){}
            try{followNow({...m,tracking:{...m.tracking,mode:'pose'}});failed++}catch(e){}
          }else {if($('len').textContent!=='—')stale++; if(m.tracking?.phase==='pending')unbound++;}
        }
        await wait(7);
      }
      const rows=Array.from(detected.values()),x=rows.map(v=>v.x);
      return {frames:rows.length,unbound,motion:Math.max(...x)-Math.min(...x),failed,stale,
        valid:rows.every(v=>v.aligned&&v.reference===false&&v.mode==='remeasured'&&v.proof>=4&&v.note.includes('重测')),
        single:new Set(rows.map(v=>JSON.stringify(v.full))).size===1,
        first:rows[0],last:rows.at(-1),phase:shown?.m.tracking?.phase};
    });
    console.log(track);
    assert(track.frames>=60&&track.unbound===0&&track.valid&&!track.single&&track.failed===0&&track.stale===0);
    assert.equal(track.first.source,initial.id);
    assert.equal(track.first.reference,false);
    assert(track.motion>4.);
    await page.waitForFunction(()=>shown?.m.tracking?.phase==='lost',{},{timeout:3600});
    await page.waitForTimeout(400);
    assert(await page.evaluate(()=>!shown?.m.shots.track&&!shown.m.shots.rigid&&
       ['len','wid','hei','vol','distance'].every(k=>$(k).textContent==='—')));
    await page.click('#tracking');
    await page.waitForFunction(()=>online&&!shown?.m.tracking&&$('tracker').hidden);
    assert.deepEqual(errors,[]);
    console.log('PASS verified seed, re-estimated spans, substitution, hard stop and release');
  }finally{await browser.close()}
})().catch(e=>{console.error(e.stack);process.exitCode=1});
