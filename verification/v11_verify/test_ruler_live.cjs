// Receive and solve in the actual browser session. Return only instrument
// counters, logical state and observed distances, never camera buffers.
'use strict';
const assert=require('node:assert/strict');

module.exports=async function trial(page,url,decoder,rate){
 await page.goto(url+'/?verify='+decoder);
 await page.waitForFunction(()=>window.studioStatus&&studioStatus().chipCount>0,null,{timeout:35000});
 const before=await rate(page,decoder+'_receiving');
 const active=()=>page.evaluate(()=>studioStatus());
 const hud=()=>page.evaluate(()=>{
    const id=k=>document.getElementById('ru'+k);
    return {status:id('Flag').textContent,bound:id('Source').textContent,
      count:parseInt(id('Step').textContent,10),result:[...id('Value').querySelectorAll('b')].map(u=>u.textContent),
      label:id('Label').textContent,note:id('Prompt').textContent.slice(0,72),
      projection:!id('Toggle').hidden};
 });
 const ready=()=>page.waitForFunction(()=>document.getElementById('ruler').open&&
           !document.getElementById('ruNew').disabled,null,{timeout:34000});
 const click=async id=>{
   await page.locator('#'+id).click();await ready();return hud();
 };
 const initial=await active();
 assert(!initial.archive&&initial.source==='hardware'&&initial.epoch===99&&before.n>1);
 let status=await click('assisted');
 for(let k=0;k<3&&status.status==='未取景';k++){
   console.log('freeze unavailable',status.note);
   await page.waitForTimeout(900);
   status=await click('ruNew');
 }
 console.log('lock',status.bound,status.note);
 if(status.status!=='待核对'){
   await page.click('#ruClose');return false;
 }
 const frames=status.bound.match(/#([0-9]+) 至 #([0-9]+) · E99/);
 assert(frames&&((+frames[2]-frames[1])>>>0)===7);
 let measured=0;
 for(const kind of ['face','corner']){
    await page.click('[data-ruler="'+kind+'"]');
    let state=await click('ruHint');
    if(state.count!==4){
      console.log('no suggestion',kind,state.note);
      assert(!state.projection&&state.result.length===0);continue;
    }
    state=await click('ruMeasure');
    assert.equal(state.bound,status.bound);
    console.log('measurement',kind,JSON.stringify(state));
    if(!state.projection){
       assert.equal(state.result.length,0);continue;
    }
    assert.equal(state.status,'辅助结果');
    assert.equal(state.result.length,kind==='face'?4:5);
    if(kind==='face')assert.match(state.label,/单面/);
    else assert.match(state.label,/三维/);
    await page.locator('#ruToggle').click();
    assert.match(await page.locator('#ruCoord').textContent(),/右目/);
    assert(await page.locator('#ruMeasure').isDisabled());
    await page.locator('#ruToggle').click();
    assert.deepEqual((await hud()).result,state.result);
    measured++;
 }
 const rx=page.waitForResponse(r=>r.url().endsWith('/ruler/release'));
 await page.click('#ruClose');
 assert((await rx).ok());
 await page.waitForFunction(frame=>{
    const s=studioStatus(),gap=(s.id-frame)>>>0;
    return s.source==='hardware'&&s.chipFrame===s.id&&gap>0&&gap<2147483648&&!s.snapshot&&!s.frozen;
 },Number(frames[2]),{timeout:32000});
 const after=await rate(page,decoder+'_resumed');
 assert(after.n>1);
 console.log('verified fresh exposure after release, accepted modes',measured);
 return measured>0;
};
