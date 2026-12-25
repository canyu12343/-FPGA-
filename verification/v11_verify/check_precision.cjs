'use strict';
const {chromium}=require('playwright'),assert=require('node:assert/strict');
const origin=process.argv[2];
assert.match(origin,/^http:\/\/127\.0\.0\.1:\d{4,5}$/);
assert.notEqual(new URL(origin).port,'18613');
(async()=>{
  const browser=await chromium.launch({channel:'msedge',headless:true,
    args:['--disable-background-networking','--disable-sync','--disable-extensions']});
  try{
    const page=await browser.newPage({viewport:{width:1440,height:975}});
    const errors=[];
    page.on('pageerror',e=>errors.push(e.message));
    await page.goto(origin);
    await page.waitForFunction(()=>online&&document.body.dataset.test==='precision');
    assert(await page.isVisible('#line8'));
    await page.click('#line8');
    await page.waitForFunction(()=>!pending&&$('staticNote').textContent.length>0);
    const result=await page.evaluate(()=>{
      const b=shown.m.shots?.rigid;
      const rejects=[];
      if(b){
        for(const fn of [
          p=>p.consensus.checks[0].exterior[0].near=15,
          p=>p.consensus.samples[2].tick=p.consensus.samples[1].tick,
          p=>p.consensus.vertex_px=20,
          p=>p.consensus.independent[1].converged=false,
          p=>p.consensus.checks[2].depth_proof.trusted=0,
          p=>p.frame.crc=~p.frame.crc
        ]){
          const s=structuredClone(b);
          fn(s);
          rejects.push(!confirmedOptics(shown.m,s));
        }
      }
      return {paused,id:shown.m.frame,mode:viewMode,key:shown.m.key,source:b?.key,
        disabled:$('line8').disabled,note:$('staticNote').textContent,header:$('modelId').textContent,
        state:$('fitState').textContent,volume:$('vol').textContent,count:b?.consensus.samples.length,
        engine:b?.engine,end:b?.consensus.samples.at(-1),rejects};
    });
    console.log(result);
    assert(result.paused&&result.disabled);
    assert.equal(result.engine,'binocular_lines');
    assert.deepEqual(result.end,result.id);
    assert.equal(result.key,result.source);
    assert.equal(result.mode,6);
    assert.equal(result.count,8);
    assert.ok(Number(result.volume)>0);
    assert.match(result.state,/轮廓/);
    assert.match(result.note,/首末帧视差通过/);
    assert.match(result.header,/末帧点读/);
    assert.equal(result.rejects.length,6);
    assert(result.rejects.every(Boolean));
    await page.click('#freeze');
    await page.waitForFunction(()=>!paused&&online&&!$('line8').disabled&&shown.m.source==='live');
    // Synthesize lost evidence, not a fresh success or a held measurement.
    await page.route('**/static8',r=>r.fulfill({status:200,json:{ok:false,why:'blocked_end'}}));
    await page.click('#line8');
    await page.waitForFunction(()=>!pending&&$('staticNote').textContent.includes('侧边'));
    assert(await page.evaluate(()=>!paused&&shown.m.source==='live'&&!shown.m.shots.rigid?.box&&
      $('vol').textContent==='—'&&$('len').textContent==='—'));
    assert.deepEqual(errors,[]);
    console.log('PASS independent page, rejected evidence and no latent dimensions');
  }finally{await browser.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
