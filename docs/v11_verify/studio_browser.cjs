// Dedicated headless browser test. Route strictly to loopback, never record camera contents.
'use strict';
const assert = require('node:assert/strict');
const {chromium}=require('playwright');
const base='http://127.0.0.1:'+Number(process.argv[2]||18615);
const seconds=Number(process.argv[3]||24);
const include=process.argv[4]||'all';
const decoder=process.argv[5]||'main';
assert(['main','worker'].includes(decoder));
assert(Number.isInteger(seconds)&&seconds>0&&seconds<=900);
const problems=[];
async function open(ctx,path){
  const p=await ctx.newPage();
  p.on('pageerror',e=>problems.push(e.message.slice(0,200)));
  p.on('console',e=>{if(e.type()==='error')problems.push(e.text().slice(0,100))});
  await p.goto(base+path);
  await p.waitForFunction(()=>typeof studioStatus==='function');
  return p;
}
async function sample(p,ms){
  return p.evaluate(ms=>new Promise(resolve=>{
    const start=performance.now(),d0=studioStatus();
    let id=null,after=0,stale=0,point=0,n=0,face=0,skipped=0,crc=0,drift=0;
    let worst=0,t0=performance.now();
    function watch(){
      const t=performance.now(),now=studioStatus();
      if(!now.source){stale++}
      else if(now.id!==id){
        if(id!==null){
          skipped+=Math.max(0,now.id-id-1);
          if(now.id<=id)drift++;
          if(now.crc===crc)after++;
        }
        n++;id=now.id;crc=now.crc;
        point+=Number(now.points>0);face+=Number(now.plane);worst=Math.max(worst,t-t0);t0=t;
        if(now.keys!==[now.id.toString(16).padStart(8,'0'),now.keys?.split('-')[1],now.crc.toString(16).padStart(8,'0')].join('-'))drift++;
      }
      if(t-start<ms)return requestAnimationFrame(watch);
      resolve({seen:now.seen-d0.seen,presented:n,missedBetween:skipped,stale,point,face,repeatedCRC:after,
               wrong:drift,maxGapMs:+worst.toFixed(2),seconds:+((t-start)/1e3).toFixed(3),
               distinctHz:+(n*1e3/(t-start)).toFixed(3)});
    }
    requestAnimationFrame(watch);
  }),ms);
}
async function runLive(ctx){
  const p=await open(ctx,'/?verify='+decoder);
  await p.waitForFunction(()=>studioStatus().source==='hardware'&&studioStatus().plane);
  await p.waitForTimeout(600);
  const st=await sample(p,seconds*1000);
  const policy=await p.evaluate(()=>[studioStatus().threaded,studioStatus().verifyFailures]);
  console.log('LIVE',decoder,JSON.stringify(st),JSON.stringify(policy));
  assert.deepEqual(policy,[decoder==='worker',0]);
  assert(st.presented>2&&st.point>0&&st.wrong===0);
  if(include!=='live'){
    await p.click('[data-view="disp"]');
    await p.click('#palette');await p.click('[data-view="depth"]');
    await p.click('#hold');
    const a=await p.evaluate(()=>studioStatus());
    await p.waitForTimeout(220);
    assert(a.frozen&&a.id===(await p.evaluate(()=>studioStatus().id)));
    await p.click('#sensorImage',{position:{x:400,y:215}});
    await p.click('#sensorImage',{position:{x:415,y:225}});
    assert(a.id===(await p.evaluate(()=>studioStatus().id)));
    await p.click('#hold');
    await p.waitForFunction(old=>studioStatus().id>old,a.id);
    for(const key of ['right','raw','left'])await p.click('[data-view="'+key+'"]');
    if(await p.isVisible('[data-scene="axis"]')){
      await p.click('[data-scene="axis"]');
      await p.waitForFunction(()=>studioStatus().mode==='axis'&&[98,99].includes(studioStatus().epoch)&&studioStatus().points>0);
    }
    if((await p.evaluate(()=>studioStatus().epoch))===99){
      await p.click('[data-scene="xyz"]');
      await p.waitForFunction(()=>{
        const t=studioStatus();
        return t.mode==='xyz'&&t.points>0&&t.id===t.chipFrame&&t.chipCount>=t.chipSupport&&t.chipFilter&&
               t.chipSupport>=t.points&&t.chipMax<=.14;
      });
    }else{
      assert(!await p.isVisible('[data-scene="xyz"]'));
    }
    for(const key of ['full','shape','photo','focus']){
      await p.click('[data-scene="'+key+'"]');
      await p.waitForFunction(k=>studioStatus().mode===k,key);
    }
    assert(!await p.isVisible('#chipFilter'));
    const pos=await p.locator('#space').boundingBox();
    await p.mouse.move(pos.x+110,pos.y+90);await p.mouse.down();
    await p.mouse.move(pos.x+180,pos.y+159);await p.mouse.up();
    await p.mouse.wheel(0,120);await p.click('#reset');
    await p.click('#measure');
    await p.waitForFunction(()=>document.getElementById('measure').disabled===false,null,{timeout:29000});
    console.log('INSPECTION',await p.evaluate(()=>[studioStatus().type,studioStatus().snapshot,
      document.getElementById('notice').textContent]));
    const captured=await p.evaluate(()=>studioStatus());
    assert(captured.snapshot&&captured.source==='inspection');
    assert(['surface','solid'].includes(captured.type));
    await p.click('#return');
    await p.waitForFunction(()=>studioStatus().source==='hardware');
    await p.click('#help');assert(await p.locator('dialog').isVisible());await p.click('#dismiss');
    await p.click('#alignment');
    assert.equal(await p.textContent('#sheetTitle'),'双目自检');
    assert((await p.textContent('#sheetText')).includes('采集时差'));
    const cells=await p.locator('.dyGrid b').count();
    assert(cells===0||cells===24);
    console.log('OPTICAL_CELLS',cells);
    await p.click('#dismiss');
    // Two independent headless renderers. A second tab in the same
    // process may have an intentionally throttled animation clock.
    const second=await chromium.launch({channel:'msedge',headless:true,args:['--disable-background-networking']});
    try{
      const other=await second.newContext({viewport:{width:1366,height:768}});
      await other.route('**/*',r=>new URL(r.request().url()).origin===base?r.continue():r.abort());
      const extra=await open(other,'/?cloud=1&verify='+decoder);
      await extra.waitForFunction(()=>studioStatus().source==='hardware'&&studioStatus().points>0);
      await extra.waitForTimeout(600);
      const duo=await Promise.all([p,extra].map(t=>sample(t,Math.min(seconds*1000,20000))));
      console.log('DUAL',JSON.stringify(duo));
      assert(duo.every(z=>!z.wrong&&z.point>0&&z.presented>2));
      await extra.close();
    }finally{await second.close()}
  }
  await p.close();
}
async function history(ctx){
  const p=await open(ctx,'/?review=1');
  await p.waitForFunction(()=>studioStatus().source==='development',null,{timeout:125000});
  const hasReview=await p.locator('#sixFit').isVisible();
  const inventory=new Set(),counts={prior:0,next:0,joint:0,combined:0,review:0,applied:0,photo:0,planned:0,withheld:0};
  for(const tier of ['500','1000','2000','3000','0']){
    await p.click('[data-tier="'+tier+'"]');
    const size=await p.locator('#caseList option').count();
    for(let j=0;j<size;j++){
      if(j)await p.selectOption('#caseList',String(j));
      await p.waitForFunction(done=>studioStatus().source==='development'&&!done.includes(studioStatus().caseIndex)&&
          !document.getElementById('new').disabled,[...inventory]);
      const status=await p.evaluate(()=>studioStatus());
      assert(status.archive&&status.source==='development');
      inventory.add(status.caseIndex);
      if(status.cube)counts.next++;
      await p.click('#pack');
      const snap=await p.locator('.packing').getAttribute('data-result');
      if(status.cube){
        assert(['A','B','C','none'].includes(snap));
        assert.equal(await p.locator('.packChoice').count(),3);counts.planned++;
      }else{
        assert.equal(snap,'withheld');assert.equal(await p.locator('.packChoice').count(),0);
        counts.withheld++;
      }
      await p.click('#dismiss');
      await p.click('#old');
      const older=await p.evaluate(()=>studioStatus());
      assert(older.caseIndex===status.caseIndex&&older.source==='development');
      if(older.cube)counts.prior++;
      for(const method of ['joint','combined',...(hasReview?['review']:[]),'auto']){
        await p.click('[data-fit="'+method+'"]');
        const item=await p.evaluate(()=>studioStatus());
        assert.equal(item.method,method); assert.equal(item.caseIndex,status.caseIndex);
        if(method!=='auto'&&item.cube)counts[method]++;
        if(method==='review'&&item.cube){
          const title=await p.locator('#modelTitle').textContent();
          assert(['六面复核','保留初始解'].includes(title));
          if(title==='六面复核')counts.applied++;
        }
        if(tier==='0')assert(!item.cube);
      }
      if(status.cube){
        await p.click('[data-scene="photo"]');
        const faces=await p.evaluate(()=>+document.getElementById('space').dataset.faces);
        assert(faces>=0&&faces<=3);
        if(faces)counts.photo++;
        await p.click('[data-scene="focus"]');
      }
      if(tier==='0')assert(!status.cube&&!older.cube);
    }
  }
  await p.click('#compare');
  assert.equal(await p.locator('dialog table').count(),2);
  await p.click('#dismiss');
  console.log('DEVELOPMENT',inventory.size,counts);
  assert.equal(inventory.size,27);assert(counts.photo>=12);
  assert.equal(counts.planned,19);assert.equal(counts.withheld,8);
  if(hasReview){assert.equal(counts.review,19);assert.equal(counts.applied,18)}
  assert.equal(counts.joint,19);assert.equal(counts.combined,19);
  assert.equal(counts.next,19);assert.equal(counts.prior,10);
  if(!await p.locator('#live').isDisabled()){
    await p.click('#live');await p.waitForFunction(()=>studioStatus().source==='hardware');
  }
  await p.close();
}
(async()=>{
  const browser=await chromium.launch({channel:'msedge',headless:true,args:['--disable-background-networking']});
  try{
    const ctx=await browser.newContext({viewport:{width:1440,height:900}});
    await ctx.route('**/*',r=>new URL(r.request().url()).origin===base?r.continue():r.abort());
    if(include!=='archive')await runLive(ctx);
    if(include==='all'||include==='archive')await history(ctx);
    await ctx.close();
    assert.deepEqual(problems,[]);
    console.log('PASS browser');
  }catch(e){console.error(problems.slice(0,6));throw e}
  finally{await browser.close()}
})().catch(e=>{console.error(e);process.exitCode=1});
