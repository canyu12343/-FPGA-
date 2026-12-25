// Exercise only the independent synthetic server. No control of a running tab.
'use strict';
const {chromium}=require('playwright'),assert=require('node:assert/strict');
const origin=process.argv[2];
assert.match(origin,/^http:\/\/127\.0\.0\.1:\d{4,5}$/);
assert(new URL(origin).port!=='18613'&&process.argv[3]==='--synthetic');
(async()=>{
  const browser=await chromium.launch({channel:'msedge',headless:true,
    args:['--disable-background-networking','--disable-sync','--disable-extensions']});
  try{
    const p=await browser.newPage({viewport:{width:1536,height:860}});
    const errors=[];
    p.on('pageerror',err=>errors.push(err.message));
    await p.goto(origin+'/?carton=1');
    await p.waitForFunction(()=>document.body.dataset.test==='sides'&&online&&shown?.m?.shots?.carton);
    const count=await p.evaluate(async()=>{
      const count=[0,0,0,0],start=performance.now();
      let prior=null;
      while(Math.min(...count)<12&&performance.now()-start<17000){
        await new Promise(done=>requestAnimationFrame(done));
        if(!online||!shown||shown.m.key===prior)continue;
        const m=shown.m,v=parcelNow(m),k=Math.floor(m.frame.id/33)%4;
        prior=m.key;
        if(!v||!$('modelId').textContent.startsWith('#'+m.frame.id))throw Error('frame changed');
        const full=k===0||k===3;
        if(full!==!!v.box||['len','wid','hei','vol','distance'].some(x=>($(x).textContent!=='—')!==full))
          throw Error('stale metrics');
        if(k===0&&(v.proposal!=='independent_side'||!$('modelId').textContent.includes('侧棱与顶面复核')))
          throw Error('no complete witness');
        if(k===1){
          if(!v.side_witness||$('fitState').textContent!=='已测侧面'||!$('modelId').textContent.includes('侧面跨度'))
            throw Error('partial side');
          const bad=structuredClone(m.shots.carton);
          bad.side_witness.height+=10;
          let invalid=false;
          try{parcelNow({...m,shots:{carton:bad}});}catch{invalid=true;}
          if(!invalid)throw Error('unbound span');
        }
        if(k===2&&v.side_witness)throw Error('false side');
        count[k]++;
      }
      return count;
    });
    assert.deepEqual(errors,[]);
    assert(Math.min(...count)>=12,JSON.stringify(count));
    console.log('PASS solid, visible side, paper decoy and direct redraw',count);
  }finally{await browser.close();}
})().catch(e=>{console.error(e.message);process.exitCode=1;});
