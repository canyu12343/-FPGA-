// Synthetic localhost only. No screenshot, recording or camera access.
'use strict';
const assert=require('node:assert/strict'),{chromium}=require('playwright');
const url=process.argv[2];
assert.match(url,/^http:\/\/127\.0\.0\.1:\d{4,5}$/);
assert(process.argv[3]==='--synthetic'&&new URL(url).port!=='18613');
(async()=>{
 const browser=await chromium.launch({channel:'msedge',headless:true,
   args:['--disable-background-networking','--disable-sync','--disable-extensions']});
 try{
  const page=await browser.newPage({viewport:{width:1536,height:860}});
  const issues=[];
  page.on('pageerror',e=>issues.push(e.message));
  await page.goto(url);
  await page.waitForFunction(()=>online&&shown&&shown.m.shots.carton);
  const result=await page.evaluate(()=>{
    if(!cartons||viewMode!==2||document.body.dataset.test!=='carton')throw Error('mode');
    const src=shown,m=shown.m,z=parcelNow(m),checks=[];
    for(const k of ['id','tick','cal','epoch','crc','generation']){
      let bad=false;
      try{parcelNow({...m,shots:{carton:{...z,frame:{...z.frame,[k]:-1}}}});}
      catch(e){bad=e.message==='carton proof';}
      if(!bad)throw Error('accepted wrong frame '+k);
    }
    const clock=displayRates();
    function admit(id,ms,full,gen=0){
      const frame={...m.frame,id,generation:gen};
      const key=String(id);
      const packet={...m,key,frame,dim:false,loc_ok:true,loc_error:0,shots:{carton:{
        ...z,key,frame,reason:full?'verified_carton':'pending',face_support:80,
        box:full?{}:null,plane:{},surface:{found:true},depth_proof:{cells:5},lid:{rear_cells:2}
      }}};
      return clock.observe({m:packet},ms);
    }
    if(admit(0xfffffffe,0,true)||admit(0xffffffff,200,false)||admit(0xffffffff,510,true))throw Error('duplicate rate');
    const rate=admit(0,1000,true);
    if(rate.draw!==2||rate.fit!==1||admit(0xfffffffe,1100,true))throw Error('bad wrap or duplicate');
    const gap=admit(3,16000,false);
    if(gap.n!==1||gap.fit!==0||admit(4,16200,true,1)?.n!==2||admit(0,16400,true,2))throw Error('stale or crossed rate');
    clock.reset();
    for(let i=0;i<=450;i++){
      const t=admit(i,i*1000/30,i%3!==0);
      if(i===450&&(t.fit!==20||t.draw!==30||t.models!==300))throw Error('rate totals');
    }
    const signature=c=>{
      const p=c.getContext('2d').getImageData(0,0,640,480).data;
      let h=1,bright=0;
      for(let i=0;i<p.length;i+=44){h=Math.imul(h^p[i],16777619);bright+=p[i]>0;}
      return [h,bright];
    };
    for(const mode of [2,4,5,6]){
      show(src);change(mode);const start=main.getBoundingClientRect().y;
      const raw=signature(feeds[0]);
      erase(true);
      const screen=signature(main);
      if(online||shown||!holdSince||$('held').hidden||!$('none').hidden||
         !$('freeze').disabled||!$('inspect').disabled||!$('static8').disabled||
         ['len','wid','hei','vol','near','severity','distance','d','z','fitHz','hz'].some(k=>$(k).textContent!=='—'))
        throw Error('readings or actions survived a gap');
      if(screen[1]===0||!raw[1]||signature(feeds[0])[0]!==raw[0])throw Error('flash to black');
      erase(true);
      if(signature(main)[0]!==screen[0]||Math.abs(main.getBoundingClientRect().y-start)>.5)
        throw Error('layout or redraw');
      show(src);
      if(!online||holdSince||!$('held').hidden||shown!==src)throw Error('resume failed');
      checks.push([mode,screen[1]]);
    }
    erase(true);return checks;
  });
  await page.waitForFunction(()=>!holdSince&&!shown&&!$('none').hidden);
  assert(await page.evaluate(()=>!online&&$('len').textContent==='—'&&
    main.getContext('2d').getImageData(0,0,640,480).data.every((v,i)=>i%4===3||!v)));
  await page.click('#cartonMode');
  await page.waitForFunction(()=>!cartons&&online&&!shown.m.shots.carton);
  await page.click('#cartonMode');
  await page.waitForFunction(()=>cartons&&online&&!!shown.m.shots.carton);
  assert.deepEqual(issues,[]);
  console.log('PASS identity, four retained views, removal, restart, mode switch',result);
 }finally{await browser.close();}
})().catch(e=>{console.error(e.stack);process.exitCode=1;});
