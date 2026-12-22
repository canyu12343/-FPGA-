// Local workstation only. No image capture, no frame extraction or export.
// Take two points on the existing viewport; the line is not a box dimension.
'use strict';
const assert=require('node:assert/strict'),{chromium}=require('playwright');
assert(process.argv.length===3&&process.argv[2]==='--physical');
(async()=>{
  const browser=await chromium.launch({channel:'msedge',headless:true,args:[
    '--disable-background-networking','--disable-extensions','--disable-sync'
  ]});
  try{
    const page=await browser.newPage({viewport:{width:1540,height:900}});
    const errors=[];
    page.on('pageerror',e=>errors.push(e.message));
    await page.goto('http://127.0.0.1:18613/',{waitUntil:'domcontentloaded'});
    await page.waitForFunction(()=>online&&shown?.m.source==='live'&&
        $('live').textContent==='硬件在线'&&!document.body.dataset.test);
    let last=-1,observed=0,estimated=0;
    const hit=async(x,y)=>{
      await page.locator('#main').scrollIntoViewIfNeeded();
      const b=await page.locator('#main').boundingBox();
      await page.mouse.click(b.x+(x+.5)*b.width/640,b.y+(y+.5)*b.height/480);
    };
    for(let i=0;i<8;i++){
      await page.waitForFunction(id=>online&&!paused&&shown?.m.frame.id!==id,last);
      await hit(285,225);
      const state=await page.evaluate(()=>({ok:!$('caliper').disabled,frozen:paused,frame:shown.m.frame.id}));
      assert(state.frozen&&state.frame!==last);
      last=state.frame;
      if(state.ok){
        await page.click('#caliper');await hit(358,226);
        const result=await page.evaluate(()=>{
          const f=shown.m;
          if(endpoint.exposure!==shown||!paused||!f.frame.cal||
             f.source!=='live'||$('lineNote').hidden)throw Error('not a physical lock');
          const face=planar?.length??null;
          if(planar){
            if(!pickedFace()||!$('faceLength').textContent.includes('推算')||
               !Number.isFinite(face)||!planar.support)throw Error('unsupported planar line');
          }
          if(!segment){
            if(Caliper.sample(shown.p,shown.m.cam,endpoint.a.x,endpoint.a.y)&&selected.xyz)
              throw Error('missing endpoint');
            return {status:'missing raw sample',face};
          }
          const points=[segment.first,segment.second].map(({x,y})=>{
            const k=7*(y*640+x);
            const q=shown.p[k+4]+shown.p[k+5]*256,c=f.cam;
            if(!q||q>=6144||(shown.p[k+6]&18)!==2)throw Error('not measured');
            const s=64*c.baseline_mm/(q-c.d_cx*64);
            return [(x-c.cx)*s,(y-c.cy)*s*c.fx/c.fy,c.fx*s];
          });
          const l=Math.sqrt(points[0].reduce((d,x,k)=>d+(points[1][k]-x)**2,0));
          if(Math.abs(l-segment.length)>1.e-7||
             !$('lineLength').textContent.endsWith('#'+f.frame.id))throw Error('not the same measure');
          return {status:'ok',face,len:segment.length,local:segment.fitted?.length??null};
        });
        if(result.status==='ok'||result.face!==null){
          await page.click('nav [data-view="6"]');
          assert.equal(await page.evaluate(()=>segment?.length),result.len);
          assert.equal(await page.evaluate(()=>planar?.length??null),result.face);
          await page.click('nav [data-view="4"]');
        }
        if(result.status==='ok')observed++;
        if(result.face!==null)estimated++;
        console.log(last,JSON.stringify(result));
      }else console.log(last,'no first sample');
      await page.click('#freeze');
      await page.waitForFunction(()=>!paused&&!endpoint&&!segment&&!planar&&$('lineNote').hidden);
    }
    assert.deepEqual(errors,[]);
    console.log('PASS numeric contract, line samples',observed,'projected',estimated,'of 8, no external ground truth');
  }finally{await browser.close();}
})().catch(e=>{console.error(e.message);process.exitCode=1;});
