// Inspect browser buffers in RAM. No screenshots or saved sensor output.
'use strict';
const {chromium}=require('playwright'), assert=require('node:assert/strict');
const base=process.argv[2],fixture=process.argv[3]==='--synthetic';
assert.match(base,/^http:\/\/127\.0\.0\.1:\d{4,5}$/);
assert(fixture?new URL(base).port!=='18613':
       process.argv[3]==='--physical'&&base==='http://127.0.0.1:18613');
(async()=>{
  const browser=await chromium.launch({channel:'msedge',headless:true,
    args:['--disable-background-networking','--disable-sync','--disable-extensions']});
  try{
    const page=await browser.newPage({viewport:{width:1540,height:900}}),issues=[];
    page.on('pageerror',e=>issues.push(e.message));
    await page.goto(base);
    await page.waitForFunction(()=>online&&shown&&shown.m.frame.epoch===98);
    assert.equal(await page.evaluate(()=>document.body.dataset.test==='axial'),fixture);
    await page.click('#freeze');
    const proof=await page.evaluate(async verifyMeta=>{
      if(!paused||viewMode!==4||quality!==1)throw Error("freeze");
      const s=shown,p=s.p,used=[],m=s.m;
      const valid=(q,c)=>q>0&&q<6144&&(c&18)===2;
      for(const [mode,required] of [[1,64],[2,192],[3,65],[0,0]]){
        if(s!==shown||quality!==mode)throw Error('mode change or stale');
        let n=0;
        for(let i=0,k=4;i<N;i++,k+=7){
          const q=p[k]|(p[k+1]<<8),c=p[k+2];
          const keep=valid(q,c)&&(c&required)===required;
          if(heat[i]!==((keep?depth[q]:bg)>>>0))throw Error('depth mask drift');
          if(keep)n++;
        }
        used.push(n);
        if(mode===3){
          if(!$('quality').textContent.includes('双轴'))throw Error("title");
          for(const q of [0,1,64,6143,6144,65535])for(let c=0;c<256;c++){
            if(visibleCode(q,c)!==(valid(q,c)&&(c&65)===65))throw Error('confidence byte');
          }
        }
        $('quality').click();
      }
      if(quality!==1||!used[2]||used[2]>used[0]||used[0]>used[3])throw Error('coverage');
      if(verifyMeta){
        for(const [epoch,layout] of [[97,m.confidence_layout],[98,null],[98,'other'],[99,m.confidence_layout]]){
          const invalid={...m,frame:{...m.frame,epoch},confidence_layout:layout};
          const h=new TextEncoder().encode(JSON.stringify(invalid)),len=new Uint32Array([h.length]);
          let bad=false;
          try{await unpack(new Response(new Blob([len,h,p])));}
          catch(e){if(e.message==='frame metadata')bad=true;else throw e;}
          if(!bad)throw Error('incompatible old bit accepted');
        }
      }
      $('quality').click();$('quality').click();
      let a=null,b=null;
      for(let i=0,k=4;i<N;i++,k+=7){
        const q=p[k]|(p[k+1]<<8),c=p[k+2];
        if(!valid(q,c))continue;
        if(!a&&(c&65)===65)a=[i%640,Math.floor(i/640)];
        if(!b&&!(c&1))b=[i%640,Math.floor(i/640)];
        if(a&&b)break;
      }
      if(!a||!b)throw Error('no mixed pair');
      selected=point(...a,s);
      readings();
      if(!$('guide').textContent.includes('双轴支持'))throw Error('picked supported');
      $('caliper').click();
      selected=point(...b,s);
      readings();
      if(!segment||!$('guide').textContent.includes('双轴未通过')||
         $('lineNote').dataset.confirmed!=='0'||!$('lineSupport').textContent.includes('缺少双轴支持')||
         !$('lineLength').textContent.includes('未核实'))throw Error('unconfirmed endpoints');
      $('caliper').click();
      return {id:m.frame.id,used};
    },fixture);
    await page.click('nav [data-view="6"]');
    const cloud=await page.evaluate(()=>{
      if(viewMode!==6||quality!==3)throw Error('cloud lost filter');
      const get=()=>heat.reduce((s,v)=>s+(v!==(bg>>>0)),0);
      const before=get(),a=spinY;
      spinY+=.25;draw();const turned=get();spinY=a;draw();
      const p=shown.p,c=shown.m.cam,expected=new Float32Array(N);
      expected.fill(Infinity);
      const ca=Math.cos(spinY),sa=Math.sin(spinY),cb=Math.cos(spinX),sb=Math.sin(spinX);
      let total=0;
      for(let y=0;y<480;y+=3)for(let x=0;x<640;x+=3){
        const j=7*(y*640+x),q=p[j+4]|(p[j+5]<<8);
        if(q<=0||q>=6144||(p[j+6]&83)!==67)continue;
        const z=c.fx*c.baseline_mm/(q/64-c.d_cx);
        if(z>4500)continue;
        const a=(x-c.cx)*z/c.fx,b=(y-c.cy)*z/c.fy;
        const h=ca*(z-850)-sa*a;
        const u=Math.round(320+panX+600*zoom/850*(ca*a+sa*(z-850)));
        const v=Math.round(240+panY+600*zoom/850*(cb*b-sb*h));
        if(u<0||u>=639||v<0||v>=479)continue;
        total++;
        for(const i of [v*640+u,v*640+u+1,(v+1)*640+u,(v+1)*640+u+1])
          expected[i]=Math.min(expected[i],sb*b+cb*h);
      }
      for(let i=0;i<N;i++){
        if(!Number.isFinite(expected[i])&&expected[i]===zbuf[i])continue;
        if(!Number.isFinite(zbuf[i])||Math.abs(expected[i]-zbuf[i])>.001)throw Error('cloud mismatch');
      }
      if(!total||!before||!turned||!$('hint').textContent.includes(total+' 个投影点'))throw Error('projection');
      return {total,before,turned};
    });
    assert.deepEqual(issues,[]);
    console.log('PASS E98',JSON.stringify({proof,cloud,fixture}));
  }finally{await browser.close();}
})().catch(e=>{console.error(e);process.exit(1);});
