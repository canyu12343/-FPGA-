// Archives only. Verify image colors against the original wire fields, not a screenshot.
'use strict';
const assert=require('node:assert/strict');
const {chromium}=require('playwright');
const base='http://127.0.0.1:'+Number(process.argv[2]);
const errors=[];

async function layout(page){
 for(const [width,height] of [[1920,1080],[1440,900],[1366,768],[1180,755],[1024,768],[981,710],[820,1100],[430,920],[390,844],[320,760]]){
  await page.setViewportSize({width,height});
  const report=await page.evaluate(()=>{
   const bar=document.querySelector('#heatBar'),s=document.querySelector('#heatScale');
   const screen=document.querySelector('#sensorImage'),rect=screen.getBoundingClientRect();
   const visible=n=>n.getBoundingClientRect().width>0;
   return [document.documentElement.scrollWidth-innerWidth,bar.scrollWidth-bar.clientWidth,
     s.scrollWidth-s.clientWidth,bar.getBoundingClientRect().top-rect.bottom,
     rect.width,rect.height,[...bar.children].filter(visible).length];
  });
  assert(report.slice(0,3).every(n=>n<2)&&report[3]>=-1&&report[4]>=260&&report[5]>170&&report[6]>=3,
       [width,height,report].join(' '));
 }
 await page.setViewportSize({width:1440,height:900});
}

async function test(){
 const browser=await chromium.launch({channel:'msedge',headless:true,args:[
   '--disable-background-networking','--no-first-run','--disable-sync','--disable-extensions',
   '--disable-component-update','--disable-default-apps']});
 try{
   const ctx=await browser.newContext({viewport:{width:1440,height:900},serviceWorkers:'block'});
   await ctx.route('**/*',r=>{
     const u=new URL(r.request().url());
     if(u.origin===base&&r.request().method()==='GET'&&!/^\/(live|record|measure)\b/.test(u.pathname))return r.continue();
     errors.push('unapproved request');return r.abort();
   });
   const p=await ctx.newPage();
   p.on('pageerror',e=>errors.push(String(e).slice(0,120)));
   await p.goto(base+'/?review=1');
   await p.waitForFunction(()=>window.studioStatus?.().source==='development',null,{timeout:80000});
   await p.click('[data-view=disp]');
   await p.click('#layers');
   await layout(p);
   const result=await p.evaluate(async()=>{
     const e=id=>document.getElementById(id);
     const click=id=>e(id).click(),attr=id=>e(id).getAttribute('aria-pressed');
     const test=(ok,s)=>{if(!ok)throw Error(s)};
     const id=studioStatus().caseIndex;
     const r=await fetch('/sample?n='+id,{headers:{'X-OmniStereo':'studio-v11'}});
     const data=FramePacket.decode(await r.arrayBuffer()),src=data.raw,cam=data.m.cam;
     const screen=e('sensorImage'),g=screen.getContext('2d');
     const pixels=()=>new Uint32Array(g.getImageData(0,0,640,480).data.buffer);
     const bar=()=>new Uint32Array(e('heatLegend').getContext('2d').getImageData(0,0,1024,1).data.buffer);
     const view=mode=>document.querySelector('[data-view='+mode+']').click();
     let checks=0,weak=null,strong=null;
     function verify(disp,strict){
       const rendered=pixels(),color=bar();
       let count=0;
       for(let i=0,k=0;i<rendered.length;i++,k+=7){
         const q=src[k+4]+256*src[k+5],c=src[k+6],d=q/64-cam.d_cx;
         const eligible=q>=1&&q<=6143&&(disp||d>0)&&(!strict||((c&2)&&(c&64)&&!(c&16)));
         const t=disp?q/6144:Math.log(3600*d/(cam.fx*cam.baseline_mm))/Math.log(18);
         const value=eligible?color[Math.min(1023,Math.max(0,Math.round(1023*t)))]:0xff18110c;
         if(rendered[i]!==value)throw Error('native color mismatch at '+i);
         count+=!!eligible;
         if(disp&&strict&&i%640>140&&i%640<460&&i>=160*640&&i<320*640){
           if(eligible&&strong===null)strong=i;
           if(!eligible&&d>0&&q<6144&&weak===null)weak=i;
         }
       }
       test(e('heatSummary').innerText==='着色 '+(count*100/rendered.length).toFixed(1)+'%','legend percentage');
       checks+=rendered.length;
       return count;
     }
     test(attr('heatFilter')==='true'&&attr('heatZoom')==='false','incorrect initial scale');
     const n=verify(true,true);
     click('heatFilter');const full=verify(true,false);
     test(full>n&&n>0,'missing strong filter');
     click('heatFilter');view('depth');verify(false,true);
     click('palette');verify(false,true);
     click('heatFilter');verify(false,false);click('heatFilter');
     test(strong!==null&&weak!==null,'missing probes');
     const touch=i=>{
       const r=screen.getBoundingClientRect(),s=Math.min(r.width/640,r.height/480);
       screen.dispatchEvent(new MouseEvent('click',{clientX:r.x+r.width/2+(i%640-319.5)*s,
                 clientY:r.y+r.height/2+(Math.floor(i/640)-239.5)*s,bubbles:true}));
     };
     touch(weak);test(e('probe').textContent.includes('未通过'),'low confidence pin');
     touch(strong);test(e('probe').textContent.includes('已选 A 点'),'original pin');
     const readout=e('probe').textContent;
     click('heatZoom');test(attr('heatZoom')==='true'&&e('heatZoom').title.includes('选点'),'focus source');
     const locked=e('heatScale').innerText;
     for(let i=0;i<3;i++)click('palette');
     test(locked===e('heatScale').innerText&&readout===e('probe').textContent,'changed geometry');
     view('disp');test(attr('heatZoom')==='true'&&e('heatNear').textContent.includes('px'),'units');
     click('clearProbe');click('heatZoom');verify(true,true);
     // Stand-alone reference, intentionally reverse the corner order too.
     const k0={fx:600,fy:600,cx:320,cy:240,baseline_mm:30,d_cx:0};
     const corners=Array.from({length:8},(_,i)=>[i&2?100:0,i&1?0:100,i&4?1100:1000]);
     for(const c of [corners,corners.slice().reverse()]){
       const h=Q6Heat.relief(k0,c);
       for(const [y,v] of [[240,100],[300,0],[330,-50]])
         test(Math.abs(h(320,y,18*64)-v)<1e-8,'height unit or sign');
       test(!Number.isFinite(h(320,240,0))&&!Number.isFinite(h(320,240,6144)),'invalid q');
     }
     test(Q6Heat.relief(k0,null)===null&&Q6Heat.relief(k0,corners.map(([x,y,z])=>[y,x,z]))===null,'bad model');
     const b=data.m.auto||data.m.box;
     if(!data.m.auto)click('baseFit');
     test(b&&!e('heatHeight').hidden,'missing archive solid');
     click('heatHeight');
     test(attr('heatHeight')==='true'&&e('heatFilter').hidden&&e('heatZoom').hidden&&
         e('heatNear').textContent==='≥400 mm'&&e('heatFar').textContent==='≤0 mm','height mode');
     const [a,t]=b.corners[0][1]>b.corners[1][1]?b.corners:b.corners.slice(0,2).reverse();
     const axis=t.map((v,i)=>v-a[i]),length=Math.hypot(...axis);
     const rendered=pixels(),color=bar();
     for(let i=0,k=0;i<rendered.length;i++,k+=7){
       const q=src[k+4]+256*src[k+5],c=src[k+6],d=q/64-cam.d_cx;
       let value=0xff18110c;
       if(q>0&&q<6144&&d>0&&(c&0x52)===0x42){
         const z=cam.fx*cam.baseline_mm/d;
         const xyz=[(i%640-cam.cx)*z/cam.fx,((i/640|0)-cam.cy)*z/cam.fy,z];
         const h=axis.reduce((sum,v,j)=>sum+v*(xyz[j]-a[j]),0)/length;
         value=color[Math.max(0,Math.min(1023,Math.round(1023*h/400)))];
       }
       test(rendered[i]===value,'height color mismatch at '+i);
     }
     checks+=rendered.length;
     touch(strong);test(e('probe').textContent.includes('相对箱底'),'height pin');
     view('disp');test(!e('probe').textContent.includes('相对箱底')&&!e('heatFilter').hidden,'stale reading');
     click('heatHeight');touch(strong);click(data.m.auto?'baseFit':'new');
     test(attr('heatHeight')==='false'&&!e('probe').textContent.includes('相对箱底'),'stale plane');
     click('new');
     click('heatZoom');test(attr('heatZoom')==='true','no auto focus');
     return {n,full,checks,id};
   });
   await p.click('#nextCase');
   await p.waitForFunction(k=>studioStatus().caseIndex!==k&&!!studioStatus().source,result.id);
   assert.equal(await p.getAttribute('#heatZoom','aria-pressed'),'false');
   await p.click('[data-view=left]');
   assert(!(await p.isVisible('#heatBar')));
   assert.deepEqual(errors,[]);
   console.log('PASS desktop/native colors',result.checks,'strong/all',result.n,result.full,
         '10 viewports, strict probes, local scale, metric relief and archive reset');
 }finally{await browser.close()}
}
test().catch(e=>{console.error(e);process.exitCode=1});
