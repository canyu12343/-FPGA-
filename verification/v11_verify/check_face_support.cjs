// Aggregate support for a fixed grid of chords on a measured face only.
'use strict';
const {chromium}=require('playwright'),assert=require('node:assert/strict');
assert(process.argv.length===3&&process.argv[2]==='--physical');
(async()=>{
  const browser=await chromium.launch({channel:'msedge',headless:true,
    args:['--disable-background-networking','--disable-sync','--disable-extensions']});
  try{
    const page=await browser.newPage({viewport:{width:1540,height:900}});
    await page.goto('http://127.0.0.1:18613/',{waitUntil:'domcontentloaded'});
    await page.waitForFunction(()=>online&&shown?.m.source==='live'&&
         $('live').textContent==='硬件在线'&&!document.body.dataset.test);
    let previous=-1;
    const result=[];
    for(let i=0;i<16;i++){
      await page.waitForFunction(id=>online&&!paused&&shown.m.frame.id!==id,previous);
      const s=await page.evaluate(()=>{
        pause(true);
        const face=pickedFace(),id=shown.m.frame.id,cam=shown.m.cam;
        const out={id,exposure:!!face};
        if(face){
          const pointAt=(u,v)=>{
            const p=[(1-u)*(1-v),u*(1-v),u*v,(1-u)*v];
            const comp=k=>Math.round(p.reduce((d,t,j)=>d+t*face.left[j][k],0));
            return {x:comp(0),y:comp(1)};
          };
          const lines=[[{x:285,y:225},{x:358,y:226}]];
          for(let v of [.25,.5,.75])for(let u of [.25,.5,.75])
             lines.push([pointAt(u-.16,v),pointAt(u+.16,v)]);
          out.lines=lines.map(([a,b])=>{
            const direct=Caliper.measure(shown.p,cam,a,b);
            const plane=Caliper.faceLine(shown.p,cam,face,a,b);
            const inside=!!(Caliper.onFace(cam,face,a)&&Caliper.onFace(cam,face,b));
            return {direct:direct?.length??null,fit:direct?.fitted?.length??null,
                    plane:plane?.length??null,inside};
          });
        }
        pause(false);
        return out;
      });
      assert(s.id!==previous);previous=s.id;result.push(s);
    }
    console.log('verified frames',result.filter(r=>r.lines).length,'of',result.length);
    for(let j=0;j<10;j++){
      const rows=result.filter(r=>r.lines).map(r=>r.lines[j]);
      const aggregate=k=>{
        const v=rows.map(x=>x[k]).filter(Number.isFinite);
        return v.length?[v.length,Math.min(...v),Math.max(...v)]:[0];
      };
      console.log(JSON.stringify({j,inside:rows.filter(v=>v.inside).length,
                         raw:aggregate('direct'),patch:aggregate('fit'),face:aggregate('plane')}));
    }
  }finally{await browser.close();}
})().catch(e=>{console.error(e.message);process.exitCode=1;});
