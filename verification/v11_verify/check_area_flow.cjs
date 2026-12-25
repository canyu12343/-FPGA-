'use strict';
const {chromium}=require('playwright'),assert=require('node:assert/strict');
const [origin,duration,pattern]=process.argv.slice(2);
assert.match(origin,/^http:\/\/127\.0\.0\.1:\d{4,5}$/);
assert.notEqual(new URL(origin).port,'18613');
assert.match(pattern,/^[01]{24}$/);
(async()=>{
  const browser=await chromium.launch({channel:'msedge',headless:true,
    args:['--disable-background-networking','--disable-sync','--disable-extensions']});
  try{
    const page=await browser.newPage({viewport:{width:1440,height:900}});
    const errors=[];
    page.on('pageerror',e=>errors.push(e.message));
    await page.goto(origin);
    await page.waitForFunction(()=>online&&document.body.dataset.test==='flow'&&shown.m.source==='live');
    const result=await page.evaluate(async ({pattern,duration})=>{
      const ages=[],seen=[];
      let prev=-1,last='',wrong=0,total=0,area=0,backwards=0,missing=0,expected=0,omitted=0;
      const begin=performance.now();
      while(performance.now()-begin<1000*duration){
        if(!online||!shown){missing++;}
        else if(shown.m.key!==last){
          const m=shown.m,a=areaNow(m),id=m.frame.id;
          const want=pattern[id%pattern.length]==='1';
          total++;
          if(want)expected++;
          if(id<=prev)backwards++;
          if(prev>=0)omitted+=Math.max(0,id-prev-1);
          ages.push(m.age_ms);last=m.key;prev=id;
          if(a){
            area++;
            if(!want||a.key!==last||a.box||a.plane||a.frame.id!==id||
               a.frame.crc!==m.frame.crc||a.frame.tick!==m.frame.tick||!m.exact_position)wrong++;
            seen.push(a.age_ms);
          }
        }
        await new Promise(r=>setTimeout(r,3));
      }
      function stat(a){a.sort((x,y)=>x-y);return [0.5,0.95,1].map(p=>a[Math.max(0,Math.ceil(p*a.length)-1)]);}
      return {area,total,expected,wrong,backwards,missing,hz:total*1000/(performance.now()-begin),
        omitted,age_ms:stat(ages),area_age_ms:stat(seen)};
    },{pattern,duration:Number(duration)});
    assert.deepEqual(errors,[]);
    console.log(JSON.stringify(result));
  }finally{await browser.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
