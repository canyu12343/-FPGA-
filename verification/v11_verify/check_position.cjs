'use strict';
const {chromium}=require('playwright'),assert=require('node:assert/strict');
const origin=process.argv[2];
assert.match(origin,/^http:\/\/127\.0\.0\.1:\d{4,5}$/);
assert.notEqual(new URL(origin).port,'18613');
(async()=>{
  const browser=await chromium.launch({channel:'msedge',headless:true,
    args:['--disable-background-networking','--disable-sync','--disable-extensions']});
  try{
    const page=await browser.newPage({viewport:{width:1440,height:900}});
    const errors=[];
    page.on('pageerror',e=>errors.push(e.message));
    await page.goto(origin);
    await page.waitForFunction(()=>online&&document.body.dataset.test==='area'&&!!areaNow(shown.m));
    const info=await page.evaluate(()=>{
      const m=shown.m,a=areaNow(m);
      const reject=(param={})=>!areaNow({...m,...param});
      const vetoes=['tick','generation','id','crc','epoch','cal'].map(k=>reject({frame:{...m.frame,[k]:-1}}));
      vetoes.push(...[{key:''},{dim:true},{loc_ok:false},{loc_error:true},{exact_position:false},
                    {source:'fast'},{shots:{fast:{...a,box:{}}}}].map(reject));
      return {vetoes,head:$('fitState').textContent,help:$('hint').textContent,cost:$('hostTime').textContent,
         unit:$('vol').textContent,mm:$('len').textContent,xyz:$('surface').textContent,
         attached:a.key===m.key&&!surfaceNow(m),id:m.frame.id};
    });
    assert(info.attached&&info.vetoes.every(Boolean));assert.match(info.head,/区域定位/);
    assert.match(info.help,/黄色虚线/);assert.match(info.xyz,/XYZ/);
    assert.equal(info.unit,'—');assert.equal(info.mm,'—');
    await page.click('#proposal');
    assert(await page.evaluate(()=>!areaNow(shown.m)));
    await page.click('#proposal');
    await page.click('#inspect');
    await page.waitForFunction(()=>paused&&shown.m.source==='fast');
    assert.equal(await page.evaluate(()=>shown.m.frame.id),info.id);
    assert(await page.evaluate(()=>!areaNow(shown.m)&&!!shown.m.shots.fast.surface.found&&!shown.m.shots.fast.box));
    assert.deepEqual(errors,[]);
    console.log('PASS same-frame area, no dimensions, ID checks, hide and freeze',info.head);
  }finally{await browser.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
