// No screenshots, tracing, cookies, storage state, persistent profile or camera I/O.
'use strict';
const assert=require('node:assert/strict');
const {chromium}=require('playwright');
const base='http://127.0.0.1:'+Number(process.argv[2]||18616);
const all=process.argv.includes('--all');
async function inspect(p){
  return p.evaluate(()=>{
    const a=studioStatus();
    const v=id=>document.getElementById(id);
    const q=s=>document.querySelector(s);
    return {
      ...a,hasReview:!v('sixFit').hidden,fail:v('emptyView').hidden===false,
      faces:Number(v('space').dataset.faces||0),sample:q('#roster .active')?.dataset.tier,
      refusal:v('caseStatus').textContent.includes('拒测'),
      tape:v('caseList').selectedOptions[0]?.textContent.includes('尺量'),
      step:v('chapter').textContent, caption:v('tourNote').textContent,
      status:v('caseStatus').textContent,
      end:v('sheet').open,more:v('dialogActions').childElementCount
    };
  });
}
async function layout(p){
  for(const [width,height] of [[1920,1080],[1440,900],[1366,768],[1280,720],[1024,768],[900,700],[430,840],[360,750]]){
    await p.setViewportSize({width,height});
    await p.waitForTimeout(220);
    const pos=await p.evaluate(()=>{
      const all=[...document.querySelectorAll('header,main,#reviewBar,.bar,.data,.action,#numbers')].filter(b=>b.offsetWidth);
      return {body:document.body.scrollWidth-window.innerWidth,
        bars:all.filter(b=>b.scrollWidth>b.clientWidth+1).map(b=>b.id||b.className||b.nodeName),
        card:document.getElementById('space').offsetHeight};
    });
    console.log('SIZE',width,pos);assert(pos.card>128);
    assert.equal(pos.body,0);assert.equal(pos.bars.length,0);
  }
  await p.setViewportSize({width:1440,height:900});
}
async function run(){
  const browser=await chromium.launch({channel:'msedge',headless:true,args:['--disable-background-networking']});
  const errors=[],surprises=[];
  try{
    const context=await browser.newContext({viewport:{width:1440,height:900}});
    await context.route('**/*',r=>{
      const url=new URL(r.request().url());
      if(url.origin===base&&!/^\/(live|measure|record)\b/.test(url.pathname))return r.continue();
      surprises.push(url.pathname);return r.abort();
    });
    const p=await context.newPage();
    p.on('pageerror',e=>errors.push(e.message.slice(0,128)));
    p.on('console',e=>{if(e.type()==='error')errors.push(e.text().slice(0,128))});
    await p.goto(base+'/?review=1');
    await p.waitForFunction(()=>window.studioStatus?.().source==='development',{},{timeout:140000});
    assert(await p.locator('#live').isDisabled(),'review should not start a receiver');
    await layout(p);
    if(process.argv.includes('--layout'))return;
    await p.click('#tour');
    await p.waitForFunction(()=>studioStatus().tour?.[1]===0);
    await p.click('[data-view=left]');
    assert.equal((await inspect(p)).tour,null,'failed to return control');
    await p.click('#old');
    await p.click('#compare');
    await p.click(all?'#dialogActions button:last-child':'#dialogActions button:first-child');
    const n=all?27:6,seen=new Set(),solids=new Set(),refusals=new Set(),empty=new Set();
    const phases=[...Array(n)].map(()=>new Set());
    let mosaic=0,active=0;
    const start=Date.now();
    while(Date.now()-start<(n+1)*12000){
      const a=await inspect(p);
      if(a.end&&!a.tour)break;
      if(a.source&&a.step&&a.tour&&a.tour[1]>=0&&!a.fail){
        const [i,k,count]=a.tour;
        if(a.step.startsWith(String(i+1).padStart(2,'0'))&&a.status){
          assert.equal(count,n);assert.equal(a.source,'development');assert(a.archive);
          assert.equal(a.method,a.hasReview&&k>=2?'review':'auto');
          assert.equal(a.view,['raw','disp','left','left'][k]);
          assert.equal(a.mode,a.cube?['full','focus','shape','photo'][k]:'full');
          if(!all&&i<4){assert.equal(Number(a.sample),[500,1000,2000,3000][i]);assert(a.tape)}
          if(!all&&i===4)assert(a.refusal);
          if(!all&&i===5)assert.equal(a.sample,'0');
          seen.add(a.caseIndex);phases[i].add(k);
          if(i!==active){active=i;console.log('VISITED',active+1)}
          if(a.cube){
            solids.add(a.caseIndex);
            if(k===3&&a.faces>0)mosaic++;
          }else if(a.sample==='0')empty.add(a.caseIndex);
          else if(a.refusal)refusals.add(a.caseIndex);
        }
      }
      await p.waitForTimeout(220);
    }
    const end=await inspect(p);
    console.log('TOUR',{count:seen.size,solids:solids.size,refused:refusals.size,empty:empty.size,
      textured:mosaic,seconds:(Date.now()-start)/1000,end:end.end,errors,surprises});
    assert(end.end&&end.more===2);assert(phases.every(s=>s.size===4));assert.equal(seen.size,n);
    assert.equal(solids.size,all?19:4);assert.equal(refusals.size,all?2:1);
    assert.equal(empty.size,all?6:1);assert(mosaic>0);assert.deepEqual(errors,[]);assert.deepEqual(surprises,[]);
    console.log('PASS development tour');
  }finally{await browser.close()}
}
run().catch(e=>{console.error(e);process.exitCode=1});
