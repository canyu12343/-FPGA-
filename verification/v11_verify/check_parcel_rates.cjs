// Extra, independent localhost reader. No interaction with the operator's browser.
// Read only numerical counters from draws. No screenshots, frames or DOM are saved.
'use strict';
const {chromium}=require('playwright');
const assert=require('node:assert/strict');
const origin='http://127.0.0.1:18613';
const seconds=Number(process.argv[2]);
assert(Number.isInteger(seconds)&&seconds>=5&&seconds<=120&&process.argv[3]==='--live');
(async()=>{
  const browser=await chromium.launch({channel:'msedge',headless:true,
    args:['--disable-background-networking','--disable-sync','--disable-extensions']});
  try{
    const page=await browser.newPage({acceptDownloads:false,serviceWorkers:'block',
                                      viewport:{width:1536,height:860}});
    const faults=[];
    page.on('pageerror',err=>faults.push(err.name));
    const allow=new Set(['/','/app.js','/caliper.js','/viewguide.js','/field.js','/style.css',
                         '/status','/live','/trial']);
    await page.route('**/*',route=>{
      const request=route.request(),u=new URL(request.url());
      if(u.origin!==origin||!allow.has(u.pathname)||request.method()!=='GET')
        return route.abort();
      return route.continue();
    });
    await page.goto(origin+'/?carton=1',{waitUntil:'domcontentloaded',timeout:12000});
    await page.waitForFunction(()=>online&&shown?.m?.shots?.carton&&!paused,null,{timeout:9000});
    const result=await page.evaluate(async ms=>{
      const counters={page:0,face:0,box:0,miss:0,malformed:0,unseen:0,q6:0,occluded:0,guided:0,direct:0,adjacent:0,side:0,closed:0};
      const reasons={},engines={},gaps=[],compute=[],age=[],sizes=[];
      const t0=performance.now();
      let prior=shown.m.frame,prev=t0,start=prior,firstComplete=shown.m.counts.complete;
      let end=start,complete=firstComplete;
      while(performance.now()-t0<ms){
        await new Promise(done=>requestAnimationFrame(done));
        const now=performance.now();
        if(document.hidden||paused)throw Error('unexpected state');
        if(!online||!shown){counters.miss++;continue;}
        const m=shown.m,f=m.frame;
        if(!m.live||m.source!=='live'||start.cal!==f.cal||start.epoch!==f.epoch||
                ![97,98].includes(f.epoch))throw Error('hardware profile changed');
        const delta=(f.id-prior.id)>>>0;
        if(!delta)continue;
        if(delta>=0x80000000||BigInt(f.tick)<=BigInt(prior.tick))throw Error('nonmonotone source');
        const r=parcelNow(m);
        if(!r||r.inherited_dimensions||$('seq').textContent!=='#'+f.id||
          r.frame.id!==f.id||r.key!==m.key||$('modelId').textContent.indexOf('#'+f.id)!==0||
          (!!r.box)!==($('wid').textContent!=='—'))counters.malformed++;
        if(!r)throw Error('not in same-frame mode');
        if(r.proposal==='q6_island'){
          counters.q6++;
          if(!r.box||r.island?.accepted!==1||!r.crossing||!r.visibility||
                !$('modelId').textContent.includes('Q6 区域定位'))counters.malformed++;
        }
        if(r.box&&r.proposal==='upright_front'){
          counters.direct++;
          if(!r.visibility||r.wall?.accepted!==1||!$('modelId').textContent.includes('正面与顶面复核'))counters.malformed++;
        }
        if(r.box&&r.proposal==='upright_votes'){
          counters.adjacent++;
          if(!r.visibility||r.return_face?.confirmed!==1||!(r.rim_votes?.back>=14)||
             !$('modelId').textContent.includes('相邻双面复核'))counters.malformed++;
        }
        if(r.proposal==='independent_side'){
          counters.closed++;
          if(!r.box||!r.visibility||r.closure?.accepted!==1||
             !$('modelId').textContent.includes('侧棱与顶面复核'))counters.malformed++;
        }
        if(r.side_witness||r.reason==='visible_side'){
          counters.side++;
          const u=r.side_witness;
          if(r.box||r.guide||!r.plane||!u||$('fitState').textContent!=='已测侧面'||
             !$('modelId').textContent.includes('侧面跨度 '+num(u.span)+' mm · 高 '+num(u.height)+' mm')||
             ['len','wid','hei','vol','distance'].some(k=>$(k).textContent!=='—'))counters.malformed++;
        }
        if(r.guide||r.reason==='near_surface'){
          counters.guided++;
          if(r.box||r.plane||r.surface||!r.guide?.near?.length||$('fitState').textContent!=='遮挡待排除'||
             !r.guide.near.every(([x,y,q])=>{const p=point(x,y,shown);return p.q===q&&p.xyz;}))counters.malformed++;
        }
        if(r.reason==='occluded_carton'){
          counters.occluded++;
          if(r.box||r.plane||!r.visibility||$('fitState').textContent!=='遮挡待排除')counters.malformed++;
        }
        counters.unseen+=delta-1;
        counters.page++;counters.face+=Number(!!r.plane);counters.box+=Number(!!r.box);
        reasons[r.reason]=(reasons[r.reason]||0)+1;
        const k=r.engine||'python';
        engines[k]=(engines[k]||0)+1;
        if(r.box)sizes.push(r.box.dims);
        compute.push(r.ms);age.push(r.age_ms);
        gaps.push(now-prev);prev=now;prior=f;end=f;complete=m.counts.complete;
      }
      const duration=(performance.now()-t0)/1000;
      const pct=a=>{
        a.sort((x,y)=>x-y);
        return a.length?[.05,.5,.95].map(p=>+a[Math.floor(p*(a.length-1))].toFixed(3)):null;
      };
      return {epoch:start.epoch,duration,counts:counters,engines,reasons,
        pageHz:counters.page/duration,faceHz:counters.face/duration,modelHz:counters.box/duration,
        sensorDelta:(end.id-start.id)>>>0,rxDelta:complete-firstComplete,
        drawGapMs:pct(gaps),solveMs:pct(compute),ageMs:pct(age),
        dims:[0,1,2].map(i=>pct(sizes.map(s=>s[i])))};
    },seconds*1000);
    console.log(JSON.stringify(result));
    assert(result.counts.page>0&&result.counts.malformed===0);
    assert(result.sensorDelta===result.counts.unseen+result.counts.page);
    assert.deepEqual(faults,[]);
  }finally{await browser.close();}
})().catch(e=>{console.error(e.message);process.exitCode=1;});
