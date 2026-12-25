// Isolated synthetic UI test. No server, camera, local profile or real network.
'use strict';
const path=require('node:path'),assert=require('node:assert/strict');
const {chromium}=require('playwright');
const {execFileSync}=require('node:child_process');
const web=path.resolve(__dirname,'../../software/host_pc/geometry_v11/studio');
async function test(){
  const model=JSON.parse(execFileSync('python',['-B','-s','-X','utf8',
    path.resolve(__dirname,'test_target_grid.py'),'--fixture'],
    {windowsHide:true,encoding:'utf8',env:{...process.env,MKL_NUM_THREADS:'1',OPENBLAS_NUM_THREADS:'1',OMP_NUM_THREADS:'1'}}));
  const app=await chromium.launch({channel:'msedge',headless:true});
  const failures=[];
  try{
    const p=await app.newPage({viewport:{width:1440,height:900}});
    await p.route('**/*',r=>r.abort());
    p.on('pageerror',e=>failures.push(e.message));
    await p.setContent('<!doctype html><body><dialog id="sheet"><div id="sheetText"></div></dialog></body>');
    await p.addStyleTag({path:path.join(web,'studio.css')});
    await p.addScriptTag({path:path.join(web,'gauge.js')});
    await p.evaluate(o=>{
      const dialog=(_,args)=>{document.getElementById('sheetText').replaceChildren(...args);document.getElementById('sheet').showModal()};
      let first=true;
      window.events=[];
      window.TargetGauge.open(dialog,async (url,req)=>{
        if(req.method!=='POST'||req.body)throw Error('bad op');
        events.push(url);
        if(first){first=false;return {m:{phase:'rejected',reason:'missing_frames'}}}
        return {m:o[url.split('/')[2]]};
      },()=>null);
    },model);
    p.setDefaultTimeout(6500);
    const action=n=>p.locator('[data-grid="'+n+'"]');
    const ready=async n=>p.waitForFunction(k=>!document.querySelector('[data-grid="'+k+'"]').disabled,n);
    await ready('probe');
    assert(await action('fit').isDisabled());
    await action('probe').click();
    assert.equal(await p.locator('.fieldRows span').count(),54);
    assert.equal(await p.locator('.fieldMap .used').count(),0);
    await action('add').click();
    await ready('fit');
    assert(await p.locator('.fieldOptions select').isDisabled());
    assert((await p.locator('.fieldMap .used').count())>=4);
    await action('fit').click();
    await ready('validate');
    assert(await action('add').isHidden());
    await action('validate').click();
    assert.equal(await p.locator('.fieldRows span').count(),54);
    assert.match(await p.locator('.fieldEvidence').innerText(),/跨度误差/);
    assert.match(await p.locator('.fieldFit').innerText(),/→/);
    for(const width of [1440,970,800,390,360]){
      await p.setViewportSize({width,height:782});
      const dims=await p.evaluate(()=>['#sheet','.fieldGauge','.fieldRows','.fieldOptions','.fieldFit']
          .map(k=>document.querySelector(k)).map(n=>[n.clientWidth,n.scrollWidth]));
      assert(dims.every(([a,b])=>a>100&&b<=a+2),JSON.stringify({width,dims}));
    }
    await action('reset').click();
    assert(await action('add').isHidden());
    await action('reset').click();
    assert(await action('fit').isDisabled());
    assert(!(await p.locator('.fieldOptions select').isDisabled()));
    assert.equal(await p.locator('.fieldMap .used').count(),0);
    const log=await p.evaluate(()=>{document.getElementById('sheet').close();return events});
    await p.waitForSelector('.fieldGauge',{state:'detached'});
    assert.deepEqual(log,['read','read','probe/24','add/24','fit','validate/24','reset'].map(s=>'/target/'+s));
    assert.deepEqual(failures,[]);
    console.log('PASS synthetic new pose, overlay, retries, lock, compare, reset, close, five widths');
  }finally{await app.close()}
}
test().catch(e=>{console.error(e);process.exitCode=1});
