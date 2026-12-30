'use strict';
// Synthetic E99 station, ordinary cartons. The operator confirms A only.
// No stream resets, repeated timestamps, bad CRCs or simulated solver errors.
const assert=require('node:assert/strict');
const fs=require('node:fs'),path=require('node:path'),vm=require('node:vm');
const fixture=path.resolve(__dirname,'../logistics/test_turn_dispatch.cjs');
const code=fs.readFileSync(fixture,'utf8'),end=code.lastIndexOf('(async()=>{');
assert.ok(end>0);
const station=vm.compileFunction(code.slice(0,end)+`
  let seed=101;
  const camera=live;
  live=(i,repeated)=>{
    const f=camera(i,repeated);
    f.m.solid.initial=seed;
    return f;
  };
  return {s,$,book,rpc,faults,action,press,feed,turning,currentPanel,reviewStart,
    swap(i,mode){
      // A vanishes behind a hand. Valid E99 packets keep arriving. The
      // extractor loses its key, then starts a new track on lookalike B.
      assert.equal(turning().prior.length,i);
      assert.ok(!turning().reading&&!s.busy);
      for(let j=0;j<36&&mode!=='renew'&&turning();j++){
        const f=live(i);
        f.m.solid={state:'unavailable',reason:'stale_key'};
        f.box=null;f.spatialKind=null;
        now+=26;s.lastOK=now;s.shown=f;s.parcelFrame();s.onTurnFrame();
      }
      if(mode!=='brief')seed=seq-6;
      return seed;
    }};
`,['require','__dirname'],{filename:fixture});

const risks=[];
async function run(before,mode='unattended'){
  const p=station(require,path.dirname(fixture)),{s,$,book,press,action,turning}=p;
  await p.reviewStart();
  assert.equal(s.shown.m.solid.initial,101);
  press('确认同一只箱');
  assert.ok(turning()?.excluded,'expected a confirmed search-to-review handoff');
  let seed=101;
  for(let i=0;i<3&&turning();i++){
    if(i===before)seed=p.swap(i,mode);
    if(!turning()||$('sheet').open)break; // Never confirm B as the original carton.
    await p.feed(i,i===0?53:34);
    if(i===before&&!['brief','renew'].includes(mode)){
      assert.ok($('sheet').open&&action('确认原箱仍在'),'must explicitly reidentify');
      assert.equal(p.rpc.filter(x=>x==='/repeat').length,i);
      const click=action('确认原箱仍在');
      if(mode==='decline')press('结束本组');
      if(mode==='cancel'){
        $('sheet').close();
        await p.feed(i,2);
      }
      if(mode==='again'){
        p.swap(i);
        assert.ok(!turning()&&!$('sheet').open);
        click.click();
      }
      if(mode==='continue'){
        click.click();
        assert.ok(turning()&&!$('sheet').open);
        const requests=p.rpc.length;
        await p.feed(i,7);
        assert.equal(p.rpc.length,requests,'reconfirm needs new stable frames');
        await p.feed(i,37);
      }
    }
  }
  const stops=p.rpc.filter(url=>url==='/repeat').length;
  assert.deepEqual(p.faults,[]);
  if(s.repeatState?.total===3&&action('按复测值分拣')){
    press('按复测值分拣');
    const link=p.currentPanel().querySelector('.pd-link');
    assert.equal(link.children.length,3);
    assert.match(link.children[0].textContent,/B 道 → B 道/);
    assert.match(link.children[2].textContent,/40 帧/);
    const button=p.currentPanel().querySelector('.go');
    if(!button.disabled)button.click();
  }
  const rows=book.list(),name=before===null?'control':'swap before stop '+(before+1);
  console.log(name,mode,'track 101 ->',seed,'stops',stops,'ledger',rows.length,
    rows[0]?.kind||'-',rows[0]?.dims.join('x')||'-');
  if(before===null||['renew','brief','continue'].includes(mode)){
    assert.equal(stops,3);assert.equal(rows.length,1);
    assert.equal(rows[0].frames.split('|').length,24);
    assert.equal(rows[0].revision.keys.length,16);
    assert.equal(rows[0].kind,rows[0].revision.final);
    assert.equal(book.revisions().split('\r\n').filter(Boolean).length,2);
  }else{
    assert.equal(stops,before);
    if(rows.length)risks.push(name);
  }
}
(async()=>{
  await run(null); // Uninterrupted operation must still register once.
  await run(0);    // Handoff confirmation, before any turn is recorded.
  await run(1);
  await run(2);    // Two recorded views of A, next view belongs to B.
  for(const mode of ['continue','brief','renew','decline','cancel','again'])await run(2,mode);
  assert.deepEqual(risks,[],'a lost and replaced track inherited the old same-carton confirmation');
})().catch(e=>{console.error(e);process.exitCode=1});
