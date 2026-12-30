// Drive the real station buttons and visibility handler in one Node process.
// The existing logistics test owns the DOM shim, scalar frames and fake HTTP.
'use strict';
const fs=require('node:fs'), path=require('node:path'), vm=require('node:vm');
const assert=require('node:assert/strict');
const fixture=path.resolve(__dirname,'../logistics/test_turn_dispatch.cjs');
const text=fs.readFileSync(fixture,'utf8');
const end=text.lastIndexOf('(async()=>{');
assert.ok(end>0);
const create=vm.compileFunction(text.slice(0,end)+`
  const start=source.indexOf(" document.addEventListener('visibilitychange',()=>{");
  const visibility=source.slice(start,source.indexOf(' function dialog(',start));
  assert.ok(visibility.includes('targetSearch'));
  s.canvas={classList:{contains:()=>false}};
  vm.runInContext([section(' function offline(', ' const threaded='),
                   visibility,section(' async function submit(', " $('pose').onclick=confirmPose")].join('\\n'),s);
  return {s,$,book,desk,packets,live,box,tick,action,currentPanel,timers,triad,
    visibility(hidden){document.hidden=hidden;for(const f of listeners.visibilitychange)f()}};
`,['require','__dirname'],{filename:'parcel-fixture.js'});

function page(){
  const p=create(require,path.dirname(fixture)),{s,$,box,live}=p;
  p.show=(small=true)=>{
    const f=live(),b=box(0,small);
    b.fresh=true;
    f.m.solid.box=f.box=b;s.shown=f;s.lastOK=1;
    $('pack').disabled=false;
    return f;
  };
  p.show();
  p.witness=()=>{p.show();s.parcelFrame()};
  p.open=()=>{$('dispatch').click();return p.currentPanel()};
  p.save=()=>{
    if(!$('sheet').open)p.open();
    const button=p.currentPanel()?.querySelector('.go');
    if(!button||button.disabled)return null;
    const before=p.book.list().length;
    button.click();
    return p.book.list().length>before?p.book.list().at(-1).kind:null;
  };
  p.start=async()=>{
    if(!$('sheet').open)p.open();
    const b=p.action('自动找箱并分拣');
    if(b&&!b.disabled)b.click();
    await p.tick();
    assert.equal(s.busy,false);
    assert.equal(p.timers.size,0);
  };
  p.hook=fn=>{
    const base=s.request;
    s.request=async(url,opts)=>{
      const result=await base(url,opts);
      if(url.startsWith('/observation?'))fn(result.m,p.packets.length,result);
      return result;
    };
  };
  return p;
}

const issues=[];
function audit(name,registered){
  console.log(registered?'RISK':'PASS',name,registered||'withheld');
  if(registered)issues.push(name);
}
async function pending(mode,change){
  const p=page();
  if(mode==='measure')p.show(false);
  p.hook((m,i,result)=>{
    if(mode==='target'&&i<2)return;
    if(change==='hidden'||change==='hidden-roundtrip'){
      p.visibility(true);
      if(change==='hidden-roundtrip'){
        p.visibility(false);
        p.show(mode==='measure');
      }
    }
    if(change==='new-rx')p.show(false).m.rx_generation++;
    if(change==='new-cal')p.show(false).m.frame.cal++;
    if(change==='new-box')p.show(mode==='measure');
    if(change==='pre-trigger')m.acquisition.post_trigger=false;
    if(change==='verified')m.box.accuracy_verified=true;
    if(change==='raw')result.raw.testCrc++;
  });
  if(mode==='measure')await p.$('measure').click();
  else await p.start();
  if(change==='hidden'){
    p.visibility(false);
    if(!p.s.snapshot)p.show(mode==='measure');
  }
  assert.equal(p.s.busy,false);
  const early=p.save();
  if(early)return early;
  // A missing fresh witness alone must not mask the invalid request.
  if(!p.s.snapshot){p.show(mode==='target');p.s.parcelFrame()}
  return p.save();
}
async function similar(gap){
  const p=page();
  const base=p.s.request;
  let asks=0;
  p.s.request=async(url,opts)=>{
    if(url==='/do/target'&&++asks===2&&gap==='empty')
      return {m:{phase:'rejected',reason:'missing_views'}};
    const reply=await base(url,opts);
    if(url.startsWith('/observation?')&&p.packets.length>=2){
      const m=reply.m;
      const b=m.box,angle=26*Math.PI/180;
      b.dims=[240,157,92];b.volume_cm3=240*157*92/1000;
      b.corners=b.corners.map((_,j)=>{
        const u=(j&2?120:-120),v=(j&4?78.5:-78.5);
        return [15+u*Math.cos(angle)-v*Math.sin(angle),15+(j&1?-46:46),
          1000+u*Math.sin(angle)+v*Math.cos(angle)];
      });
      if(gap==='motion'&&p.packets.length===2)m.acquisition.motion_restarts=1;
    }
    return reply;
  };
  await p.start();
  assert.equal(p.save(),null,'a similar item still needs a new matching frame');
  if(gap==='motion')assert.equal(asks,3);
}
async function settings(){
  const p=page(),panel=p.open();
  const margin=panel.all().find(x=>x['aria-label']==='边长浮动 %');
  margin.value=26;
  panel.querySelector('.pd-fields').fire('input');
  assert.equal(panel.dataset.route,'hold');
  assert.equal(panel.querySelector('.go').disabled,true);
  await p.start();
  p.witness();
  audit('invalid margin during automatic receiving',p.save());
}
async function decimalBoundary(){
  const p=page();
  await p.start();
  p.witness();
  const panel=p.currentPanel(),fields=panel.querySelector('.pd-fields');
  for(const [label,value] of [['边长浮动 %',0],['每侧余隙 mm',.1],['A 道内径 mm 第一边',236.2]]){
    panel.all().find(x=>x['aria-label']===label).value=value;
    fields.fire('input');
  }
  // In tenths of a mm this is 2360+2*1=2362 exactly. The two
  // remaining sides also fit in A and no other orientation is needed.
  const lane=p.save();
  console.log('Decimal exact fit, expected A, saved',lane);
  if(lane!=='A')issues.push('decimal exact fit');
}
async function freshRemeasurement(){
  const p=page();
  for(let i=0;i<2;i++){
    p.show();
    const n=p.packets.length;
    await p.start();
    assert.equal(p.packets.length,n+2,'both searches must really run');
    p.witness();
    const lane=p.save();
    if(!lane)break;
    p.action('返回实时取景').click();await p.tick();
  }
  assert.equal(p.book.list().length,1,'a second click did not confirm parcel removal');
}
async function healthy(){
  const p=page();
  await p.start();
  assert.equal(p.save(),null,'the last inspection alone cannot authorize a receipt');
  p.witness();
  assert.equal(p.save(),'A');
  assert.equal(p.save(),null);
  p.$('sheet').close();await p.tick();
  assert.equal(p.save(),null);
  assert.ok(p.s.OmniDispatchPanel.handoff.waiting());
  p.$('sheet').close();await p.tick();
  p.show(false);
  p.s.lastOK=0;p.s.shown=null;
  const empty=p.open();
  assert.equal(empty.dataset.route,'hold');
  assert.equal(empty.querySelector('.go').disabled,true);
  assert.equal(p.book.list().length,1);
  console.log('PASS same exposures blocked on reopening; empty second slot withheld');
}
async function oldSeries(){
  const p=page();
  await p.triad('ordinary');
  p.action('按复测值分拣').click();
  p.visibility(true);p.visibility(false);
  p.show(true);
  audit('completed series panel after generation change',p.save());
}
(async()=>{
  await healthy();
  for(const issue of ['hidden','hidden-roundtrip','pre-trigger','verified','new-box','raw'])
    audit('measure '+issue,await pending('measure',issue));
  for(const issue of ['hidden','new-rx','new-cal','new-box','raw'])
    audit('target '+issue,await pending('target',issue));
  await oldSeries();
  await settings();
  await decimalBoundary();
  await freshRemeasurement();
  await similar('empty');
  await similar('motion');
  if(process.argv.includes('--strict'))assert.deepEqual(issues,[]);
  console.log('Unresolved cases:',issues.length);
})().catch(e=>{console.error(e);process.exitCode=1});
