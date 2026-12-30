'use strict';
// Actual DOM callbacks and automatic turn controller, no camera or requests.
// Match the metadata emitted by stream.py and observability.view.
const assert=require('node:assert/strict');
const fs=require('node:fs'),path=require('node:path'),vm=require('node:vm');
const fixture=path.resolve(__dirname,'../logistics/test_turn_dispatch.cjs');
const src=fs.readFileSync(fixture,'utf8'),end=src.lastIndexOf('(async()=>{');
assert.ok(end>0);
const h=vm.compileFunction(src.slice(0,end)+`
  vm.runInContext(section(' function blocked(m){',' function facetAdvice('),s);
  return {s,$,live,turning,reset,tick,rpc,faults,press,action,book,
    time:n=>{now+=n},age:n=>{age=n},note:()=>lastMessage};
`, ['require','__dirname'],{filename:fixture})(require,path.dirname(fixture));
const {s,$,live,turning,reset,tick,rpc,faults,press,action,book}=h;
const card=$('turnCoach'),text=()=>card.querySelector('.tc-action').textContent;
function link(q){
  const {m}=q,f=m.frame;
  m.key=[f.id.toString(16).padStart(8,'0'),BigInt(f.tick).toString(16).padStart(16,'0'),
    f.crc.toString(16).padStart(8,'0')].join('-');
  q.xyz={frame:f.id,crc:40000+f.id};
  m.xyz8={frame:f.id,crc:q.xyz.crc,raw_crc:f.crc};
}
function single(away='right'){
  const q=live(),m=q.m,x=away==='left'?-40:15;
  const plane={corners:[[x-100,-70,1000],[x+100,-70,1000],[x+100,70,1000],[x-100,70,1000]],
    xyz:[x,0,1000],observed:[200,140],thickness_observed:false};
  Object.assign(m,{loc_ok:true,loc_error:0,dt:0,luma:[97,99],weak_eye:0,dark:false,dim:false,glare:false,
    confidence_layout:'axes_r4_q6_v11',solid:{state:'waiting'},
    tracking:{stable:true,votes:3,volume:false,mode:'refit',plane,view:{away,angle_deg:25,common:false}}});
  Object.assign(q,{plane,box:null,poorLight:false,spatialKind:null});
  link(q);return q;
}
function dark(eyes){
  const q=single();
  Object.assign(q.m,{luma:[eyes&1?22:97,eyes&2?20:99],weak_eye:eyes,dark:eyes===3,
    tracking:{stable:false,votes:0,volume:false,mode:'off'},solid:{state:'unavailable'}});
  q.poorLight=true;q.plane=null;return q;
}
function start(print=false,whole=false){
  reset('opening');
  s.shown=whole?live():single();
  if(whole==='untracked')delete s.shown.m.solid.initial;
  $('repeatView').click();press(print?'印刷纸箱':'确认同一只箱');
  assert.ok(turning());
  assert.equal(card.dataset.phase,'start');
}
function push(q,ms=26){
  s.shown=q;h.time(ms);s.onTurnFrame();
  assert.deepEqual(rpc,[],'opening guidance must not trigger a measurement or a planning request');
}
function initial(away=''){
  assert.equal(card.dataset.away,away);
  assert.equal(card.querySelector('progress').value,0);
  assert.equal(turning().lastSeen,turning().started);
  assert.equal(turning().count||0,0);
  assert.ok(!turning().waitingView&&!turning().still&&!turning().seen);
  assert.equal(s.repeatState,null);
}
async function stop(){
  if(turning())$('repeatView').click();
  await tick();
  h.age(0);
  assert.equal(turning(),null);
  assert.ok(card.hidden);
}
async function main(){
  for(const print of [false,true]){
    start(print);
    push(single());initial('right');
    assert.match(text(),/试摆.*右端.*远处/);
    assert.doesNotMatch(text(),/°/);
    push(single('left'));initial('left');
    assert.match(text(),/左端/);
    for(const [eyes,label] of [[1,/左镜头/],[2,/右镜头/],[3,/补光/]]){
      push(dark(eyes));initial();assert.match(text(),label);
    }
    const bright=single();bright.m.glare=true;
    push(bright);initial();assert.match(text(),/强光/);
    const none=single();
    none.plane=null;none.m.tracking={stable:false,votes:0,volume:false};
    push(none);initial();assert.match(text(),/画面中央/);
    assert.match(card.querySelector('.tc-detail').textContent,/桌面/);
    const collecting=single();
    collecting.m.tracking.view={away:'',angle_deg:0};
    collecting.m.solid.state='discovering';
    push(collecting);initial();assert.match(text(),/松手/);
    const q=single();
    push(q);initial('right');
    push(q);initial();assert.match(text(),/等待新画面/);
    const crc=single();crc.m.frame.crc=q.m.frame.crc;link(crc);
    push(crc);initial();
    const late=single();late.m.frame.tick=q.m.frame.tick;link(late);
    push(late);initial();
    const fast=single();fast.m.frame.tick=String(BigInt(fast.m.frame.tick)+95000n);link(fast);
    push(fast);initial();
    push(single());initial('right');
    push(q);initial();assert.match(text(),/等待新画面/);
    push(single('left'),181);initial();
    push(single('left'));initial('left');
    await stop();
  }
  console.log('PASS standard and printed first sight, either end, lighting, placement, frame and clock replay');

  for(const bad of [
    q=>q.owner++,q=>q.m.key+='0',q=>q.m.xyz8.frame++,q=>q.m.xyz8.raw_crc++,q=>q.xyz.crc++,
    q=>q.m.loc_ok=false,q=>q.m.dt=2,q=>q.m.glare=true,q=>q.m.solid.frame=q.m.frame.id-1,
    q=>q.m.tracking.volume=true,q=>q.m.tracking.votes=2,q=>q.m.tracking.stable=false,
    q=>q.plane={...q.plane},q=>q.m.tracking.view.away='clockwise',q=>q.m.tracking.view.away='left',
    q=>q.m.tracking.view.angle_deg=60,q=>q.m.solid.reason='occluding_layer',
    q=>q.m.luma[1]=15,q=>q.poorLight=true,q=>q.m.tracking.plane.corners[2][0]=NaN,
    q=>h.age(181)
  ]){
    start();push(single());initial('right');
    const q=single();bad(q);push(q);initial();
    assert.doesNotMatch(text(),/往远处/);
    await stop();
  }
  start();push(single());initial('right');h.age(216);push(single());
  assert.equal(turning(),null);await stop();
  start();push(single());push(dark(3),15001);
  assert.match(h.note(),/15 秒/);
  assert.equal(turning(),null);await stop();
  console.log('PASS invalid locator, owner, same-exposure evidence, turn side, UI withdrawal and 15 s stop');

  start();
  for(let i=0;i<14;i++){push(single());initial('right')}
  for(let i=1;i<=8;i++){
    push(live());assert.equal(turning().still.n,i);assert.equal(card.dataset.away,'');
  }
  assert.ok(turning().still.ms<250);
  push(single());
  assert.equal(card.dataset.away,'','single-face arrow reappeared after a full cuboid');
  assert.doesNotMatch(text(),/试摆/);
  for(let i=0;i<16&&!turning().identityGate;i++){
    const q=live();q.m.solid.initial=102;push(q);
  }
  assert.ok(turning().identityGate&&action('确认原箱仍在'));
  press('结束本组');await stop();
  for(const whole of [true,'untracked']){
    start(false,whole);
    push(single());push(single());
    assert.equal(card.dataset.away,'','opened a group on an already complete cuboid');
    await stop();
  }
  start();push(single());initial('right');
  const foreign=single();foreign.m.rx_generation++;
  push(foreign);
  assert.equal(turning(),null);await stop();
  assert.deepEqual(faults,[]);
  assert.equal(book.list().length,0);
  console.log('PASS no added votes, no requests, unchanged original-carton check and ledger');
}
main().catch(e=>{console.error(e);process.exitCode=1});
