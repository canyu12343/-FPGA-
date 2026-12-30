// Actual controller and coach in a tiny deterministic page. No file data,
// real requests, graphics, device, timers or backend decisions.
'use strict';
const assert=require('node:assert/strict');
const path=require('node:path'),fs=require('node:fs'),vm=require('node:vm');
const dir=path.resolve(__dirname,'../../../software/host_pc/geometry_v11/studio');
const read=n=>fs.readFileSync(path.join(dir,n+'.js'),'utf8');
const recovery=require(path.join(dir,'turn-recovery.js'));
const station=read('studio');
const controller=station.slice(station.indexOf(' // BEGIN guided-turn'),station.indexOf(' async function keepVisit'));
const coach=read('turn-coach');
assert.ok(controller.includes('OmniTurnRecovery')&&coach.includes('OmniTurnRecovery'),'missing recovery hook');
const noop=()=>{},doc={hidden:false,addEventListener:noop};
function node(){
  return {ownerDocument:doc,hidden:false,open:false,children:[],classList:{toggle:noop},dataset:{},
    setAttribute(k,v){this[k]=v},append(...kids){this.children.push(...kids)},
    replaceChildren(...kids){this.children=kids}};
}
doc.createElement=doc.createElementNS=node;
const card=node(),control=node();
function find(cls,x=card){
  if(x.className===cls)return x;
  for(const child of x.children){
    const v=find(cls,child);
    if(v)return v;
  }
}
function text(cls){return find(cls==='evidence'?'tc-proof':'tc-'+cls)?.textContent}
let now=100,last='',seq=0,calls=[];
const s=vm.createContext({document:doc,$:id=>id==='turnCoach'?card:control,set:noop,
  currentLive:()=>true,lastOK:1,age:()=>1,withdrawAt:215,trial:null,cloud:false,client:{physical:true},
  busy:false,repeatState:null,generation:2,when:()=>now,write:t=>{last=t},lock:x=>{s.busy=x},
  request:url=>{calls.push(url);return new Promise(noop)}});
vm.runInContext('globalThis.window=globalThis',s);
vm.runInContext(read('turn-recovery'),s);
vm.runInContext(coach,s);
vm.runInContext(controller,s);
const session=()=>vm.runInContext('turning',s);
const cam={fx:615,fy:615,cx:320,cy:240,baseline_mm:30,d_cx:0};
function live(deg,{dims=[260,160,150],x=0,y=0,z=0,roll=0,id=(++seq)>>>0,crc=(id+1087)>>>0}={}){
  const a=deg*Math.PI/180,b=roll*Math.PI/180;
  const corners=Array.from({length:8},(_,i)=>{
    const u=(i&2 ? .5:-.5)*dims[0],v=(i&4 ? .5:-.5)*dims[1];
    const h=(i&1 ? -.5:.5)*dims[2]+y,r=u*Math.cos(a)-v*Math.sin(a)+x;
    return [15+r*Math.cos(b)-h*Math.sin(b),r*Math.sin(b)+h*Math.cos(b),
      900+z+u*Math.sin(a)+v*Math.cos(a)];
  });
  return {m:{cam,frame:{id,crc,tick:String(642512*seq),epoch:99,cal:31,generation:7},origin:'hardware',capture_class:42,
    live:true,rx_generation:5,accuracy_verified:false},box:{corners,dims},spatialKind:deg==null?null:'cuboid'};
}
function sample(f){return s.turnSample(f.m,f.box)}
function target(from,to){
  return {away:to>from?'right':'left',angle_deg:Math.abs(to-from),tolerance_deg:2,
    stop_deg:[Math.abs(to)-2,Math.abs(to)+2],min_face_px:24,separation_deg:18,
    support_checked:true,feedback_required:true,simulated:true,accuracy_verified:false};
}
// Seed a previously recorded stop. Everything until the NEXT capture
// request is run by the actual onTurnFrame. No visit is added by the test.
function start(from=40,to=65,options={}){
  s.dropRepeat();s.busy=false;calls=[];last='';
  s.shown=live(from,options);
  s.startTurns();
  const g=session(),base=sample(s.shown),cue=target(from,to);
  assert.ok(g&&base);
  if(options.setup)g.setup={from:base,cue:{...cue,future_turns:2,first_unrecorded:true}};
  else{g.prior.push(base);g.target=cue}
  return g;
}
function feed(deg,n=1,options={}){
  for(let i=0;i<n;i++){
    s.shown=live(deg,options);now+=options.dt??26;s.onTurnFrame();
  }
}
function stopped(g){
  assert.equal(session(),g);
  assert.equal(g.count,0);
  assert.equal(card.dataset.away,'');
  assert.equal(find('tc-progress').value,0);
  assert.deepEqual(calls,[]);
}
function requestOnce(g){
  assert.equal(g.count,12);
  assert.equal(card.dataset.phase,'read');
  assert.deepEqual(calls,['/do/measure']);
  assert.equal(g.prior.length,1);
  assert.equal(s.repeatState,null);
}

for(const sign of [1,-1]){
  const g=start(40*sign,65*sign);
  feed(32*sign);
  assert.doesNotMatch(text('detail'),/反侧/);
  feed(32*sign,2);
  assert.equal(card.dataset.away,sign===1?'right':'left');
  assert.match(text('detail'),/反侧/);
  assert.match(text('action'),/33°/);
  feed(69*sign,3);
  assert.match(text('detail'),/转过目标/);
  assert.match(text('action'),/4°/);
  assert.equal(card.dataset.away,sign===1?'left':'right');
  feed(65*sign,11);assert.equal(calls.length,0);
  feed(65*sign);
  requestOnce(g);
}
// Folded bearing increases even though the physical command is negative.
start(27,-33);
feed(-26,3);
assert.equal(card.dataset.away,'left');
assert.doesNotMatch(text('detail'),/反侧|转过目标/);
const setup=start(15,27,{setup:true});
feed(32,3);
assert.equal(card.dataset.away,'left');
assert.match(text('detail'),/转过目标/);
assert.equal(setup.prior.length,0);
assert.match(text('stage'),/不计次/);
console.log('PASS signed overrun and opposite direction, mirrored turns, folded bearing and setup');

const retry=start(27,67);
retry.prior.push(sample(live(67)));
retry.target=target(67,47);
retry.adjust=s.lastTurnCorrection(retry,sample(live(45.5)),sample(live(44.5)),sample(live(45.5)));
assert.ok(retry.adjust);
feed(45.5,3);assert.equal(card.dataset.phase,'adjust');assert.equal(card.dataset.away,'right');
feed(50,3);assert.equal(card.dataset.phase,'adjust');assert.equal(card.dataset.away,'left');
assert.doesNotMatch(text('detail'),/反侧|转过目标/);
feed(null);feed(47,5);stopped(retry);
assert.match(text('stage'),/重测第 3 次/);
feed(47,11);assert.equal(calls.length,0);feed(47);
assert.deepEqual(calls,['/do/measure']);
assert.equal(retry.prior.length,2);
assert.equal(retry.adjust.sign,1);
console.log('PASS third stop fine adjustment after interruption never repeats an obsolete direction');

for(const [delta,label] of [[{x:60},/偏右/],[{x:-60},/偏左/],[{z:60},/偏远/],
                          [{z:-60},/偏近/],[{x:60,z:60},/偏移/]]){
  const g=start(40,65,{roll:14});
  const shifted={...delta,roll:14};
  feed(65,1,shifted);
  assert.match(text('evidence'),/疑似/);
  feed(65,12,shifted);stopped(g);
  if(!delta.x)assert.equal(s.turnArrival(g,sample(s.shown)),'','even a correct angle can be displaced');
  assert.match(text('evidence'),label);
  assert.match(text('detail'),/桌面/);
  feed(65,10,{z:20,roll:14});stopped(g); // Inside entry threshold only.
  feed(65,5,{z:5,roll:14});stopped(g);
  feed(65,1,{z:5,roll:14});assert.equal(g.count,1);
  feed(65,10,{z:5,roll:14});assert.equal(calls.length,0);
  feed(65,1,{z:5,roll:14});requestOnce(g);
}
const bad=start();
feed(65,18,{y:38});stopped(bad);assert.match(text('evidence'),/底面/);
feed(65,18,{roll:13});stopped(bad);assert.match(text('evidence'),/底面/);
feed(65,18,{dims:[289,160,150]});stopped(bad);assert.match(text('evidence'),/三边/);
feed(65,2,{x:580});stopped(bad);assert.match(text('evidence'),/边缘/);
console.log('PASS five support-plane shifts, hysteresis, height, changed normal, spans and clipped views');

const lost=start();
feed(65,8);assert.equal(lost.count,8);
feed(null,1,{dt:3000});stopped(lost);
assert.match(text('evidence'),/12 秒/);assert.match(text('detail'),/若换箱/);
feed(65,4);stopped(lost);assert.match(text('detail'),/无法确认/);
const first=sample(s.shown);
feed(65,1,{id:first.id,crc:first.crc});stopped(lost);
feed(65,3);stopped(lost);
feed(65,1,{crc:first.crc});stopped(lost);
feed(65,1,{id:first.id-1,crc:42});stopped(lost);
feed(65,5);stopped(lost);feed(65);
assert.equal(lost.count,1);
feed(65,10);assert.deepEqual(calls,[]);
feed(65);requestOnce(lost);
const reset=start();
feed(65,6);feed(65,1,{dt:181});stopped(reset);
feed(65,6);seq+=6;feed(65);stopped(reset);
feed(null);now+=15000;feed(65);
assert.equal(session(),null);assert.equal(card.hidden,true);
assert.match(last,/15 秒/);assert.deepEqual(calls,[]);
seq=0xfffffff9;
const wrapped=start();feed(65,12);requestOnce(wrapped);
console.log('PASS recovery rechecks, replay, nonconsecutive frames, expired session and uint32 rollover');

// A visible branch change cannot be repaired by an endpoint that only
// appears correct modulo 180 degrees. No attempted capture until restart.
const uncertain=start();
feed(127);feed(132);
feed(245,18);stopped(uncertain);
assert.equal(s.turnArrival(uncertain,sample(s.shown)),'');
assert.match(text('action'),/停止本组/);
feed(null);feed(65,20);stopped(uncertain);
s.guideRepeat();
assert.equal(session(),null);
const fresh=start();feed(65,12);requestOnce(fresh);
const nearSquare=[260,250,150],square=start(46,66,{dims:nearSquare});
feed(90,1,{dims:nearSquare});feed(93,1,{dims:nearSquare});
feed(66,16,{dims:nearSquare});stopped(square);
assert.match(text('action'),/停止本组/);
const changed=start(23,48,{dims:[260,234,150]});
feed(48,18,{dims:[260,245,150]});stopped(changed);
assert.equal(s.turnArrival(changed,sample(s.shown)),'');
assert.match(text('evidence'),/接近正方形/);
console.log('PASS visible modulo-180 and near-square modulo-90 crossings require restart');

// The local module has no access to the ledger, requests or writable state.
const frozen=start(),a=sample(live(65,{z:75}));
frozen.seen=a;frozen.lastSeen=now;
const ctx={session:frozen,sample:a,now,turned:s.turned,turnStable:s.turnStable,
  isOpening:s.isOpening,isTurnTarget:s.isTurnTarget};
const before=structuredClone(frozen);
Object.freeze(frozen.prior);Object.freeze(frozen);
assert.equal(recovery.observe(ctx),true);
assert.deepEqual(structuredClone(frozen),before);
assert.equal(recovery.decorate({...ctx,state:'wait'},null),null);
const v=Object.freeze({phase:'turn',away:'right',remaining:3});
assert.equal(recovery.decorate({...ctx,state:'wait',sample:{...a}},v),v);
assert.equal(recovery.decorate({...ctx,state:'pending'},v),v);
assert.equal(recovery.decorate({...ctx,state:'wait',now:now+181},v),v);
assert.equal(recovery.observe({...ctx,session:{...frozen,prior:[],move:{}}}),false);
assert.equal(recovery.observe({...ctx,session:{...frozen,reading:a}}),false);
console.log('PASS no receipt or controller mutation, no stale advice, no placement or pending override');
