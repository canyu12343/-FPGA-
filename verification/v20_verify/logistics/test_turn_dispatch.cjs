'use strict';
// One in-memory page. Exercise the actual guided controller, coach, report,
// desk, target search and receiving buttons. No browser, socket or file data.
const assert = require('node:assert/strict');
const fs = require('node:fs'), vm = require('node:vm'), path = require('node:path');
const dir = path.resolve(__dirname, '../../../software/host_pc/geometry_v11/studio');
const read = name => fs.readFileSync(path.join(dir, name + '.js'), 'utf8');
const source = read('studio');
function section(a,b) {
  const i=source.indexOf(a), j=source.indexOf(b,i);
  assert.ok(i>=0&&j>i,'studio section changed '+a);
  return source.slice(i,j);
}
const noop=()=>{}, tick=()=>new Promise(resolve=>setImmediate(resolve));
const document={hidden:false}, ids=new Map(), listeners={};
class Element {
  constructor(tag) {
    this.tag=tag; this.ownerDocument=document;
    this.dataset={};this.style={};this.className='';this.classList={toggle:noop,add:noop,remove:noop};
    this.children=[];this.events={};this.disabled=false;this.open=false;this.textContent='';
  }
  get valueAsNumber(){return Number(this.value)}
  get validity(){return {valid:Number.isFinite(this.valueAsNumber)&&this.valueAsNumber>=this.min&&this.valueAsNumber<=this.max}}
  get lastElementChild(){return this.children.at(-1)}
  append(...nodes){for(const x of nodes){x.parent=this;this.children.push(x)}}
  replaceChildren(...nodes){this.children=[];this.append(...nodes)}
  remove(){if(this.parent)this.parent.children=this.parent.children.filter(x=>x!==this)}
  setAttribute(k,v){this[k]=v}
  getContext(){return new Proxy({},{get:()=>noop})}
  addEventListener(k,fn){(this.events[k]??=[]).push(fn)}
  fire(k){for(const f of this.events[k]||[])f()}
  click(){assert.ok(!this.disabled,'disabled '+this.textContent);this.fire('click');return this.onclick?.()}
  close(){this.open=false;queueMicrotask(()=>this.fire('close'))}
  showModal(){this.open=true}
  all(){return this.children.flatMap(x=>[x,...x.all()])}
  querySelector(q){
    return this.all().find(x=>q.split(/,\s*/).some(c=>c[0]==='.'?x.className===c.slice(1):
      c[0]==='#'?x.id===c.slice(1):c===x.tag));
  }
}
document.createElement=tag=>new Element(tag);
document.createElementNS=(_,tag)=>new Element(tag);
document.body=new Element('body');
document.addEventListener=(k,f)=>(listeners[k]??=[]).push(f);
function $(id) {
  if(!ids.has(id))ids.set(id,new Element(id));
  return ids.get(id);
}
$('targetLog').append(new Element('summary'),new Element('ol'));
const action=prefix=>$('dialogActions').children.find(x=>x.textContent.startsWith(prefix));
const currentPanel=()=>$('sheetText').querySelector('.parcelDesk');
function press(prefix){
  assert.equal($('sheet').open,true);
  const b=action(prefix);
  assert.ok(b,'missing action '+prefix+' / '+$('dialogActions').children.map(x=>x.textContent).join(','));
  b.click();
}

global.window=global;
require(path.join(dir,'packing.js'));
const desk=require(path.join(dir,'parcel-desk.js'));
const book=desk.ledger();
let now=1,seq=1000,shots=0,age=0,lastMessage='',mode='',packets=[],active,release;
const rpc=[], faults=[], timers=new Set();
const s=vm.createContext({
  document,$,set:(id,t)=>{$(id).textContent=t},write:t=>{lastMessage=t},why:String,fmt:String,nicePercent:String,
  table:()=>new Element('table'),console,performance:{now:()=>now},age:()=>age,when:()=>now,
  wait:async ms=>{now+=ms},request,clearTimeout:noop,addEventListener:noop,
  setInterval:f=>{timers.add(f);return f},clearInterval:f=>timers.delete(f),
  setTimeout:(f,n)=>{now+=n;queueMicrotask(f)},LocatorProof:{checksum:raw=>raw.testCrc},
  PackBench:global.PackBench,OmniDispatch:{...desk,ledger:()=>book},
  client:{physical:true,target_available:true,printed_entry:true,catalog:false},
  generation:4,trial:null,cloud:false,archive:false,snapshot:false,frozen:false,trialView:false,front:null,
  busy:false,repeatState:null,lastOK:1,withdrawAt:215,selected:'v19',tour:null,shown:null,
  slabs:null,drawRelay:null,endTurn:noop,paintTurn:null,stopReader:noop,expiryTimer:0,observedAt:null,lastFrameTimes:null,
  last:'',lastOpen:0,lastFPS:0,visits:[],Space:{revokeInk:noop},ctrl:[],heightView:false,above:null,
  heatLock:null,clearProbe:noop,clear:()=>{s.shown=null},status:noop,draw:noop,
  show:p=>{s.shown={...p,box:p.m.box,owner:s.generation};$('pack').disabled=false}
});
vm.runInContext('globalThis.window=globalThis',s);
for(const file of ['turn-recovery','turn-coach','target-search','parcel-panel'])vm.runInContext(read(file),s,{filename:file+'.js'});
vm.runInContext([
  section(' function newContext()', " $('hold').onclick"),
  section(' function currentLive()', ' function readOne('),
  section(' function dialog(', ' // The server counts'),
  section(' const targetPairs=', " $('groundProof').onclick"),
  section(" $('sheet').addEventListener('close'", " $('alignment').onclick"),
  section(' function lock(', ' function confirmPose('),
  section(' // BEGIN guided-turn', ' async function submit(')
].join('\n'),s,{filename:'station-fragments.js'});
const turning=()=>vm.runInContext('turning',s);

const cam={fx:585,fy:589,baseline_mm:30,cx:318,cy:237,d_cx:0,width:640,height:480};
const angles=[26,46,66],spans=[[420,210,166],[421,212,165],[419,209,167]];
function box(i,second=false) {
  const dims=second?[236,154,90]:spans[i].slice();
  const [l,w,h]=dims,t=angles[i]*Math.PI/180, xyz=[15,15,1000];
  const corners=Array.from({length:8},(_,k)=>{
    const x=(k&2? .5 : -.5)*l,z=(k&4? .5 : -.5)*w;
    return [xyz[0]+x*Math.cos(t)-z*Math.sin(t),xyz[1]+(k&1?-.5:.5)*h,
      xyz[2]+x*Math.sin(t)+z*Math.cos(t)];
  });
  return {dims,xyz,corners,volume_cm3:l*w*h/1000,accuracy_verified:false};
}
function frame(id){
  return {id,crc:100000+id,epoch:99,cal:22,generation:7,capture_class:42,
    tick:String((1n<<60n)+BigInt(id)*642512n)};
}
function live(i=0,repeat=false){
  const b=box(i),f=frame(repeat?seq:++seq);
  b.fresh=true;
  const m={cam,origin:'hardware',live:true,frame:f,capture_class:42,rx_generation:3,
    accuracy_verified:false,solid:{state:'live',frame:f.id,crc:f.crc,initial:101,box:b}};
  return {owner:s.generation,m,spatialKind:'cuboid',box:b};
}
function burst(target){
  const i=target?0:packets.length;
  const frames=Array.from({length:8},()=>frame(++seq));
  if(i===2&&mode==='old')for(let j=0;j<8;j++)frames[j]=frame(seq-21+j);
  if(i===2&&mode==='replay')frames[3].crc=packets[0].frames[4].crc;
  const m={cam,origin:'inspection',live:false,mode:target?'target':'measure',
    request:'shot-'+(++shots),frame:{...frames[7]},frames,rx_generation:3,capture_class:42,
    motion:.3,box:box(i,target&&mode!=='review'),outcome:'solid',accuracy_verified:false,acquisition:{post_trigger:true},
    evidence:{route:'review',solver:'v19_refine',used_reference:false,combined:'ok',visibility:'checked',
      motion:.3,source:'measured_floor',floor_observed:true,top:'ok',support_policy:'whole_frame',perimeter:{clear:true}}};
  if(i===2&&mode==='pre-trigger')m.acquisition.post_trigger=false;
  if(i===2&&mode==='rx')m.rx_generation++;
  if(i===2&&mode==='cal')m.frame.cal++;
  if(i===2&&mode==='foreign')m.origin='development';
  if(target&&mode==='target-reset'&&packets.length)m.rx_generation++;
  packets.push(m);return m;
}
function receipt(){
  const i=packets.length-1,frames=packets.map(x=>x.frame.id),mm=packets.map(x=>x.box.dims.slice());
  const r={phase:'recorded',total:i+1,frames,mm,guided:true,feedback:true,repeat_only:true,
    accuracy_verified:false,bearings:angles.slice(0,i+1)};
  if(i<2){
    r.next='token-'+frames[i];
    r.next_view={away:'right',simulated:true,feedback_required:true,support_checked:true,accuracy_verified:false,
      angle_deg:20,min_face_px:24,separation_deg:18,tolerance_deg:2,stop_deg:[angles[i+1]-2,angles[i+1]+2]};
  }else{
    const med=spans[0].slice(),vol=med[0]*med[1]*med[2]/1000;
    r.summary={ok:true,show_model:true,median_mm:med,median_volume_cm3:vol,views_deg:angles.slice(),
      projection:{compatible:true,movement_px:[1,2,3]},span_pct:[.48,1.44,1.21],angle_deg:40,ratio:1};
    if(turning().compare)r.turn_comparison={kind:'compared',links:3,count:3,method:'median',frames:frames.slice(),
      diagnostic_only:true,metric_authorized:false,accuracy_verified:false,mm:med.slice(),volume_cm3:vol,
      shift_px:3,view_shift_px:[1,2,3]};
    if(mode==='changed-wall')r.turn_comparison.kind='changed_wall';
    if(mode==='cross-links')r.turn_comparison.frames[0]++;
    if(mode==='weak')r.turn_comparison.links=2;
    if(mode==='bad-summary')delete r.summary.span_pct;
    if(mode==='shift')r.summary.projection.movement_px[1]=4.1;
    if(mode==='wrong-source')r.frames[0]++;
    if(mode==='roof')r.surface_notice={kind:'roof_conflict',index:3,frame:frames[2],crc:active.frame.crc,
      exposures:1,diagnostic_only:true,metric_authorized:false,accuracy_verified:false};
  }
  return r;
}

const delayed=new Set(['expired','hidden','owner','missing','timeout','vanish-return']);
async function request(url,options={}){
  rpc.push(url);
  const headers=options.headers||{}, t=turning(), token=s.repeatState?.next||'aimed';
  function check(value,text){if(!value)faults.push(mode+' '+text)}
  if(url==='/first-view'){
    const m=s.shown.m;
    check(headers['X-Printed']==='same-walls'&&headers['X-Upright']==='confirmed','opening');
    return {m:{phase:'position',total:0,frame:{...m.frame},capture_class:42,rx_generation:m.rx_generation,
      initial:m.solid.initial,anchor:m.solid.box,diagnostic_only:true,metric_authorized:false,
      accuracy_verified:false,printed_start:'direct',setup:null,age_ms:15}};
  }
  if(url==='/do/compare-stop')return {m:{stopped:true}};
  if(['/do/compare','/do/measure','/do/target'].includes(url)){
    check(options.method==='POST','method');
    if(t)check(t.compare?url==='/do/compare'&&headers['X-Front']===token:url==='/do/measure','mode/token');
    active=burst(url==='/do/target');
    return {m:{phase:'running',request:active.request}};
  }
  if(url==='/state')return {m:{phase:'ready',has_report:true,request:active.request}};
  if(url==='/observation?id='+active.request)return {m:active,raw:{testCrc:active.frame.crc}};
  check(url==='/repeat'&&headers['X-Series']===token&&headers['X-Upright']==='confirmed'&&
    headers['X-Observation']===active.request,'wrong handoff');
  const answer={m:receipt()};
  if(packets.length===3&&delayed.has(mode))await new Promise(r=>{release=r});
  return answer;
}
async function feed(i,n,repeated=false){
  for(let j=0;j<n;j++){
    if(mode==='lag'&&s.repeatState?.total===3)break;
    s.shown=live(i,repeated);now+=26;s.parcelFrame();s.onTurnFrame();
    if(s.busy||turning()?.probing)await tick();
  }
  await tick();
}
function reset(name){
  assert.ok(!turning()&&!s.repeatState&&!$('sheet').open&&!s.snapshot,'prior group leaked');
  mode=name;packets=[];rpc.length=0;release=null;age=0;lastMessage='';
  s.shown=live();s.lastOK=now;
}
async function triad(name,print=false){
  reset(name);
  $('repeatView').click();
  press(print?'印刷纸箱':'确认同一只箱');
  assert.ok(turning());assert.equal($('dispatch').disabled,true);
  await feed(0,15,true);
  assert.equal(packets.length,0,'duplicate frames triggered a measurement');
  await feed(0,34);
  assert.equal(s.repeatState?.total,1,name+' A '+lastMessage);
  assert.equal(rpc.filter(x=>x==='/first-view').length,Number(print));
  await feed(0,19);
  assert.equal($('turnCoach').dataset.away,'right',name+' arrow');
  assert.equal(packets.length,1,'same bearing recorded twice');
  await feed(1,32);
  assert.equal(s.repeatState?.total,2,name+' B '+lastMessage);
  await feed(2,32);
  assert.equal(packets.length,3,name+' C '+lastMessage);
  if(delayed.has(name)){
    assert.ok(s.busy&&release,'missing pending /repeat');
    if(name==='hidden'){
      document.hidden=true;
      for(const f of listeners.visibilitychange)f();
      document.hidden=false;
    }else if(name==='expired')age=216;
    else if(name==='owner')s.generation++;
    else if(name==='missing')s.shown.spatialKind=null;
    else if(name==='timeout')now+=15001;
    else if(name==='vanish-return'){
      s.shown=live(2);s.shown.spatialKind=null;s.onTurnFrame();
      s.shown=live(2);s.onTurnFrame();
    }
    release();await tick();
  }
  assert.equal(s.busy,false,name+' stayed busy');
  assert.equal(turning(),null,name+' session not released');
  assert.equal($('turnCoach').hidden,true,name+' stale coaching');
  assert.equal($('dispatch').disabled,false,name+' dispatch locked');
  assert.equal(timers.size,0);
}

function register(count,lane){
  const panel=currentPanel();
  assert.ok(panel,'no dispatch panel '+lastMessage);
  assert.equal(panel.dataset.route,lane);
  const save=panel.querySelector('.go');
  assert.ok(save&&!save.disabled);
  assert.equal(book.list().length,count-1,'registration must be manual');
  save.click();
  assert.equal(save.disabled,true);
  const rows=book.list();
  assert.equal(rows.length,count);
  assert.equal(rows.at(-1).kind,lane);
  assert.equal(rows.at(-1).frames.split('|').length,packets.length*8);
  assert.match(panel.querySelector('.pd-receipt').textContent,/已登记/);
  assert.match(panel.querySelector('.pd-list').children[0].textContent,new RegExp('本页 '+count+' 件'));
  return rows.at(-1);
}
async function series(name,print,count){
  await triad(name,print);
  const memo=s.repeatState;
  assert.equal(memo?.total,3,lastMessage);
  assert.equal(memo.compareRequested,print);
  assert.equal(memo.proofs.length,3);
  assert.equal(memo.proofs.every(p=>p?.source==='static'),true);
  press('按复测值分拣');
  const row=register(count,'B');
  assert.deepEqual(Array.from(row.dims),spans[0]);
  for(const p of memo.proofs)assert.throws(()=>book.add(p,desk.defaults()),/已经登记/);
  $('sheet').close();await tick();
  $('repeatView').click();
  press('按复测值分拣');
  const p=currentPanel();
  assert.equal(p.querySelector('.go').disabled,true,'reopened report offered duplicate');
  assert.equal(p.querySelector('.pd-receipt').textContent,
    '已登记第 '+row.id+' 件 · '+desk.labels[row.kind]+' · 条件已锁定');
  assert.equal(p.querySelector('.pd-upright').querySelector('input').disabled,true);
  const next=action('结束本组');
  assert.equal(next?.id,'seriesNext');
  next.click();await tick();
  assert.equal($('sheet').open,false);
  assert.equal(s.repeatState,null,'previous receipt still occupies the next box');
  assert.equal(book.list().length,count);
}
async function pair(name,count){
  // No reset helper here. The preceding series must itself release the page.
  mode=name;packets=[];rpc.length=0;
  s.shown=live();s.lastOK=now;
  $('dispatch').click();
  assert.equal(currentPanel().querySelector('.go').disabled,true,'preview registered');
  press('自动找箱并分拣');await tick();
  assert.equal(packets.length,2,name+' '+lastMessage);
  assert.equal(s.busy,false);
  assert.equal(timers.size,0);
  if(name==='target-reset'){
    assert.equal(s.snapshot,false,'stale report replaced live receiver');
    assert.match(lastMessage,/原读数已撤回/);
    assert.equal($('sheet').open,false,'cross-RX pair offered');
    $('dispatch').click();
    assert.equal(currentPanel().querySelector('.go').disabled,true);
    assert.equal(book.list().length,count);
    $('sheet').close();
  }else{
    assert.equal(s.snapshot,false);
    const review=action('同一箱，转面复核');
    assert.ok(review&&review.disabled);
    assert.ok(currentPanel().querySelector('.go').disabled);
    s.lastOK=now;s.shown=live(0,true);s.parcelFrame();
    assert.ok(currentPanel().querySelector('.go').disabled,'last inspected frame authorized');
    s.shown=live();
    s.shown.box=s.shown.m.solid.box={...box(0,true),fresh:true};s.parcelFrame();
    assert.ok(!review.disabled);
    register(count,'A');
    assert.equal(review.disabled,true,'registered pair offered a second route');
    assert.equal(action('结束本组'),undefined);
    press('确认上一件已移开');
  }
  await tick();
  assert.equal(s.snapshot,false);
}
async function reviewStart(noFrame=false){
  reset('review');
  $('dispatch').click();press('自动找箱并分拣');await tick();
  assert.equal(packets.length,2);assert.equal(s.snapshot,false);
  assert.ok(action('同一箱，转面复核').disabled);
  s.lastOK=now;s.shown=live();s.parcelFrame();
  assert.ok(!action('同一箱，转面复核').disabled);
  const panel=currentPanel(),field=panel.all().find(x=>x['aria-label']==='边长浮动 %');
  field.value=26;panel.querySelector('.pd-fields').fire('input');
  assert.equal(action('同一箱，转面复核').disabled,true);
  field.value=3;panel.querySelector('.pd-fields').fire('input');
  press('同一箱，转面复核');await tick();
  assert.equal(s.snapshot,false);assert.equal(turning(),null);
  assert.equal(s.repeatState,null);
  if(noFrame){
    now+=15001;s.checkParcelTime();await tick();
    assert.ok(!$('sheet').open&&!turning()&&packets.length===2);
    return;
  }
  s.lastOK=now;s.shown=live(0,true);s.parcelFrame();
  assert.ok(!action('确认同一只箱'),'accepted the last target frame');
  s.shown=live();s.shown.spatialKind=null;s.parcelFrame();
  assert.ok(!action('确认同一只箱'),'offered a turn without a current cuboid');
  s.shown=live();s.parcelFrame();await tick();
  assert.ok(action('确认同一只箱'),'missing new confirmation');
  assert.equal(turning(),null,'prior search confirmation armed a turn');
  assert.deepEqual(rpc.filter(x=>x.startsWith('/do/')),['/do/target','/do/target']);
  const prior=packets;packets=[];
  return prior;
}
async function reviewInvalid(test){
  await reviewStart();
  const old=action('确认同一只箱');
  if(test==='hidden'){
    document.hidden=true;for(const f of listeners.visibilitychange)f();document.hidden=false;
  }else if(test==='stale'){
    age=216;
  }else if(test==='timeout'){
    now+=180001;s.checkParcelTime();
  }else if(test==='rx'){
    s.shown=live();s.shown.m.rx_generation++;s.parcelFrame();
  }else if(test==='cancel'){
    $('sheet').close();await tick();
  }else{
    s.shown=live(1);
  }
  old.click();await tick();
  assert.ok(!turning()&&!s.repeatState&&!$('sheet').open,'stale handoff '+test);
  assert.equal(packets.length,0);
}
async function reviewSeries(overlap){
  const old=await reviewStart();
  const used=old.flatMap(m=>m.frames.map(f=>f.crc));
  press(overlap?'确认同一只箱':'印刷纸箱');
  assert.ok(turning());assert.equal(turning().prior.length,0);
  const base=s.request;
  s.request=async(url,opts)=>{
    const r=await base(url,opts);
    if(url.startsWith('/observation?')&&packets.length===overlap)r.m.frames[1].crc=used[0];
    return r;
  };
  try{
    await feed(0,34);
    if(turning()){await feed(0,19);await feed(1,32)}
    if(turning())await feed(2,32);
  }finally{s.request=base}
  assert.equal(turning(),null);
  if(overlap){
    assert.equal(rpc.filter(x=>x==='/repeat').length,overlap-1,'target exposure reached /repeat');
    assert.ok(!s.repeatState&&!$('sheet').open);
    assert.match(lastMessage,/找箱帧/);
    return;
  }
  assert.equal(rpc.filter(x=>x==='/do/compare').length,3);
  assert.equal(rpc.filter(x=>x==='/repeat').length,3);
  assert.equal(s.repeatState?.total,3,lastMessage);
  assert.ok(packets.every(p=>p.frames.every(f=>!used.includes(f.crc))));
  press('按复测值分拣');
  const row=register(4,'B');
  assert.equal(row.frames.split('|').length,24);
  press('结束本组');await tick();
}
async function catchup(){
  const first={id:0,tick:'1'},last={id:0xffffffff,tick:String((1n<<64n)-1n)};
  assert.ok(s.parcelAfter(first,last)&&!s.parcelAfter(last,first));
  await triad('lag');
  const previous=action('按复测值分拣');
  press('按复测值分拣');
  const save=currentPanel().querySelector('.go');
  assert.equal(save.disabled,true);
  assert.match(currentPanel().querySelector('.pd-receipt').textContent,/等待第 3 停/);
  s.shown=live(2,true);s.parcelFrame();
  assert.equal(save.disabled,false,'same frame ID, CRC and tick should release an initial wait');
  s.shown=live(2);s.parcelFrame();
  assert.equal(save.disabled,false);
  press('结束本组');await tick();
  await triad('new-receipt');
  previous.click();
  assert.ok(action('按复测值分拣')&&!currentPanel(),'older dialog consumed a new confirmation');
  press('结束本组');await tick();
}
async function withdrawn(fault){
  await triad('withdrawn');
  const memo=s.repeatState;
  if(fault!=='report')press('按复测值分拣');
  s.shown=live(2);
  if(fault==='age')age=216;
  else if(fault==='moved')s.shown=live(1);
  else if(fault==='crc')s.shown.m.solid.crc++;
  else if(fault==='clock')s.shown.m.frame.tick=memo.parcelEnd.frame.tick;
  else if(fault==='cal')s.shown.m.frame.cal++;
  else if(fault==='light')s.shown.poorLight=true;
  else {
    s.shown.m.solid={state:'facets'};s.shown.box=null;s.shown.spatialKind=null;
  }
  if(fault==='click'||fault==='age')currentPanel().querySelector('.go').click();
  else s.parcelFrame();
  assert.equal(s.repeatState,memo,'report lost '+fault);
  if(fault==='report')press('按复测值分拣');
  assert.equal(currentPanel().querySelector('.go').disabled,true,'save stayed active '+fault);
  age=0;s.shown=live(2);s.parcelFrame();
  assert.equal(currentPanel().querySelector('.go').disabled,true,'similar carton restored old ticket '+fault);
  $('sheet').close();await tick();$('repeatView').click();press('按复测值分拣');
  assert.equal(currentPanel().querySelector('.go').disabled,true,'reopening restored old ticket '+fault);
  assert.equal(book.list().length,4);
  press('结束本组');await tick();
}
async function staticDesk(reason){
  reset(reason);
  const m=burst(false);
  s.inspectDisplay({m});
  assert.ok(s.snapshot);
  if(reason==='old-snapshot')now+=15001;
  $('dispatch').click();
  const panel=currentPanel(),save=panel.querySelector('.go');
  assert.equal(panel.dataset.route,'B','snapshot advice should remain visible');
  assert.ok(save.disabled,'snapshot alone is sufficient to save');
  const observe=f=>{s.lastOK=now; s.shown=f;s.parcelFrame()};
  if(reason==='old-snapshot'){
    assert.ok(s.snapshot,'old report should stay on screen');
    press('返回实时取景');await tick();return;
  }
  assert.ok(!s.snapshot&&!s.shown,'inspection failed to release the live camera');
  if(reason==='no-hardware'){
    now+=15001;s.checkParcelTime();
  }else{
    // Still stuck behind the last measured frame, then its exact final exposure.
    seq-=2;observe(live());observe(live());
    assert.ok(save.disabled);
    if(reason==='new-item'){
      const other=live();
      other.box=other.m.solid.box={...box(0,true),fresh:true};observe(other);
    }else{
      observe(live());
      assert.ok(!save.disabled,'matching independent exposure did not unlock entry');
      const next=live(),h=next.m.frame;
      if(reason==='return')next.spatialKind=null;
      if(reason==='CRC')h.crc=next.m.solid.crc=m.frames[2].crc;
      if(reason==='reset')next.m.rx_generation++;
      if(reason==='regress')h.tick=m.frame.tick;
      if(reason==='timeout')now+=180001;
      if(reason==='dark')next.poorLight=true;
      if(reason==='late-at-click'){
        age=216;save.click();age=0;
      }else if(reason==='detached'){
        $('sheet').close();await tick();
        assert.equal(book.list().length,4);return;
      }else if(reason==='accept'){
        register(5,'B');press('返回实时取景');await tick();return;
      }else observe(next);
    }
  }
  assert.ok(save.disabled,'ticket remained active '+reason);
  observe(live());
  assert.ok(save.disabled,'similar item revived ticket '+reason);
  assert.equal(book.list().length,4);
  press('返回实时取景');await tick();
}
async function replayWalk(){
  reset('replay-walk');
  const v19=box(0),sample={ref:'synthetic',index:1};
  s.archive=true;
  s.shown={owner:s.generation,box:v19,m:{origin:'development',sample,v19,live:false,ruler:[17,18,19]}};
  const walk=$('parcelWalk'),lines=()=>walk.children.map(x=>x.lastElementChild.textContent);
  s.replayParcel();
  assert.equal(walk.hidden,false);
  assert.deepEqual(lines(),['V19 · 开发回放','本组未采集','420.0 × 210.0 × 166.0','B 道']);
  $('dispatch').click();
  assert.equal(currentPanel().querySelector('.go').disabled,true);
  assert.equal($('dialogActions').children.length,0);
  $('sheet').close();await tick();
  s.shown.box=s.shown.m.v19=null;s.replayParcel();
  assert.deepEqual(lines(),['V19 · 拒测','本组未采集','无有效三边','不分道']);
  s.shown.box=v19;s.shown.m.v19={...v19};s.replayParcel();
  assert.equal(lines().at(-1),'不分道','wrong source model in replay');
  s.selected='auto';s.replayParcel();
  assert.ok(walk.hidden&&!walk.children.length);
  s.selected='v19';s.shown=null;s.replayParcel();
  assert.ok(walk.hidden&&!walk.children.length);
  assert.equal(book.list().length,4);
}
(async()=>{
  for(const name of [...delayed,'rx','cal','foreign','old','pre-trigger']){
    await triad(name,name==='hidden');
    if(name==='vanish-return'){
      assert.ok(s.repeatState?.summary&&s.repeatState.parcelInterrupted);
      assert.ok($('sheet').open&&!action('按复测值分拣'));
      $('sheet').close();await tick();$('repeatView').click();
      assert.ok(!action('按复测值分拣'),'reopened report restored authorization');
      press('结束本组');await tick();
      continue;
    }
    assert.equal(s.repeatState,null,name+' published a late report');
    assert.equal($('sheet').open,false,name+' stale dialog');
    assert.equal(rpc.filter(x=>x==='/repeat').length,delayed.has(name)?3:2,name+' posted a stale observation');
    if(name==='hidden')assert.ok(rpc.includes('/do/compare-stop'));
  }
  console.log('PASS pending C revoked on age, hidden, owner, missing and timeout; mismatch RX, calibration, source and pre-trigger');
  for(const name of ['changed-wall','cross-links','weak','wrong-source','shift','roof','replay']){
    await triad(name,['changed-wall','cross-links','weak'].includes(name));
    assert.ok(!$('sheet').open||!action('按复测值分拣'),name+' enabled registration');
    if($('sheet').open)press('结束本组');
    assert.equal(s.repeatState,null,name+' failed to reset');
  }
  await triad('bad-summary');
  assert.ok(!s.repeatState&&!$('sheet').open,'malformed report stuck at 3/3');
  assert.match(lastMessage,/不完整|停止/);
  assert.equal(book.list().length,0);
  await series('ordinary',false,1);
  await pair('target-reset',1);
  await series('printed',true,2);
  await pair('target',3);
  assert.equal(book.csv().split('\r\n').length,5);
  assert.ok(!/data:image|raw_left|raw_right|actual|true_mm/.test(book.csv()));
  assert.deepEqual(faults,[]);
  console.log('PASS comparison, projection, roof, exposure replay, malformed memo and direct next-item reset');
  console.log('PASS ordinary and printed guided series, median B, 24-frame dedup, pair RX reset, next box A');
  await reviewStart(true);
  for(const reason of ['hidden','stale','timeout','cancel','rx','angle'])await reviewInvalid(reason);
  for(const overlap of [1,2,3,0])await reviewSeries(overlap);
  assert.deepEqual(faults,[]);
  console.log('PASS fresh confirmation, search CRC excluded before each stop, pair to printed triad to one manual entry');
  await catchup();
  for(const fault of ['live','report','click','age','moved','crc','clock','cal','light'])await withdrawn(fault);
  console.log('PASS series loss withdraws registration while keeping report, including click race and lookalike return');
  await replayWalk();
  console.log('PASS development-only route preview, rejected/missing model, no ledger or ruler fallback');
  s.archive=false;s.selected='v19';
  for(const failure of ['old-snapshot','no-hardware','new-item','return','CRC','reset','regress',
    'timeout','dark','late-at-click','detached','accept'])await staticDesk(failure);
  console.log('PASS new live witness required for inspection, withdrawal, no return after loss, manual save');
  assert.equal(book.list().length,5);
})().catch(e=>{console.error(e,lastMessage,faults);process.exitCode=1});
