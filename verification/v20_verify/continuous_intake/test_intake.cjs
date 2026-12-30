'use strict';
// In-memory DOM, receiver, clocks and transport. Exercise the actual toolbar,
// target loop, review dialogs, guided turns and ledger without a live page.
const assert=require('node:assert/strict');
const fs=require('node:fs'),path=require('node:path'),vm=require('node:vm');
const fixture=path.resolve(__dirname,'../logistics/test_turn_dispatch.cjs');
const src=fs.readFileSync(fixture,'utf8'),end=src.lastIndexOf('(async()=>{');
assert.ok(end>0,'station fixture changed');
const create=vm.compileFunction(src.slice(0,end)+`
  spans.splice(0,3,[282,180,120],[283,180,120],[280,180,120]);
  vm.runInContext(section(' function poorLight(m){',' function lightNote('),s);
  s.canvas={classList:{contains:()=>false}};
  vm.runInContext(section(' function offline(',' const threaded='),s);
  function frameIn(ms=26,edit=()=>{},step=1,delayed=0){
    seq+=step-1;now+=ms;s.observedAt=now-delayed;s.lastOK=now;
    s.shown=live();
    Object.assign(s.shown.m,{loc_ok:true,loc_error:0,dt:0,luma:[97,99]});
    edit(s.shown);s.parcelFrame();
  }
  return {s,$,action,currentPanel,press,frameIn,book,tick,turning,feed,triad,rpc,reset,document,listeners,
    faults,timers,note:()=>lastMessage,packets:()=>packets,clearShots:()=>{packets=[]},
    again:()=>{now+=26;s.parcelFrame()},advance:n=>{now+=n;s.checkParcelTime()},
    intake:()=>vm.runInContext('intake',s),age:n=>{age=n},mode:x=>{mode=x}};
`,['require','__dirname'],{filename:fixture});
const h=create(require,path.dirname(fixture));
const {s,$,action,currentPanel,press,frameIn,book,tick,turning,feed,rpc,reset,document,listeners,
  faults,timers,note,packets,clearShots,again,advance,intake,age}=h;
const save=()=>currentPanel().querySelector('.go');
const targetCount=()=>rpc.filter(x=>x==='/do/target').length;
const empty=q=>{q.spatialKind=null;q.box=null;q.m.solid={state:'waiting'}};
const count=(n,...args)=>{for(let i=0;i<n;i++)frameIn(...args)};
function off(){
  assert.equal(intake(),null,note());
  assert.ok(!s.busy&&!turning()&&timers.size===0,note());
}
function arm(){
  reset('review');
  $('intake').click();
  assert.equal(intake()?.phase,'wait',note());
  assert.equal($('intake')['aria-pressed'],'true');
}
async function found(){
  await tick();
  assert.equal(intake()?.phase,'card',note());
  assert.ok(!s.snapshot&&$('sheet').open&&!$('stopIntake').hidden);
  assert.ok(save().disabled,'must wait for the fresh live witness');
  frameIn();
  assert.ok(!save().disabled,note());
}
async function gates(){
  reset('review');count(20);
  assert.equal(targetCount(),0,'default must be off');
  $('intake').click();
  for(let i=0;i<4;i++)again();
  frameIn(26,undefined,1,150); // Arrived after click, exposed before it.
  assert.ok(!intake().still);
  count(7,51,undefined,2);
  assert.ok(intake().still.ms>=250&&intake().still.n===7);
  assert.equal(targetCount(),0,'under eight distinct observations');
  frameIn(26,empty);
  count(8,47);
  assert.ok(intake().still.n===8&&intake().still.ms<250);
  assert.equal(targetCount(),0,'only host clock ready');
  frameIn(26,empty);
  count(12,11);
  assert.ok(intake().still.ms<250);
  assert.equal(targetCount(),0,'only sensor clock ready');
  frameIn(26,empty);
  count(10);
  frameIn(26,q=>{q.m.solid.initial=222});
  assert.equal(intake().still.n,1,'reacquisition must start a new window');
  count(11);assert.equal(targetCount(),0);
  frameIn();assert.equal(targetCount(),1);
  for(let j=0;j<8;j++)again();
  assert.equal(targetCount(),1,'only one request while first one is in flight');
  await found();
  assert.equal(targetCount(),2);
  assert.equal(book.list().length,0);
  $('stopIntake').click();off();
  assert.ok(currentPanel()&&!save().disabled,'stopping leaves manual review available');
  $('sheet').close();await tick();
  console.log('PASS default off, pre-click frames, 8 observations, both clocks, track change, one pair and manual witness');
}
async function cancellation(){
  for(const reason of ['user','timeout','hidden','disconnect','unfresh','profile','owner',
    'fit','archive','frozen','mode','rx','rewind','crc','miss']){
    arm();count(10);
    const prior=s.shown.m.frame;
    if(reason==='user')$('intake').click();
    if(reason==='timeout')advance(30001);
    if(reason==='hidden'){
      document.hidden=true;for(const f of listeners.visibilitychange)f();document.hidden=false;
    }
    if(reason==='disconnect')s.newContext();
    if(reason==='unfresh'){age(216);s.checkParcelTime();age(0)}
    if(reason==='profile')frameIn(26,q=>q.m.frame.cal++);
    if(reason==='owner'){s.generation++;s.checkParcelTime()}
    if(reason==='fit'){s.selected='prior';s.checkParcelTime();s.selected='v19'}
    if(reason==='archive'){s.archive=true;s.checkParcelTime();s.archive=false}
    if(reason==='frozen'){s.frozen=true;s.checkParcelTime();s.frozen=false}
    if(reason==='mode')$('measure').fire('click');
    if(reason==='rx')frameIn(26,q=>q.m.rx_generation++);
    if(reason==='rewind')frameIn(26,q=>{q.m.frame.tick=prior.tick});
    if(reason==='crc')frameIn(26,q=>{q.m.frame.crc=prior.crc});
    if(reason==='miss'){count(15,26,empty);advance(30001)}
    assert.equal(intake(),null,reason);
    count(16);
    assert.equal(targetCount(),0,reason);
    off();
  }
  const base=s.request;
  for(const reason of ['stop','offline','gate','generation']){
    arm();
    let resume;
    s.request=async(url,opts)=>{
      const r=await base(url,opts);
      if(url==='/do/target'&&['stop','offline'].includes(reason))await new Promise(ok=>{resume=ok});
      if(url.startsWith('/observation?')){
        if(reason==='gate')r.m.frames[0].crc=s.shown.m.frame.crc;
        if(reason==='generation')r.m.rx_generation++;
      }
      return r;
    };
    count(12);await tick();
    if(resume){
      if(reason==='stop')$('intake').click();else s.newContext();
      resume();await tick();
    }
    s.request=base;
    off();
    assert.equal(targetCount(),1,reason);
    assert.ok(!$('sheet').open&&!s.snapshot,'late result '+reason);
  }
  console.log('PASS stop, timeout, visibility, stream, profile, modes, late completion and first burst barrier');
}
async function reviewStops(){
  arm();count(12);await tick();
  assert.ok(currentPanel()&&save().disabled&&!s.shown&&!s.lastOK);
  s.offline();off();frameIn();
  assert.ok(save().disabled,'disconnect before the first witness restored eligibility');
  $('sheet').close();await tick();
  for(const edit of [q=>q.m.solid.frame++,q=>q.box.fresh=false,q=>q.m.loc_ok=false,
    q=>q.m.luma[0]=12,q=>q.m.glare=true,q=>q.m.dt=2,q=>q.m.solid.crc++]){
    arm();count(10);frameIn(26,edit);count(10);
    assert.equal(targetCount(),0,'bad exposure did not break still window');
    $('intake').click();off();
  }
  for(const why of ['close','expired','cancel','stop','turn','weak']){
    arm();count(12);await found();
    assert.match(currentPanel().querySelector('.pd-receipt').textContent,/同一箱，转面复核/);
    if(why==='close')$('sheet').close();
    else if(why==='expired'){
      advance(180001);off();assert.ok(save().disabled);
      $('sheet').close();
    }else{
      clearShots();press('同一箱，转面复核');await tick();
      if(why==='cancel')press('取消复核');
      else if(why==='stop')$('stopIntake').click();
      else{
        frameIn();press('印刷纸箱');assert.ok(turning());
        if(why==='turn')$('intake').click();
        else{
          h.mode('weak');
          await feed(0,34);await feed(0,19);await feed(1,32);await feed(2,32);
          off();assert.ok(!currentPanel()&&!action('按复测值分拣'));
          press('结束本组');
        }
      }
    }
    await tick();off();
    assert.ok(!$('sheet').open&&!s.repeatState,why);
    count(20);assert.equal(targetCount(),2);
  }
  await h.triad('ordinary');
  assert.ok(!currentPanel()&&action('按复测值分拣'),'manual route must still open the report first');
  press('结束本组');await tick();off();
  assert.equal(book.list().length,0);
  console.log('PASS invalid live evidence, modal cancel, timeout, turn stop, print failure and manual report');
}
async function workflow(){
  arm();
  count(30,26,empty);
  assert.equal(targetCount(),0,'empty workstation');
  count(12);await found();
  assert.equal(currentPanel().dataset.route,'review');
  assert.match(save().textContent,/人工复核队列/);
  assert.ok(!action('同一箱，转面复核').disabled);
  const search=packets().slice();clearShots();
  press('同一箱，转面复核');await tick();frameIn();
  assert.ok(!turning()&&action('确认同一只箱'));
  press('印刷纸箱');
  assert.ok(turning()?.searchProof);
  await feed(0,34);await feed(0,19);await feed(1,32);await feed(2,32);
  assert.equal(currentPanel()?.dataset.route,'review',note());
  assert.ok(!save().disabled&&action('查看复测报告'));
  assert.equal(book.list().length,0);
  assert.equal(new Set([...search,...packets()].flatMap(p=>p.frames.map(f=>f.crc))).size,40);
  save().click();
  const first=book.csv();
  assert.equal(book.list().length,1);
  count(40,26,empty);
  assert.equal(targetCount(),2,'absence cannot assert physical handoff');
  const firstButton=action('结束本组');
  assert.match(firstButton.textContent,/确认上一件已移开/);
  firstButton.click();await tick();
  assert.equal(intake()?.phase,'wait',note());
  count(11);assert.equal(targetCount(),2,'old stationary history counted again');
  frameIn();await found();
  assert.equal(targetCount(),4);
  firstButton.click();
  assert.equal(book.csv(),first);
  assert.ok(!save().disabled);
  save().click();save().fire('click');
  assert.equal(book.list().length,2);
  assert.ok(book.csv().startsWith(first));
  press('确认上一件已移开');await tick();
  assert.equal(intake()?.phase,'wait');
  count(12);await found();save().click();
  $('stopIntake').click();off();
  press('返回实时取景');await tick();
  $('intake').click();off();
  assert.match(note(),/先在物流分拣中确认换件/);
  $('dispatch').click();press('确认上一件已移开');await tick();
  count(25);off();
  assert.equal(targetCount(),6,'manual handoff must not silently re-enable the mode');
  assert.equal(book.list().length,3);
  assert.deepEqual(faults,[]);
  console.log('PASS 40 independent exposures, automatic suggestion only, manual entry and handoff, next identical carton');
}
(async()=>{await gates();await cancellation();await reviewStops();await workflow()})()
  .catch(e=>{console.error(e,note(),faults);process.exitCode=1});
