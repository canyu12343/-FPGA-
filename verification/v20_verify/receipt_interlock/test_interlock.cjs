'use strict';
// No camera, browser, saved observations or server. Drive the same DOM events
// and post-trigger synthetic exposures as the end-to-end guided-turn fixture.
const assert=require('node:assert/strict');
const fs=require('node:fs'),path=require('node:path'),vm=require('node:vm');
const fixture=path.resolve(__dirname,'../logistics/test_turn_dispatch.cjs');
const src=fs.readFileSync(fixture,'utf8'),end=src.lastIndexOf('(async()=>{');
assert.ok(end>0,'guided DOM fixture changed');
const station=vm.compileFunction(src.slice(0,end)+`
  spans.splice(0,3,[282,180,120],[283,180,120],[280,180,120]);
  return {s,$,book,press,action,currentPanel,tick,triad,live,reset,burst,feed,reviewStart,
    faults,document,listeners,age:n=>{age=n},witness:(i=0)=>{s.lastOK=now;s.shown=live(i);s.parcelFrame()}};
`,['require','__dirname'],{filename:fixture})(require,path.dirname(fixture));
const {s,$,book,press,action,currentPanel,tick,triad,live,reset,burst,feed,reviewStart,
  faults,document,listeners}=station;
const save=()=>currentPanel().querySelector('.go');
const notice=()=>currentPanel().querySelector('.pd-receipt').textContent;
async function pair(){
  reset('review');
  $('dispatch').click();press('自动找箱并分拣');await tick();
  station.witness();
  assert.equal(currentPanel().dataset.route,'review');
}
async function close(){
  $('sheet').close();await tick();
}
async function still(old){
  reset('still');
  const m=old||burst(false);
  s.inspectDisplay({m});
  $('dispatch').click();station.witness();
  return m;
}
async function remove(series=false){
  const b=action(series?'结束本组':'确认上一件已移开');
  assert.ok(b&&!b.hidden&&!b.disabled&&b.textContent.includes('确认上一件已移开'));
  b.click();await tick();
  assert.ok(!$('sheet').open&&!s.repeatState);
  assert.equal(s.OmniDispatchPanel.handoff.waiting(),null);
  return b;
}
async function main(){
  await pair();
  const firstButton=save().textContent;
  save().click();
  const firstNotice=notice();
  assert.equal(book.list().length,1);
  assert.ok(action('同一箱，转面复核').disabled);
  const first=book.csv();
  press('返回实时取景');await tick();
  // No physical handoff. Fresh independent exposures used to count a second
  // item when the operator followed the instruction to measure again.
  await triad('same-box');
  press('按复测值分拣');
  const oldCard=currentPanel();
  const oldMemo=s.repeatState,oldItem=s.OmniDispatch.fromSeries(oldMemo,oldMemo.proofs);
  if(!save().disabled)save().click();
  assert.equal(book.list().length,1,'pair and independent triad counted one carton twice');
  assert.match(firstButton,/计入人工复核队列/);
  assert.match(firstNotice,/已计入人工复核队列/);
  assert.ok(save().disabled);
  assert.match(notice(),/已登记第 1 件/);
  assert.equal(book.csv(),first);
  assert.throws(()=>book.add(oldItem,s.OmniDispatch.defaults()),/已登记第 1 件/);
  document.hidden=true;
  for(const f of listeners.visibilitychange)f();
  action('结束本组').click();
  assert.ok($('sheet').open&&s.OmniDispatchPanel.handoff.waiting());
  document.hidden=false;
  const retired=await remove(true);
  assert.equal(book.csv(),first);
  assert.throws(()=>book.add(oldItem,s.OmniDispatch.defaults()),/换件前/);
  oldCard.querySelector('.go').fire('click');
  // Even a freshly constructed memo for these unspent 24 frames is too old.
  s.repeatState={...oldMemo,parcelOwner:s.generation};
  station.witness(2);$('dispatch').click();
  assert.ok(save().disabled);
  assert.match(notice(),/换件前/);
  press('结束本组');await tick();
  assert.equal(book.csv(),first);
  console.log('PASS pair to independent triad counted once, hidden handoff, late click and rebuilt memo');

  await still();
  assert.ok(!save().disabled);
  save().click();
  const second=book.csv();
  assert.ok(second.startsWith(first)&&book.list().length===2);
  retired.click();
  assert.equal(s.OmniDispatchPanel.handoff.waiting().id,2);
  press('返回实时取景');await tick();
  const pending=await still();
  assert.ok(save().disabled);
  assert.match(notice(),/已登记第 2 件/);
  const stale=save();
  await remove();
  stale.fire('click');
  await still({...pending,frames:pending.frames.map(f=>({...f}))});
  assert.ok(save().disabled);
  assert.match(notice(),/换件前/);
  press('返回实时取景');await tick();
  await still();
  assert.ok(!save().disabled);
  station.age(216);save().click();station.age(0);
  station.witness();
  assert.ok(save().disabled);
  assert.equal(book.csv(),second);
  press('返回实时取景');await tick();
  console.log('PASS next still, stale handoff button, reconstructed still and loss at click');

  // An unrelated page or closing the dialog never means the box was removed.
  await pair();save().click();
  const third=book.csv();
  assert.ok(third.startsWith(second)&&book.list().length===3);
  await close();
  // A different, still-unspent pair may be measured again while waiting.
  // Neither turning nor ending that group acknowledges removal.
  await reviewStart();
  press('确认同一只箱');
  await feed(0,34);await feed(0,19);await feed(1,32);await feed(2,32);
  const cachedSearch=s.repeatState.searchProof;
  press('按复测值分拣');
  assert.ok(save().disabled);
  assert.match(notice(),/已登记第 3 件/);
  press('查看复测报告');
  press('结束本组');await tick();
  assert.equal(s.OmniDispatchPanel.handoff.waiting().id,3);
  s.archive=true;s.shown=null;
  $('dispatch').click();
  assert.ok(!action('确认上一件已移开')&&save().disabled);
  await close();
  s.archive=false;
  $('dispatch').click();
  assert.ok(save().disabled&&!s.shown);
  await remove();
  assert.equal(book.csv(),third);
  await reviewStart();
  press('印刷纸箱');
  await feed(0,34);await feed(0,19);await feed(1,32);await feed(2,32);
  const mixed=s.OmniDispatch.fromSeries({...s.repeatState,searchProof:cachedSearch},s.repeatState.proofs);
  assert.ok(mixed,'crossing observations otherwise pass geometry and freshness ordering');
  assert.throws(()=>book.add(mixed,s.OmniDispatch.defaults()),/换件前/);
  press('按复测值分拣');
  assert.ok(!save().disabled);
  save().click();
  const fourth=book.csv(),revisions=book.revisions();
  assert.ok(fourth.startsWith(third)&&book.list().length===4);
  assert.equal(revisions.trim().split('\r\n').length,2);
  await close();$('dispatch').click();
  assert.match(notice(),/已登记第 4 件/);
  await remove(true);
  assert.equal(book.csv(),fourth);
  assert.equal(book.revisions(),revisions);
  console.log('PASS review while locked, replay, no model, stale search + new stops rejected, fresh 40 frames and CSV');
  assert.deepEqual(faults,[]);
}
main().catch(e=>{console.error(e);process.exitCode=1});
