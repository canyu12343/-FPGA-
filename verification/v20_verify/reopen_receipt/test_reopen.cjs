'use strict';
// Reuse the synthetic camera and DOM. Drive the actual toolbar, dialog, report
// and receipt listeners, with no browser, board, saved observations or sockets.
const assert = require('node:assert/strict');
const fs = require('node:fs'), path = require('node:path'), vm = require('node:vm');
const fixture = path.resolve(__dirname, '../logistics/test_turn_dispatch.cjs');
const src = fs.readFileSync(fixture, 'utf8'), end = src.lastIndexOf('(async()=>{');
assert.ok(end > 0, 'guided DOM fixture changed');
const make = vm.compileFunction(src.slice(0, end) + `
  // A single 280 mm frame fits A. The three-stop upper bound is
  // 283 * 1.03 + 10 = 301.49 mm, so the real decision is review.
  spans.splice(0, 3, [282,180,120], [283,180,120], [280,180,120]);
  return {s,$,press,action,currentPanel,book,rpc,faults,feed,tick,live,triad,reviewStart,register};
`, ['require', '__dirname'], {filename: fixture});
const {s,$,press,action,currentPanel,book,rpc,faults,feed,tick,live,triad,reviewStart,register}
  = make(require, path.dirname(fixture));
const save = () => currentPanel().querySelector('.go');
const status = () => currentPanel().querySelector('.pd-receipt').textContent;
async function close(){
  assert.ok($('sheet').open);
  $('sheet').close();
  await tick();
}
async function reopen(){
  const before = book.csv(), calls = rpc.slice();
  $('dispatch').click();
  await tick();
  assert.ok($('sheet').open);
  assert.equal(book.csv(), before, 'opening a report must never register an item');
  assert.deepEqual(rpc, calls, 'opening a report must not trigger another exposure');
}
async function review(printed=false){
  await reviewStart();
  press(printed ? '印刷纸箱' : '确认同一只箱');
  await feed(0,34); await feed(0,19); await feed(1,32); await feed(2,32);
  assert.ok(s.repeatState?.searchProof && s.repeatState.total === 3);
  assert.equal(s.repeatState.compareRequested, printed);
  assert.ok(action('按复测值分拣'));
  return s.repeatState;
}
function loseModel(){
  s.shown=live(2);
  s.shown.m.solid={state:'facets'};
  s.shown.box=null;
  s.shown.spatialKind=null;
  s.parcelFrame();
}
async function next(){
  press('结束本组，准备下一件');
  await tick();
  assert.equal(s.repeatState,null);
  assert.ok(!$('sheet').open);
}
async function main(){
  const first=await review(true);
  press('按复测值分拣');
  assert.equal(currentPanel().dataset.route,'review');
  await close();
  await reopen();
  assert.equal(currentPanel()?.dataset.route,'review','toolbar fell back to the last live frame');
  assert.ok(!save().disabled && !currentPanel().querySelector('.pd-pass'));
  assert.ok(currentPanel().querySelector('.pd-link').children.length);
  assert.equal(book.list().length,0);
  press('查看复测报告');
  assert.ok(action('按复测值分拣'));
  assert.equal(s.repeatState,first);
  await close();
  loseModel();
  await reopen();
  assert.equal(currentPanel().dataset.route,'review');
  assert.match($('sheetTitle').textContent,/历史报告/);
  assert.match(status(),/撤销/);
  assert.ok(save().disabled);
  await close();
  s.shown=live(2);s.parcelFrame();
  await reopen();
  assert.ok(save().disabled);
  save().fire('click');
  assert.equal(book.list().length,0,'return of similar box restored a lost receipt');
  await next();
  await reopen();
  assert.equal(currentPanel().dataset.route,'A','new item should use the live frame again');
  assert.ok(save().disabled && action('自动找箱并分拣'));
  await close();
  console.log('PASS printed triad overrides A preview, no model, withdrawal, return, explicit next');

  await review();
  await close();
  await reopen();
  register(1,'review');
  const csv=book.csv();
  await close();
  await reopen();
  assert.match(status(),/已登记第 1 件/);
  assert.ok(save().disabled);
  await close();
  loseModel();
  await reopen();
  assert.match(status(),/已登记第 1 件/);
  assert.equal(currentPanel().dataset.route,'review');
  assert.ok(save().disabled);
  save().fire('click');
  assert.equal(book.csv(),csv);
  await next();
  console.log('PASS ordinary triad, saved receipt locked on reopen and after loss');

  for(const problem of ['links','proof','interrupted']){
    const memo=await review(true);
    await close();
    if(problem==='links')memo.turn_comparison.links=2;
    if(problem==='proof')memo.proofs[1]=memo.proofs[0];
    if(problem==='interrupted')memo.parcelInterrupted=true;
    await reopen();
    assert.equal(s.repeatState,memo);
    assert.match($('sheetTitle').textContent,/同箱复测/);
    assert.ok(!currentPanel()&&!action('按复测值分拣'),problem+' exposed a fallback route');
    await next();
  }
  await triad('ordinary');
  await close();
  await reopen();
  assert.equal(currentPanel().dataset.route,'review');
  assert.ok(!save().disabled);
  // No frame callback between close and reopen. The button must recheck
  // the current scene synchronously, not inherit the last dialog's state.
  await close();
  s.shown=null;
  await reopen();
  assert.ok(save().disabled);
  assert.match(status(),/撤销/);
  await close();
  s.shown=live(2);s.parcelFrame();
  await reopen();
  assert.ok(save().disabled);
  await next();
  await triad('lag');
  await close();
  await reopen();
  assert.ok(save().disabled);
  assert.match(status(),/等待第 3 停/);
  s.shown=live(2,true);s.parcelFrame();
  assert.ok(!save().disabled,'initially delayed live receiver should catch up');
  await next();
  assert.equal(book.csv(),csv);
  assert.deepEqual(faults,[]);
  console.log('PASS report-only failures, direct triad, no frame at reopen and delayed receiver');
}
main().catch(e=>{console.error(e);process.exitCode=1});
