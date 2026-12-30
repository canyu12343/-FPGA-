'use strict';
// Generate two fresh 8-exposure searches, ask for three fresh turns, then
// check that only the key side name travels to the operator. No production
// function is replaced. The fixture simulates hardware and user input.
const fs=require('node:fs'),path=require('node:path'),vm=require('node:vm');
const assert=require('node:assert/strict');
const fixture=path.resolve(__dirname,'../logistics/test_turn_dispatch.cjs');
const code=fs.readFileSync(fixture,'utf8'),end=code.lastIndexOf('(async()=>{');
assert.ok(end>0);
const point="  field.value=3;panel.querySelector('.pd-fields').fire('input');";
const setup=code.slice(0,end);
assert.equal(setup.split(point).length,2);
const create=vm.compileFunction(setup.replace(point,point+`
  const gate=panel.all().find(x=>x['aria-label']==='B 道内径 mm 第一边');
  gate.value=width;panel.querySelector('.pd-fields').fire('input');
  assert.equal(panel.dataset.route,expected?'review':'B');
  assert.equal(panel.reviewFocus(),expected);
  if(expected)assert.match(panel.querySelector('.pd-note').textContent,/优先复量长/);
`)+`
  return {s,$,press,tick,book,faults,reviewStart,action,turning,feed,live,currentPanel,
    log:()=>rpc.slice(),packets:()=>packets};
`,['require','__dirname','width','expected'],{filename:fixture});

async function walk(width,expected,{configure,refuse=false}={}){
  const {s,$,press,tick,book,faults,reviewStart,turning,feed,log,currentPanel,packets}=
    create(require,path.dirname(fixture),width,expected);
  const old=await reviewStart();
  if(configure)configure(s);
  const visible=()=>[$('sheetText'),...$('sheetText').all()].map(n=>n.textContent).join(' ');
  assert.equal(visible().includes('重点复量长'),!!expected);
  press('确认同一只箱');
  assert.equal(turning().parcelFocus,expected);
  await feed(0,34);
  if(turning()){await feed(0,19);await feed(1,32)}
  if(turning())await feed(2,32);
  assert.equal(turning(),null);
  if(refuse){
    assert.ok(!s.repeatState);
    assert.deepEqual(faults,[]);
    assert.equal(book.list().length,0);
    return;
  }
  assert.equal(s.repeatState.total,3);
  assert.equal(s.repeatState.parcelFocus,expected);
  // The station double formats integral lengths without a decimal.
  assert.equal(/长 419(?:\.0)?～421(?:\.0)? mm/.test(visible()),!!expected);
  assert.equal(new Set([...old,...packets()].flatMap(p=>p.frames.map(f=>f.crc))).size,40);
  const readings=JSON.stringify(s.repeatState.mm);
  press('按复测值分拣');await tick();
  assert.equal(currentPanel().dataset.route,expected?'review':'B');
  assert.equal(book.list().length,0);
  assert.deepEqual(faults,[]);
  return {readings,rpc:log()};
}
module.exports={walk};
if(require.main===module)(async()=>{
  const ordinary=await walk(450,'');
  const tight=await walk(431,'长');
  assert.deepEqual(ordinary,tight);
  console.log('PASS 2 x 8 + 3 x 8, operator focus, same requests and spans, no route override');
})().catch(e=>{console.error(e);process.exitCode=1});
