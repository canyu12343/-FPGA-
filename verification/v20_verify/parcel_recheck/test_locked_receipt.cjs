'use strict';
// Run the existing in-memory station with its real controls and in-memory CSV.
// Only the three synthetic box sizes differ from the guided-turn fixture.
const assert=require('node:assert/strict');
const fs=require('node:fs'),path=require('node:path'),vm=require('node:vm');
const fixture=path.resolve(__dirname,'../logistics/test_turn_dispatch.cjs');
const text=fs.readFileSync(fixture,'utf8'),end=text.lastIndexOf('(async()=>{');
assert.ok(end>0);
const page=vm.compileFunction(text.slice(0,end)+`
  for(let i=0;i<3;i++)spans[i]=[170,120,225];
  return {s,$,book,triad,press,currentPanel,tick,faults,first:()=>packets[0],
    expire(){age=216;s.shown=live(2);s.parcelFrame();assert.equal(s.seriesCurrent(s.repeatState),false)}};
`,['require','__dirname'],{filename:fixture})(require,path.dirname(fixture));
const {s,$,book,triad,press,currentPanel,tick,faults}=page;
const issues=[];
function expect(name,actual,want){
  try{assert.deepEqual(actual,want,name)}
  catch(e){issues.push(name+' '+JSON.stringify(actual)+' != '+JSON.stringify(want))}
}
function controls(p){
  const fields=p.querySelector('.pd-fields');
  const inputs=fields.all().filter(x=>x.type==='number');
  const pad=inputs.find(x=>x['aria-label']==='每侧余隙 mm');
  const upright=p.querySelector('.pd-upright').querySelector('input');
  const reset=p.all().find(x=>x.textContent==='恢复示例条件');
  assert.ok(upright&&pad&&reset&&inputs.length===15);
  return {upright,inputs,pad,reset,fields,save:p.querySelector('.go')};
}
function toggle(p,on){
  const {upright}=controls(p);
  if(!upright.disabled){upright.checked=on;upright.fire('change')}
}
function gap(p,n){
  const {pad,fields}=controls(p);
  if(!pad.disabled){pad.value=n;fields.fire('input')}
}
function card(p){
  return [p.dataset.route,p.querySelector('.pd-tiles').querySelector('strong')?.textContent,
    p.querySelector('.pd-pass')?.children[0].textContent,p.querySelector('.pd-note').textContent.split('。')[0]];
}
const flip=['A','A 道','A','将箱底短边竖起'],stand=['B','B 道','B','保持箱底朝下'];
function csv(){
  const [head,...rows]=book.csv().slice(1).trimEnd().split('\r\n')
    .map(line=>Array.from(line.matchAll(/"((?:[^"]|"")*)"(?:,|$)/g),m=>m[1].replaceAll('""','"')));
  return rows.map(r=>Object.fromEntries(head.map((k,i)=>[k,r[i]])));
}
function lock(p,name,standing=false){
  const {upright,pad,inputs,reset,save}=controls(p),id=standing?2:1;
  const row=book.list().at(-1),out=csv().at(-1),shown=card(p);
  const lane=standing?'B 道':'A 道',vertical=standing?'高':'宽';
  const receipt=p.querySelector('.pd-receipt').textContent;
  console.log(name,shown.join(' / '),'|',receipt,'| CSV',out['建议'],out['竖直边']);
  expect(name+' 主卡',shown,standing?stand:flip);
  expect(name+' 最近一件',p.querySelector('.pd-list').children[1].lastElementChild.textContent,lane);
  expect(name+' 登记提示',receipt.includes('已登记第 '+id+' 件')&&receipt.includes(lane),true);
  expect(name+' 锁定',[upright.disabled,inputs.every(x=>x.disabled),reset.disabled,save.disabled],[true,true,true,true]);
  expect(name+' 条件',[upright.checked,pad.valueAsNumber],[standing,standing?5:6]);
  assert.deepEqual([book.list().length,row.id,row.kind,row.vertical],[id,id,lane[0],vertical]);
  assert.deepEqual([csv().length,out['建议'],out['竖直边'],out['摆放条件'],out['曝光序列']],
    [id,lane,vertical,standing?'保持直立':'允许翻转',row.frames]);
  assert.equal(Number(out['单侧余隙 mm']),standing?5:6);
  assert.equal(out['上界试摆原边（通道长宽高）'].split('×')[2],vertical);
}
function withheld(item,name){
  assert.ok(item);
  const p=s.OmniDispatchPanel.panel(item,'',()=>true);
  expect(name,[p.dataset.route,!!p.querySelector('.pd-pass'),p.querySelector('.go').disabled],
    ['hold',false,true]);
}
async function open(name){
  await triad(name);press('按复测值分拣');
  const p=currentPanel(),{upright,inputs,reset,save}=controls(p);
  assert.ok(!upright.disabled&&inputs.every(x=>!x.disabled)&&!reset.disabled&&!save.disabled);
  reset.click();assert.deepEqual(card(p),flip);
  return p;
}
(async()=>{
  let p=await open('first');
  toggle(p,true);assert.deepEqual(card(p),stand);
  toggle(p,false);gap(p,30);assert.equal(p.dataset.route,'B');
  gap(p,6);assert.deepEqual(card(p),flip);assert.equal(book.list().length,0);
  const memo=s.repeatState;
  controls(p).save.click();const original=book.csv();
  lock(p,'登记');
  toggle(p,true);lock(p,'改直立');
  toggle(p,false);gap(p,30);lock(p,'改余隙');
  // A pending change callback must also restore the receipt from its snapshot.
  const {upright,pad,fields}=controls(p);
  upright.checked=true;pad.value=30;fields.fire('input');lock(p,'延迟回调');
  const {reset}=controls(p);if(!reset.disabled)reset.click();
  lock(p,'恢复示例');
  page.expire();lock(p,'过期');
  $('sheet').close();await tick();$('repeatView').click();press('按复测值分拣');
  p=currentPanel();lock(p,'重开');
  // A constituent exposure is already spent, but it is not the series receipt.
  withheld(memo.proofs[0],'部分曝光重合');
  // Same 24 keys and median, but the first observation differs by 1 mm.
  const m=page.first(),dims=[171,120,225],mm=[dims,...memo.mm.slice(1)];
  const alt=s.parcelProof({...m,box:{...m.box,dims,volume_cm3:171*120*225/1000}});
  withheld(s.OmniDispatch.fromSeries({...memo,mm},[alt,...memo.proofs.slice(1)]),'同曝光不同读数');
  press('结束本组');await tick();
  assert.ok(!s.repeatState&&!$('sheet').open);
  assert.equal(book.csv(),original);
  p=await open('abandoned');page.expire();
  assert.ok(controls(p).save.disabled);
  press('结束本组');await tick();
  assert.equal(book.csv(),original);
  p=await open('next');toggle(p,true);assert.deepEqual(card(p),stand);
  controls(p).save.click();lock(p,'新件',true);
  // The current defaults now say upright. The old receipt still says flip.
  const old=s.OmniDispatchPanel.panel(s.OmniDispatch.fromSeries(memo,memo.proofs));
  assert.deepEqual(card(old),flip);
  assert.equal(controls(old).pad.valueAsNumber,6);
  assert.match(old.querySelector('.pd-receipt').textContent,/已登记第 1 件/);
  assert.ok(book.csv().startsWith(original));
  assert.deepEqual(faults,[]);
  assert.equal(issues.length,0,issues.join('\n'));
  console.log('PASS trial changes, receipt lock, overlap, expiry, reopening and independent next box');
})().catch(e=>{console.error(e);process.exitCode=1});
