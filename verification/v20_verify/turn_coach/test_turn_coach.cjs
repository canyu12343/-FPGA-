// Actual workstation controller, synthetic poses, no device or image input.
'use strict';
const assert=require('node:assert/strict');
const fs=require('node:fs'),path=require('node:path'),vm=require('node:vm');
const studio=path.resolve(__dirname,'../../../software/host_pc/geometry_v11/studio');
const coach=require(path.join(studio,'turn-coach.js'));
const code=fs.readFileSync(path.join(studio,'studio.js'),'utf8');
const controller={};
vm.runInNewContext(code.slice(code.indexOf(' // BEGIN guided-turn'),code.indexOf(' // END guided-turn')),controller);
const {turnSample,turnStep,turned,isOpening,isTurnTarget,lastTurnCorrection}=controller;
const cam={fx:615,fy:615,cx:320,cy:240,baseline_mm:30,d_cx:0};
let serial=0;
function sample(deg,dims=[260,160,150]){
  const rad=deg*Math.PI/180,c=Math.cos(rad),s=Math.sin(rad);
  const corners=Array.from({length:8},(_,i)=>{
    const x=(i&2 ? .5 : -.5)*dims[0],z=(i&4 ? .5 : -.5)*dims[1];
    return [15+c*x-s*z,(i&1 ? -.5 : .5)*dims[2],900+s*x+c*z];
  });
  return turnSample({cam,frame:{id:++serial,crc:9000+serial,tick:String(642512*serial)}},{corners,dims});
}
function cue(before,after){
  return {away:after>before?'right':'left',angle_deg:Math.abs(after-before),
    stop_deg:[Math.abs(after)-2,Math.abs(after)+2],tolerance_deg:2,
    feedback_required:true,simulated:true,accuracy_verified:false,support_checked:true,
    min_face_px:24,separation_deg:18};
}
const initial=()=>({prior:[],started:0,lastSeen:0,waitUntil:0});
const planned=(sign=1)=>({...initial(),prior:[sample(27*sign)],target:cue(27*sign,67*sign)});
function step(s,a,now=1000){
  if(a&&(!s.seen||a.id!==s.seen.id&&a.crc!==s.seen.crc)){
    s.seen=a;s.lastSeen=now;
  }
  return {session:s,sample:a,now,state:turnStep(s,a,now),turned,isOpening,isTurnTarget};
}
function show(input){
  const before=structuredClone(input.session);
  const result=coach.describe(input);
  assert.deepEqual(structuredClone(input.session),before,'display mutated the controller');
  return result;
}
function arrow(model,side,amount){
  assert.equal(model.away,side);
  assert.ok(Math.abs(model.remaining-amount)<1e-6);
  assert.match(model.action,side==='right'?/右端再往远处转/:/左端再往远处转/);
}
function still(model){
  assert.ok(model);
  assert.equal(model.away,null);
  assert.equal(model.remaining,null);
  assert.doesNotMatch(model.action+model.detail,/左端|右端|顺时针/);
}

for(const sign of [1,-1]){
  const side=sign>0?'right':'left',reverse=sign>0?'left':'right';
  const s=planned(sign);
  arrow(show(step(s,sample(27*sign))),side,40);
  arrow(show(step(s,sample(60*sign))),side,7);
  arrow(show(step(s,sample(70*sign))),reverse,3);
  const arrived=show(step(s,sample(67*sign)));
  still(arrived);assert.equal(arrived.phase,'hold');
  // An unsigned camera bearing alone would give the wrong instruction.
  const folded={...initial(),prior:[sample(27*sign)],target:cue(27*sign,-33*sign)};
  arrow(show(step(folded,sample(-26*sign))),reverse,7);
  const opening={...initial(),setup:{from:sample(15*sign),cue:{...cue(15*sign,27*sign),
    first_unrecorded:true,future_turns:2}}};
  const trial=show(step(opening,sample(15*sign)));
  arrow(trial,side,12);assert.equal(trial.total,0);assert.match(trial.stage,/不计次/);
  const first=show(step(opening,sample(27*sign)));
  assert.equal(first.phase,'hold');assert.doesNotMatch(first.stage,/试摆/);
  opening.setup.cue.future_turns=1;
  still(show(step(opening,sample(15*sign))));

  // The retry interval is anchored to the failed measurement, even after
  // moving past it. Do not blindly repeat the initial textual instruction.
  const retry={...initial(),prior:[sample(27*sign),sample(67*sign)],target:cue(67*sign,47*sign)};
  retry.adjust=lastTurnCorrection(retry,sample(45.5*sign),sample(44.5*sign),sample(45.5*sign));
  assert.ok(retry.adjust);
  const correction=show(step(retry,sample(45.5*sign)));
  assert.equal(correction.total,2);assert.equal(correction.phase,'adjust');
  arrow(correction,side,2.25);
  arrow(show(step(retry,sample(46*sign))),side,1.75);
  arrow(show(step(retry,sample(50*sign))),reverse,2.25);
  const ready=show(step(retry,sample(47*sign)));
  still(ready);assert.equal(ready.phase,'hold');
  retry.adjust.sign=0;
  still(show(step(retry,sample(45.5*sign))));
}

// Missing or stale proof must revoke both words of motion and the arrow.
const invalid=step(planned(),sample(50));
for(const edits of [{away:'clockwise'},{angle_deg:61},{stop_deg:[60,30]},
                    {accuracy_verified:true},{simulated:false},{support_checked:false},
                    {feedback_required:false},{separation_deg:14},{tolerance_deg:3}]){
  const s=planned();Object.assign(s.target,edits);
  still(show(step(s,sample(43))));
}
for(const props of [{isTurnTarget:undefined},{turned:()=>NaN},{turned:()=>66},
                    {sample:null},{sample:{...invalid.sample}},{now:1181},
                    {state:'wait'},{state:'pending'},{state:'plan'},{state:'idle'}])
  still(show({...invalid,...props}));
for(const props of [{reading:invalid.sample},{probing:invalid.sample},{conflict:{}},{waitUntil:1200}]){
  still(show({...invalid,session:{...invalid.session,...props}}));
}
for(const sight of ['edge','range','pose','unknown']){
  const a={...sample(43),sight};
  still(show(step(planned(),a)));
}
const square=planned();square.prior=[sample(27,[160,160,150])];
still(show(step(square,sample(43,[160,160,150]))));
const fine={...initial(),prior:[sample(23,[160,160,150])],target:cue(23,43)};
arrow(show(step(fine,sample(23,[160,160,150]))),'right',20);
still(show(step(fine,sample(16,[160,160,150]))));
const offAxis=planned();
offAxis.target.stop_deg=[65,66];
const bearing=show(step(offAxis,sample(67)));
still(bearing);assert.match(bearing.detail,/目标视角 65\.0°～66\.0°/);
const malformed=step(planned(),sample(50));
delete malformed.sample.sight;
still(show(malformed));
const repeated=planned(),previous=sample(50);
arrow(show(step(repeated,previous)),'right',17);
still(show(step(repeated,{...sample(51),crc:previous.crc},1020)));
still(show(step(repeated,{...sample(52),id:previous.id},1040)));
const narrow=step(initial(),sample(0));
assert.match(show(narrow).action,/窄面/);
narrow.session.waitingView={n:5,since:800,at:1000,ms:190,last:narrow.sample};
const probe=show(narrow);still(probe);assert.equal(probe.phase,'probe');assert.equal(probe.progress,5/8);
narrow.session.waitingView.tries=2;
assert.equal(show(narrow).phase,'check');
assert.equal(coach.describe(null),null);
assert.equal(show({...invalid,now:16001}),null);
assert.equal(show({...invalid,session:{...invalid.session,lastSeen:180001},now:180001}),null);
assert.equal(show({...invalid,session:{...invalid.session,prior:Array(3)}}),null);

// Eight fresh observations and 250 ms are independent requirements.
const session=initial();
let input;
for(let i=0;i<8;i++)input=step(session,sample(27),100+25*i);
const stable=show(input);
assert.equal(stable.phase,'hold');assert.equal(stable.frames,8);
assert.equal(stable.ms,166);assert.equal(stable.progress,166/250);
const duplicate=show(step(session,{...input.sample},301));
assert.equal(duplicate.phase,'wait');assert.equal(duplicate.progress,166/250);
for(let i=0;i<3;i++)assert.equal(show(step(session,sample(27),350+i*24)).phase,'hold');
const take=show(step(session,sample(27),422));
assert.equal(take.phase,'read');assert.equal(take.progress,1);still(take);
const slower=initial();
for(let i=0;i<6;i++){serial++;input=step(slower,sample(27),100+50*i)}
assert.equal(show(input).progress,.75);
assert.equal(show(step(slower,sample(27),540)).frames,1);
assert.equal(show(step(slower,null,560)).progress,0);

// A minimal DOM double also checks browser export, caching and revocation.
const doc={
  createElement(tag){
    return {tag,ownerDocument:doc,attrs:{},dataset:{},children:[],textContent:'',
      append(...nodes){this.children.push(...nodes)},
      replaceChildren(...nodes){this.children=nodes},
      setAttribute(k,v){this.attrs[k]=String(v)}};
  },
  createElementNS(ns,tag){assert.equal(ns,'http://www.w3.org/2000/svg');return this.createElement(tag)}
};
const win={};
vm.runInNewContext(fs.readFileSync(path.join(studio,'turn-coach.js'),'utf8'),{window:win});
assert.ok(Object.isFrozen(win.OmniTurnCoach));
const root=doc.createElement('section'),paint=input=>win.OmniTurnCoach.render(root,input);
paint(step(planned(),sample(60)));
assert.equal(root.dataset.away,'right');
const figure=root.children[0],line=figure.children.find(n=>n.attrs.class==='tc-arrow');
assert.ok(line.attrs.d);assert.equal(line.attrs.transform,'');
paint(step(planned(-1),sample(-60)));
assert.equal(root.children[0],figure);
assert.match(line.attrs.transform,/scale\(-1 1\)/);
paint(step(planned(),null));
assert.equal(line.attrs.d,'');assert.equal(root.dataset.away,'');
paint(null);
assert.equal(root.hidden,true);assert.deepEqual(root.dataset,{});
assert.equal(root.children.length,0);
paint(step(initial(),sample(27)));
assert.equal(root.hidden,false);assert.equal(root.dataset.phase,'hold');
console.log('PASS turn coach · real turn math, both directions, retries, stale frames, stability and DOM withdrawal');
