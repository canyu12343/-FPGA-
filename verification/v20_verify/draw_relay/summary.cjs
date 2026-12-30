'use strict';
// Input is an already authenticated view trace from the existing adjudicator.
// No paths, guessed frame IDs, resampling, rendering or scoring.
const assert=require('node:assert/strict');
const nonnegative=x=>Number.isSafeInteger(x)&&x>=0;
const id=x=>nonnegative(x)&&x<=0xffffffff;
function describe(rows){
  if(!rows.length)return null;
  const ranked=rows.slice().sort((a,b)=>a-b);
  const q=p=>ranked[Math.ceil(p*ranked.length)-1];
  return {p50:q(.50),p95:q(.95),max:q(1)};
}
function summarize(view,startNs=0,endNs=Math.round(view.duration*1e6)){
  const {ids,times,drawRelay}=view;
  assert(drawRelay&&ids.length===times.length&&nonnegative(startNs)&&nonnegative(endNs)&&
    startNs<endNs&&endNs<=Math.round(view.duration*1e6),'trace interval');
  const {begin,end,samples}=drawRelay;
  assert(['watch','1'].includes(begin.mode)&&begin.mode===end.mode,'relay mode');
  const delta={};
  for(const k of ['earlyHeaders','eligible','launched','completed','blocked']){
    assert(nonnegative(begin[k])&&nonnegative(end[k])&&end[k]>=begin[k],'counter '+k);
    delta[k]=end[k]-begin[k];
  }
  for(const item of [begin,end]){
    assert(item.launched<=item.eligible&&item.completed<=item.eligible&&
      item.eligible<=item.earlyHeaders&&item.blocked<=item.launched,'counter order');
    assert(item.mode!=='watch'||item.launched===0,'observation scheduled a request');
  }
  assert(samples.length<=delta.completed,'more observations than completed handoffs');
  const ticks=times.map(t=>Math.round(t*1e6));
  let observed=0;
  function inside(n){return startNs<=ticks[n]&&ticks[n]<endNs}
  for(let i=0;i<ticks.length;i++){
    const step=(ids[i]-ids[i-1])>>>0;
    assert(id(ids[i])&&nonnegative(ticks[i])&&ticks[i]<Math.round(view.duration*1e6)&&
      (!i||ticks[i]>=ticks[i-1]&&step>0&&step<0x80000000),'observation order');
    if(inside(i))observed++;
  }
  let prev=-1;
  const selected=[];
  for(const row of samples){
    const [n,frame,held,paint,dispatch,lead,wait]=row;
    assert(row.length===7&&nonnegative(n)&&n>prev&&id(frame)&&ids[n]===frame&&
      [held,paint,dispatch,wait].every(nonnegative)&&Number.isSafeInteger(lead),'wrong relay stamp');
    prev=n;
    if(inside(n))selected.push(row);
  }
  const fields=['hintToPromotion','priorDraw','promotionToGET','verifiedMinusGET','waitForPaint'];
  const us=Object.fromEntries(fields.map((key,i)=>[key,describe(selected.map(r=>r[i+2]))]));
  return {mode:begin.mode,wholeRunCounters:delta,startNs,endNs,observed,matched:selected.length,
    beforePreviousDrawEnded:selected.filter(r=>r[4]<r[3]).length,
    beforeVerified:selected.filter(r=>r[5]>0).length,us};
}
module.exports={summarize};
