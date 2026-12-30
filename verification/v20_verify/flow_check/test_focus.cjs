'use strict';
// Independent shape evaluator. Only the sealed development predictions are
// permitted with --e97, never the photographs, distances or grading rows.
const path=require('node:path'),assert=require('node:assert/strict');
const fs=require('node:fs'),crypto=require('node:crypto'),vm=require('node:vm');
const root=path.resolve(__dirname,'../../..');
const fixture=path.join(__dirname,'../logistics/test_desk.cjs');
const source=fs.readFileSync(fixture,'utf8'),end=source.indexOf('const static1=');
assert.ok(end>0);
const {desk,proof,read}=vm.compileFunction(source.slice(0,end)+'return {desk,proof,read}',
  ['require','__dirname'],{filename:fixture})(require,path.dirname(fixture));
const mark=n=>[0,1,2].filter(i=>n&(1<<i));
const descending=(a,b)=>b-a;
function route(d,c){
  const limits=c.limits.slice().sort(descending);
  if(d.slice().sort(descending).some((x,i)=>x>limits[i]))return 'oversize';
  const candidates=c.bins.filter(({inner:a})=>{
    const cap=a.map(x=>x-2*c.clearance);
    const n=c.upright?2:3;
    if(c.upright&&d[2]>cap[2]+1e-10)return false;
    const avail=cap.slice(0,n).sort(descending);
    return d.slice(0,n).sort(descending).every((x,i)=>x<=avail[i]+1e-10);
  });
  const volume=bin=>bin.inner.reduce((a,b)=>a*b);
  candidates.sort((x,y)=>volume(x)-volume(y)||x.id.localeCompare(y.id,'en'));
  return candidates[0]?.id||'unfit';
}
function inspect(item,c){
  const base=desk.plan(item,c),saved=JSON.stringify([item,c,base]);
  const f=desk.focus(item,c);
  assert.equal(saved,JSON.stringify([item,c,desk.plan(item,c)]));
  assert.equal(!!f,base.kind==='review');
  if(!f)return null;
  assert.ok(Object.isFrozen(f));
  const center=item.dims;
  assert.equal(f.lower,desk.labels[route(base.low,c)]);
  assert.equal(f.upper,desk.labels[route(base.high,c)]);
  // Check all eight corners rather than recoding the production bisection.
  function stable(mask,t){
    const want=route(center,c);
    for(let i=0;i<8;i++){
      const d=center.map((n,k)=>{
        const sign=i&(1<<k)?1:-1;
        const full=(sign>0?base.high:base.low)[k];
        if(!(mask&(1<<k)))return full;
        return n+sign*Math.min(Math.abs(full-n),t/10);
      });
      if(route(d,c)!==want)return false;
    }
    return true;
  }
  assert.ok(stable(f.mask,f.tenths));
  const count=mark(f.mask).length;
  for(let mask=1;mask<=7;mask++){
    if(mark(mask).length<count)assert.ok(!stable(mask,0));
    if(mark(mask).length===count)assert.ok(!stable(mask,f.tenths+1));
  }
  return f;
}

function direct(){
  const c=desk.defaults();
  const observe=d=>inspect(proof(1,d),c);
  assert.equal(observe([240,170,120]),null);
  for(let mask=1;mask<=7;mask++){
    const sizes=[290,200,150].map((v,i)=>v-((1<<i)&mask?1:16));
    const f=observe(sizes);
    assert.equal(f.mask,mask);assert.equal(f.tenths,10);
  }
  assert.equal(observe([290,170,120]).tenths,0);
  assert.equal(observe([291,170,120]).tenths,9);
  assert.equal(observe([611,250,151]).lower,desk.labels.unfit);
  assert.equal(observe([611,250,151]).upper,desk.labels.oversize);
  const u=proof(7,[220,101,149]);
  assert.equal(inspect(u,c),null);
  assert.equal(inspect(u,{...c,upright:true}).mask,4);
  assert.throws(()=>inspect({...u},c));
  // A small interval on the last stop may hide the true range of observed
  // sizes. The review must include the earlier observation, even at margin 0.
  assert.equal(desk.fromPair(proof(11,[291,167,120],'target'),proof(29,[282,167,120],'target')),null);
  const q=desk.fromPair(proof(11,[291,167,120],'target'),proof(29,[284,167,120],'target'));
  assert.equal(inspect(q,{...c,margin:0}).mask,1);
  assert.equal(desk.plan(q,{...c,margin:0}).kind,'review');
  console.log('PASS 7 nonempty focus sets, active upper/lower bounds, upright only, multi-window evidence');
}

function e97(){
  const raw=fs.readFileSync(path.join(root,'.sim_out/v19/duel_a_pred_20261227_125726_761841.json'));
  const sha=crypto.createHash('sha256').update(raw).digest('hex');
  assert.equal(sha,'3e96a18a32d0d0be49e369f4fe63d024552122fc3b5bde1e2893f2c5ec843545');
  const doc=JSON.parse(raw);
  assert.equal(doc.type,'duel_e97_v1');assert.equal(doc.development_only,true);
  assert.equal(doc.blind,false);assert.equal(doc.accuracy_verified,false);
  const c=desk.defaults(),book=desk.ledger();
  let models=0;
  const counts=[false,true].map(upright=>({upright,review:0,sides:[0,0,0],belowTenth:0,atLeastOneMM:0}));
  for(const [i,row] of Object.values(doc.rows).entries()){
    const b=row.refine;
    const item=desk.fromFrame({owner:9,box:b,m:{v19:b,sample:{index:i,ref:'local'},
      origin:'development',live:false}},{owner:9,archive:true,fit:'v19'},read);
    assert.equal(!!item,Array.isArray(b.dims));
    if(!item)continue;
    models++;assert.throws(()=>book.add(item,c));
    for(let size=70;size<=100;size++)for(const stats of counts){
      const bins=c.bins.map(b=>({id:b.id,inner:b.inner.map(n=>n*size/100)}));
      const f=inspect(item,{...c,upright:stats.upright,bins});
      if(!f)continue;
      stats.review++;
      stats.sides[mark(f.mask).length-1]++;
      if(!f.tenths)stats.belowTenth++;
      if(f.tenths>=10)stats.atLeastOneMM++;
    }
  }
  assert.equal(models,19);assert.equal(counts[0].review,89);
  assert.equal(book.list().length,0);
  console.log('development, modeled visits',models,JSON.stringify(counts));
}
direct();
if(process.argv[2]==='--e97')e97();
