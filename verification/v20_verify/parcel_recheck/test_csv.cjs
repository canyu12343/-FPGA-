'use strict';
// Synthetic E99 receipts. Parse only the exported text when recomputing a
// decision; no in-memory plan, prediction file, imagery or hardware required.
const assert=require('node:assert/strict');
const fs=require('node:fs'), path=require('node:path'), vm=require('node:vm');
const studio=path.resolve(__dirname,'../../../software/host_pc/geometry_v11/studio');
global.window=global;
require(path.join(studio,'packing.js'));
const desk=require(path.join(studio,'parcel-desk.js'));
const mode={owner:1,physical:true,stationary:true};
let first=100;
const volume=v=>v[0]*v[1]*v[2];

function proof(dims,target=false,api=desk){
  const frames=Array.from({length:8},()=>{
    const id=first++;
    return {id,epoch:99,cal:7,generation:2,capture_class:42,crc:id+7000,
      tick:String((1n<<60n)+BigInt(id)*642512n)};
  });
  const box={dims,volume_cm3:volume(dims)/1000,accuracy_verified:false};
  const m={origin:'inspection',live:false,mode:target?'target':'measure',outcome:'solid',
    request:'=SHOULD_NOT_EXPORT',box,frame:frames.at(-1),frames,capture_class:42,
    acquisition:{post_trigger:true},motion:.2,accuracy_verified:false,
    evidence:{solver:'v19_refine',route:'review',combined:'ok',used_reference:false,
      visibility:'checked',floor_observed:true,source:'measured_floor',motion:.2,
      support_policy:'whole_frame',top:'ok',perimeter:{clear:true}}};
  const item=api.fromFrame({m,box,owner:1},mode,PackBench.read);
  assert.ok(item);
  return item;
}
function pair(a,b){return desk.fromPair(proof(a,true),proof(b,true))}
function series(printed,searchProof){
  const mm=[[246,154,90],[250,151,94],[244,156,92]],median=[246,154,92];
  const v=mm.map(d=>proof(d));
  const memo={phase:'recorded',total:3,guided:true,feedback:true,repeat_only:true,
    frames:v.map(x=>Number(x.keys.at(-1).split('/')[3])),accuracy_verified:false,mm,
    compareRequested:printed,turn_comparison:printed?{kind:'compared'}:undefined,
    summary:{ok:true,show_model:true,median_mm:median,median_volume_cm3:volume(median)/1000,
      projection:{compatible:true,movement_px:[1,2,3]}}};
  return desk.fromSeries({...memo,searchProof},v);
}

// RFC-style quoted fields, with embedded CRLF and doubled quotes. Reject
// malformed rows and duplicate headers instead of silently dropping columns.
function parse(text){
  assert.ok(text.startsWith('\ufeff')&&text.endsWith('\r\n'));
  const rows=[];
  let pos=1;
  while(pos<text.length){
    const row=[];
    while(true){
      assert.equal(text[pos++],'"');
      let token='';
      while(pos<text.length){
        const ch=text[pos++];
        if(ch!=='"')token+=ch;
        else if(text[pos]==='"'){token+='"';pos++}
        else break;
      }
      row.push(token);
      if(text[pos]!==',')break;
      pos++;
    }
    assert.equal(text.slice(pos,pos+2),'\r\n');pos+=2;
    rows.push(row);
  }
  const keys=rows.shift();
  assert.equal(new Set(keys).size,keys.length);
  assert.equal(keys.length,50);
  assert.deepEqual(keys.slice(0,19),['序号','登记时间 UTC','来源','长 mm','宽 mm','高 mm',
    '体积 L','体积重 kg','复核下界 kg','复核上界 kg','建议','体积重除数 cm³/kg',
    '单侧余隙 mm','边长浮动 %','三边上限 mm','通道内径 ABC mm','摆放条件','竖直边','曝光序列']);
  return rows.map(row=>{
    assert.equal(row.length,keys.length);
    return Object.fromEntries(keys.map((k,i)=>[k,row[i]]));
  });
}

const axes=['长','宽','高'],desc=(a,b)=>b-a;
const triple=(row,prefix,suffix='')=>axes.map(k=>row[prefix+k+suffix+' mm']);
const dims=(row,prefix,suffix)=>triple(row,prefix,suffix).map(Number);
function replay(row){
  const count=Number(row['观测组数']),keys=row['曝光序列'].split('|');
  assert.equal(keys.length,count*8);
  const groups=[];
  for(let i=0;i<3;i++){
    const id='第'+(i+1)+'组';
    if(i<count){
      assert.equal(row[id+'末帧号'],keys[8*i+7].split('/')[3]);
      groups.push(dims(row,id));
    }else assert.deepEqual([row[id+'末帧号'],...triple(row,id)],['','','','']);
  }
  const nominal=count===3?axes.map((_,i)=>groups.map(a=>a[i]).sort(desc)[1]):groups.at(-1);
  assert.deepEqual(dims(row,''),nominal);
  const fraction=Number(row['边长浮动 %'])/100;
  const lo=axes.map((_,i)=>Math.min(...groups.map(g=>g[i]))*(1-fraction));
  const hi=axes.map((_,i)=>Math.max(...groups.map(g=>g[i]))*(1+fraction));
  assert.deepEqual(dims(row,'复核下界'),lo);
  assert.deepEqual(dims(row,'复核上界'),hi);
  const divisor=1000*Number(row['体积重除数 cm³/kg']);
  for(const [key,sizes] of [['复核下界 kg',lo],['体积重 kg',nominal],['复核上界 kg',hi]])
    assert.equal(Number(row[key]),volume(sizes)/divisor);
  const bins=row['通道内径 ABC mm'].split('|').map(b=>b.split('x').map(Number));
  const limits=row['三边上限 mm'].split('x').map(Number).sort(desc);
  const pad=Number(row['单侧余隙 mm'])*2,upright=row['摆放条件']==='保持直立';
  function decision(v){
    if([...v].sort(desc).some((x,i)=>x>limits[i]))return {label:'超限 · 人工处理'};
    let winner=null;
    for(const [i,bin] of bins.entries()){
      for(let a=0;a<3;a++)for(let b=0;b<3;b++){
        if(a===b)continue;
        const c=3-a-b;
        if(upright&&c!==2)continue;
        const oriented=[v[a],v[b],v[c]];
        const slack=bin.map((x,j)=>{
          const s=x-oriented[j]-pad;
          return Math.abs(s)<=8*Number.EPSILON*Math.max(x,oriented[j],pad)?0:s;
        });
        if(Math.min(...slack)<0)continue;
        if(!winner||volume(bin)<winner.size||
           (i===winner.index&&Math.min(...slack)>Math.min(...winner.slack)))
          winner={index:i,size:volume(bin),label:'ABC'[i]+' 道',oriented,slack};
      }
    }
    return winner||{label:'无通道可容纳'};
  }
  const lower=decision(lo),mid=decision(nominal),upper=decision(hi);
  assert.equal(row['下界判定'],lower.label);
  assert.equal(row['名义判定'],mid.label);
  assert.equal(row['上界判定'],upper.label);
  assert.equal(row['建议'],lower.label===upper.label?mid.label:'临界 · 请复量');
  assert.ok(row['判定依据']&&row['取值依据']);
  const key='上界试摆原边（通道长宽高）';
  if(upper.oriented){
    const order=row[key].split('×');
    assert.deepEqual([...order].sort(),[...axes].sort());
    assert.deepEqual(order.map(a=>hi[axes.indexOf(a)]),upper.oriented);
    assert.deepEqual(dims(row,'上界试摆','向尺寸'),upper.oriented);
    assert.deepEqual(dims(row,'上界试摆','向余量'),upper.slack);
    if(upright)assert.equal(order[2],'高');
    if(row['竖直边']!=='待复核')assert.equal(row['竖直边'],order[2]);
  }else assert.ok([row[key],...triple(row,'上界试摆','向尺寸'),...triple(row,'上界试摆','向余量')].every(x=>x===''));
}

const book=desk.ledger(),cfg={...desk.defaults(),margin:0};
const nominal=[288,192,140],a=pair([291,192,140],nominal),b=pair([288,194,140],nominal);
book.add(a,cfg);book.add(b,cfg);
assert.throws(()=>book.add(a,cfg),/已经登记/);
assert.throws(()=>book.add(proof([221,123,85],true),cfg));
book.add(series(false),desk.defaults());book.add(series(true),desk.defaults());
book.add(proof([170,120,225]),desk.defaults());
book.add(proof([170,120,225]),{...desk.defaults(),upright:true});
book.add(proof([595,120,90]),cfg);
book.add(proof([250,140,110]),{...cfg,limits:[200,190,180]});
book.add(proof([365,260,195]),cfg);
book.add(proof([501,320,305]),cfg);
book.add(proof([127,127,127]),cfg);
const decimal=desk.defaults();
decimal.bins[0].inner=[236.2,156,91];
book.add(proof([236,154,90]),{...decimal,clearance:.1,margin:0});
const csv=book.csv(),rows=parse(csv);
assert.ok(!csv.includes('SHOULD_NOT_EXPORT'));
assert.equal(rows.length,12);
for(const row of rows)replay(row);
for(const key of ['长 mm','宽 mm','高 mm','体积重 kg','复核下界 kg','复核上界 kg'])
  assert.equal(rows[0][key],rows[1][key]);
assert.deepEqual(rows.slice(0,2).map(r=>r['建议']),['临界 · 请复量','A 道']);
assert.equal(rows[0]['上界判定'],'B 道');assert.equal(rows[0]['竖直边'],'待复核');
assert.match(rows[2]['取值依据'],/^三停/);assert.match(rows[3]['取值依据'],/^印刷复核/);
assert.deepEqual(rows.slice(4).map(r=>r['建议']),
  ['A 道','B 道','无通道可容纳','超限 · 人工处理','B 道','C 道','A 道','A 道']);
nominal[0]=192;cfg.bins[0].inner[0]=1;cfg.margin=22;
assert.ok(book.list().every(row=>Object.isFrozen(row.audit)));
assert.equal(book.csv(),csv);
console.log('PASS 12 receipts reconstructed from CSV only, 19-column prefix unchanged, duplicate blocked');
console.log('PASS equal kg bounds distinguish review from A; upper orientation, clearances and vetoes');

// Only system text and validated numbers are exported. Inject unusual text
// via the clock of an isolated VM to exercise the encoder without adding a
// public escape hatch to the trusted receipt API.
let text;
const isolated={OmniParcelRules:require(path.join(studio,'parcel-rules.js')),
  Date:class {toISOString(){return text}}};
vm.runInNewContext(fs.readFileSync(path.join(studio,'parcel-desk.js'),'utf8'),isolated);
const other=isolated.OmniDispatch;
for(const t of ['ABC, "D"\r\nE','=1+1',' +3','-2','@SUM(A1)','\t7','\r0','\nTest','＝3','　＠A']){
  text=t;
  const log=other.ledger();
  log.add(proof([180,120,90],false,other),other.defaults());
  const row=parse(log.csv())[0];
  assert.equal(row['登记时间 UTC'],t.startsWith('ABC')?t:"'"+t);
}
console.log('PASS quoted comma, quotes, CRLF, and formula/control-prefix protection');

// Same rule, forty fresh exposures. No prior size can vote for the final
// median. This item would be in review at the first two stops alone.
{
  const policy=desk.defaults();
  policy.bins[0].inner[0]=270;
  const search=pair([257,154,92],[258,154,92]),linked=series(false,search);
  assert.ok(linked&&Object.isFrozen(linked.search));
  assert.deepEqual(linked.dims,[246,154,92]);
  assert.equal(linked.keys.length,24);
  assert.equal(linked.spans.length,3);
  const before=desk.revision(linked,policy);
  assert.ok(before.decided);
  assert.equal(before.prior,'review');
  assert.equal(before.final,'A');
  assert.deepEqual(before.delta,[-12,0,0]);
  const ledger=desk.ledger(),event=ledger.add(linked,policy);
  assert.ok(Object.isFrozen(event.revision)&&Object.isFrozen(event.revision.delta));
  assert.equal(ledger.list().length,1);
  assert.ok(ledger.receipt(linked));
  assert.equal(ledger.receipt(search),null);
  assert.ok(ledger.overlaps(search));
  assert.throws(()=>ledger.add(search,policy),/已经登记/);
  assert.throws(()=>ledger.add(series(false,search),policy),/已经登记/);
  const other=desk.ledger();other.add(search,policy);
  assert.throws(()=>other.add(linked,policy),/已经登记/);
  assert.equal(other.revisions().split('\r\n').filter(Boolean).length,1);
  policy.bins[0].inner[0]=200;
  assert.equal(event.revision.final,'A');
  assert.equal(desk.revision(linked,policy).final,'B');
  const text=ledger.revisions(),main=parse(ledger.csv());
  assert.equal(main.length,1);
  const fields=text.split('\r\n')[1].slice(1,-1).split('","');
  assert.equal(fields.length,19);
  assert.equal(fields[0],main[0]['序号']);
  assert.deepEqual(fields.slice(2,5),[desk.labels.review,'A 道','长']);
  assert.deepEqual(fields.slice(5,17).map(Number),[257,154,92,258,154,92,246,154,92,-12,0,0]);
  assert.equal(fields[18],main[0]['曝光序列']);
  assert.equal(new Set((fields[17]+'|'+fields[18]).split('|')).size,40);
  assert.ok(!text.includes('SHOULD_NOT_EXPORT'));
  assert.equal(series(false,null),null);
  assert.equal(series(false,{...search}),null);
  assert.equal(series(true,linked),null);
  assert.equal(series(false,pair([266,154,92],[266,154,92])),null); // outside 8% span
  assert.ok(series(true,search));
  const n=first;
  first=Number(search.keys.at(-1).split('/')[3])-2;
  assert.equal(series(false,search),null); // overlap the earlier 16
  first=n;
  console.log('PASS held to A, 40 unique exposures / 1 receipt, rollover of user settings, wrong parcel withheld');
}
