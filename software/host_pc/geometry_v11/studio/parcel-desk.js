'use strict';
// Downstream-only. Keep immutable scalar evidence, no images or product labels.
(function(root) {
  const rules = typeof module === 'object' && module.exports
    ? require('./parcel-rules.js') : root.OmniParcelRules;
  const vec = a => Array.isArray(a) && a.length===3 && [0,1,2].every(i=>
    Number.isFinite(a[i]) && a[i]>0 && a[i]<=10000);
  const same = (a,b) => vec(a) && vec(b) && a.every((v,i)=>Math.abs(v-b[i])<1e-6);
  const u32 = n => Number.isInteger(n) && n>=0 && n<=0xffffffff;
  const goodFrame = f => !!f && [f.id,f.crc,f.epoch,f.cal,f.generation].every(u32) &&
    typeof f.tick==='string' && /^(0|[1-9]\d{0,19})$/.test(f.tick) && BigInt(f.tick)<(1n<<64n);
  const frameKey = f => [f.epoch,f.cal,f.generation,f.id,f.tick,f.crc].join('/');
  const later=(b,a)=>{
    const df=(Number(b[3])-Number(a[3]))>>>0;
    const dt=BigInt.asUintN(64,BigInt(b[4])-BigInt(a[4]));
    return df>0&&df<0x80000000&&dt>0n&&dt<(1n<<63n);
  };
  const trusted = new WeakSet();
  function make(source, label, dims, keys, spans=[dims],printed=false,search=null){
    const item=Object.freeze({source,label,printed,search,dims:Object.freeze([...dims]),
      keys:Object.freeze([...keys]),spans:Object.freeze(spans.map(d=>Object.freeze([...d])))});
    trusted.add(item);
    return item;
  }
  function contiguous(m){
    const v=m.frames;
    if(!Array.isArray(v)||v.length!==8||!goodFrame(m.frame))return false;
    for(let i=0;i<8;i++){
      const b=v[i], a=v[i-1];
      if(!goodFrame(b)||b.epoch!==99||b.capture_class!==42||
         b.cal!==m.frame.cal||b.generation!==m.frame.generation)return false;
      if(i){
        const dt=Number(BigInt.asUintN(64,BigInt(b.tick)-BigInt(a.tick)));
        if(((b.id-a.id)>>>0)!==1||!(dt>27000000*.02335&&dt<27000000*.02425))return false;
      }
    }
    return m.frame.capture_class===42 && new Set(v.map(f=>f.crc)).size===8 &&
      frameKey(v[7])===frameKey(m.frame);
  }
  // Authorization is inherited from the displayed station path. Only a checked
  // static receipt qualifies for a ledger entry, never a stream of video frames.
  function fromFrame(shot, ctx, read){
    if(!shot?.m||!shot.box||shot.poorLight||!ctx||ctx.blocked||
       !Number.isInteger(ctx.owner)||ctx.owner!==shot.owner||typeof read!=='function')return null;
    const m=shot.m,box=shot.box;
    const v=read(m,box,null);
    if(!v||!same(v.dims,box.dims)||!Number.isFinite(box.volume_cm3)||
       Math.abs(v.dims.reduce((x,y)=>x*y,1)/1000-box.volume_cm3)>1e-5*box.volume_cm3)return null;
    if(ctx.archive && m.origin==='development' && m.live===false &&
       ctx.fit==='v19' && m.v19===box && m.sample?.ref && Number.isInteger(m.sample.index)){
      return make('replay','开发实拍 · 样本 '+(m.sample.index+1),v.dims,[]);
    }
    if(!ctx.physical||ctx.archive||m.accuracy_verified!==false||
       !goodFrame(m.frame)||m.frame.epoch!==99||m.capture_class!==42)return null;
    if(m.origin==='hardware' && m.live===true && ctx.current===true &&
       shot.spatialKind==='cuboid' && m.solid?.state==='live' && m.solid.box===box &&
       box.fresh===true && m.solid.frame===m.frame.id && m.solid.crc===m.frame.crc){
      return make('preview','实时取样 · #'+m.frame.id,v.dims,[]);
    }
    const e=m.evidence,auto=m.mode==='target';
    if(!ctx.stationary||m.origin!=='inspection'||m.live!==false||
       (!auto&&m.mode!=='measure')||m.outcome!=='solid'||box!==m.box||box.fresh||
       e?.route!=='review'||e.visibility!=='checked'||e.used_reference!==false||
       e.combined!=='ok'||e.floor_observed!==true||e.source!=='measured_floor'||
       (auto&&!e.support_policy)||m.acquisition?.post_trigger!==true||box.accuracy_verified!==false||
       !Number.isFinite(m.motion)||m.motion<0||!contiguous(m))return null;
    if(e.support_policy!=null||m.motion>1){
      if(e.solver!=='v19_refine'||e.motion!==m.motion||e.perimeter?.clear!==true)return null;
      if(m.motion>1 ? e.support_policy!=='two_walls'||e.facets!=='ok'||
         !Array.isArray(e.exterior)||e.exterior.length!==2 :
         e.support_policy!=='whole_frame'||(e.top!=='ok'&&e.facets!=='ok'))return null;
    }
    return make(auto?'target':'static',(auto?'找箱单次 · #':'静置 8 帧 · #')+m.frame.id,v.dims,m.frames.map(frameKey));
  }
  // The search controller calls this only after checking the camera CRC,
  // 3-D centre and size agreement. Never average a pair into a fictitious frame.
  function independent(keys){
    const frames=keys.map(k=>k.split('/'));
    const epoch=frames[0].slice(0,3).join('/');
    if(frames.some(k=>k.slice(0,3).join('/')!==epoch)||
       new Set(frames.map(k=>k[5])).size!==frames.length)return false;
    // Eight-frame constituents are already checked by contiguous(). Gaps
    // between stops can be long but neither sequence may reverse or overlap.
    for(let i=8;i<frames.length;i+=8)if(!later(frames[i],frames[i-1]))return false;
    return true;
  }
  function fromPair(a,b){
    if(![a,b].every(p=>trusted.has(p)&&p.source==='target'))return null;
    const keys=[...a.keys,...b.keys];
    if(!independent(keys)||
       !a.dims.every((d,i)=>Math.abs(d-b.dims[i])<=Math.max(5,.03*Math.min(d,b.dims[i]))))return null;
    return make('pair','自动找箱 · 两次一致 · #'+keys.at(-1).split('/')[3],b.dims,keys,[a.dims,b.dims]);
  }
  function fromSeries(memo,proofs){
    const s=memo?.summary;
    if(memo?.phase!=='recorded'||memo.total!==3||memo.guided!==true||
       memo.feedback!==true||memo.repeat_only!==true||memo.accuracy_verified!==false||
       s?.ok!==true||s.show_model!==true||s.projection?.compatible!==true||
       !Array.isArray(s.projection.movement_px)||s.projection.movement_px.length!==3||
       ![0,1,2].every(i=>s.projection.movement_px[i]>=0 &&
         Number.isFinite(s.projection.movement_px[i])&&s.projection.movement_px[i]<=4)||
       !vec(s.median_mm)||!Array.isArray(memo.mm)||memo.mm.length!==3||
       !Array.isArray(memo.frames)||memo.frames.length!==3||new Set(memo.frames).size!==3||
       !Array.isArray(proofs)||proofs.length!==3||memo.roofViews?.some(Boolean)||
       (memo.compareRequested && memo.turn_comparison?.kind!=='compared'))return null;
    const keys=[];
    for(let i=0;i<3;i++){
      const p=proofs[i];
      if(!trusted.has(p)||p.source!=='static'||!same(p.dims,memo.mm[i])||
         !u32(memo.frames[i])||String(memo.frames[i])!==p.keys.at(-1).split('/')[3])return null;
      keys.push(...p.keys);
    }
    if(keys.length!==24||!independent(keys))return null;
    for(let i=0;i<3;i++){
      const v=memo.mm.map(d=>d[i]).sort((a,b)=>a-b);
      if(Math.abs(s.median_mm[i]-v[1])>1e-6||v[2]/v[0]-1>.08+1e-10)return null;
    }
    if(!Number.isFinite(s.median_volume_cm3)||
       Math.abs(s.median_volume_cm3-s.median_mm.reduce((a,b)=>a*b,1)/1000)>.001)return null;
    const search=memo.searchProof;
    if(search!==undefined){
      if(!trusted.has(search)||search.source!=='pair'||search.keys.length!==16||
         !independent([...search.keys,...keys]))return null;
      // A wrong item selected after a turn must not inherit the original
      // confirmation. Reuse the existing max/min continuity limit for all
      // five observations, without adding a vote to the three-stop result.
      for(let i=0;i<3;i++){
        const values=[...search.spans,...memo.mm].map(v=>v[i]);
        if(Math.max(...values)/Math.min(...values)-1>.08+1e-10)return null;
      }
    }
    return make('series','三视角复测 · #'+memo.frames.join(' / #'),s.median_mm,keys,memo.mm,
      memo.compareRequested===true,search);
  }
  const defaults=()=>({divisor:6000,clearance:5,margin:3,upright:false,limits:[600,450,400],
    bins:[{id:'A',inner:[300,210,160]},{id:'B',inner:[450,340,300]},{id:'C',inner:[600,450,400]}]});
  const desc=(a,b)=>b-a;
  const lane=t=>t.oversize?'oversize':t.best?.id||'unfit';
  function plan(item,config){
    if(!trusted.has(item))throw Error('没有有效观测');
    return evaluateBounds(item,config);
  }
  // Read-only calculator for a tabletop demo. It cannot mint an observation,
  // a receipt or an exposure key. The station still enters through plan().
  function preview(dims,config){
    if(!vec(dims))throw Error('请填写三个有效的正数尺寸');
    return evaluateBounds({dims,spans:[dims]},config);
  }
  function evaluateBounds(item,config){
    if(!Number.isFinite(config?.margin)||config.margin<0||config.margin>25||
       !vec(config.limits)||!Array.isArray(config.bins)||config.bins.length!==3||
       ![0,1,2].every(i=>config.bins[i]?.id==='ABC'[i]&&vec(config.bins[i].inner))||
       !(config.divisor>=100&&config.divisor<=100000)||!(config.clearance<=100))throw Error('请核对分拣条件');
    // Limits constrain the longest, second and shortest sides respectively.
    const cfg={...config,limits:[...config.limits].sort(desc),rankedLimits:true};
    const evalOne=d=>rules.evaluate(d,cfg);
    const range=sign=>item.dims.map((_,i)=>{
      const group=item.spans.map(a=>a[i]);
      return (sign<0?Math.min(...group):Math.max(...group))*(1+sign*cfg.margin/100);
    });
    const low=range(-1),high=range(1),nom=evalOne(item.dims),lo=evalOne(low),hi=evalOne(high);
    // Larger dimensions can only remove feasible gates. Select a lane only
    // when a single minimum-volume gate wins over the entire tested interval.
    const kind=lane(lo)===lane(hi)?lane(nom):'review';
    // Give a *single* orientation valid for all smaller observations.
    // For equal spans prefer the unturned height if required.
    const vertical=kind.length===1?(cfg.upright?2:high.lastIndexOf(hi.best.oriented[2])):-1;
    return {kind,nom,lo,hi,low,high,upright:cfg.upright===true,vertical,
      cc:config.clearance,margin:cfg.margin,divisor:cfg.divisor,
      limits:cfg.limits,bins:cfg.bins.map(b=>[...b.inner])};
  }
  const labels={A:'A 道',B:'B 道',C:'C 道',oversize:'超限 · 人工处理',unfit:'无通道可容纳',review:'临界 · 请复量'};
  // Append scalar evidence after the original 19 columns. Each observation
  // corresponds to the next eight exposure keys, in acquisition order.
  const axes=['长','宽','高'];
  // Smallest set of physical sides that could settle a review. Keep
  // unselected sides' full intervals, including every observed position.
  // Intersect selected sides with a band about the reported values. Larger
  // dimensions can only lose gates or exceed limits, never regain a gate.
  // Hence endpoint agreement suffices for a fixed gate order (also upright).
  // Sensitivity only. Never replace plan(), a measurement or a bin.
  function focus(item,config){
    const p=plan(item,config);
    if(p.kind!=='review')return null;
    const cfg={...config,limits:p.limits,rankedLimits:true};
    const stable=(mask,tenths)=>{
      const radius=tenths/10;
      const endpoint=(a,sign)=>lane(rules.evaluate(a.map((num,i)=>{
        if(!(mask&(1<<i)))return num;
        return sign<0?Math.max(num,item.dims[i]-radius):Math.min(num,item.dims[i]+radius);
      }),cfg));
      return endpoint(p.low,-1)===endpoint(p.high,1);
    };
    const all=[0,1,2];
    for(const family of [[1,2,4],[3,5,6],[7]]){
      let best=null;
      for(const mask of family){
        if(!stable(mask,0))continue;
        let lo=0,hi=1+Math.ceil(10*Math.max(...all.map(i=>
          Math.max(item.dims[i]-p.low[i],p.high[i]-item.dims[i]))));
        while(hi-lo>1){
          const mid=(lo+hi)>>>1;
          if(stable(mask,mid))lo=mid;
          else hi=mid;
        }
        if(!best||lo>best.tenths)best={mask,tenths:lo};
      }
      if(best){
        const names=all.filter(i=>best.mask&(1<<i)).map(i=>axes[i]).join('、');
        return Object.freeze({...best,names,lower:labels[lane(p.lo)],upper:labels[lane(p.hi)]});
      }
    }
    throw Error('尺寸中心与观测区间不一致');
  }
  const sides=(prefix,suffix='')=>axes.map(axis=>prefix+axis+suffix+' mm');
  const auditFields=['观测组数','取值依据',
    ...[1,2,3].flatMap(i=>['第'+i+'组末帧号',...sides('第'+i+'组')]),
    ...sides('复核下界'),...sides('复核上界'),
    '下界判定','名义判定','上界判定','判定依据',
    '上界试摆原边（通道长宽高）',...sides('上界试摆','向尺寸'),...sides('上界试摆','向余量')];
  function audit(item,p){
    const basis=item.source==='static'?'静置单组':item.source==='pair'?'双次找箱取第2组':
      item.printed?'印刷复核三停逐边中位数':'三停逐边中位数';
    const groups=[0,1,2].flatMap(i=>i<item.spans.length?
      [item.keys[8*i+7].split('/')[3],...item.spans[i]]:['','','','']);
    const lower=lane(p.lo),upper=lane(p.hi);
    const reason=lower!==upper?'上下界判定不同，需复量':
      upper==='oversize'?'上下界均超外形上限':upper==='unfit'?'上下界均无适配通道':
      '上下界同道，选内体积最小的适配通道';
    // A review may have a valid upper-bound trial but no final assignment.
    // Oversize always vetoes a bin even when its physical opening is large.
    let trial=['','','','','','',''];
    if(upper.length===1){
      const {oriented,slack}=p.hi.best;
      // Match plan()'s vertical tie-break. The other indices sum to 3-z.
      const z=p.upright?2:p.high.lastIndexOf(oriented[2]);
      const x=p.high.findIndex((v,i)=>i!==z&&v===oriented[0]);
      trial=[[x,3-x-z,z].map(i=>axes[i]).join('×'),...oriented,...slack];
    }
    return Object.freeze([item.spans.length,basis,...groups,...p.low,...p.high,
      labels[lower],labels[lane(p.nom)],labels[upper],reason,...trial]);
  }
  // Compare both measurements under ONE rule set. Only the later three
  // inspections decide the lane. No bin rule is sent to any solver.
  function revision(item,config){
    if(!trusted.has(item)||!item.search)return null;
    const before=plan(item.search,config),after=plan(item,config);
    const delta=item.dims.map((n,i)=>n-item.search.dims[i]);
    return Object.freeze({
      prior:before.kind,final:after.kind,delta:Object.freeze(delta),
      stage:item.search.spans,keys:item.search.keys,
      decided:before.kind==='review'&&after.kind.length===1,
      oldFocus:before.kind==='review'?focus(item.search,config).names:''
    });
  }
  function ledger(){
    const rows=[],seen=new Map();
    const eligible=item=>trusted.has(item)&&['static','series','pair'].includes(item.source);
    // A physical station has one occupied place. Offline batch calculations
    // do not have an operator, live frames or a physical handoff.
    let staffed=false,waiting=null;
    const latest=new Map(),cutoff=new Map();
    const stream=k=>k.slice(0,3).join('/');
    function remember(key){
      const frame=key.split('/'),id=stream(frame),last=latest.get(id);
      if(!last||later(frame,last))latest.set(id,frame);
    }
    function observe(f){
      if(goodFrame(f)&&f.epoch===99)remember(frameKey(f));
    }
    function confirmRemoved(expected,frame){
      if(!waiting||waiting!==expected)return false;
      observe(frame);
      // Include every inspection made while locked, even those never saved.
      for(const [id,f] of latest)cutoff.set(id,f);
      waiting=null;
      return true;
    }
    function station(){
      staffed=true;
      return Object.freeze({observe,waiting:()=>waiting,confirmRemoved});
    }
    // A reopened report may rebuild an immutable item from the same evidence.
    // A subset, changed reading or different method must not inherit a route.
    const evidence=i=>i.search?[...i.search.keys,...i.keys]:i.keys;
    const exact=(a,b)=>a.source===b.source&&a.printed===b.printed&&a.keys.length===b.keys.length&&
      a.keys.every((k,i)=>k===b.keys[i])&&a.dims.every((n,i)=>n===b.dims[i])&&
      a.spans.length===b.spans.length&&
      a.spans.every((d,j)=>d.every((n,i)=>n===b.spans[j][i]));
    function receipt(item){
      if(!eligible(item))return null;
      const hit=seen.get(item.keys[0]);
      if(!hit)return null;
      const a=hit.item;
      if(!exact(a,item)||!!a.search!==!!item.search||a.search&&!exact(a.search,item.search))return null;
      return hit;
    }
    const overlaps=item=>eligible(item)&&evidence(item).some(k=>seen.has(k));
    function check(item,forReview=false){
      if(!eligible(item))return '完成静置精测、两次一致的自动找箱或三视角复测后可登记';
      if(overlaps(item))return '同一批曝光已经登记';
      if(rows.length>=100)return '本页已满 100 条，请先导出并另开一页';
      if(staffed){
        const first=(item.search||item).keys[0].split('/'),previous=cutoff.get(stream(first));
        if(previous&&!later(first,previous))return '这是换件前的观测，仅供查看。请重新找箱或测量。';
        if(waiting&&!forReview)return '已登记第 '+waiting.id+' 件。当前测量仅供复核，移走上一件后请确认换件并重新测量。';
      }
      return '';
    }
    function add(item,config){
      const why=check(item);
      if(why)throw Error(why);
      const p=plan(item,config);
      const rec=Object.freeze({id:rows.length+1,at:new Date().toISOString(),label:item.label,
        dims:item.dims,litres:p.nom.volumeL,kg:p.nom.volumeKg,kind:p.kind,divisor:p.divisor,
        clearance:p.cc,margin:p.margin,limits:p.limits.join('x'),bins:p.bins.map(v=>v.join('x')).join('|'),
        upright:p.upright?'保持直立':'允许翻转',vertical:['长','宽','高'][p.vertical]||'待复核',
        kgMin:p.lo.volumeKg,kgMax:p.hi.volumeKg,frames:item.keys.join('|'),audit:audit(item,p),
        revision:revision(item,config)});
      const snapshot=Object.freeze({item,rec,settings:Object.freeze({
        divisor:p.divisor,clearance:p.cc,margin:p.margin,upright:p.upright,
        limits:Object.freeze([...config.limits]),
        bins:Object.freeze(p.bins.map((v,i)=>Object.freeze({id:'ABC'[i],inner:Object.freeze([...v])})))
      })});
      rows.push(rec);
      evidence(item).forEach(k=>seen.set(k,snapshot));
      if(staffed){
        remember(item.keys.at(-1));
        waiting=rec;
      }
      return rec;
    }
    const fields=['序号','登记时间 UTC','来源','长 mm','宽 mm','高 mm','体积 L','体积重 kg','复核下界 kg',
      '复核上界 kg','建议','体积重除数 cm³/kg','单侧余隙 mm','边长浮动 %','三边上限 mm','通道内径 ABC mm','摆放条件','竖直边','曝光序列',
      ...auditFields];
    function quote(v){
      let text=String(v);
      // CSV quoting alone does not stop spreadsheet formula evaluation.
      if(typeof v==='string'&&/^(?:[\t\r\n]|[\s\x00-\x1f]*[=+@＝＋＠－-])/.test(text))text="'"+text;
      return '"'+text.replaceAll('"','""')+'"';
    }
    function csv(){
      const data=rows.map(r=>[r.id,r.at,r.label,...r.dims,r.litres,r.kg,r.kgMin,r.kgMax,labels[r.kind],
        r.divisor,r.clearance,r.margin,r.limits,r.bins,r.upright,r.vertical,r.frames,...r.audit]);
      return '\ufeff'+[fields,...data].map(row=>row.map(quote).join(',')).join('\r\n')+'\r\n';
    }
    function revisions(){
      const header=['序号','登记时间 UTC','按登记条件复算找箱','登记时建议','原需复量',
        ...sides('找箱1'),...sides('找箱2'),...sides('三停中位数'),
        ...sides('三停中位数减找箱2'),'找箱16帧','复测24帧'];
      const data=rows.filter(r=>r.revision).map(r=>{
        const a=r.revision;
        return [r.id,r.at,labels[a.prior],labels[a.final],a.oldFocus,
          ...a.stage.flat(),...r.dims,...a.delta,a.keys.join('|'),r.frames];
      });
      return '\ufeff'+[header,...data].map(row=>row.map(quote).join(',')).join('\r\n')+'\r\n';
    }
    return Object.freeze({add,check,receipt,overlaps,station,csv,revisions,list:()=>rows.slice()});
  }
  const api=Object.freeze({fromFrame,fromPair,fromSeries,plan,preview,focus,defaults,ledger,revision,labels:Object.freeze(labels)});
  if(typeof module==='object'&&module.exports)module.exports=api;
  else root.OmniDispatch=api;
})(globalThis);
