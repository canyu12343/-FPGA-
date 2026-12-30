// Read-only projection of the automatic three-view controller. The controller
// owns frame admission, the angular plan, all timers and the measurement.
(function(root,factory){
  'use strict';
  const api=factory();
  if(typeof module==='object'&&module.exports)module.exports=api;
  if(root)root.OmniTurnCoach=api;
})(typeof window==='object'?window:null,()=>{
  'use strict';
  const eps=1e-7;
  const stamp=n=>Number.isInteger(n)&&n>=0&&n<=0xffffffff;
  const frame=(a,b)=>!!a&&!!b&&stamp(a.id)&&stamp(a.crc)&&a.id===b.id&&a.crc===b.crc;
  const vector=v=>Array.isArray(v)&&v.length===3&&v.every(Number.isFinite);
  const pose=a=>a&&['','short','long'].includes(a.sight)&&vector(a.up)&&a.up[1]<-.45&&vector(a.axis)&&
    vector(a.dims)&&a.dims.every(n=>n>0)&&a.dims[0]>=a.dims[1]&&
    Number.isFinite(a.angle)&&a.angle>=0&&a.angle<=90&&stamp(a.id)&&stamp(a.crc);

  // Display-only history. Do not advance s.lastSeen, establish a tracking
  // identity or give a single-face observation any of the eight still votes.
  const openingClocks=new WeakMap();
  function firstSight({session:s,state,opening,now}){
    if(!opening||s.seen||s.track!=null||s.trackGap||s.searchProof||s.reidentify||
       s.setup||s.direct||s.move||s.adjust||s.conflict||s.identityGate||now<s.waitUntil||
       !['start','wait','preflight'].includes(state))return null;
    const {m,xyz,plane,low,blocked}=opening,f=m?.frame,v=m?.solid,t=m?.tracking;
    if(m?.live!==true||m.origin!=='hardware'||m.accuracy_verified!==false||
       m.capture_class!==42||f?.epoch!==99||!m.loc_ok||m.loc_error||
       !Number.isFinite(m.dt)||Math.abs(m.dt)>1||m.confidence_layout!=='axes_r4_q6_v11'||
       ![f.id,f.crc,f.cal,f.generation,m.rx_generation,xyz?.crc].every(stamp)||
       m.xyz8?.frame!==f.id||m.xyz8.raw_crc!==f.crc||xyz.frame!==f.id||xyz.crc!==m.xyz8.crc||
       !v||v.state==='live'||v.box||v.pose||v.facet||m.box||t?.volume!==false||
       (v.frame!=null&&v.frame!==f.id)||(v.crc!=null&&v.crc!==f.crc)||
       typeof f.tick!=='string'||!/^(0|[1-9]\d{0,19})$/.test(f.tick))return null;
    const tick=BigInt(f.tick);
    if(tick>=(1n<<64n)||m.key!==[f.id.toString(16).padStart(8,'0'),tick.toString(16).padStart(16,'0'),
       f.crc.toString(16).padStart(8,'0')].join('-'))return null;
    const last=openingClocks.get(s),recent=last?.recent||[];
    const gap=last?(f.id-last.id)>>>0:0;
    if(last){
      const dt=BigInt.asUintN(64,tick-last.tick),n=BigInt(gap);
      if(!gap||gap>=0x80000000||recent.includes(f.crc)||now<=last.at||
         dt<=630450n*n||dt>=654750n*n)return null;
    }
    if(recent.length===8)recent.shift();
    recent.push(f.crc);
    openingClocks.set(s,{id:f.id,tick,at:now,recent});
    if(!last||state==='start'||gap>6||now-last.at>180)return null;
    if(!Array.isArray(m.luma)||m.luma.length!==2||
       !m.luma.every(y=>Number.isFinite(y)&&y>=0&&y<=255))return null;
    const weak=(m.luma[0]<33?1:0)+(m.luma[1]<33?2:0);
    if(weak!==m.weak_eye||low!==!!(weak||m.dark||m.dim))return null;
    if(low)return weak===1?'dark-left':weak===2?'dark-right':'dark';
    if(m.glare===true)return 'glare';
    if(m.glare!==false)return null;
    if(blocked)return 'center';
    const h=t.view,p=plane?.corners,b=m.cam?.baseline_mm;
    if(!t.stable||!h?.angle_deg)return ['discovering','checking'].includes(v.state)?'collect':'center';
    if(t.stable!==true||!Number.isInteger(t.votes)||t.votes<3||t.votes>5||
       !plane||plane!==t.plane||plane.thickness_observed!==false||
       !Array.isArray(p)||p.length!==4||!p.every(q=>vector(q)&&q[2]>0)||
       !Number.isFinite(b)||b<=0||b>=500||!['left','right'].includes(h?.away)||
       !Number.isInteger(h.angle_deg)||h.angle_deg<5||h.angle_deg>55||h.angle_deg%5)return null;
    // Corroborate the given end against observability.view's signed
    // projection and dead band. Never invent a direction from the plane.
    const a=p[0].map((x,i)=>(p[1][i]+p[2][i]-x-p[3][i])/2);
    const c=p[0].map((x,i)=>(x+p[1][i]+p[2][i]+p[3][i])/4);
    const width=Math.hypot(...a),projection=(c[0]-b/2)*a[0]+c[1]*a[1]+c[2]*a[2];
    if(!(a[0]>0&&width>=2&&Math.abs(a[1])<=.25*width&&Number.isFinite(projection))||
       h.away!==(projection<-.03*width*width?'left':'right'))return null;
    return h.away;
  }

  // Use signed turns only. The folded camera bearing can increase or
  // decrease for the same physical turn, and cannot identify an endpoint.
  function movement({session:s,sample:a,turned,isTurnTarget,isOpening}){
    const setup=s.setup,base=setup?setup.from:s.prior.at(-1);
    const cue=setup?setup.cue:s.target,check=setup?isOpening:isTurnTarget;
    if(!pose(base)||(!setup&&base.sight)||Boolean(setup)!==(s.prior.length===0)||
       typeof check!=='function'||check(cue)!==true||
       typeof turned!=='function'||!['right','left'].includes(cue.away))return null;
    const step=turned(base,a),tol=cue.tolerance_deg;
    const square=p=>p.dims[0]/p.dims[1]<=1.08;
    // Same unambiguous hand-turn range as v20/aimed. Outside that range
    // the long axis may have changed names, especially on a square base.
    const gap=(cue.away==='right'?1:-1)*cue.angle_deg-step;
    if(!Number.isFinite(step)||Math.max(Math.abs(step),Math.abs(gap))>65+eps||
       (square(base)||square(a))&&Math.max(Math.abs(step),Math.abs(gap),cue.angle_deg+tol)>=25)return null;
    if(!s.adjust)return Math.abs(gap)>tol+eps?gap:0;

    // The old retry note describes a turn FROM the failed measurement.
    // Show only what remains now, and reverse the arrow after an overshoot.
    const {from,sign,min,max}=s.adjust;
    if(setup||!pose(from)||![1,-1].includes(sign)||!Number.isFinite(min)||
       !Number.isFinite(max)||min<1||max<=min||max>2*tol+eps)return null;
    const done=turned(from,a);
    if(!Number.isFinite(done)||Math.abs(done)>65+eps)return null;
    const low=Math.max(gap-tol,(sign>0?min:-max)-done);
    const high=Math.min(gap+tol,(sign>0?max:-min)-done);
    if(low>=high)return null;
    if(low<=eps&&high>=-eps)return 0;
    const left=(low+high)/2;
    return Math.abs(left)<=65+eps?left:null;
  }

  function describe(input){
    const {session:s,sample:a,now,state}=input||{};
    if(!Array.isArray(s?.prior)||s.prior.length>=3||
       ![now,s.started,s.lastSeen].every(Number.isFinite)||s.started>s.lastSeen||
       now<s.lastSeen||now-s.started>180000||now-s.lastSeen>15000)return null;
    const total=s.prior.length;
    const trial=(s.setup||s.move)&&!s.reading&&state!=='settle'&&state!=='take';
    const stage=s.adjust?'重测第 '+(total+1)+' 次':trial?'试摆 · 不计次':
      s.compare?'印刷复核':'自动三视角';
    const view={stage,total,away:null,remaining:null,frames:0,ms:0,progress:0};
    function show(phase,action,detail,evidence){
      return {...view,phase,action,detail,evidence};
    }
    function progress(windowState){
      if(!windowState)return;
      const {n,since,at,ms}=windowState;
      if(!Number.isInteger(n)||n<1||![since,at,ms].every(Number.isFinite)||ms<0||
         since<s.started||since>at||at>now)return;
      // Use the last counted exposure, never wall time between callbacks.
      view.frames=Math.min(n,8);
      view.ms=Math.floor(Math.min(ms,at-since,250));
      view.progress=Math.min(view.frames/8,view.ms/250);
    }
    // onTurnFrame stores the new object in s.seen only for a new id AND
    // new CRC. Equal values in a subsequent sample are not fresh evidence.
    const live=pose(a)&&a===s.seen&&now-s.lastSeen<=180;
    const thin=a?.sight==='short'?'窄面':a?.sight==='long'?'宽面':'';
    const evidence=live&&(a.sight===''||thin)?
      (thin?thin+'不足':'双面入镜')+' · 视角 '+a.angle.toFixed(1)+'°':'等待完整立体框';
    const pause=()=>show('pause','先停下，核对原底面','转向不明确，请勿按上次角度继续转',evidence);
    if(s.probing)return show('probe',s.printPlan?'正在预演三个停点':'保持不动，正在核对试摆','只检查当前姿态，这一步不计次',evidence);
    if(s.reading||state==='take'){
      if(live&&!s.conflict)progress(s.still);
      return show('read','保持不动，等本次记入','精测另取 8 对新图，确认前不要转箱',
        s.conflict?'姿态有变化':evidence);
    }
    if(!a&&!total){
      const cue=firstSight(input);
      if(cue){
        const time='约 '+Math.max(1,Math.ceil((15000-now+s.lastSeen)/1000))+' 秒后停止';
        if(cue==='dark')return show('wait','先给箱面和桌面补光','两眼都能看清后再摆箱',time);
        if(cue.startsWith('dark-'))return show('wait','检查'+(cue==='dark-left'?'左':'右')+'镜头是否被挡',
          '单眼偏暗，先不要转箱',time);
        if(cue==='glare')return show('wait','避开直射镜头的强光','让箱面和桌面都能看清',time);
        if(cue==='collect')return show('wait','松手，等双目找第二面','先保持箱子静止，还没开始计次',time);
        if(cue==='center')return show('wait','把箱子放在两眼画面中央','露出箱底四周的桌面，手离开箱角',time);
        view.away=cue;
        return show('probe','试摆 · 画面'+(cue==='right'?'右':'左')+'端慢慢往远处转',
          '绕箱底中心转，露出相邻面就先停','已定位正面 · '+time);
      }
      if(!s.seen&&!s.trackGap&&s.track==null&&!s.searchProof&&!s.move&&!s.setup&&
         (state==='wait'||state==='preflight'))
        return show('wait','先保持不动，等待新画面','暂时无法确认摆放方向',evidence);
    }
    if(state==='start')return show('start','让两眼都看清宽面和窄面','同一只箱，保持原底面和机位',evidence);
    if(state==='placement'&&s.move&&!total&&s.printPlan){
      if(!live||!a||s.move.shifted)return show('wait','松手，等重新看清箱体','请勿按旧提示继续移动','未计入测量');
      const h=s.move.h;
      return show('probe','保持朝向，向'+(h.direction==='nearer'?'镜头移近':'远处移')+
        '约 '+h.move_mm/10+' 厘米','先确认同一平面有足够空间。移动后重新找箱。','预计摆位 · 不计次');
    }
    if(!a)return show('wait','移开遮挡，让双目看清箱体','保持原底面，等立体框重新出现',evidence);
    if(a.sight==='range')return show('pause','停止本组后再调整距离','固定相机，让箱体回到可测范围','超出视差范围');
    if(a.sight==='edge')return show('pause','让箱体在双目画面内留边','保持机位，核对箱底中心的位置','箱体靠近画面边缘');
    if(a.sight==='pose')return show('pause','停止本组并检查相机','核对标定和纸箱底面后重新开始','姿态信息不足');
    if(!live||state==='wait'){
      if(state==='wait'&&s.last&&now-s.lastAt<=180)progress(s.still);
      return show('wait','先保持不动，等待新帧','收到新的完整观测后再调整','本帧未计入静稳检查');
    }
    if(s.conflict||state==='pending'||now<s.waitUntil)
      return show('check','保持不动，核对当前姿态','等新的转向提示再动',evidence);
    if(state==='plan')return show('pause','停止本组，重新确认实物','未取得可信的下一步转向',evidence);
    if(state==='preflight'){
      const w=s.waitingView;
      if(w&&frame(a,w.last))progress(w);
      return show('probe','先静置，准备规划三个停点','先确认三个方向都能看见同一对印刷面',evidence);
    }
    if(state==='settle'&&!a.sight&&frame(a,s.last)){
      progress(s.still);
      return show('hold','取景到位，松手静置','达到两项要求后自动精测，等记入再动',evidence);
    }
    if(thin&&!total&&!s.setup){
      const w=s.waitingView;
      if(w&&frame(a,w.last)&&w.tries!==2){
        progress(w);
        return show('probe','先静置，等试摆建议','正在检查初始取景，这一步不计次',evidence);
      }
      return show('check','斜放纸箱，多露出'+thin,'两眼都需看清相邻两面，勿遮挡箱角',evidence);
    }
    if(thin?state!==a.sight:state!=='rotate'&&!(state==='adjust'&&s.adjust))return pause();
    const delta=movement(input);
    if(delta===null)return pause();
    if(delta===0){
      if(thin)return show('check','多露出'+thin+'，勿重复转动','固定箱底中心，确保两眼都看清两面',evidence);
      if(state==='adjust')return show('check','先保持静止，等待新帧','不要重复微调，等新画面确认',evidence);
      const [low,high]=(s.setup?.cue||s.target).stop_deg;
      return show('check','先停下，核对箱底中心',
        '目标视角 '+low.toFixed(1)+'°～'+high.toFixed(1)+'°，两面都要入镜',evidence);
    }
    view.away=delta>0?'right':'left';
    view.remaining=Math.abs(delta);
    const side=delta>0?'右':'左',amount=!s.adjust&&view.remaining>=5?
      Math.round(view.remaining):Math.round(view.remaining*10)/10;
    return show(s.adjust?'adjust':'turn','画面'+side+'端再往远处转'+(amount?'约 '+amount:'不足 0.1')+'°',
      '绕箱底中心转动，到位后松手',evidence);
  }

  const panels=new WeakMap();
  function build(root){
    const doc=root.ownerDocument;
    const el=(tag,cls)=>{
      const node=doc.createElement(tag);node.className=cls;return node;
    };
    const svg=(tag,attrs)=>{
      const node=doc.createElementNS('http://www.w3.org/2000/svg',tag);
      for(const [key,value] of Object.entries(attrs))node.setAttribute(key,value);
      return node;
    };
    const pic=svg('svg',{viewBox:'0 0 120 94','aria-hidden':'true',class:'tc-plan'});
    const path=(cls,d)=>svg('path',{class:cls,d});
    // Fixed top-view diagram. The camera sits at the bottom, so motion
    // away from the camera always points UP on the indicated screen side.
    const arrow=path('tc-arrow','');
    pic.append(path('tc-orbit','M13 39a47 32 0 1 0 94 0a47 32 0 1 0-94 0'),
      path('tc-box','M27 20H55L60 25L65 20H93V58H27Z'),
      path('tc-tape','M27 35H93V43H27Z'),
      path('tc-fold','M27 39H93M32 24V31M88 47V54'),
      svg('circle',{class:'tc-pivot',cx:60,cy:39,r:5}),
      path('tc-camera','M33 80H52V89H33Z M37 80V76H41V80 M45 80V76H49V80'),arrow);
    const lens=svg('text',{x:58,y:89});lens.textContent='相机';pic.append(lens);
    const body=el('div','tc-body'),head=el('div','tc-head');
    const count=el('b','tc-count'),stage=el('span','tc-stage'),proof=el('span','tc-proof');
    const action=el('strong','tc-action'),detail=el('span','tc-detail');
    const meter=el('div','tc-meter'),bar=el('progress','tc-progress'),readout=el('span','tc-readout');
    bar.max=1;bar.value=0;bar.setAttribute('aria-label','静稳检查进度');
    head.append(count,stage,proof);
    meter.append(bar,readout);
    body.append(head,action,detail,meter);
    root.replaceChildren(pic,body);
    const ui={arrow,count,stage,proof,action,detail,bar,readout};
    panels.set(root,ui);
    return ui;
  }
  function render(root,input){
    const base=describe(input);
    const v=globalThis.OmniTurnRecovery?.decorate(input,base)??base;
    if(!root)return v;
    if(!v){
      root.hidden=true;
      if(panels.delete(root)){
        root.replaceChildren();
        delete root.dataset.phase;delete root.dataset.away;
      }
      return null;
    }
    const ui=panels.get(root)||build(root);
    const set=(node,text)=>{if(node.textContent!==text)node.textContent=text};
    if(root.dataset.phase!==v.phase)root.dataset.phase=v.phase;
    if(root.dataset.away!==(v.away||'')){
      root.dataset.away=v.away||'';
      ui.arrow.setAttribute('d',v.away?'M105 59Q121 34 95 10L96 23 M95 10L108 11':'');
      ui.arrow.setAttribute('transform',v.away==='left'?'translate(120 0) scale(-1 1)':'');
    }
    set(ui.count,'已记 '+v.total+' / 3');
    const focus=input?.session?.parcelFocus;
    set(ui.stage,focus?v.stage+(input.session.priorityView?' · 优先观察':' · 复量')+focus:v.stage);
    set(ui.proof,v.evidence);
    set(ui.action,v.action);
    set(ui.detail,v.detail);
    if(ui.bar.value!==v.progress)ui.bar.value=v.progress;
    set(ui.readout,'静稳 '+v.frames+'/8 帧 · '+v.ms+'/250 ms');
    if(root.hidden)root.hidden=false;
    return v;
  }
  return Object.freeze({describe,render});
});
