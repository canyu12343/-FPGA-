// A one-way interlock before turnStep. No timers, visits, measurements or DOM.
// observe() may withhold one live pose. Only the controller ever admits it.
(function(root,factory){
  'use strict';
  const api=factory();
  if(typeof module==='object'&&module.exports)module.exports=api;
  if(root)root.OmniTurnRecovery=api;
})(typeof window==='object'?window:null,()=>{
  'use strict';
  const legs=new WeakMap();
  const dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
  const finite=a=>Array.isArray(a)&&a.length===3&&[0,1,2].every(i=>Number.isFinite(a[i]));
  const stamp=x=>Number.isInteger(x)&&x>=0&&x<=0xffffffff;
  const pose=p=>p&&stamp(p.id)&&stamp(p.crc)&&finite(p.center)&&p.center[2]>60&&
    finite(p.axis)&&finite(p.up)&&Math.abs(dot(p.up,p.up)-1)<1e-4&&p.up[1]<-.45&&
    Math.abs(dot(p.axis,p.axis)-1)<1e-4&&Math.abs(dot(p.up,p.axis))<1e-4&&
    finite(p.dims)&&p.dims[0]>=p.dims[1]&&p.dims.every(n=>n>0)&&
    Number.isFinite(p.angle)&&p.angle>=0&&p.angle<=90;
  const footprint=p=>p.center.map((v,i)=>v-p.up[i]*p.dims[2]/2);
  const shapeMatches=(base,p)=>base.dims.every((d,i)=>
    Math.max(d,p.dims[i])<=1.08*Math.min(d,p.dims[i])+1e-7);

  // Both poses are in the same rig-midpoint coordinates. Compare BOTTOM
  // centres in the reference support plane. Project camera right onto that
  // plane and use up x right for its positive-Z direction, including roll.
  function displacement(base,p){
    const u=base.up,old=footprint(base),d=footprint(p).map((v,i)=>v-old[i]);
    const q=Math.hypot(u[1],u[2]);
    const x=(d[0]-u[0]*dot(d,u))/q,z=(u[2]*d[1]-u[1]*d[2])/q;
    return {length:Math.hypot(x,z),height:Math.abs(dot(d,u)),x,z};
  }

  function offsetText({length,x,z}){
    // Name only a dominant, measured component. The UI never treats an
    // offset estimate as clearance to move or as a new distance command.
    const [where,mm]=Math.abs(x)>2*Math.abs(z)?[x>0?'偏右':'偏左',Math.abs(x)]:
      Math.abs(z)>2*Math.abs(x)?[z>0?'偏远':'偏近',Math.abs(z)]:['偏移',length];
    return '底心'+where+'约 '+Math.round(mm/10)+' 厘米';
  }

  function observe(input){
    const {session:s,sample:a,now,turned,turnStable,isTurnTarget,isOpening}=input||{};
    if(!Array.isArray(s?.prior))return false;
    const total=s.prior.length,trial=total===0&&s.setup;
    const base=trial?trial.from:s.prior.at(-1),cue=trial?trial.cue:s.target;
    // The first acquisition and a requested floor translation have no
    // fixed turn pivot. Keep the original preflight, wait and read rules.
    if(!base||total>=3||s.move||s.direct||s.probing||s.reading||s.conflict||
       now<s.waitUntil||!pose(base)||typeof turned!=='function'||typeof turnStable!=='function'||
       (trial?isOpening?.(cue):isTurnTarget?.(cue))!==true){
      legs.delete(s);return false;
    }
    let g=legs.get(s);
    if(!g||g.base!==base||g.cue!==cue||g.adjust!==s.adjust||g.total!==total){
      // Live-to-static deviations can exceed one frame of tracking jitter.
      // Use 3x the controller's centre tolerance to enter a hold, 2x to exit.
      const unit=Math.max(5,.009*Math.hypot(...base.center));
      g={base,cue,total,adjust:s.adjust,enter:3*unit,exit:2*unit,history:[]};
      legs.set(s,g);
    }
    g.note=null;g.sample=a;g.at=now;
    function stop(kind,action,detail,evidence){
      g.note={kind,action,detail,evidence};g.trend=null;return true;
    }
    function requireCheck(){
      g.recheck=true;g.still=null;g.trend=null;g.sliding=null;g.turn=null;
    }
    const ambiguous=()=>stop('ambiguous','停止本组，重新确认原箱',
      '箱体转向可能混淆，请从第一停重新开始','无法核对本段转向');
    if(![now,s.started,s.lastSeen].every(Number.isFinite)||now<s.lastSeen||
       s.lastSeen<s.started||now-s.started>180000||now-s.lastSeen>15000){
      legs.delete(s);return true;
    }
    if(!a){
      requireCheck();
      const seconds=Math.max(0,Math.ceil((15000-now+s.lastSeen)/1000));
      return stop('missing','先停下，让箱体重新入镜','确认原箱和原底面。若换箱，请停止本组',
        '无完整框 · 约 '+seconds+' 秒后停止');
    }
    const prev=g.prev,gap=prev?(a.id-prev.id)>>>0:1,dt=now-g.last;
    if(a!==s.seen||s.lastSeen!==now||!pose(a)||!gap||gap>=0x80000000||
       g.history.includes(a.crc)||prev&&dt<=0){
      requireCheck();
      return stop('stale','先停下，等待新观测','未取得连续新姿态，勿按旧箭头继续转','本帧未计入');
    }
    if(prev&&(gap>6||dt>180))requireCheck();
    g.prev=a;g.last=now;g.history.push(a.crc);
    if(g.history.length>8)g.history.shift();
    if(!['','short','long'].includes(a.sight)){
      requireCheck();return true; // Preserve edge, range and calibration notices.
    }
    if(g.ambiguous)return ambiguous();
    if(!shapeMatches(base,a)||s.prior.some(p=>!pose(p)||!shapeMatches(p,a))){
      requireCheck();
      return stop('shape','先核对是否仍是同一只箱','让两面都入镜。若换箱，请停止并重新开始','三边与原观测不符');
    }
    const d=displacement(base,a);
    if(dot(base.up,a.up)<Math.cos(8*Math.PI/180)||d.height>g.enter){
      requireCheck();
      return stop('plane','检查箱底是否仍在原平面','保持原底面，若移动过相机请重新开始','底面估计有变化');
    }
    if(d.length>(g.slip?g.exit:g.enter)){
      const steady=g.sliding&&turnStable(g.sliding,a);
      requireCheck();g.slip=true;g.sliding=a;
      if(!steady)return stop('drift','先别转，检查箱底中心','保持原底面，等立体框稳定','疑似发生平移');
      return stop('slip','先将底心移回上次位置','确认桌面有空间。保持朝向，缓慢平移',offsetText(d));
    }
    g.slip=false;g.sliding=null;
    // A physical axis is unsigned. Passing through its wrap can make the
    // wrong half-turn look identical to a requested landing. Once we have
    // actually seen such a boundary crossing, do not follow the alias.
    const step=turned(base,a);
    const square=p=>p.dims[0]/p.dims[1]<=1.08;
    const period=square(base)||square(a)?90:180;
    // A rectangular reference can be re-fitted as near-square in a later
    // view. Apply the planner's shorter limit before testing a landing,
    // even when the folded bearing alone already lies in its target band.
    if(period===90&&cue.angle_deg+cue.tolerance_deg>=25){
      requireCheck();
      return stop('square','先停下，核对箱底长短边','等两面都清楚。仍难区分请重新开始','底面接近正方形');
    }
    if(!Number.isFinite(step)){
      requireCheck();
      return stop('axis','先停下，核对原底面','无法辨认转轴，勿按旧箭头继续转','转向不明');
    }
    if(g.turn?.period===period&&Math.abs(step-g.turn.step)>period/2&&
       Math.abs(turned(g.turn.pose,a))<period/4)g.ambiguous=true;
    g.turn={period,step,pose:a};
    if(g.ambiguous)return ambiguous();

    if(g.recheck){
      if(!g.still||!turnStable(g.still.first,a)||!turnStable(g.still.last,a))
        g.still={first:a,since:now,n:0};
      const w=g.still;
      w.last=a;w.n++;
      if(w.n<3||now-w.since<120)return stop('recover','确认还是原箱，先松手静置',
        '外形相近也可能换箱。无法确认请停止本组','重新核对底心和三边');
      g.recheck=false;g.still=null;
    }

    // Only annotate a correction already authorized by the angular coach.
    // Do not reuse this classification for the separate fine-adjustment path.
    const sign=cue.away==='right'?1:-1,advance=step*sign;
    const kind=s.adjust?null:advance>cue.angle_deg+cue.tolerance_deg+1e-7?'over':
      advance< -Math.max(3,cue.tolerance_deg)?'reverse':null;
    if(!kind)g.trend=null;
    else if(g.trend?.kind!==kind)g.trend={kind,since:now};
    else if(now-g.trend.since>=40)g.note={kind,away:(kind==='over'?-sign:sign)>0?'right':'left'};
    return false;
  }

  function decorate(input,view){
    const {session:s,sample:a,now,state}=input||{};
    const g=legs.get(s),n=g?.note;
    if(!view||!n||g.sample!==a||now<g.at||now-g.at>180||!Number.isFinite(now)||
       s.prior.length!==g.total||s.adjust!==g.adjust||s.reading||s.probing||
       (s.setup?.cue||s.target)!==g.cue||(s.setup?.from||s.prior.at(-1))!==g.base)
      return view;
    if(n.away){
      if(view.phase!=='turn'||view.away!==n.away||!Number.isFinite(view.remaining))return view;
      return {...view,detail:n.kind==='over'?'已转过目标，按当前箭头回调':'当前在起点反侧，按箭头回调'};
    }
    if(state!=='wait'||a&&['edge','range','pose'].includes(a.sight))return view;
    return {...view,phase:['missing','recover','stale'].includes(n.kind)?'wait':'pause',
      away:null,remaining:null,progress:0,frames:0,ms:0,
      action:n.action,detail:n.detail,evidence:n.evidence};
  }

  return Object.freeze({observe,decorate});
});
