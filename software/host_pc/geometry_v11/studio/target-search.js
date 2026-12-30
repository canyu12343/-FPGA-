'use strict';
// The ordinary inspection path owns HTTP, decoding and display. Keep only
// numeric identities between requests, never an earlier packet or its pixels.
window.TargetSearch=(()=>{
  const limit=8, budget=25000;
  const reasons={
    local_measure_only:'请先结束转面复测，清除空场或第一面记录',
    local_support_required:'请露出相邻两面和箱底周围的地面',
    unobserved_support:'未确认箱底周围的支撑面，请保持地面可见',
    two_walls_required:'请斜放箱子，让两眼都看清相邻两面',
    unobserved_background:'箱边外可见的背景不足，请留出空隙',
    unverified_contour:'箱边与背景未分开，请移开紧邻箱体的物品',
    unresolved_uprights:'两个立面的深度支持不足，请调整朝向',
    motion_at_object:'箱体附近有移动，请保持静止',
    overlapping_motion:'移动区域与箱体重叠，请松手后再测',
    broad_motion:'画面移动过大，请固定相机和箱体',
    global_lighting_change:'光照变化过大，请保持照明稳定',
    different_profile:'采集条件已改变，请重新开始',
    repeated_exposure:'检测到重复帧，已停止找箱',
    invalid_target:'观测与本次请求不匹配，已停止找箱',
    target_overlap:'观测重复或时间不连续，已停止找箱'
  };
  const fatal=new Set(['camera_offline','different_profile','discontinuity','local_measure_only',
    'invalid_command','expired_report','busy','inspection_error','repeated_exposure','repeated_eye',
    'unverified_locator','camera_line_clock','unsynchronized','profile_change','invalid_target','target_overlap']);
  // A gap or missing evidence contributes no vote. Motion, conflicting fits,
  // and unknown refusals always cut the pair.
  const missing=new Set(['capture_timeout','missing_frames','missing_views','unobserved_background',
    'unresolved_silhouette','unresolved_outer_edge','missing_wall_range','two_walls_required',
    'unresolved_uprights','local_support_required','sparse_confirmed_floor','no_ground_direction',
    'weak_floor_consensus','insufficient_views','too_few_floor_returns','too_few_optical_lines']);
  // Only an optical refusal can suggest a turn. A network gap, a moving
  // hand or a dark camera never supplies evidence for a placement decision.
  const difficult=new Set(['missing_views','two_walls_required','missing_wall_range',
    'unresolved_uprights','local_support_required','unobserved_support','unresolved_outer_edge',
    'unresolved_silhouette','unobserved_background','too_few_optical_lines','insufficient_views']);
  const uint=n=>Number.isSafeInteger(n)&&n>=0&&n<=0xffffffff;
  const vector=v=>Array.isArray(v)&&v.length===3&&v.every(Number.isFinite);
  const identity=['id','crc','tick','cal','epoch','generation','capture_class'];

  function consecutive(a,b,single){
    const n=(b.id-a.id)>>>0;
    if(!n||n>=0x80000000||(single&&n!==1))return false;
    // 27 MHz, matching cadence.interval for OSR3. Preserve 64-bit ticks.
    const dt=BigInt.asUintN(64,BigInt(b.tick)-BigInt(a.tick));
    return dt>630450n*BigInt(n)&&dt<654750n*BigInt(n);
  }

  function check(run,packet){
    const m=packet?.m, end=m?.frame, frames=m?.frames;
    if(!packet?.raw||m?.live!==false||m.origin!=='inspection'||m.mode!=='target'||
       m.accuracy_verified!==false||m.capture_class!==42||m.acquisition?.post_trigger!==true||
       !Number.isSafeInteger(m.rx_generation)||m.rx_generation<0||
       !Array.isArray(frames)||frames.length!==8||!end||!uint(end.cal)||
       !Number.isSafeInteger(end.generation)||end.generation<0||
       identity.some(k=>frames[7]?.[k]!==end[k])||LocatorProof.checksum(packet.raw)!==end.crc)
      return 'invalid_target';
    const prev=run.tail;
    if(prev&&(end.cal!==prev.cal||end.generation<prev.generation||m.rx_generation<run.rx||
              (end.generation!==prev.generation&&m.rx_generation===run.rx)))
      return 'different_profile';
    for(const [i,f] of frames.entries()){
      if(!f||!uint(f.id)||!uint(f.crc)||f.epoch!==99||f.capture_class!==42||
         f.cal!==end.cal||f.generation!==end.generation||typeof f.tick!=='string'||
         !/^[0-9]{1,20}$/.test(f.tick)||BigInt(f.tick)>0xffffffffffffffffn)
        return 'invalid_target';
      if(run.crcs.has(f.crc)||(run.tail&&!consecutive(run.tail,f,i!==0)))return 'target_overlap';
      run.crcs.add(f.crc);
      run.tail={id:f.id,tick:f.tick,cal:f.cal,generation:f.generation};
    }
    run.rx=m.rx_generation;
    if(m.outcome==='rejected'&&!m.box)return m.evidence?.combined||'missing_views';
    const b=m.box, e=m.evidence;
    if(m.outcome!=='solid'||!b||!vector(b.dims)||!b.dims.every(x=>x>0)||
       b.dims[0]<b.dims[1]||!vector(b.xyz)||b.xyz[2]<=0||b.accuracy_verified!==false||
       e?.solver!=='v19_refine'||e.combined!=='ok'||e.visibility!=='checked'||
       e.floor_observed!==true||e.source!=='measured_floor'||e.used_reference!==false||
       e.perimeter?.clear!==true||!Number.isFinite(e.motion)||e.motion<0)return 'invalid_target';
    if(e.support_policy==='whole_frame'){
      if(e.motion>1||(e.top!=='ok'&&e.facets!=='ok'))return 'invalid_target';
    }else if(e.support_policy!=='two_walls'||e.motion<=1||e.facets!=='ok'||
             !Array.isArray(e.exterior)||e.exterior.length!==2)return 'invalid_target';
    return '';
  }

  function similar(a,b){
    // measure.geometry orders the horizontal spans long/short, then height.
    return a.dims.every((x,i)=>Math.abs(x-b.dims[i])<=Math.max(5,.03*Math.min(x,b.dims[i])))&&
      Math.hypot(...a.xyz.map((x,i)=>x-b.xyz[i]))<=20;
  }

  function create({once,auto,log,take,lock,show,why,write,available,allowed,busy,fresh=()=>true,
                   proof=()=>null,accept=()=>true,placement=null}){
    const summary=log.querySelector('summary'), list=log.querySelector('ol');
    const label=auto.textContent;
    let current=null;
    function refresh(){
      const visible=available()===true;
      once.hidden=auto.hidden=!visible;
      once.disabled=!!current||busy();
      auto.disabled=!current&&busy();
      auto.textContent=current?'停止找箱':label;
      log.hidden=!visible||!summary.textContent;
    }
    function progress(r,note){
      summary.textContent='找箱 '+r.count+' / '+r.max+' 组 · 拒绝 '+r.rejected+' 组 · '+note;
    }
    function row(text){
      const li=document.createElement('li');
      li.textContent=text;
      list.append(li);
      current.pending=false;
    }
    function finish(r,note,packet,prior=null){
      if(current!==r)return;
      current=null;
      clearInterval(r.timer);
      r.cancel();
      progress(r,note);
      lock(false);
      refresh();
      if(packet)show(packet,prior);
      write(note+' · '+r.count+' 组，拒绝 '+r.rejected+' 组'+
            (packet?'。显示末组原读数，未核验精度。':'。'));
    }
    function stop(note='已停止找箱'){
      if(current?.pending)row('未完成 · '+note);
      if(current)finish(current,note);
    }
    async function start(repeat=false,after=null){
      if(current||busy()||available()!==true)return;
      if(!allowed()){
        write('请返回实时画面，结束转面或复测并清除参照后再找箱。');
        return;
      }
      // Continuous intake supplies the last LIVE stamp, never a candidate
      // measurement. The first new burst must follow it on the same clock.
      const r={max:repeat?limit:1,count:0,rejected:0,crcs:new Set(after?.recent),requests:new Set(),
               tail:after,rx:after?.rx,
               until:performance.now()+budget,missingSince:null};
      current=r;
      const cancelled=new Promise(resolve=>{r.cancel=resolve});
      function valid(){
        if(current!==r)return false;
        const now=performance.now();
        if(!available()||!allowed())stop('采集状态已改变，已停止找箱');
        else if(now>=r.until)stop('已到 25 秒，停止找箱');
        else if(fresh())r.missingSince=null;
        else if(r.missingSince===null)r.missingSince=now;
        else if(now-r.missingSince>=1000)stop('实时画面已中断，停止找箱');
        return current===r;
      }
      list.replaceChildren();
      progress(r,'等待实时画面');
      lock(true);
      refresh();
      r.timer=setInterval(valid,100);
      let prior=null,misses=0,assisted=false;
      async function adjust(first){
        // One bounded intervention only. Keep the original 25 s deadline,
        // reserve time for a new acquisition, and discard any preceding pair.
        const until=Math.min(performance.now()+6000,r.until-3000);
        let view=first,last='',echo=-Infinity;
        while(valid()&&performance.now()<until){
          if(view?.ready){
            r.barrier=view.stamp;
            write('新角度已稳定，开始采集新的 8 帧。');
            return;
          }
          const msg=view?.cue||'等待双目重新看清箱子。';
          if(msg!==last&&(performance.now()-echo>=250||!view?.guide)){
            last=msg;echo=performance.now();
            progress(r,'正在调整取景');
            write('先调整取景 · '+msg+' 稳定后自动继续，最多等 6 秒。');
          }
          await new Promise(resolve=>setTimeout(resolve,32));
          if(!valid())return;
          view=r.missingSince===null?placement(r.tail,r.rx,view?.still):null;
          if(view?.changed){stop('相机或采集代次改变，请重新找箱。');return}
        }
      }
      try{
        while(valid()){
          if(r.missingSince!==null){
            await new Promise(resolve=>setTimeout(resolve,60));
            continue;
          }
          r.count++;
          r.pending=true;
          progress(r,'正在核验新 8 帧');
          let result=await Promise.race([take('target',valid),cancelled]);
          if(!valid())return;
          let packet=result?.packet, m=packet?.m;
          const id=m?.request??result?.request;
          let reason;
          if((packet&&!id)||(id&&(typeof id!=='string'||r.requests.has(id)))||
             (m&&result.request&&m.request!==result.request))reason='target_overlap';
          else{
            if(id)r.requests.add(id);
            reason=packet?check(r,packet):result?.reason||'invalid_target';
            if(after&&m&&(m.rx_generation!==after.rx||m.frame?.generation!==after.generation))
              reason='different_profile';
            if(packet&&r.barrier&&!fatal.has(reason)){
              const f=m?.frames?.[0];
              if(!f||m.rx_generation!==r.barrier.rx||f.cal!==r.barrier.cal||
                 f.generation!==r.barrier.generation)reason='different_profile';
              else if(!consecutive(r.barrier,f,false)||m.frames.some(v=>r.barrier.recent.includes(v.crc)))
                reason='target_overlap';
              r.barrier=null;
            }
          }
          const moved=(m?.acquisition?.motion_restarts??result?.motion_restarts??0)>0;
          const optical=difficult.has(reason)&&!moved&&packet&&m?.outcome==='rejected'&&!m.box;
          misses=optical?misses+1:0;
          if(moved)prior=null;
          const prefix=moved?'检测到移动，已重新计数。':'';
          if(reason){
            r.rejected++;
            if(!missing.has(reason))prior=null;
            const note=prefix+(reasons[reason]||why(reason))+
              (reason==='capture_timeout'&&Number.isInteger(result?.peak)?'，最多收到 '+result.peak+' 帧':'');
            row('拒绝 · '+note);
            if(fatal.has(reason)||r.count===r.max){
              finish(r,'末组未通过 · '+note);
              return;
            }
            if(repeat&&!assisted&&placement&&misses>=2&&r.missingSince===null&&
                r.until-performance.now()>=4000){
              const first=placement(r.tail,r.rx,null);
              if(first?.changed){stop('相机或采集代次改变，请重新找箱。');return}
              if(first?.guide){
                prior=null;assisted=true;
                // Drop the failed response, including its stereo image, before waiting.
                result=packet=m=null;
                await adjust(first);
              }
            }
          }else{
            const b=m.box, match=prior&&similar(prior,b);
            const note=match?'两次一致':prior?'两次不符':'仅一次';
            const policy=m.evidence.support_policy==='whole_frame'?'全景静止':'双侧面';
            row(prefix+policy+' · 末帧 #'+m.frame.id+' · '+note);
            if(match||r.count===r.max){
              // A report may finish during a momentary receiver reset. Don't
              // switch to a still image while the camera is disappearing.
              while(valid()&&r.missingSince!==null)
                await new Promise(resolve=>setTimeout(resolve,60));
              // An ordinary comparison can still be displayed after an RX
              // reset. Do not issue a paired receipt across that boundary.
              const paired=match&&prior.rx===m.rx_generation&&prior.generation===m.frame.generation;
              if(valid()){
                if(!accept(m)){
                  finish(r,'当前相机或箱体已变化，原读数已撤回。请重新找箱');
                  return;
                }
                const receipt=paired?prior.receipt:null;
                finish(r,note,packet,receipt);
                // Return only the exact request identity to an explicit
                // caller. No packet, frame or pixel survives in the caller.
                if(receipt)return m.request;
              }
              return;
            }
            // Never cherry-pick an older match after a disagreement.
            prior={dims:b.dims.slice(),xyz:b.xyz.slice(),receipt:proof(m),
              rx:m.rx_generation,generation:m.frame.generation};
          }
        }
      }catch(error){
        if(current===r){
          r.rejected++;
          row('请求中断 · '+error.message);
          finish(r,'本次观测已中断，停止找箱');
        }
      }
    }
    once.onclick=()=>start(false);
    auto.onclick=()=>current?stop():start(true);
    return Object.freeze({start,stop,refresh,get running(){return !!current}});
  }
  return Object.freeze({create});
})();
