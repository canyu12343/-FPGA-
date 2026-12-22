'use strict';
// Field trials record numerical observations for a fixed duration.
// No labels or request body are sent by the browser.
(()=>{
  const box=document.getElementById('field'),btn=document.getElementById('fieldStart');
  const say=s=>document.getElementById('fieldResult').textContent=s;
  if(!box||sub)return;
  let checking=false,running=false;
  async function request(post){
    if(checking)return;
    checking=true;btn.disabled=true;
    try{
      const r=await fetch('/trial',{method:post?'POST':'GET',cache:'no-store',
        headers:{'X-OmniStereo':'osc9-v11','X-Observation':shown?.m.desk?.phase==='on'?'desk':shown?.m.tracking?.mode==='measure'?'refit':'rigid'},signal:AbortSignal.timeout(2500)});
      if(!r.ok)throw Error('trial');
      const a=await r.json();
      if(a.status==='disabled')return;
      box.hidden=false;
      if(post&&!a.ok){
        say(a.why==='desk_expired'?'参照已失效或剩余不足 17 秒。请重新采集空桌。':a.why==='following'?'请停止位置跟踪，或重新采空桌并启动连续重测。':a.why==='mode_changed'?'测量模式已变，请核对状态。':a.why==='busy'?'另一窗口已开始。':'暂无连续输入。');
        running=a.why==='busy';
        return;
      }
      running=a.status==='active';
      if(running)say((a.desk?'空桌自动测量':a.kind==='refit'?'逐帧重测':'独立建模')+'，保持箱体静止，剩余 '+Math.ceil(a.remaining??a.seconds)+' 秒。');
      if(a.status==='done'){
        const v=a.summary,fit=v.solvers[a.kind];
        const first=v.faults.length?'记录不完整，请核查。':'';
        const span=v.full?'中位尺寸 '+v.sides[1].map(x=>x.toFixed(1)).join(' × ')+' mm。':'未测出三边。';
        say(first+'收到 '+v.n+' 帧，'+(a.desk?'工位自动 ':a.kind==='refit'?'逐帧重测 ':'自动建模 ')+v.full+' / '+fit.attempts+' 次。'+span+
           ' 记录 '+a.name+'。尚未与实测尺寸核对。');
      }
      if(a.status==='failed')say('本地记录未完成。请检查磁盘和程序日志。');
    }catch(e){say('工作站没有响应。请检查连接。');}
    finally{
      checking=false;
      btn.disabled=running;
      if(running)setTimeout(()=>request(false),900);
    }
  }
  btn.onclick=()=>{
    if(paused||!online||pending){say('请恢复实时画面，等待当前操作完成。');return;}
    const state=shown?.m.tracking;
    if(state&&(state.mode!=='measure'||state.phase!=='live')){
      say('仅支持自动建模或逐帧重测。请结束位置跟踪，返回独立测量。');return;
    }
    request(true);
  };
  box.ontoggle=()=>{if(box.open&&!running)request(false);};
  request(false);
})();
