'use strict';
// Only the pitch enum and an operator action cross this interface. Pose
// selection, output provenance and the stored intrinsics stay on the server.
window.TargetGauge=(()=>{
  const reason={
    grid_missing_left:'左眼未识别全棋盘。让长边横放，四周白边都入镜。',
    grid_missing_right:'右眼棋盘不完整。请确认右眼也能看到全部黑白格。',
    grid_missing_raw_left:'左原图未找到完整棋盘。稍远一点，留出白边。',
    grid_missing_raw_right:'右原图未找到完整棋盘。稍远一点，留出白边。',
    grid_landscape:'把棋盘长边横放，减小旋转或倾斜。',
    grid_cropped:'角点离边界太近。请将整张图略微移向画面中心。',
    grid_too_small:'格子太小，请稍靠近镜头。',
    grid_same_pose:'这个位置已经记过了。请移动或转动棋盘。',
    grid_moved:'检测到棋盘移动。保持一秒再点。',
    moved_surface:'画面仍有移动。请让棋盘静止。',
    grid_check_pitch:'角点跨度与所选格长不符。确认每格的实际长度和画面缩放。',
    grid_coverage:'姿态还不够。请覆盖上、下、左、右区域，增加一次倾斜。',
    grid_expired:'输入已改变，请重新打开现场标定。',
    grid_unstable_fit:'本组拟合不稳定。请检查打印比例和纸面平整度，补充不同角度。',
    grid_same_burst:'不能重复使用同一批曝光。换个姿态再试。',
    grid_planarity:'无法拟合平面。请铺平棋盘或固定在平板上。',
    grid_full:'当前组已满。请先完成求解或清空该组。',
    grid_different_pitch:'格长与本组不一致。换棋盘前请先清空本组。',
    grid_locked:'候选已锁定。新角度仅用于复核。',
    grid_order:'双目顺序或视差异常。请核对镜头方向。',
    poor_signal:'画面偏暗，请增加照明。',
    missing_frames:'没有收到连续 8 帧，请稍候重试。',
    grid_empty:'请先记录多个棋盘姿态。',
    grid_fit_first:'还没有可复核的候选。请先完成求解。',
    grid_solver:'求解未收敛。请检查平面与图案，再补一个姿态。',
    unsynchronized:'左右采集时差过大。等待同步恢复后再测。',
    unverified_locator:'定位链路状态异常。等待下一组完整数据。',
    busy:'上一次核验还在进行。'
  };
  function el(tag,cls,txt){
    const item=document.createElement(tag);
    if(cls)item.className=cls;
    if(txt!==undefined)item.textContent=txt;
    return item;
  }
  const fmt=(v,d=2)=>Number.isFinite(v)?v.toFixed(d):'—';
  function row(name,txt){
    const node=el('div','fieldRow');
    node.append(el('span','',name),el('b','',txt));return node;
  }
  function results(data){
    const p=data.observation,area=el('section','fieldResult');
    if(!p)return area;
    const h=el('div','fieldResultHead');
    h.append(el('b','','棋盘核验    #'+data.first+' – '+data.last),
          el('span','','左减右 · 54 个角点 · px'));
    const cells=el('div','fieldRows');
    for(const v of p.residual_grid_px.flat()){
      const cell=el('span','',fmt(v));
      const color=v>=0?'246,164,88':'73,173,250';
      cell.style.backgroundColor='rgba('+color+','+Math.min(.7,.09+Math.abs(v)*.82)+')';
      cell.title='竖直偏移 '+fmt(v,3)+' px';cells.append(cell);
    }
    const values=el('div','fieldValues'),q=p.native;
    values.append(row('原图行差 P95',fmt(p.raw_abs_px[1])+' px'),
      row('校正行差 P95',fmt(p.row_abs_px[1])+' px'),
      row('内角点参考跨度',p.nominal_mm.join(' × ')+' mm'),
      row('双目三角测量',p.measured_mm.map(v=>fmt(v,1)).join(' × ')+' mm'),
      row('左眼姿态估深',fmt(p.mono_z_mm,1)+' mm'),
      row('FPGA 有效点',q.valid+' / '+q.in_range),
      row('Q6 视差误差中位',q.abs_px?fmt(q.abs_px[0],3)+' px':'支持不足'),
      row('Q6 视差误差 P95',q.abs_px?fmt(q.abs_px[1],3)+' px':'支持不足'));
    area.append(h,cells,values,el('p','fieldFine',
      '蓝色向上，橙色向下。横跨 8 格、竖跨 5 格。视差参考由左眼和实量格长确定，仅在角点围成的区域检验。'));
    return area;
  }
  function open(dialog,request,current){
    const panel=el('div','fieldGauge'),sheet=document.getElementById('sheet');
    const layout=el('div','fieldLayout'),camera=el('div','fieldCamera');
    const feed=el('canvas'),cap=el('span','fieldStamp','等待实时画面');
    feed.width=640;feed.height=240;
    camera.append(feed,cap);
    const ctx=feed.getContext('2d',{alpha:false});
    const image=ctx.createImageData(640,240),pixels=new Uint32Array(image.data.buffer);
    const sides=el('div','fieldStatus');
    layout.append(camera,sides);
    const controls=el('div','fieldOptions'),pitch=el('select');
    pitch.setAttribute('aria-label','实量每格边长');
    for(const [name,mm] of [['每格 24 mm · A4','24'],['每格 18 mm · iPad','18']]){
      const o=el('option','',name);o.value=mm;pitch.append(o);
    }
    const actions={};
    const note=el('p','fieldNotice','正在连接当前机位');
    const proof=el('div','fieldEvidence'),summary=el('div','fieldFit');
    controls.append(pitch);
    for(const [name,txt] of [['probe','只核验'],['add','记录姿态'],['fit','求解候选'],['validate','新姿态复核'],['reset','清空本组']]){
      const b=el('button',name==='add'||name==='validate'?'go':'',txt);
      actions[name]=b;b.dataset.grid=name;b.disabled=true;
      b.onclick=()=>{
        if(name==='reset'&&b.textContent==='清空本组'){
          b.textContent='再点一次清空';
          setTimeout(()=>{b.textContent='清空本组'},3500);return;
        }
        b.textContent=txt;
        run(name);
      };
      controls.append(b);
    }
    const guide=el('p','fieldGuide','用 10 × 7 格棋盘，长边横放，量准每格长度。让白边完整入镜，保持静止。');
    panel.append(layout,guide,controls,note,summary,proof,el('p','fieldFine',
      '本机仅临时保留角点与数值。20 分钟无新增或关闭服务后清除。候选不写入 FPGA，不改变当前测量。'));
    let alive=true,ready=false,working=false,info=null;
    function paint(){
      const currentPacket=current();
      if(!currentPacket?.raw){
        ctx.fillStyle='#08111a';ctx.fillRect(0,0,640,240);
        cap.textContent='等待完整实时帧';return;
      }
      for(let y=0;y<240;y++)for(let slot=0;slot<2;slot++){
        let addr=7*(2*y*640)+slot+2,k=y*640+320*slot;
        for(let x=0;x<320;x++,addr+=14){
          const b=currentPacket.raw[addr];
          pixels[k++]=0xff000000|b*0x10101;
        }
      }
      ctx.putImageData(image,0,0);
      ctx.strokeStyle='#72f2d6bb';ctx.lineWidth=1;
      ctx.beginPath();
      for(const x of [120,200,320,440,520]){ctx.moveTo(x,0);ctx.lineTo(x,240)}
      for(const y of [90,150]){ctx.moveTo(0,y);ctx.lineTo(640,y)}
      ctx.stroke();
      cap.textContent='左校正 / 右校正     实时 #'+currentPacket.m.frame.id;
    }
    function sync(){
      const fit=info?.candidate,active=info?.coverage.count>0;
      pitch.disabled=working||active;
      if(active)pitch.value=String(info.pitch);
      for(const [name,b] of Object.entries(actions))b.disabled=working||(!ready&&name!=='reset');
      actions.add.hidden=!!fit;actions.fit.hidden=!!fit;actions.validate.hidden=!fit;
      actions.fit.disabled=working||!info?.coverage.sufficient;
      actions.reset.disabled=working||!active;
      if(!info)return;
      const a=info.coverage,grid=el('div','fieldMap');
      for(const count of a.cells)grid.append(el('b',count?'used':'',count||'·'));
      sides.replaceChildren(el('b','','姿态覆盖    '+a.count+' / '+info.minimum+' 组起'),
          grid,el('span','',a.zones+' 个区域  ·  最大夹角 '+fmt(a.turn_deg,0)+'°'));
      if(fit){
        summary.replaceChildren(row('候选重投影 RMS',fmt(fit.rms_px,3)+' px'),
            row('候选基线',fmt(fit.baseline_mm,3)+' mm'),
            row('左右焦距 fx',fit.fx.map(v=>fmt(v,1)).join(' / ')+' px'),
            row('独立新姿态',info.tests+' 组'));
        const diff=info.comparison;
        if(diff){
          const pair=(a,b,unit)=>fmt(a,3)+' → '+fmt(b,3)+' '+unit;
          summary.append(row('行差 P95 中位',pair(diff.installed_row_p95_px,diff.row_p95_px,'px')),
            row('跨度最大误差中位',pair(diff.installed_span_max_pct,diff.span_max_pct,'%')));
        }
        guide.textContent=diff?'复核组中位数按「当前板上 → 候选」排列。前者含板上重采样，后者按原图角点计算。候选仍未应用。':
          '候选已锁定。移动棋盘到新位置再复核。当前板上校正仍使用原标定。';
      }else{
        summary.replaceChildren();
        const missing=[[0,1,2],[6,7,8],[0,3,6],[2,5,8]].map((z,i)=>
          z.some(j=>a.cells[j])?'':['上方','下方','左侧','右侧'][i]).filter(Boolean);
        if(a.sufficient)guide.textContent='已达到基本覆盖要求。可继续补充空白区域，或求解候选。';
        else if(active)guide.textContent='棋盘中心还需覆盖 '+(missing.join('、')||'更多不同位置')+'。至少 4 个区域、姿态相差 20°，换角度时保持纸面平整。';
        else guide.textContent='用 10 × 7 格棋盘，长边横放，量准每格长度。让白边完整入镜，保持静止。';
      }
    }
    async function run(op){
      if(!alive||working)return;
      working=true;sync();
      if(op!=='read')proof.replaceChildren();
      note.textContent=op==='fit'?'正在联合求解两只镜头…':'正在读取机位…';
      note.classList.remove('warn');
      const path='/target/'+op+(['probe','add','validate'].includes(op)?'/'+pitch.value:'');
      try{
        const response=await request(path,{method:'POST'},45000);
        if(!alive)return;
        const r=response?.m;
        if(r?.phase!=='ready')throw Error(reason[r?.reason]||'未通过检查，请核对画面和棋盘。');
        info=r;ready=true;
        note.textContent={read:'可先只核验一组。记录不同姿态后可在线求解双目标定。',
          probe:'单组核验完成，未加入拟合。',add:'已加入本组。移动棋盘，保持静止后再记录。',
          fit:'候选已计算，请换一个新角度复核。',reset:'已清空本次标定。',validate:'新姿态复核完成，未参与拟合。'}[op];
        if(r.observation)proof.replaceChildren(results(r));
        if(r.test)proof.prepend(row('候选行差 P95 · 同焦距换算',fmt(r.test.row_p95_px,3)+' px'),
           row('候选最大跨度误差',fmt(r.test.span_max_pct)+' %'));
      }catch(e){
        if(!alive)return;
        note.textContent=e.message;note.classList.add('warn');
        if(op==='read'||e.message===reason.grid_expired){
          ready=false;
          setTimeout(()=>{if(alive&&!ready&&!working)run('read')},2000);
        }
      }finally{working=false;if(alive)sync()}
    }
    dialog('在线标定与深度核验',[panel]);
    paint();const timer=setInterval(paint,145);
    function stop(){
      if(sheet.open&&panel.isConnected)return;
      alive=false;clearInterval(timer);ctx.clearRect(0,0,640,240);
      panel.remove();
      sheet.removeEventListener('close',stop);
    }
    sheet.addEventListener('close',stop);
    run('read');
  }
  return Object.freeze({open});
})();
