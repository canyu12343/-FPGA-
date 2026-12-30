'use strict';
// Render only on demand. No per-frame timers, requests or canvas copies.
window.OmniDispatchPanel=(()=>{
  const desk=window.OmniDispatch;
  const ledger=desk.ledger(),handoff=ledger.station();
  let config=desk.defaults();
  function el(tag,cls='',txt=''){
    const x=document.createElement(tag);
    x.className=cls;x.textContent=txt;
    return x;
  }
  const fmt=(val,n=2)=>val.toFixed(n);
  const dims=(v,n=1)=>v.map(k=>fmt(k,n)).join(' × ');
  const sum=(a,key)=>a.reduce((n,r)=>n+r[key],0);
  // Development replay can demonstrate the current sorting settings only.
  // Its one model supplies no evidence of a turn or a physical receipt.
  function replay(root,item){
    const model=item?.source==='replay'?item:null;
    const step=(name,value,cls='')=>{
      const cell=el('li',cls);
      cell.append(el('span','',name),el('b','',value));return cell;
    };
    const lane=model?desk.labels[desk.plan(model,config).kind]:'不分道';
    root.replaceChildren(
      step('① 自动建模',model?'V19 · 开发回放':'V19 · 拒测'),
      step('② 转面需实板','本组未采集','pd-skip'),
      step('③ 三边 · mm',model?dims(model.dims):'无有效三边'),
      step('④ 通道预览',lane,'pd-preview'));
    root.hidden=false;
  }
  function button(t,fn,cls=''){
    const x=el('button',cls,t);
    x.type='button';x.addEventListener('click',fn);return x;
  }
  function download(revision=false){
    if(!ledger.list().length||revision&&!ledger.list().some(r=>r.revision))return;
    const a=el('a'), blob=new Blob([revision?ledger.revisions():ledger.csv()],{type:'text/csv;charset=utf-8'});
    a.href=URL.createObjectURL(blob);
    a.download=(revision?'PG200-recheck-':'PG200-receiving-')+new Date().toISOString().replace(/[^\d]/g,'').slice(0,14)+'.csv';
    a.click();setTimeout(()=>URL.revokeObjectURL(a.href),3000);
  }
  function metric(title,value,sub){
    const x=el('div','pd-metric');
    x.append(el('span','',title),el('strong','',value),el('small','',sub));
    return x;
  }
  // Compare the largest allowed observation to the chosen gate in the
  // one orientation that has to work for all observations in this set.
  function fitView(p){
    const view=el('div','pd-fit');
    if(p.kind==='review'){
      const name=v=>desk.labels[v.oversize?'oversize':v.best?.id||'unfit'];
      view.append(el('span','','按下界判断为 '+name(p.lo)+'，按上界判断为 '+name(p.hi)+'。'));
    }else if(p.kind.length===1){
      const b=p.hi.best;
      view.append(el('div','pd-key','上界尺寸 / 通道内径 · mm　浅色含两侧预留'));
      const least=Math.min(...b.slack);
      b.oriented.forEach((size,i)=>{
        const row=el('div','pd-axis'+(b.slack[i]===least?' pd-tight':''));
        const bar=el('span','pd-track'),padded=el('i'),extent=el('i');
        padded.style.width=Math.min(100,(size+2*p.cc)*100/b.inner[i])+'%';
        extent.style.width=Math.min(100,size*100/b.inner[i])+'%';
        bar.setAttribute('aria-hidden','true');bar.append(padded,extent);
        row.append(el('span','',['长向','宽向','高度'][i]),bar,
          el('span','',fmt(size,1)+' / '+fmt(b.inner[i],1)),
          el('b','','余 '+fmt(b.slack[i],1)));
        view.append(row);
      });
    }
    return view;
  }
  function setting(title,nums,min,max,place){
    const field=el('div','pd-setting'),name=el('span','',title);
    field.append(name);
    const inputs=nums.map((v,i)=>{
      const x=el('input');
      x.type='number';x.step='.1';x.required=true;x.min=min;x.max=max;x.value=v;
      x.setAttribute('aria-label',title+(nums.length===3?' '+place[i]:''));
      field.append(x);return x;
    });
    return {field,set:(a,locked=false)=>inputs.forEach((x,i)=>{x.value=a[i];x.disabled=locked}),
      read:()=>inputs.map(x=>{if(!x.validity.valid)throw Error('输入超出范围');return x.valueAsNumber})};
  }
  function panel(item,hint='',authorize=()=>false,waiting=()=>false,onSaved=()=>{}){
    const root=el('section','parcelDesk');
    const head=el('div','pd-bind');
    head.append(el('b','',item?.label||'没有可用三边'),
      el('span','',item?dims(item.dims)+' mm':'尚未分拣'));
    const metrics=el('div','pd-tiles'), note=el('div','pd-note'), lanes=el('div','pd-lanes');
    const editor=el('details','pd-editor'),fields=el('div','pd-fields');
    const orientation=el('label','pd-upright'), upright=el('input');
    upright.type='checkbox';upright.checked=config.upright;
    orientation.append(upright,el('span','','保持直立，只能水平转向'));
    const list=el('div','pd-list'),message=el('span','pd-receipt');
    message.setAttribute('role','status');
    const actions=el('div','pd-actions'), save=button('确认本件并登记',()=>{
      try{
        if(ledger.check(item)||!authorize()){
          root.recheck();return;
        }
        const next=read();
        if(desk.plan(item,next).kind!==root.dataset.route){refresh();return}
        const rec=ledger.add(item,next);
        onSaved(rec);
        config=next;refresh();
        table();
      }catch(e){message.textContent='未登记，请检查条件和观测来源。'}
    },'go'), exportBtn=button('导出 CSV',()=>download()),
      auditBtn=button('导出复测对照',()=>download(true));
    actions.append(save,message,exportBtn,auditBtn);
    const div=setting('除数 cm³/kg',[config.divisor],100,100000),
      pad=setting('每侧余隙 mm',[config.clearance],0,100),
      margin=setting('边长浮动 %',[config.margin],0,25),
      axes=['第一边','第二边','第三边'],
      limit=setting('三边上限 mm',config.limits,.1,10000,axes),
      gates=config.bins.map(b=>setting(b.id+' 道内径 mm',b.inner,.1,10000,axes));
    function read(){
      return {divisor:div.read()[0],clearance:pad.read()[0],margin:margin.read()[0],upright:upright.checked,
        limits:limit.read(),bins:gates.map((g,i)=>({id:'ABC'[i],inner:g.read()}))};
    }
    const basics=el('div','pd-basic');
    basics.append(div.field,pad.field,margin.field);
    function populate(c,locked){
      div.set([c.divisor],locked);pad.set([c.clearance],locked);margin.set([c.margin],locked);
      upright.checked=c.upright;upright.disabled=locked;limit.set(c.limits,locked);
      gates.forEach((g,i)=>g.set(c.bins[i].inner,locked));reset.disabled=locked;
    }
    const reset=button('恢复示例条件',()=>{
      if(!ledger.overlaps(item))populate(desk.defaults(),false);
      refresh();
    });
    fields.append(basics,limit.field,...gates.map(g=>g.field));
    const caption=el('summary','','分拣条件 · 本页生效');
    editor.append(caption,fields,
      el('p','','通道按长、宽、高填。三边上限按从大到小核对，通道两侧各留余隙。浮动是分拣试算条件，不能代替精度验证。'),reset);
    upright.addEventListener('change',refresh);
    fields.addEventListener('input',refresh);
    const fit=el('div','pd-diagram');
    const link=el('section','pd-link');
    root.append(head,metrics,link,lanes,orientation,fit,note,editor,actions,list,
      el('div','pd-small','仅作分拣建议。体积重按外尺寸换算，未接电子秤，不计费。登记仅保留在本页内存，刷新前请导出。'));
    root.canReview=()=>item?.source==='pair'&&!ledger.check(item,true)&&authorize();
    // Pass only the names of the sides. The solver cannot see gate sizes,
    // suggested ranges or earlier estimates.
    root.reviewFocus=()=>root.canReview()?desk.focus(item,read())?.names||'':'';
    root.recheck=()=>{
      if(!item||ledger.check(item,true)||root.dataset.valid!=='yes')return;
      const current=authorize();
      save.disabled=!current||!!handoff.waiting();
      if(root.reviewButton)root.reviewButton.disabled=!current;
      if(handoff.waiting())message.textContent=ledger.check(item);
      else if(!save.disabled)message.textContent=item.source==='series'?
        '保持最后一停的箱位，确认仍是同一件后登记。':
        root.reviewButton&&root.dataset.route==='review'?
        '临界件建议先选下方「同一箱，转面复核」。需转人工时再登记。':'每件实物只确认一次';
      else if(item.source!=='series')message.textContent=waiting()?
        '保持原箱不动，等待新的双目画面核对后可登记。':'原箱或取景无法核对，请重新测量。';
      else message.textContent=waiting()?'等待第 3 停的实时画面，请保持原箱不动。':
        '未能核对当前箱体，已撤销登记资格。报告保留，请结束本组后重新测量。';
    };
    function refresh(){
      link.replaceChildren();
      metrics.replaceChildren();lanes.replaceChildren();fit.replaceChildren();save.disabled=true;
      if(root.reviewButton)root.reviewButton.disabled=true;
      message.textContent='';root.dataset.route='hold';root.dataset.valid='no';
      const ticket=ledger.receipt(item);
      if(!ticket&&ledger.overlaps(item)){
        populate(config,true);caption.textContent='条件已锁定';
        note.textContent='部分曝光与已登记记录重合，不能再分道。请核对原收据或换件重新测量。';
        message.textContent=ledger.check(item);return;
      }
      let p,active,focus;
      try{
        active=ticket?.settings||read();p=item?desk.plan(item,active):null;
        if(p?.kind==='review')focus=desk.focus(item,active);
        if(ticket){
          populate(active,true);caption.textContent='登记时条件 · 只读';
        }else config=active;
        root.dataset.valid='yes';
      }catch(e){note.textContent='请检查分拣条件。内径和除数须为正数，边长浮动限 0～25%，每侧余隙限 0～100 mm。';return}
      if(!item){
        note.textContent=hint||'需要完整箱体和当前测量凭据。请先让两眼看清相邻的两个面，再做一次静置测量。';
        if(!hint&&handoff.waiting())message.textContent='已登记第 '+handoff.waiting().id+' 件。上一件移开后可确认换件。';
        return;
      }
      root.dataset.route=p.kind;
      save.textContent=p.kind.length===1?'确认本件并登记':'确认本件，计入人工复核队列';
      const match=ticket?ticket.rec.revision:desk.revision(item,active);
      if(match){
        const direction=match.delta.map((v,i)=>'长宽高'[i]+' '+(v>=.05?'+':'')+fmt(Math.abs(v)<.05?0:v,1)).join('　');
        const status=match.decided?'复量后可分道':p.kind==='review'?'仍需复量':'同条件核对';
        link.append(el('b','',status+'　'+desk.labels[match.prior]+' → '+desk.labels[p.kind]),
          el('span','',direction+' mm'),
          el('small','','按同一条件复算。三停中位数与第二次找箱的差值，40 帧只登记一件。'));
      }
      if(p.kind==='review'||p.kind.length===1)fit.append(fitView(p));
      const ok=p.kind.length===1,eligible=ledger.check(item,true);
      let sub=p.kind==='review'?'上下界建议不同':ok?'外尺寸可通过':'暂不分道';
      metrics.append(metric(ticket?'已登记通道':eligible&&['replay','preview','target'].includes(item.source)?'预览建议':'分拣建议',desk.labels[p.kind],sub),
        metric('外接体积',fmt(p.nom.volumeL,3)+' L',item.spans.length>1?'含 '+item.spans.length+' 组边长复核':'单次尺寸换算'),
        metric('体积重',fmt(p.nom.volumeKg,3)+' kg','除数 '+p.divisor+' cm³/kg'));
      for(const b of active.bins){
        const inside=t=>t.choices.some(v=>v.id===b.id);
        const row=el('div',ok&&p.kind===b.id?'pd-pass':'');
        const marker=inside(p.hi)?'余隙足够':inside(p.lo)?'临界':'不适配';
        row.append(el('b','',b.id),el('span','',dims(b.inner,1)),el('small','',marker));
        lanes.append(row);
      }
      const kg=fmt(p.lo.volumeKg,3)+'～'+fmt(p.hi.volumeKg,3)+' kg';
      const pose=p.vertical===2?'保持箱底朝下':p.vertical===0?'将箱底长边竖起':'将箱底短边竖起';
      const detail=ok?pose+'。计入浮动后，最紧一轴仍余 '+fmt(Math.min(...p.hi.best.slack),1)+' mm。':
        focus?'下界为'+focus.lower+'，上界为'+focus.upper+'。优先复量'+focus.names+'。'+
          (focus.tenths?'按当前读数试算，这些边各收窄至 ±'+fmt(focus.tenths/10,1)+' mm 内即可消除分歧。':
          '按当前读数试算，±0.1 mm 仍有分歧，请人工核对。')+' 实际分道仍需重新测量。':
        p.kind==='oversize'?'外形超过三边上限，请转人工。':'三条通道均缺少余隙，请转人工。';
      note.textContent=detail+' 边长按 ±'+p.margin+'% 复核，体积重范围 '+kg+'。';
      if(ticket)message.textContent='已登记第 '+ticket.rec.id+' 件 · '+desk.labels[ticket.rec.kind]+
        (ticket.rec.kind.length===1?'':' · 已计入人工复核队列')+' · 条件已锁定';
      else if(eligible)message.textContent=item.source==='preview'&&handoff.waiting()?
        '已登记第 '+handoff.waiting().id+' 件。移走上一件后先确认换件，再测下一件。':eligible;
      else root.recheck();
    }
    function table(){
      list.replaceChildren();
      const rows=ledger.list();
      exportBtn.disabled=!rows.length;
      const followed=rows.filter(r=>r.revision);
      auditBtn.hidden=!followed.length;
      auditBtn.disabled=!followed.length;
      if(!rows.length)return;
      const warnings=rows.filter(r=>r.kind.length!==1).length;
      list.append(el('b','','本页 '+rows.length+' 件 · '+fmt(sum(rows,'litres'))+' L · 需复核 '+warnings+' 件'));
      if(followed.length)list.append(el('small','','其中找箱后转面 '+followed.length+' 件，临界转可分道 '+
        followed.filter(r=>r.revision.decided).length+' 件。用序号关联复测对照与登记 CSV。'));
      for(const r of rows.slice(-4).reverse()){
        const v=el('div');
        v.append(el('span','','#'+r.id+'  '+r.label),el('span','',fmt(r.kg,3)+' kg'),el('b','',desk.labels[r.kind]));
        list.append(v);
      }
      if(rows.length>4)list.append(el('small','','仅列最近 4 件，CSV 包含全部登记和对应分拣条件。'));
    }
    root.confirmSettings=()=>{
      refresh();
      if(root.dataset.valid!=='yes')editor.open=true;
      return root.dataset.valid==='yes';
    };
    refresh();table();return root;
  }
  return Object.freeze({panel,replay,handoff});
})();
