'use strict';
// Offline, forward-only application of a measured cuboid. All bin rules stay here.
// No image, ground truth, product catalogue or prior decision enters a fit.
window.PackBench=(()=>{
  const axes=[[0,1,2],[1,0,2],[0,2,1],[2,0,1],[1,2,0],[2,1,0]];
  const valid=v=>Array.isArray(v)&&v.length===3&&v.every(k=>Number.isFinite(k)&&k>0&&k<=50000);
  const vol=a=>a[0]*a[1]*a[2]/1e6;
  const f=n=>n.toFixed(1),fmt=a=>a.map(f).join(' × ');
  const defaults=()=>({bins:[[300,200,150],[400,300,250],[500,400,400]],pad:5,reserve:5,upright:true});
  let settings=defaults();
  function read(m,box,plane){
    if(!m)return null;
    let source='';
    if(m.origin==='development'&&m.sample?.ref&&!m.live){
      source='开发实拍 · '+m.sample.ref;
    }else if(m.origin==='hardware'&&m.live&&Number.isInteger(m.frame?.id)&&Number.isInteger(m.frame?.crc)){
      if(box&&(m.solid?.state!=='live'||box!==m.solid.box||!box.fresh||
              m.solid.frame!==m.frame.id||m.solid.crc!==m.frame.crc))return null;
      source='真板 · #'+m.frame.id;
    }else if(m.origin==='inspection'&&!m.live&&Number.isInteger(m.frame?.id)){
      if(box&&(!['solid','two_poses'].includes(m.outcome)||box!==m.box))return null;
      source=(m.outcome==='two_poses'?'两次转面 · 末帧 #':'静置 · 末帧 #')+m.frame.id;
    }else return null;
    if(!box){
      const face=m.face?.observed_median_mm||plane?.observed;
      return {source,face:Array.isArray(face)&&face.length===2&&face.every(n=>Number.isFinite(n)&&n>0)?[...face]:null};
    }
    if(!valid(box.dims)||!Number.isFinite(box.volume_cm3)||!(box.volume_cm3>0)||
       Math.abs(vol(box.dims)-box.volume_cm3/1000)>1e-5*Math.max(1e-5,vol(box.dims)))return null;
    return Object.freeze({source,dims:Object.freeze([...box.dims])});
  }
  function trial(dims,policy){
    if(!valid(dims)||!policy||typeof policy.upright!=='boolean'||!Array.isArray(policy.bins)||
       policy.bins.length!==3||!policy.bins.every(valid)||
       !(Number.isFinite(policy.pad)&&policy.pad>=0&&policy.pad<=100&&
         Number.isFinite(policy.reserve)&&policy.reserve>=0&&policy.reserve<=50))throw new Error('规格超出范围');
    const order=axes.slice(0,policy.upright?2:6);
    const guarded=dims.map(n=>n*(1+policy.reserve/100)+2*policy.pad);
    const nominal=dims.map(n=>n+2*policy.pad);
    const release=delta=>delta.every(n=>n>=-1e-8);
    const rows=policy.bins.map((bin,index)=>{
      const choices=order.map(map=>{
        const clear=map.map((k,i)=>bin[i]-guarded[k]);
        const now=map.map((k,i)=>bin[i]-nominal[k]);
        const status=release(clear)?2:release(now)?1:0;
        return {map,clear,now,status,room:Math.min(...clear),volume:vol(bin),index,bin};
      });
      choices.sort((a,b)=>b.status-a.status||b.room-a.room);
      return choices[0];
    });
    const eligible=rows.filter(a=>a.status===2).sort((a,b)=>a.volume-b.volume||b.room-a.room||a.index-b.index);
    const winner=eligible[0]||null;
    return {rows,winner,volume:vol(dims),guarded,nominal,
      occupancy:winner?100*vol(dims)/winner.volume:null};
  }
  function el(tag,cls='',text=''){
    const x=document.createElement(tag);x.className=cls;x.textContent=text;return x;
  }
  const button=(label,action)=>{
    const btn=el('button','',label);btn.type='button';btn.addEventListener('click',action);return btn;
  };
  function number(label,value,min,max){
    const x=el('input');x.type='number';x.min=min;x.max=max;x.step='0.1';x.value=value;
    x.setAttribute('aria-label',label);return x;
  }
  function figure(row,body,guard){
    const svg=(k,props)=>{
      const e=document.createElementNS('http://www.w3.org/2000/svg',k);
      for(const [a,b] of Object.entries(props))e.setAttribute(a,b);
      return e;
    };
    const root=svg('svg',{viewBox:'0 0 340 218',role:'img','aria-label':'透明箱规、虚线预留范围与实体估计的等比例视图'});
    const bp=[row.bin,row.map.map(i=>body[i]),row.map.map(i=>guard[i])];
    const max=row.bin.map((_,i)=>Math.max(...bp.map(b=>b[i])));
    const scale=Math.min(292/(.866*(max[0]+max[1])),178/(max[2]+.44*(max[0]+max[1])));
    const corners=d=>Array.from({length:8},(_,i)=>{
      const [x,y,z]=d.map((a,j)=>a*((i>>j&1)-.5));
      return [(170+.866*(x-y)*scale).toFixed(2),(109+(.44*(x+y)-z)*scale).toFixed(2)].join(',');
    });
    function draw(d,pal,outline,dash){
      const pts=corners(d);
      const cycles=[[0,1,3,2],[0,1,5,4],[0,2,6,4],[2,3,7,6],[1,3,7,5],[4,5,7,6]];
      for(let i=0;i<6;i++){
        if(pal&&i<3)continue;
        root.append(svg('polygon',{points:cycles[i].map(k=>pts[k]).join(' '),
          fill:pal?pal[i-3]:'none',stroke:outline,'stroke-width':pal?'1.15':'1.25',
          'stroke-linejoin':'round','stroke-dasharray':dash||'none'}));
      }
    }
    draw(bp[0],null,'#405b72');
    draw(bp[1],['#0d746d','#125157','#30baaa'],'#78f4db');
    draw(bp[2],null,row.status===2?'#e1f5ff':'#ffc477','3 4');
    const p=corners(row.bin);
    for(const [a,b] of [[1,3],[3,2],[2,6],[6,4],[4,5],[5,1],[3,7],[5,7],[7,6]]){
      root.append(svg('polyline',{points:p[a]+' '+p[b],fill:'none',stroke:'#78b1ee','stroke-width':'1.2'}));
    }
    return root;
  }
  const letter=i=>'ABC'[i];
  const names=['超出箱规','余量不足','满足预留'];
  function panel(s){
    const root=el('div','packing');
    const label=el('div','packMeta',s?.source||'等待有效测量');
    root.append(label);
    if(!s?.dims){
      const face=s?.face;
      root.dataset.result='withheld';
      root.append(el('h3','',face?'只看到一个面，暂停选箱':'需要完整的长、宽、高'));
      if(face)root.append(el('p','', '可见投影约 '+fmt(face)+' mm，缺少厚度。'));
      root.append(el('p','','请斜放露出相邻面，或在工作站选“分两次测”。有完整三边后再比较箱规。'));
      return root;
    }
    const dims=s.dims;
    label.append(el('strong','',fmt(dims)+' mm'),el('strong','',vol(dims).toFixed(3)+' L'));
    const view=el('div','packView'),cards=el('div','packCards');
    const controls=el('div','packControls');
    const upright=el('input');upright.type='checkbox';
    const pad=number('每面缓冲毫米',settings.pad,0,100);
    const reserve=number('尺寸上浮百分比',settings.reserve,0,50);
    const labelWith=(text,input)=>{
      const b=el('label','',text);b.append(input);return b;
    };
    controls.append(labelWith('每面缓冲 / mm',pad),labelWith('尺寸上浮 / %',reserve),
                    labelWith('保持竖直',upright));
    const edit=el('details','packEdit');
    edit.append(el('summary','','修改三种备选箱内径 · 长 × 宽 × 高 / mm'));
    const stock=settings.bins.map((bin,k)=>{
      const row=el('div','packInputs',letter(k));
      const fields=bin.map((v,i)=>number(letter(k)+' 内'+['长','宽','高'][i],v,1,50000));
      row.append(...fields);edit.append(row);return fields;
    });
    let selection=null;
    function set(policy){
      upright.checked=policy.upright;pad.value=policy.pad;reserve.value=policy.reserve;
      stock.forEach((row,i)=>row.forEach((node,j)=>node.value=policy.bins[i][j]));
      selection=null;refresh();
    }
    controls.append(button('恢复示例',()=>set(defaults())));
    const key=el('p','packNote','按本次估计试装。示例内径可改，每面缓冲加在物体两侧。上浮为自选预留比例，不代表实测误差上限。只考虑单件、直角旋转、长方体内腔。');
    function refresh(){
      view.replaceChildren();cards.replaceChildren();
      const policy={bins:stock.map(row=>row.map(n=>n.valueAsNumber)),
                  pad:pad.valueAsNumber,reserve:reserve.valueAsNumber,upright:upright.checked};
      if([pad,reserve,...stock.flat()].some(n=>n.value===''||!n.validity.valid)){
        root.dataset.result='invalid';
        view.append(el('p','packWarn','请补全有效的正内径，缓冲限 0–100 mm，上浮限 0–50%，保留一位小数。'));
        return;
      }
      const t=trial(dims,policy);settings=policy;
      const best=t.winner;
      const row=t.rows[selection]||best||[...t.rows].sort((a,b)=>b.status-a.status||b.room-a.room)[0];
      root.dataset.result=best?letter(best.index):'none';
      const pic=el('div','packPic');
      pic.append(figure(row,dims,t.guarded),el('span','','蓝线为箱体内壁，虚线为预留范围'));
      const memo=el('div','packMemo');
      memo.append(el('span','packKey',best?'满足预留的最小容积':'选箱暂停'),
        el('strong',best?'':'packWarn',best?'推荐 '+letter(best.index)+' · '+best.volume.toFixed(2)+' L':'请复量或换大箱'),
        el('div','',best?'物品占推荐箱容积 '+t.occupancy.toFixed(1)+'%':'当前三种规格均无足够余量'));
      const fit=el('div','packFit');
      const order=row.map.map(i=>'长宽高'[i]).join(' · ');
      fit.append(el('b','','预览 '+letter(row.index)+'　'+names[row.status]),
        el('div','','箱内长、宽、高分别放物品的 '+order),
        el('div','','扣除预留后各轴总净空 / mm'));
      const gaps=el('div','packGaps');
      for(const n of row.clear){
        const text=Math.abs(n)<.05&&n<-1e-8?'缺 <0.1':f(Math.abs(n)<1e-8?0:n);
        gaps.append(el('span',n<-1e-8?'packWarn':'',text));
      }
      fit.append(gaps);memo.append(fit);view.append(pic,memo);
      for(const r of t.rows){
        const card=button('',()=>{selection=r.index;refresh()});
        card.className='packChoice';card.dataset.slot=letter(r.index);
        card.setAttribute('aria-pressed',String(row.index===r.index));
        card.append(el('b','',letter(r.index)+'　'+r.bin.join(' × ')),
                    el('span',r.status===2?'':'packWarn',names[r.status]+(best===r?' · 推荐':'')));
        cards.append(card);
      }
    }
    root.append(view,cards,controls,edit,key);
    root.addEventListener('input',()=>{selection=null;refresh()});
    set(settings);
    return root;
  }
  return Object.freeze({trial,read,panel});
})();
