'use strict';
(() => {
  const $ = id => document.getElementById(id);
  const desk = window.OmniDispatch;
  if (!desk?.preview) {
    $('stageText').textContent='请从完整仓库打开演示，分拣规则未加载';
    for (const b of document.querySelectorAll('button')) b.disabled=true;
    return;
  }
  const cfg=desk.defaults();
  const samples=[
    ['小件',[260,120,180]],['中件',[360,260,220]],['大件',[490,285,245]],
    ['临界',[289,180,120]],['超限',[635,260,185]]
  ];
  const dims=['length','width','height'].map($);
  // The rule engine validates the upper endpoint too. Reject, never clamp.
  const maxSide=Math.floor(10000*10/(1+cfg.margin/100))/10;
  for(const el of dims)el.max=String(maxSide);
  const colors={A:'#007963',B:'#255db1',C:'#a45512',R:'#a33946'};
  const dock={A:89,B:228,C:367,R:367};
  const lanes=cfg.bins.map(b=>b.id);
  const counts={A:0,B:0,C:0,R:0};
  const vector=a=>a.map(n=>Number(n.toFixed(2))).join(' × ');
  const mmText=n=>String(Number(n.toFixed(2)));
  const text=(x,y,t,sz=16,fill='#243e51',weight=600,anchor='start')=>
    `<text x="${x}" y="${y}" text-anchor="${anchor}" font-size="${sz}" font-weight="${weight}" fill="${fill}">${t}</text>`;
  const rect=(x,y,w,h,c,r=0,extra='')=>
    `<rect x="${x}" y="${y}" width="${w}" height="${h}" rx="${r}" fill="${c}" ${extra}/>`;
  const chevrons=(x,y,c)=>[0,15,30].map(k=>
    `<path d="M${x+k} ${y-10}l10 10-10 10" stroke="${c}" stroke-width="5" stroke-linecap="round" stroke-linejoin="round" fill="none"/>`).join('');
  const belt=(x,y,w)=>rect(x,y-34,w,82,'#9eacb6',9)+rect(x,y-41,w,81,'#44596a',9)+
    rect(x+6,y-34,w-12,68,'url(#steel)',5)+[y-39,y+35].map(z=>rect(x+5,z,w-10,4,'#8498a7',1)).join('');
  // Original schematic. Boxes and conveyors have no link to a device.
  function plant(){
    $('plant').innerHTML=
      rect(310,28,181,399,'#cfdae1',18)+rect(323,37,155,381,'#dde6eb',12)+
      [331,459].map(x=>rect(x,51,11,354,'#8398a7',5)+rect(x+2,55,4,346,'#f4f7fa',2)).join('')+
      [89,228,367].map(y=>rect(315,y-3,171,6,'#adbec9',3)).join('')+
      text(30,54,'输入尺寸   /   mm',17,'#435c6d')+
      text(30,87,'双目测量工位',23)+text(30,115,'离线使用示例或手填三边',16,'#556d7e',450)+
      belt(-12,228,319)+chevrons(47,228,'#516e7d')+
      rect(218,166,24,124,'#374d5e',5)+rect(223,170,14,117,'#c0cfd8',3)+
      rect(225,191,10,74,'#2bc3a0',3)+[178,278].map(y=>rect(227,y-3,6,6,'#405866',3)).join('')+
      text(230,151,'读数',15,'#397369',650,'middle')+
      `<g id="track-R" class="track">`+rect(27,319,263,101,'#fff4f4',13,'stroke="#bf6772" stroke-dasharray="7 5" stroke-width="2"')+
      rect(27,344,6,50,colors.R,3)+text(47,360,'人工复核',20,colors.R)+
      text(47,390,'临界 / 超限',15,colors.R,500)+'</g>'+
      cfg.bins.map(({id,inner})=>{
        const y=dock[id],c=colors[id];
        return `<g id="track-${id}" class="track">`+belt(498,y,199)+
          rect(500,y+36,193,6,c,3)+chevrons(528,y,c)+
          rect(710,y-51,162,104,'#fff',12,`stroke="${c}" stroke-width="2"`)+
          rect(723,y-37,48,45,c,8)+text(747,y-5,id,29,'#fff',700,'middle')+
          text(782,y-8,['小件道','中件道','大件道'][lanes.indexOf(id)],19,c)+
          text(791,y+34,inner.join(' × '),16,'#183449',600,'middle')+'</g>';
      }).join('');
    $('lift').innerHTML=rect(302,-58,196,120,'#617785',12)+rect(302,-57,196,114,'#243e50',12)+
      rect(310,-51,180,102,'#e3eaed',9)+rect(322,-43,156,86,'url(#steel)',5)+
      [315,475].map(x=>rect(x,-43,10,86,'url(#stripe)',3)).join('');
    $('printpage').innerHTML=[...cfg.bins,{id:'R'}].map(({id,inner})=>
      `<article style="--sign:${colors[id]}"><b>${id}</b><span>${inner?inner.join(' × ')+' mm':'人工复核区'}</span><small>${inner?'演示通道内尺寸  /  长 × 宽 × 高':'临界先复量  /  超限单独放置'}</small></article>`).join('');
  }
  function box(side){
    const [a,b,c]=side,s=Math.min(93/a,56/c,89/b);
    const w=Math.max(34,a*s),h=Math.max(23,c*s),dx=Math.max(14,b*s*.49),dy=dx*.65;
    const strip=Math.max(7,w*.17),left=(w-strip)*.5;
    $('parcel').innerHTML=`<g transform="translate(${-(w+dx)*.5},${(-h+dy)*.5})" filter="url(#shade)">
      <path d="M0 0L${dx} ${-dy}h${w}l${-dx} ${dy}Z" fill="#f4cf98" stroke="#a4733e"/>
      <path d="M${w} 0l${dx} ${-dy}v${h}l${-dx} ${dy}Z" fill="#a8672d" stroke="#875022"/>
      ${rect(0,0,w,h,'url(#flap)',0,'stroke="#995f2c"')}
      <path d="M${left} 0l${dx} ${-dy}h${strip}l${-dx} ${dy}Z" fill="#c99459"/>
      ${rect(left,0,strip,h*.34,'#b17a3e')}
      ${rect(5,h*.36,w*.36,h*.49,'#fff9e9',1)}
      ${rect(7,h*.45,w*.36-4,h*.26,'url(#barcode)')}
      </g>`;
  }
  function place(x,y,lift){
    $('lift').setAttribute('transform','translate(0 '+lift+')');
    $('parcel').setAttribute('transform','translate('+x+' '+y+')');
  }
  let active=null,token=0,raf=0,wait=0,running=false;
  const reduced=matchMedia('(prefers-reduced-motion: reduce)');
  function tally(){
    const count=Object.values(counts).reduce((x,y)=>x+y,0);
    $('counts').innerHTML=[['已试分',count],...Object.entries(counts)].map(([k,n])=>
      `<div class="stat"><span>${colors[k]?'<i style="--dot:'+colors[k]+'"></i>':''}${k==='R'?'复核':colors[k]?k+' 道':k}</span><b id="count-${colors[k]?k:'all'}">${n}</b></div>`).join('');
  }
  function line(a,b){
    const item=document.createElement('div'),label=document.createElement('span'),value=document.createElement('strong');
    label.textContent=a;value.textContent=b;item.append(label,value);$('detail').append(item);
  }
  const route=k=>lanes.includes(k)?k:'R';
  const gate=p=>p.oversize?'超限':p.best?.id?p.best.id+' 道':'无法装入';
  function indicate(id){
    for(const key of Object.keys(counts))$('track-'+key).classList.toggle('active',id===key);
    document.documentElement.style.setProperty('--route',colors[id]||'#586e82');
  }
  function update(){
    const values=dims.map(f=>f.valueAsNumber);
    active=null;indicate(null);place(145,228,228);
    $('detail').replaceChildren();$('stageText').textContent='等待试分';
    $('flip').setAttribute('aria-pressed',String(!cfg.upright));
    $('upright').setAttribute('aria-pressed',String(cfg.upright));
    [...$('presets').children].forEach((b,i)=>b.setAttribute('aria-pressed',String(values.every((v,k)=>v===samples[i][1][k]))));
    if(!values.every(n=>Number.isFinite(n)&&n>=1&&n<=maxSide)||dims.some(f=>!f.validity.valid)){
      $('parcel').replaceChildren();$('volume').textContent='';$('lane').textContent='等待尺寸';
      $('reason').textContent='三条边均须为 1 至 '+maxSide+' mm，可填一位小数。含浮动后不得超过 10,000 mm。';
      $('run').disabled=true;return;
    }
    const result=desk.preview(values,cfg),id=route(result.kind);
    active={values,result,id};box(values);indicate(id);
    $('lane').textContent=desk.labels[result.kind];
    $('volume').textContent=result.nom.volumeL.toFixed(3)+' L';
    if(id==='R'){
      const review=result.kind==='review';
      $('reason').textContent=review?'尺寸浮动会改变分道结果。先复量，暂不送入通道。':
        result.kind==='oversize'?'包裹超过演示外形上限，请转人工处理。':'当前摆放方式无法满足三个通道的净空，请转人工处理。';
      line('下界 / 上界',gate(result.lo)+' / '+gate(result.hi));
      if(review)line('上界含预留',vector(result.high.map(q=>q+2*result.cc))+' mm');
      else line('外形上限',vector(result.limits)+' mm');
    }else{
      const best=result.hi.best,order=best.oriented.map(n=>n/(1+result.margin/100));
      const face=['底长 L','底宽 W','原高 H'][result.vertical];
      $('reason').textContent=(result.vertical===2?'保持原高竖直':('将'+face+' 竖起'))+'，按下列方向放入。计入尺寸浮动和两侧预留后仍能通过。';
      line('摆放后三边',vector(order)+' mm');
      line('含浮动和预留',vector(best.oriented.map(v=>v+2*result.cc))+' mm');
      line('最窄方向剩余',mmText(Math.min(...best.slack))+' mm');
    }
    $('run').disabled=running;
  }
  function setSample(i){
    dims.forEach((f,k)=>f.value=String(samples[i][1][k]));
    update();
  }
  function lock(busy){
    running=busy;
    $('queue').textContent=busy?'停止演示':'▶  连播 5 件';
    for (const el of [...dims,...$('presets').children,$('upright'),$('flip')])el.disabled=busy;
    $('run').disabled=busy||!active;
  }
  function cancel(){
    token++;cancelAnimationFrame(raf);clearTimeout(wait);
    lock(false);update();
  }
  function play(sequence){
    if(running){cancel();return}
    if(!sequence&&!active)return;
    const t=++token;
    lock(true);
    function one(index){
      if(t!==token)return;
      if(sequence)setSample(index);
      const {result:p,id,values}=active,goal=dock[id];
      const label=sequence?(index+1)+' / '+samples.length+'　':'';
      box(values);place(145,228,228);
      const start=performance.now(),total=reduced.matches?350:2200;
      const ease=n=>n<=0?0:n>=1?1:n*n*(3-2*n);
      let turned=false;
      function step(now){
        if(t!==token)return;
        const q=Math.min(1,Math.max(0,(now-start)/total));
        const x=ease(q/.36),y=ease((q-.4)/.26),z=ease((q-.69)/.31);
        if(q>=.39&&!turned){
          if(id!=='R')box(p.hi.best.oriented.map(v=>v/(1+p.margin/100)));
          turned=true;
        }
        const phase=q<.36?'尺寸判定':q<.69?(id==='R'?'暂缓分道':'调整摆放'):(id==='R'?'转至人工复核区':'送往 '+id+' 道');
        if($('stageText').textContent!==label+phase)$('stageText').textContent=label+phase;
        if(!reduced.matches||q===1)place(145+255*x+(id==='R'?-182:235)*z,228+(goal-228)*y,228+(goal-228)*y);
        if(q<1){raf=requestAnimationFrame(step);return}
        counts[id]++;tally();
        $('stageText').textContent=label+(id==='R'?'已停在人工复核区':'已到 '+id+' 道');
        if(sequence&&index<samples.length-1)wait=setTimeout(()=>one(index+1),reduced.matches?1050:750);
        else lock(false);
      }
      raf=requestAnimationFrame(step);
    }
    one(0);
  }
  plant();tally();
  samples.forEach(([name],i)=>{
    const button=document.createElement('button');
    button.textContent=name;
    button.onclick=()=>setSample(i);
    $('presets').append(button);
  });
  dims.forEach(el=>el.addEventListener('input',update));
  $('flip').onclick=()=>{cfg.upright=false;update()};
  $('upright').onclick=()=>{cfg.upright=true;update()};
  $('queue').onclick=()=>play(true);
  $('run').onclick=()=>play(false);
  $('reset').onclick=()=>{
    cancel();
    for (const id in counts)counts[id]=0;
    tally();cfg.upright=false;setSample(0);
  };
  $('print').onclick=()=>{if(running)cancel();window.print()};
  document.addEventListener('visibilitychange',()=>{if(document.hidden&&running)cancel()});
  setSample(0);
})();
