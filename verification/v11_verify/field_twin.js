// Local rendering only. One immutable archive, no browser or device I/O.
'use strict';
(()=>{
const $=id=>document.getElementById(id), put=(id,s)=>{$(id).textContent=s};
const {data,heat,candidate,median,p90}=JSON.parse($('datum').textContent);
$('datum').remove();
const W=640,H=480,plot=$('plot'),ctx=plot.getContext('2d',{alpha:false,willReadFrequently:true});
const kind={measured:'尺量组',earlier:'早期实拍',empty:'空地'};
const f=(n,d=1)=>Number(n).toFixed(d), nf=n=>n.toLocaleString('zh-CN'), no=n=>String(n).padStart(2,'0');
const clamp=(v,a,b)=>Math.min(Math.max(v,a),b);
const add=(a,b)=>a.map((x,i)=>x+b[i]),sub=(a,b)=>a.map((x,i)=>x-b[i]),mul=(a,k)=>a.map(x=>x*k);
const dot=(a,b)=>a.reduce((s,v,i)=>s+v*b[i],0),norm=a=>Math.hypot(...a);
const cv=(w,h)=>Object.assign(document.createElement('canvas'),{width:w,height:h});
const label=r=>r.tier?r.tier/1000+' m':'空地';
const faces=[[0,2,6,4],[1,3,7,5],[0,1,3,2],[4,5,7,6],[0,1,5,4],[2,3,7,6]];
const edges=[1,2,4].flatMap(k=>Array.from({length:8},(_,i)=>[i,i^k,k]).filter(([i,j])=>i<j));
const crc=Uint32Array.from({length:256},(_,i)=>{
  let c=i; for(let j=0;j<8;j++)c=c&1?0xedb88320^(c>>>1):c>>>1;return c>>>0
});
async function unpack(record,bytes){
  if(bytes!==record.length)throw Error('length');
  const payload=Uint8Array.from(atob(record.z),x=>x.charCodeAt(0));
  const stream=new Blob([payload]).stream().pipeThrough(new DecompressionStream('deflate'));
  const raw=new Uint8Array(await new Response(stream).arrayBuffer());
  let n=0xffffffff;
  for(let i=0;i<raw.length;i++) n=crc[(n^raw[i])&255]^(n>>>8);
  if(raw.length!==bytes||((~n)>>>0)!==record.crc)throw Error('integrity');
  return raw;
}
const rgb=n=>[n>>16,(n>>8)&255,n&255];
const table=heat.map(rgb);
function tint(level){
  if(!level)return table[0];
  const i=Math.floor(clamp(level,1,30)),r=level-i;
  return table[i].map((v,k)=>Math.round(v+(table[Math.min(30,i+1)][k]-v)*r));
}
const fixed=d=>d<16?1+d:d<48?13+d/4:19+d/8;
function map(q,range){
  if(!q)return table[0];
  const d=q/64;
  return tint(clamp(range?1+29*(d-range[0])/(range[1]-range[0]):fixed(d),1,30));
}
function texture(a,w,h,colors){
  const c=cv(w,h),g=c.getContext('2d'),buf=g.createImageData(w,h);
  for(let i=0;i<a.length;i++){
    const [r,g,b]=colors[a[i]],k=i*4;
    buf.data[k]=r;buf.data[k+1]=g;buf.data[k+2]=b;buf.data[k+3]=255;
  }
  g.putImageData(buf,0,0);return c;
}
const supportColor=[[6,16,26],[81,97,120],[206,145,68],[94,171,255],[71,224,178]];
const supportText=['八帧均未显示','仅早期有点，未达静置要求','末帧有点，未达静置要求','末帧无点，有跨帧支持','末帧有点，有跨帧支持'];
function surfaces(r,q){
  const {fit,cam,check}=r;
  if(!fit)return null;
  const [fx,fy,cx,cy,B,dc]=cam,[p]=fit.corners;
  const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
  const m=[1,2,4].map(k=>sub(fit.corners[k],p));
  const inv=m.map((ax,j)=>{
    const normal=cross(m[(j+1)%3],m[(j+2)%3]);
    return mul(normal,1/dot(normal,ax));
  });
  const origin=inv.map(a=>dot(a,p)),what=new Uint8Array(W*H);
  const expected=new Float64Array(what.length);
  let crc32=0xffffffff;
  const counts=[0,0,0,0,0];
  for(let i=0;i<what.length;i++){
    const rx=(i%W-cx)/fx,ry=((i/W|0)-cy)/fy;
    let near=-Infinity,far=Infinity;
    for(let j=0;j<3;j++){
      const d=inv[j],den=rx*d[0]+ry*d[1]+d[2];
      const a=origin[j]/den,b=(origin[j]+1)/den;
      near=Math.max(near,Math.min(a,b));far=Math.min(far,Math.max(a,b));
    }
    if(near>0&&near<=far){
      expected[i]=fx*B/near+dc;
      const gap=q[i]/64-expected[i];
      what[i]=!q[i]?1:Math.abs(gap)<=.5?2:gap>0?3:4;
    }
    counts[what[i]]++;
    crc32=crc[(crc32^what[i])&255]^(crc32>>>8);
  }
  if(((~crc32)>>>0)!==check.checksum||counts.some((v,k)=>v!==check.count[k]))
    throw Error('inconsistent projected faces');
  const raster=texture(what,W,H,[[6,16,26],[63,80,103],[70,223,179],[255,167,77],[174,138,255]]);
  return {what,expected,raster,counts};
}
function build(r,q,b,status,extra){
  const [fx,fy,cx,cy,B,dc]=r.cam,fit=r.fit;
  const fixedLut=Array.from({length:6144},(_,i)=>map(i,null));
  const frame=texture(q,W,H,fixedLut),panel=texture(b,W/2,H/2,table);
  const radius=fit?norm(fit.dims)/2:1100;
  const center=fit?fit.xyz:[0,0,1170];
  const vertices=[],depth=[],axes=fit?[1,2,4].map(k=>sub(fit.corners[k],fit.corners[0])):null;
  let valid=0,cells=0;
  for(let i=0;i<b.length;i++)if(b[i])cells++;
  for(let i=0;i<q.length;i++)if(q[i]){
    valid++;
    const d=q[i]/64, z=fx*B/(d-dc);
    const x=(i%W-cx)*z/fx-center[0],y=(Math.floor(i/W)-cy)*z/fy-center[1],t=z-center[2];
    // Local axis-aligned margin around the fitted object. This is a viewport
    // selection, not an assignment of all neighbouring points to the object.
    if(fit){
      const margin=Math.max(24,radius*.20);
      if(!axes.every(a=>Math.abs(x*a[0]+y*a[1]+t*a[2])<=(norm(a)*.5+margin)*norm(a)))continue;
    }else if(z<140||z>3950)continue;
    depth.push(d);
    vertices.push([x,y,t,q[i]]);
  }
  if(valid!==r.points||cells!==r.blocks)throw Error('decoded count');
  depth.sort((a,b)=>a-b);
  const stride=Math.max(1,Math.ceil(vertices.length/26000));
  const pts=vertices.filter((_,j)=>j%stride===0);
  const mid=depth[Math.floor(depth.length/2)]||12;
  const interval=Math.max(.5,Math.abs((depth[Math.floor(depth.length*.98)]||24)-mid),
      Math.abs(mid-(depth[Math.floor(depth.length*.02)]||2)));
  const range=[Math.max(0,mid-interval),Math.min(96,mid+interval)];
  const local=texture(q,W,H,Array.from({length:6144},(_,i)=>map(i,range)));
  let good=0;
  for(let j=0;j<status.length;j++){
    const code=status[j];
    if(code>4||Boolean(q[j])!==(code===2||code===4))throw Error('wrong visibility mask');
    good+=Number(code>=3);
  }
  if(good!==r.visibility.whole)throw Error('coverage count');
  const support=texture(status,W,H,supportColor);
  const words=new DataView(extra.buffer);
  const perPixel=new Uint8Array(W*H);
  let used=0,spill=0,accurate=0;
  for(let i=0;i<perPixel.length;i++){
    const x=i%W,y=Math.floor(i/W),idx=(y>>1)*(W/2)+(x>>1);
    const word=words.getUint16(idx*2,true),k=word>>4;
    if(k>120)throw Error('candidate bin');
    if((word>>(2*(y&1)+(x&1)))&1){
      if(!q[i]||!k)throw Error('unmeasured colour');
      perPixel[i]=k;used++;
    }
    if(b[idx]){if(q[i])accurate++;else spill++}
  }
  if(used!==r.candidate.painted||accurate!==r.candidate.kept||spill!==r.candidate.spill)throw Error('coverage mismatch');
  const improved=texture(perPixel,W,H,candidate.map(rgb));
  let above=null,relief=null;
  if(fit){
    above=Q6Heat.relief({fx,fy,cx,cy,baseline_mm:B,d_cx:dc},fit.corners);
    if(!above)throw Error('unusable reference');
    const mm=new Uint16Array(q.length);
    for(let i=0;i<q.length;i++)if(q[i]){
      const value=above(i%W,Math.floor(i/W),q[i]);
      if(!Number.isFinite(value))throw Error('invalid point');
      mm[i]=1+Math.round(clamp(value,0,400)*1023/400);
    }
    relief=texture(mm,W,H,[table[0],...Array.from({length:1024},(_,i)=>tint(1+29*i/1023))]);
  }
  return {r,q,b,status,support,improved,perPixel,fit,frame,panel,local,pts,center,radius,axes,range,fixedLut,above,relief,surface:surfaces(r,q)};
}
let S=null,tab='model',lines=true,showPts=true,enhance=false,zoom=1,pan=[0,0],yaw=0,pitch=0;
let held=false,trial=false;
let run=0,rect=null,grab=null,scheduled=false;
const angle=()=>{yaw=-.36;pitch=.16;zoom=1;pan=[0,0];grab=null;rect=null};
function reset(){angle();held=false;trial=false;enhance=false;lines=true;showPts=true;$('cut').value=50;redraw()}
function tableFor(r){
  const {fit}=r;
  put('volume',fit?f(fit.volume_cm3/1000,2):'—');
  put('distance',fit?f(fit.rig_range_mm):'—');
  const cols=['长 · mm','宽 · mm','高 · mm','体积 · L','中心距 · mm'];
  const est=fit?[...fit.dims,fit.volume_cm3,fit.rig_range_mm]:[];
  $('report').replaceChildren();
  cols.forEach((title,i)=>{
    const row=document.createElement('tr');
    const format=v=>v==null?'—':f(i===3?v/1000:v,i===3?3:1);
    const e=fit?.err[i];
    [title,format(est[i]),format(fit?.ref[i]),e==null?'—':f(e,2)+'%'].forEach((s,j)=>{
      const td=document.createElement('td');td.textContent=s;
      if(j===3&&e!=null)td.className=e<fit.gate?'good':'warn';
      row.append(td);
    });
    $('report').append(row);
  });
  put('status',fit?(fit.passed?'三边达标':'三边未全达标'):r.split==='empty'?'空地未报箱体':'拒测');
  $('status').className=fit&&!fit.passed||(!fit&&r.split!=='empty')?'warn':'good';
  if(fit){
    const over=cols.map((s,i)=>fit.err[i]>=fit.gate?s.split(' ·')[0]:null).filter(Boolean);
    put('message',label(r)+' 档内部目标为各项误差 < '+fit.gate+'%。'+
      (over.length?'未过线的有'+over.join('、')+'。':'有参考的指标均达标。')+
      (fit.five===null?'该组未尺量体心距离。':''));
  }else put('message',r.split==='empty'?'空地对照保留真实视差。没有独立箱体，尺寸和中心距为空。':'可用面不足，无法约束三条边。保留原始视差，撤下箱体、尺寸和体积。');
}
function roster(){
  data.forEach((r,i)=>{
    const s=no(r.n)+' · '+kind[r.split]+(r.tier?' · '+label(r):'');
    $('case').add(new Option(s,String(i)));
    const b=document.createElement('button');
    b.dataset.index=String(i);b.setAttribute('aria-label',s);
    b.innerHTML='<span>'+no(r.n)+'</span><b>'+label(r)+'</b><i class="'+(r.fit?(r.fit.passed?'pass':''):'no')+'"></i>';
    b.onclick=()=>select(i);$(r.split).append(b);
  });
  put('stats','尺量 10 组的误差中位数为长 '+f(median[0],2)+'%、宽 '+f(median[1],2)+'%、高 '+f(median[2],2)+'%、体积 '+f(median[3],2)+'%、中心距 '+f(median[4],2)+'%。高度误差第 90 百分位达 '+f(p90[2],2)+'%。');
}
async function select(i){
  if(!data[i])return;
  const key=++run,r=data[i];S=null;plot.dataset.ready='0';plot.style.visibility='hidden';
  $('case').value=String(i);put('pos',no(i+1)+' / '+data.length);
  $('prev').disabled=i===0;$('next').disabled=i===data.length-1;
  document.querySelectorAll('[data-index]').forEach(e=>e.setAttribute('aria-current',String(+e.dataset.index===i)));
  put('pin','校验开发记录…');put('meter','');
  tableFor({...r,fit:null});put('status','加载中');put('message','正在核对本组视差与模型。');
  try{
    const [raw,level,state,extra]=await Promise.all([unpack(r.q,W*H*2),unpack(r.bin,W*H/4),unpack(r.visibility.mask,W*H),unpack(r.candidate.words,W*H/2)]);
    if(run!==key)return;
    const view=new DataView(raw.buffer);
    const q=Uint16Array.from({length:W*H},(_,j)=>view.getUint16(2*j,true));
    S=build(r,q,level,state,extra);
    if(!S.fit && (tab==='model'||tab==='height'||tab==='surface'))tab='native';
    tableFor(r);plot.style.visibility='visible';reset();
  }catch(e){put('pin','记录未通过检查');put('status','无数据');put('message','请用支持解压流的新版浏览器打开完整本机文件。');console.error(e)}
}
function path(pts,close=false){
  ctx.beginPath();ctx.moveTo(pts[0][0],pts[0][1]);
  for(let i=1;i<pts.length;i++)ctx.lineTo(pts[i][0],pts[i][1]);
  if(close)ctx.closePath();
}
function stroke(points,color,width,dash=[]){
  ctx.strokeStyle=color;ctx.lineWidth=width;ctx.setLineDash(dash);path(points);ctx.stroke();ctx.setLineDash([]);
}
function labelAt(x,y,caption,color,w,h){
  ctx.font='600 '+(w<470?'11':'13')+'px "Segoe UI","Microsoft YaHei UI",sans-serif';
  const width=ctx.measureText(caption).width+16;
  x=clamp(x,width/2+6,w-width/2-6);y=clamp(y,39,h-39);
  ctx.fillStyle='rgba(7,23,34,.96)';ctx.strokeStyle=color;ctx.lineWidth=.75;
  ctx.beginPath();ctx.roundRect(x-width/2,y-12,width,24,5);ctx.fill();ctx.stroke();
  ctx.fillStyle=color;ctx.textAlign='center';ctx.textBaseline='middle';ctx.fillText(caption,x,y);
}
function hidden(fit,i,k){
  // Perspective visibility in the *original* left camera, independent of orbit.
  const p=fit.corners;
  return [1,2,4].filter(t=>t!==k).every(t=>dot(p[i],sub(p[i],p[i^t]))>=0);
}
function draw3(w,h){
  const {fit,center,radius,axes,pts,fixedLut}=S;
  const co=Math.cos(yaw),si=Math.sin(yaw),ct=Math.cos(pitch),st=Math.sin(pitch);
  const factor=zoom*Math.min((w-24)/2.8,(h-52)/2.36)/radius;
  const ox=w/2+pan[0],oy=h/2+pan[1];
  const project=([x,y,z])=>{
    const fwd=-si*x+co*z;
    return [ox+(co*x+si*z)*factor,oy+(ct*y-st*fwd)*factor,st*y+ct*fwd];
  };
  const gradient=ctx.createRadialGradient(w*.48,h*.45,0,w*.5,h*.5,Math.max(w,h)*.64);
  gradient.addColorStop(0,'#142b3c');gradient.addColorStop(1,'#060f19');
  ctx.fillStyle=gradient;ctx.fillRect(0,0,w,h);
  const corners=fit?fit.corners.map(a=>sub(a,center)):[];
  const pos=corners.map(project);
  if(fit){
    const ground=mul(axes[0],-.5),u=mul(axes[1],1/norm(axes[1])),v=mul(axes[2],1/norm(axes[2]));
    const unit=radius<180?25:50,len=Math.ceil(radius*1.55/unit);
    for(let i=-len;i<=len;i++){
      for(const [a,b] of [[u,v],[v,u]]){
        const t=add(ground,mul(a,i*unit)),delta=mul(b,len*unit);
        stroke([project(sub(t,delta)),project(add(t,delta))],i===0?'#33556b':'#1b394d',.75);
      }
    }
    if(tab==='model'){
      const transparent=['#5995e623','#68bafd2d','#3e95b924','#2f83d728','#2cb6ab33','#2db0ac24'];
      const layers=faces.map((ids,k)=>({pts:ids.map(i=>pos[i]),z:ids.reduce((s,i)=>s+pos[i][2],0),k}));
      for(const a of layers.sort((a,b)=>b.z-a.z)){
        path(a.pts,true);ctx.fillStyle=transparent[a.k];ctx.fill();
      }
    }
  }
  let n=0;
  if(showPts || tab==='cloud'){
    const size=clamp((fit?factor*fit.xyz[2]/S.r.cam[0]:.85)*1.1,1.1,3.35);
    const projected=[];
    for(const p of pts){
      const [x,y,z]=project(p);
      if(x<0||x>=w||y<0||y>=h)continue;
      projected.push([x,y,z,p[3]]);
    }
    projected.sort((a,b)=>b[2]-a[2]);n=projected.length;
    ctx.globalAlpha=tab==='model' ? .78 : .94;
    for(const [x,y,z,q] of projected){
      const c=fixedLut[q];ctx.fillStyle='rgb('+c.join(',')+')';ctx.fillRect(x-size/2,y-size/2,size,size);
    }
    ctx.globalAlpha=1;
  }
  if(fit&&(lines||tab==='model')){
    const chosen={};
    for(const [i,j,k] of edges){
      const a=pos[i],b=pos[j],ghost=hidden(fit,i,k);
      stroke([a,b],ghost?'#9babbe':'#97fce1',ghost?1.4:2,ghost?[5,4]:[]);
      const mid=mul(add(a,b),.5),dx=mid[0]-ox,dy=mid[1]-oy,ds=Math.hypot(dx,dy);
      const score=ds+Math.hypot(a[0]-b[0],a[1]-b[1])*.18-(ghost?1:0)*180-
          ((mid[0]<35||mid[0]>w-35||mid[1]<54||mid[1]>h-54)?220:0);
      if(!chosen[k]||chosen[k].score<score)chosen[k]={mid,score};
    }
    if(tab==='model'){
      for(const p of pos){ctx.fillStyle='#cdfff4';ctx.beginPath();ctx.arc(p[0],p[1],2.35,0,7);ctx.fill()}
      const lead=norm(axes[1])>=norm(axes[2])?2:4;
      for(const [k,name,color] of [[lead,'长','#96f7de'],[6-lead,'宽','#a8d4ff'],[1,'高','#ffda91']]){
        const a=chosen[k].mid,d=[a[0]-ox,a[1]-oy],len=Math.max(1,norm(d));
        const delta=mul(d,(w<480?24:34)/len);
        stroke([a,add(a,delta)],color,1);
        labelAt(a[0]+delta[0],a[1]+delta[1],name+' '+f(norm(axes[Math.log2(k)])),color,w,h);
      }
    }
  }
  plot.dataset.drawn=n;plot.dataset.model=String(!!fit&&(tab==='model'||lines));
  put('meter',nf(n)+' 点 · '+(fit?'箱体邻域':'场景节选')+' · '+f(zoom,2)+'×');
  put('foot',fit?'长宽高单位为 mm，地面参考格 '+(radius<180?25:50)+' mm':'深度范围 140–3950 mm，未建立箱体坐标系');
  put('caption',tab==='cloud'?(fit?'仅显示拟合箱体周围的真实深度样本。点来自一帧，转到背面时看不到箱背上的实测点。周围可能包含地面。':'没有满足要求的模型。保留整幅场景内的部分深度样本，无效区域不补点。'):
    '点取自第 8 帧，线框来自 8 帧联合估计。半透明面用于解释形状。转动不会新增观测，虚线始终对应原拍摄角度下被遮挡的边。');
}
function draw2(w,h){
  const {fit,frame,panel,local,r}=S,split=tab==='compare';
  const scale=Math.min(w/W,h/H)*zoom,ww=W*scale,hh=H*scale;
  const cx=fit?fit.left.reduce((s,p)=>s+p[0]/8,0):W/2;
  const cy=fit?fit.left.reduce((s,p)=>s+p[1]/8,0):H/2;
  const x=ww>w?clamp(w/2-cx*scale+pan[0],w-ww,0):(w-ww)/2;
  const y=hh>h?clamp(h/2-cy*scale+pan[1],h-hh,0):(h-hh)/2;
  const divider=Math.max(x,0)+(Math.min(w,x+ww)-Math.max(x,0))*($('cut').value/100);
  rect={x,y,scale,divider,split};
  ctx.imageSmoothingEnabled=false;
  const raster=tab==='surface'?S.surface.raster:tab==='height'?S.relief:split?(trial?S.improved:frame):held?S.support:enhance?local:frame;
  ctx.drawImage(raster,x,y,ww,hh);
  if(split){
    ctx.save();ctx.beginPath();ctx.rect(0,0,divider,h);ctx.clip();ctx.drawImage(panel,x,y,ww,hh);ctx.restore();
    stroke([[divider,y],[divider,y+hh]],'#ecfbf6',1.25);
  }
  if(lines&&fit){
    const a=fit.left.map(([u,v])=>[x+u*scale,y+v*scale]);
    for(const [i,j,k] of edges){
      const ghost=hidden(fit,i,k);
      stroke([a[i],a[j]],'#061523',3.4,ghost?[4,5]:[]);
      stroke([a[i],a[j]],ghost?'#cccfd9':'#f5fcfd',1.6,ghost?[4,5]:[]);
    }
  }
  plot.dataset.drawn=S.r.points;plot.dataset.model=String(!!fit&&lines);
  if(tab==='surface'){
    const [,none,close,front,back]=S.surface.counts,total=close+front+back;
    put('meter','箱面范围 '+nf(total+none)+' 像素 · 其中 '+nf(total)+' 个有可信读数');
    put('foot','绿 · 相差 ≤ 0.5 px　橙 · 比箱面近　紫 · 比箱面远　灰 · 缺测');
    put('scale','绿点占可信读数 '+f(close*100/total,1)+'%');
    put('caption','当前模型投影里有 '+f(100*none/(total+none),1)+'% 缺少可信视差。指向绿、橙、紫三色可核对实测与模型，不会填补灰色区域。该对照使用同一批观测，精度请看尺量表。');
    return;
  }
  if(tab==='height'){
    put('meter','可用点 '+nf(r.points)+' · 指向图像查看高度');
    put('foot','以拟合箱底为 0 mm，冷色低、暖色高');
    $('scale').innerHTML='≤ 0<em><i></i></em>≥ 400 mm';
    put('caption','同一张视差图按垂直于箱底的高度着色。只显示实测点，背景也参与。遮挡和噪声会留下空隙，箱底姿态误差会使颜色偏移。高度图只帮助看形状。');
    return;
  }
  if(split&&trial){
    const t=r.candidate;
    put('pin',no(r.n)+' · 显示算法对照 · 离线重算');
    put('meter','无有效点却被着色 '+nf(t.spill)+' → 0');
    put('foot','可信位置保留率 '+f(t.kept*100/r.points,2)+'% → '+f(t.painted*100/r.points,2)+'%');
    put('caption','拖白线对比原副屏和新版候选。右侧把深度码从 30 档增至 120 档，并逐像素检查是否允许着色。深底可能增多。这个对照不会修改箱体尺寸，也不能证明实屏已经稳定。');
    return;
  }
  if(held&&!split){
    const t=r.visibility,pct=n=>f(n*100/t.n,1)+'%';
    put('pin',no(r.n)+' · 八帧支持 · '+(fit?'箱内统计':'全幅统计'));
    put('meter','末帧 '+pct(t.last)+' · 跨帧支持 '+pct(t.stable));
    put('foot','绿和蓝有跨帧支持，黄和灰未达到要求，深底为八帧均无。');
    put('scale',fit?'按模型内缩 3 像素统计':'全图统计');
    put('caption',(fit?'模型内部':'画面中')+pct(t.never)+' 的位置从未通过显示检查。另有 '+pct(t.recovered)+
       ' 在末帧不显示，但有跨帧支持（蓝色）。跨帧检查要求前后两段都有原生观测。这张图只显示证据分布，不填深度。');
    return;
  }
  put('meter',split?nf(r.blocks)+' 格 / '+nf(r.points)+' 点':'通过显示检查 '+nf(r.points)+' 点 · '+f(100*r.points/(W*H),1)+'%');
  put('foot',split?'左侧 320 × 240 单元 · 右侧 640 × 480 像素':'640 × 480 像素 · 每档原生视差 1/64 px');
  put('caption',split?'拖动分界线比较同一曝光。左侧按副屏规则每 2 × 2 像素取一个视差色档，右侧直接给通过同一可信检查的 Q6 值着色。两边都不补洞。':
    (enhance?'局部色阶按当前可见点的视差调整，超出范围的颜色截断。切回固定色尺后才可直接比较不同距离的颜色。':'固定色尺以视差分段显示，冷色对应远处。指向任一点可读原始视差和沿光轴的 Z。无效点显示深色，不会用模型代填。'));
}
function redraw(){
  if(!S||scheduled)return;scheduled=true;
  requestAnimationFrame(()=>{scheduled=false;if(S)draw()});
}
function draw(){
  const w=plot.clientWidth,h=plot.clientHeight,dpi=clamp(window.devicePixelRatio||1,1,2);
  plot.width=Math.round(w*dpi);plot.height=Math.round(h*dpi);
  ctx.setTransform(dpi,0,0,dpi,0,0);ctx.fillStyle='#08111c';ctx.fillRect(0,0,w,h);
  const geo=tab==='model'||tab==='cloud',split=tab==='compare',has=!!S.fit;
  $('split').hidden=!split;$('candidate').hidden=!split;
  put('rhs',trial?'新版候选':'原生 Q6');$('candidate').setAttribute('aria-pressed',String(trial));
  put('candidate',trial?'右侧看原生':'右侧看新版');
  document.querySelectorAll('[data-tab]').forEach(b=>{
    b.disabled=(b.dataset.tab==='model'||b.dataset.tab==='height'||b.dataset.tab==='surface')&&!has;
    b.setAttribute('aria-pressed',String(b.dataset.tab===tab));
  });
  $('points').hidden=tab!=='model';$('color').hidden=tab!=='native';$('held').hidden=tab!=='native';$('color').disabled=held;
  $('showLines').hidden=!has||tab==='model';
  for(const [k,v] of [['points',showPts],['showLines',lines],['color',enhance&&!held],['held',held],['zoom',zoom>1.01]]){
    $(k).setAttribute('aria-pressed',String(v));
  }
  put('zoom',zoom>1.01?'还原大小':'放大查看');
  put('guide',geo?'拖动旋转 · 滚轮缩放':split?'拖动白线对照 · 可隐藏边线':'指向像素读数 · 放大后可拖动');
  put('pin',no(S.r.n)+' / '+kind[S.r.split]+(S.r.tier?' · '+label(S.r):'')+' · '+
      ({model:'六面复核',cloud:'原生点重投影',native:'原生 Q6',height:'相对箱底高度',surface:'箱面核对',compare:'同帧对照'})[tab]);
  $('scale').innerHTML=(enhance&&tab==='native'? f(S.range[0],2):'远')+
    '<em><i></i></em>'+(enhance&&tab==='native'? f(S.range[1],2)+' px':'近');
  if(geo)draw3(w,h);else draw2(w,h);
  plot.dataset.ready=String(S.r.n);plot.dataset.tab=tab;
  plot.dataset.yaw=f(yaw,4);plot.dataset.zoom=f(zoom,4);
  plot.setAttribute('aria-label',geo?'三维视图，方向键旋转，按 Esc 复位':tab==='surface'?'核对画面中实测视差与箱面的位置':'视差热图，不填充无效点');
}
function at(e){
  const bb=plot.getBoundingClientRect();
  return [e.clientX-bb.left,e.clientY-bb.top];
}
function sample(e){
  if(!rect||!S)return;
  const [x,y]=at(e),u=Math.floor((x-rect.x)/rect.scale),v=Math.floor((y-rect.y)/rect.scale);
  if(u<0||u>=W||v<0||v>=H)return;
  const [, , , ,base,delta]=S.r.cam;
  if(rect.split&&x<rect.divider){
    const idx=S.b[(v>>1)*(W/2)+(u>>1)];
    put('meter','副屏格 ('+(u>>1)+', '+(v>>1)+') · '+(idx?'色档 '+idx+' / 30':'未着色'));
    return;
  }
  if(rect.split&&trial){
    const k=S.perPixel[v*W+u];
    put('meter','新版 ('+u+', '+v+') · '+(k?'视差码 '+k+' / 120':'不着色'));
    return;
  }
  if(held&&!rect.split){put('meter','('+u+', '+v+') · '+supportText[S.status[v*W+u]]);return}
  const q=S.q[v*W+u];
  if(tab==='surface'){
    const i=v*W+u,k=S.surface.what[i],p=S.surface.expected[i];
    const msg=k===0?'在箱体投影外':k===1?'缺少可信读数，不补值':
      '实测 '+f(q/64,3)+' · 模型 '+f(p,3)+' · 差 '+f(q/64-p,3)+' px';
    put('meter','('+u+', '+v+') · '+msg);return;
  }
  if(tab==='height'){
    put('meter','('+u+', '+v+') · '+(q?'相对箱底 '+f(S.above(u,v,q))+' mm · 视差 '+f(q/64,4)+' px':'未通过显示检查'));
    return;
  }
  put('meter','('+u+', '+v+') · '+(q?f(q/64,4)+' px · Z '+f(S.r.cam[0]*base/(q/64-delta))+' mm':'未通过显示检查'));
}
function switchTab(name){
  if((name==='model'||name==='height'||name==='surface')&&!S?.fit)return;
  tab=name;held=false;trial=false;angle();
  if(tab==='compare'||tab==='cloud'||tab==='height'||tab==='surface')lines=false;
  if(tab==='surface'&&S.fit){
    const vertices=S.fit.left,dx=vertices.map(a=>a[0]),dy=vertices.map(a=>a[1]);
    zoom=clamp(.70*Math.min(W/(Math.max(...dx)-Math.min(...dx)),H/(Math.max(...dy)-Math.min(...dy))),1,5);
  }
  if(tab==='native')lines=true;
  redraw();
}
function clampZoom(val){
  zoom=clamp(val,1,6);if(zoom<=1.01)pan=[0,0];redraw();
}
function slide(x){
  const l=Math.max(0,rect.x),r=Math.min(plot.clientWidth,rect.x+W*rect.scale);
  $('cut').value=String(Math.round(100*clamp((x-l)/(r-l),0,1)));redraw();
}
plot.addEventListener('pointerdown',e=>{
  if(!S||e.button!==0)return;
  const [x,y]=at(e);plot.setPointerCapture(e.pointerId);
  grab={x,y,yaw,pitch,pan:[...pan],divider:rect?.split&&(zoom<1.02||Math.abs(x-rect.divider)<22)};
  if(grab.divider)slide(x);
});
plot.addEventListener('pointermove',e=>{
  if(!grab){sample(e);return}
  const [x,y]=at(e),a=x-grab.x,b=y-grab.y;
  if(grab.divider&&rect)slide(x);
  else if(!rect){
    yaw=grab.yaw+.011*a;pitch=clamp(grab.pitch+.009*b,-1.55,1.55);
  }else pan=[grab.pan[0]+a,grab.pan[1]+b];
  redraw();
});
for(const k of ['lostpointercapture','pointercancel','pointerup'])plot.addEventListener(k,()=>{grab=null});
plot.addEventListener('pointerleave',()=>{if(!grab&&rect)redraw()});
plot.addEventListener('wheel',e=>{
  if(!S||(!plot.matches(':focus')&&!e.ctrlKey))return;
  e.preventDefault();clampZoom(zoom*Math.exp(-clamp(e.deltaY,-165,165)*.0022));
},{passive:false});
plot.addEventListener('keydown',e=>{
  if(!S||!['Escape','ArrowLeft','ArrowRight','ArrowUp','ArrowDown','+','-','='].includes(e.key))return;
  e.preventDefault();
  if(e.key==='Escape'){reset();return}
  if(['+','-','='].includes(e.key)){clampZoom(zoom*(e.key==='-' ? .8 : 1.25));return}
  const a=(e.key==='ArrowRight')-(e.key==='ArrowLeft'),b=(e.key==='ArrowDown')-(e.key==='ArrowUp');
  if(!rect){yaw+=a*.18;pitch=clamp(pitch+b*.18,-1.55,1.55)}
  else if(rect.split)$('cut').value=String(Number($('cut').value)+a*5);
  else pan=add(pan,[a*20,b*20]);
  redraw();
});
for(const b of document.querySelectorAll('[data-tab]'))b.onclick=()=>switchTab(b.dataset.tab);
$('prev').onclick=()=>select(+$('case').value-1);$('next').onclick=()=>select(+$('case').value+1);
$('case').onchange=()=>select(+$('case').value);$('home').onclick=reset;
$('zoom').onclick=()=>clampZoom(zoom>1.01?1:2.25);
$('candidate').onclick=()=>{trial=!trial;redraw()};
$('held').onclick=()=>{held=!held;redraw()};
$('color').onclick=()=>{enhance=!enhance;redraw()};
$('showLines').onclick=()=>{lines=!lines;redraw()};
$('points').onclick=()=>{showPts=!showPts;redraw()};
$('cut').oninput=redraw;
new ResizeObserver(redraw).observe(plot);
roster();
// Start with the first measured 2 m entry by sealed order, including failures.
select(data.findIndex(r=>r.split==='measured'&&r.tier===2000));
})();
