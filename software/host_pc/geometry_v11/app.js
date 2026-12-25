'use strict';
const $ = id => document.getElementById(id);
function write(id, text) {
  const el=$(id), a=String(text);
  if (el.textContent!==a) el.textContent=a;
}
const num=(x,n=1)=>Number.isFinite(x)?x.toFixed(n):'—';
const list=(p,n=1)=>p.map(a=>num(a,n)).join(' / ');
const W=640,H=480,N=W*H,sub=location.search.includes('cloud');
if (sub) document.body.classList.add('cloud');
const names=['左目原图','右目原图','左目校正','右目校正','可信深度 · mm','原始视差 · px','实测点云 · mm'];
const feeds=Array.from({length:4},(_,n)=>$('e'+n));
const main=$('main'), ctx=main.getContext('2d',{alpha:false});
const blank=()=>ctx.createImageData(W,H);
const eye=feeds.map(blank), view=blank(), heat=new Uint32Array(view.data.buffer);
const gray=eye.map(a=>new Uint32Array(a.data.buffer)), grayLUT=new Uint32Array(256);
const hot=new Uint32Array(6144), depth=new Uint32Array(6144);
const edges=[];
for (let i=0;i<8;i++) for (let b of [1,2,4]) if (i<(i^b)) edges.push([i,i^b]);
const palettes=[
  [[248,87,53],[255,182,72],[247,229,113],[73,218,179],[51,165,207],[42,85,173],[69,44,123]],
  [[249,243,192],[254,162,85],[231,93,68],[177,42,99],[111,27,115],[53,17,97],[22,12,63]],
  [[244,251,246],[168,232,211],[62,207,182],[42,153,182],[48,99,167],[47,55,124],[42,27,72]]
];
// Display masks are subsets of reliable measured codes. Picking always
// uses the underlying original pixel from this exposure.
const masks=[0,64,192,65], qualityTitles=['原生有效','相关通过','峰值通过','双轴支持'];
function axial(m){return m?.frame?.epoch===98&&m.confidence_layout==='axes_r4_q6_v11';}
function axisPass(c){return (c&83)===67;}
const opts=new URLSearchParams(location.search);
let cartons=opts.has('carton')?opts.get('carton')!=='0':document.body.dataset.cartons==='on';
let holdSince=0;
let quality=1;
let palette=0, exposure=0, viewMode=sub?6:cartons?2:4, paused=false, lockEpoch=0;
let shown=null, online=false, previous='', lastArrival=0, focus=false, selected=null;
let spinX=-.18,spinY=.18,zoom=1,drag=null,panX=0,panY=0, lastCam='';
let lastModelKey='';
function displayRates(){
  let start=null,history=[],key='',last=null,models=0;
  function reset(){start=last=null;history=[];key='';models=0;}
  function observe(s,now){
    const {frame:f,source}=s.m;
    if(source!=='live')return null;
    const shot=parcelNow(s.m),name=[f.cal,f.epoch,!!shot].join('/');
    if(key!==name){reset();key=name;start=now;}
    if(last!==null){
      const advance=(f.id-last.id)>>>0;
      if(!advance||advance>=0x80000000){
        if(f.generation===last.gen)return null;
        reset();key=name;start=now;
      }
    }
    last={id:f.id,gen:f.generation};
    // A half-open wall-time interval. Count the right endpoint only.
    // Gaps count as elapsed time. A duplicate, a pose update or a held
    // image never earns another measurement.
    const cut=Math.max(start,now-15000);
    if(now>start){
      const full=!!shot?.box;
      history.push({now,full});models+=Number(full);
    }
    while(history.length&&history[0].now<=cut)models-=Number(history.shift().full);
    if(now-cut<500)return null;
    const scale=1000/(now-cut);
    return {draw:history.length*scale,fit:shot?models*scale:null,n:history.length,models};
  }
  return {observe,reset};
}
const rates=displayRates();
function resetRates(){
  rates.reset();write('hz','—');write('fitHz','—');
}
document.addEventListener('visibilitychange',resetRates);
const rgb=(r,g,b)=>(255<<24)|(b<<16)|(g<<8)|r;
function colour(x){
  const p=palettes[palette],u=Math.min(1,Math.max(0,x))*(p.length-1),i=Math.min(Math.floor(u),p.length-2);
  const j=u-i;
  return rgb(...p[i].map((v,k)=>Math.round(v+j*(p[i+1][k]-v))));
}
function lut(cam){
  const key=[cam.fx,cam.baseline_mm,cam.d_cx,exposure,palette].join('-');
  if(lastCam===key)return;
  lastCam=key;
  for(let i=0;i<256;i++){
    const s=exposure===1?36:1.9;
    const t=exposure?Math.round(255*Math.log1p(i/s)/Math.log1p(255/s)):i;
    grayLUT[i]=rgb(t,t,t);
  }
  const fb=cam.fx*cam.baseline_mm;
  for(let q=1;q<6144;q++){
    const z=fb/(q/64-cam.d_cx);
    depth[q]=colour(Math.log(z/200)/Math.log(15));
    hot[q]=colour(1-q/6144);
  }
  const l=$('legend').getContext('2d'),a=l.createImageData(256,8),b=new Uint32Array(a.data.buffer);
  for(let i=0;i<256;i++) for(let j=0;j<8;j++) b[j*256+i]=colour(i/255);
  l.putImageData(a,0,0);
}
function trustworthy(q,c){return q>0&&q<6144&&(c&18)===2;}
function visibleCode(q,c){
  return trustworthy(q,c)&&(c&masks[quality])===masks[quality];
}
function zmm(q,c){return c.fx*c.baseline_mm/(q/64-c.d_cx);}
function xyz(x,y,q,c){
  const z=zmm(q,c);
  return [(x-c.cx)*z/c.fx,(y-c.cy)*z/c.fy,z];
}
function point(x,y,s){
  const i=7*(y*W+x),p=s.p,q=p[i+4]+256*p[i+5],c=p[i+6],cal=s.m.cam;
  return {x,y,q,c,xyz:trustworthy(q,c)?xyz(x,y,q,cal):null};
}
let endpoint=null,segment=null,planar=null;
function pickedFace(){
  if(!paused||!shown)return null;
  const m=shown.m,f=m.shots.fast;
  if(!f?.plane||f.key!==m.key||!(m.source==='fast'||m.source==='live'&&m.exact_surface)||
    m.dim||!m.loc_ok||m.loc_error||!['id','cal','crc','tick','generation','epoch'].every(k=>f.frame[k]===m.frame[k]))
    return null;
  return f.plane;
}
function canProject(){
  return selected&&Caliper.onFace(shown.m.cam,pickedFace(),selected);
}
function caliperStatus(){
  if(!shown||!paused||endpoint?.exposure!==shown){endpoint=null;segment=null;planar=null;}
  const on=!!endpoint,button=$('caliper');
  button.disabled=!on&&!(paused&&shown&&(selected?.xyz||canProject()));
  button.setAttribute('aria-pressed',String(on));
  button.classList.toggle('on',on);
  write('caliper',on?'清除 A 点':'设为 A 点');
  $('lineNote').hidden=!on;
  if(!on)return;
  const {a}=endpoint;
  const frame='#'+shown.m.frame.id;
  const start='A ('+a.x+', '+a.y+')';
  segment=Caliper.measure(shown.p,shown.m.cam,a,selected);
  planar=Caliper.faceLine(shown.p,shown.m.cam,pickedFace(),a,selected);
  write('faceLength',planar?'沿本帧已核实表面推算 '+num(planar.length,2)+' mm · '+planar.support+' 点支持':'');
  const hasAxes=axial(shown.m);
  const strong=hasAxes&&segment&&axisPass(segment.first.c)&&axisPass(segment.second.c);
  const confirmed=segment?.fitted&&(!hasAxes||strong);
  $('lineNote').dataset.confirmed=confirmed?'1':'0';
  if(!segment){
    write('lineLength',start+'　'+frame);
    write('lineDelta',a.x===selected?.x&&a.y===selected?.y?'在同帧左校正图或深度图点选 B。':'端点缺少可信视差，原始点距不可用。');
    write('lineSupport','');return;
  }
  const s=segment,b=s.second;
  write('lineLength',(confirmed?'原始点距 AB  ':'未核实点距  ')+num(s.length,2)+' mm　'+frame);
  write('lineDelta',start+' → B ('+b.x+', '+b.y+')　ΔXYZ '+list(s.change,2)+' mm');
  const step=Math.max(s.first.step??NaN,b.step??NaN);
  const detail=Number.isFinite(step)?'端点深度每码最大变化 '+num(step,2)+' mm':'接近视差极限';
  write('lineSupport',(s.fitted?'局部平面估计 '+num(s.fitted.length,2)+' mm':'端点不稳，请换点或检查遮挡')+' · '+detail+
    (hasAxes?(strong?' · 双端有双轴支持':' · 至少一端缺少双轴支持') :''));
}
function lineMarker(context,project){
  if(!endpoint||endpoint.exposure!==shown||!paused)return;
  const result=segment||planar;
  const end=result?[result.first,result.second]:[endpoint.a];
  const points=end.map(project);
  if(!points.every(p=>p.every(Number.isFinite)))return;
  context.save();
  context.shadowColor='#001222';context.shadowBlur=3;
  context.strokeStyle='#fff';context.lineWidth=1.5;
  if(points.length===2){
    if(!segment)context.setLineDash([5,4]);
    context.beginPath();context.moveTo(...points[0]);context.lineTo(...points[1]);context.stroke();context.setLineDash([]);
  }
  points.forEach(([x,y],i)=>{
    context.beginPath();context.arc(x,y,3.5,0,Math.PI*2);
    context.fillStyle=i?'#ffd878':'#56e1b8';context.fill();context.stroke();
    context.font='bold 13px Consolas';
    context.fillText(i?'B':'A',x+(x>620?-16:7),y+(y<23?17:-7));
  });
  context.restore();
}
$('caliper').onclick=()=>{
  if(!shown||!paused)return;
  if(endpoint)endpoint=null;
  else if(selected){
    const a=Caliper.sample(shown.p,shown.m.cam,selected.x,selected.y)||canProject();
    if(a)endpoint={a,exposure:shown};
  }
  caliperStatus();draw();
};
function readings(){
  caliperStatus();
  const a=selected;
  write('pixel',a?'('+a.x+', '+a.y+')  #'+shown.m.frame.id:'左校正坐标');
  write('d',a&&a.q>0&&a.q<6144?num(a.q/64,3):'—');
  write('z',a&&a.xyz?num(a.xyz[2]):'—');
  write('clickXYZ',a?(a.xyz?'XYZ  '+list(a.xyz)+' mm':'无可信深度，不补点'):'仅使用当前像素的原始 Q6');
  write('guide',a?'Q6  '+a.q+'　置信 0x'+a.c.toString(16).padStart(2,'0')+
    (axial(shown.m)&&a.xyz?(axisPass(a.c)?'　双轴支持':'　双轴未通过'):'')+
    (a.xyz&&!visibleCode(a.q,a.c)?'　未过显示筛选':''):'在深度图或左校正图点选，可锁定当前帧。');
}
function copyImages(s){
  const p=s.p;
  lut(s.m.cam);
  if(sub&&viewMode>=4)return;
  const [a,b,c,d]=gray;
  for(let i=0,j=0;i<N;i++,j+=7){
    a[i]=grayLUT[p[j]];b[i]=grayLUT[p[j+1]];c[i]=grayLUT[p[j+2]];d[i]=grayLUT[p[j+3]];
  }
  for(let k=0;k<4;k++)feeds[k].getContext('2d').putImageData(eye[k],0,0);
}
function wire(c,a,shadow=true){
  if(!a||a.length!==8)return;
  c.save();
  c.beginPath();
  for(const [i,j] of edges){
    c.moveTo(...a[i]); c.lineTo(...a[j]);
  }
  if(shadow){c.strokeStyle='rgba(7,15,26,.6)';c.lineWidth=4;c.stroke();}
  c.strokeStyle='#65ffcb'; c.lineWidth=1.6;c.stroke();
  c.restore();
}
function showNearLayer(c,s,h,right){
  const poly=right?h.right:h.left;
  c.save();
  c.beginPath();
  for(const xy of poly)c.lineTo(...xy);
  c.closePath();c.setLineDash([6,4]);
  c.strokeStyle='rgba(7,20,28,.68)';c.lineWidth=3.5;c.stroke();
  c.strokeStyle='#f8cc74';c.lineWidth=1.5;c.stroke();
  c.setLineDash([]);
  // A right-camera stamp would require independent pixel support there.
  if(!right)for(const [x,y,q] of h.near){
    const p=point(x,y,s);
    if(p.q!==q||!p.xyz)continue;
    c.beginPath();c.arc(x+.5,y+.5,3,0,2*Math.PI);
    c.fillStyle='#ff674e';c.fill();
    c.strokeStyle='#461f16';c.lineWidth=1;c.stroke();
  }
  c.restore();
}
function outline(c,a){
  c.save();c.beginPath();for(const p of a)c.lineTo(...p);c.closePath();
  c.lineWidth=4;c.strokeStyle='rgba(4,14,20,.65)';c.stroke();
  c.lineWidth=2;c.strokeStyle='#ffcf65';c.stroke();c.restore();
}
function mini(box,key,plane=null,side=false){
  if(key===lastModelKey)return;
  lastModelKey=key;
  const canvas=$('model'),c=canvas.getContext('2d');
  c.clearRect(0,0,canvas.width,canvas.height);
  if(!box&&plane){
    const [u,v,w]=plane.xyz;
    const xy=plane.corners.map(([x,y,z])=>[(x-u)*.95-(z-w)*.31,(y-v)*.93+(z-w)*.36]);
    const s=1/Math.max(...xy.map(([x,y])=>Math.max(Math.abs(x)/132,Math.abs(y)/61)));
    const uv=xy.map(([x,y])=>[150+x*s,72+y*s]);
    c.fillStyle='rgba(249,199,96,.12)';
    c.beginPath();for(const p of uv)c.lineTo(...p);c.closePath();c.fill();
    outline(c,uv);c.fillStyle='#ffd878';c.textAlign='center';c.font='15px sans-serif';
    c.fillText((side?'侧面 ':'投影 ')+plane.observed.map(q=>num(q)).join(' × ')+' mm',150,174);
    c.textAlign='start';return;
  }
  if(!box){
    c.fillStyle='#7893a9';c.font='16px sans-serif';
    c.fillText('暂无完整立体观测',72,99);
    return;
  }
  const a=box.corners.map(([x,y,z])=>{
    const [u,v,w]=box.xyz;
    const i=x-u,j=y-v,k=z-w;
    return [.80*i-.60*k,.30*i+.866*j+.40*k];
  });
  const k=1/Math.max(...a.map(([x,y])=>Math.max(Math.abs(x)/138,Math.abs(y)/84)));
  const xy=a.map(([x,y])=>[150+x*k,95+y*k]);
  c.fillStyle='rgba(55,225,190,.12)';
  for(const f of [[1,3,7,5],[0,2,3,1],[0,4,5,1]]){
    c.beginPath();for (const i of f) c.lineTo(...xy[i]);c.closePath();c.fill();
  }
  wire(c,xy,false);
}
const bg=rgb(6,15,23), zbuf=new Float32Array(N);
function cloud(s,shot){
  const p=s.p,cal=s.m.cam, box=shot?.box, pos=shot?.surface;
  const ca=Math.cos(spinY),sa=Math.sin(spinY),cb=Math.cos(spinX),sb=Math.sin(spinX);
  const crop=focus&&(box||pos?.found);
  const centre=crop?(box?box.xyz:pos.xyz):[0,0,850];
  const radius=crop?(box?Math.max(...box.dims):Math.max(50,(pos.roi[2]-pos.roi[0])*centre[2]/cal.fx)):850;
  const scale=(crop?340:600)*zoom/radius;
  const [ox,oy,oz]=centre,cx=320+panX,cy=240+panY;
  const step=crop?2:3;
  heat.fill(bg);zbuf.fill(Infinity);
  let pts=0;
  for(let v=0;v<H;v+=step){
    for(let u=0;u<W;u+=step){
      const j=7*(v*W+u),q=p[j+4]|p[j+5]<<8;
      if(!visibleCode(q,p[j+6]))continue;
      const t=zmm(q,cal);
      if(t>4500)continue;
      const x=(u-cal.cx)*t/cal.fx-ox,y=(v-cal.cy)*t/cal.fy-oy,z=t-oz;
      if(crop&&(Math.abs(x)>radius*.9||Math.abs(y)>radius*.9||Math.abs(z)>radius*.9))continue;
      const a=ca*x+sa*z,b=ca*z-sa*x,dy=cb*y-sb*b,dz=sb*y+cb*b;
      const i=Math.round(cx+scale*a),k=Math.round(cy+scale*dy);
      if(i<0||i>=W-1||k<0||k>=H-1)continue;
      const m=i+k*W;
      // A farther surfel may overlap only part of a nearer one.
      // Compare depth independently at all four covered screen pixels.
      const value=depth[q];
      if(zbuf[m]>dz){zbuf[m]=dz;heat[m]=value;}
      if(zbuf[m+1]>dz){zbuf[m+1]=dz;heat[m+1]=value;}
      if(zbuf[m+W]>dz){zbuf[m+W]=dz;heat[m+W]=value;}
      if(zbuf[m+W+1]>dz){zbuf[m+W+1]=dz;heat[m+W+1]=value;}
      pts++;
    }
  }
  ctx.putImageData(view,0,0);
  if(box||shot?.plane)(box?wire:outline)(ctx,(box||shot.plane).corners.map(([x,y,z])=>{
    x-=ox;y-=oy;z-=oz;
    return [cx+scale*(ca*x+sa*z),cy+scale*(cb*y-sb*(ca*z-sa*x))];
  }));
  lineMarker(ctx,({p:[x,y,z]})=>{
    x-=ox;y-=oy;z-=oz;
    return [cx+scale*(ca*x+sa*z),cy+scale*(cb*y-sb*(ca*z-sa*x))];
  });
  ctx.fillStyle='#afcbdf';ctx.font='12px Consolas';
  const mm=Math.pow(10,Math.floor(Math.log10(110/scale)));
  ctx.fillRect(20,455,mm*scale,2);
  ctx.fillText(num(mm,mm<1?1:0)+' mm',20,449);
  write('hint','旋转 · 滚轮缩放 · Shift 平移　步长 '+step+' px · '+pts+' 个投影点');
}
let annotate=true;
function overlay(m,n){
  // Coordinates refer to the *left rectified* raster in this response.
  return !!(annotate&&[2,4,5].includes(n)&&m.source==='live'&&m.hw_visible&&
            m.hw&&m.loc_ok&&!m.loc_error&&!m.dim);
}
function surfaceNow(m){
  const shot=m.shots?.fast;
  return annotate&&m.source==='live'&&m.exact_surface&&shot?.key===m.key&&
         shot.frame.id===m.frame.id&&shot.frame.epoch===m.frame.epoch&&
         shot.frame.cal===m.frame.cal&&shot.frame.generation===m.frame.generation&&
         shot.frame.crc===m.frame.crc&&shot.frame.tick===m.frame.tick?shot:null;
}
function areaNow(m){
  const a=m.shots?.fast;
  if(!annotate||!m.exact_position||m.source!=='live'||m.dim||m.loc_error||!m.loc_ok)return null;
  return a?.key===m.key&&a.kernel==='desk'&&a.reason==='verified_area'&&a.surface?.found&&!a.box&&
     !a.plane&&['id','tick','crc','cal','epoch','generation'].every(k=>a.frame[k]===m.frame[k])?a:null;
}
function parcelNow(m){
  const a=m.shots?.carton;
  if(!a)return null;
  if(m.source!=='live'||a.method!=='carton'||a.key!==m.key||a.inherited_dimensions!==false||
     a.accuracy_verified!==false||!['id','tick','crc','cal','epoch','generation'].every(k=>a.frame[k]===m.frame[k])||
     ((a.box||a.plane)&&(m.dim||m.loc_error||!m.loc_ok||!a.surface?.found||!(a.face_support>=40)))||
     (a.box&&(!a.plane||a.reason!=='verified_carton'||!(a.depth_proof?.cells>=4)||!(a.lid?.rear_cells>=2))))throw Error('carton proof');
  if(a.guide&&(a.box||a.plane||a.surface||m.dim||m.loc_error||!m.loc_ok||
     !['near_surface','occluded_carton'].includes(a.reason)||!(a.guide.near?.length>=1)||
     !(a.guide.agrees>=64&&a.guide.cells>=5&&a.guide.known>=96)))throw Error('guide evidence');
  const s=a.side_witness;
  const clear=o=>o?.near<=4&&o.known>=16&&o.far*2>o.known&&o.far>=12;
  if(s||a.reason==='visible_side'||a.proposal==='measured_side'){
    if(!s||a.box||a.guide||!a.plane||a.reason!=='visible_side'||a.proposal!=='measured_side'||
        !clear(s.end)||!s.opposite||clear(s.opposite)||s.end.corner+s.opposite.corner!==6||
        s.side?.confirmed!==1||s.points!==a.face_support||!(s.tiles>=5&&s.known>=96&&s.agree>=64)||
        ![s.span,s.height].every((x,i)=>x>0&&Math.abs(x-a.plane.observed[i])<1e-4))throw Error('side observation');
  }
  if(a.closure||a.ends||a.proposal==='independent_side'){
    if(!a.box||a.proposal!=='independent_side'||a.wall?.accepted!==1||a.return_face?.confirmed!==1||
        a.closure?.accepted!==1||a.closure.stage!==13||!a.visibility||
        a.ends?.length!==2||!a.ends.every(clear))throw Error('side proof');
  }
  if(a.box&&a.proposal==='upright_front'&&(!a.visibility||a.wall?.accepted!==1))throw Error('front evidence');
  if(a.box&&a.proposal==='upright_votes'&&(!a.visibility||a.wall?.accepted!==1||
     a.support_fit?.accepted!==1||a.return_face?.tested!==1||!a.rim_votes||
     (a.return_face.visible_px>=8&&a.return_face.confirmed!==1)))throw Error('return face');
  return a;
}
function followNow(m){
  const x=m.shots?.track;
  if(!x)return null;
  const inherited=m.tracking?.mode==='pose'&&x.inherited_dimensions===true&&x.label==='pose';
  const fresh=m.tracking?.mode==='measure'&&x.inherited_dimensions===false&&x.label==='remeasured'&&
    x.source_method==='bench'&&x.depth_proof?.cells>=4&&x.empty?.cal===m.frame.cal;
  const ok=m.source==='live'&&m.tracking?.phase==='live'&&(inherited||fresh)&&
    x.key===m.key&&x.source_frame.id===m.tracking.seed&&['id','cal','epoch','generation','crc','tick'].every(k=>x.frame[k]===m.frame[k])&&
    ['cal','epoch','generation'].every(k=>x.source_frame[k]===m.frame[k]);
  if(!ok)throw Error('unaligned pose');
  return x;
}
function liveOutline(c,hw){
  const {x0:x,y0:y,x1,y1}=hw,w=x1+1-x,h=y1+1-y;
  const d=Math.min(14,w*.33,h*.33);
  c.save();c.lineWidth=2;c.strokeStyle='#90ffe8';c.shadowColor='#071c25';c.shadowBlur=2;
  c.beginPath();
  for(const [X,Y,s,t] of [[x,y,1,1],[x+w,y,-1,1],[x,y+h,1,-1],[x+w,y+h,-1,-1]]){
    c.moveTo(X+s*d,Y);c.lineTo(X,Y);c.lineTo(X,Y+t*d);
  }
  c.stroke();c.restore();
}
$('proposal').onclick=()=>{
  annotate=!annotate;
  $('proposal').setAttribute('aria-pressed',String(annotate));
  $('proposal').classList.toggle('on',annotate);
  draw();
};
function draw(){
  const s=shown;if(!s)return;
  const m=s.m, which=m.source;
  const track=followNow(m);
  const parcel=parcelNow(m);
  const shot=which==='rigid'||which==='fast'?m.shots[which]:parcel?(annotate?parcel:null):track&&annotate?track:surfaceNow(m)||areaNow(m);
  const box=shot?.box;
  const filtered=viewMode===4||viewMode===6;
  $('quality').hidden=!filtered;
  write('quality',qualityTitles[quality]);
  write('mode',names[viewMode]+(filtered?' · '+qualityTitles[quality]:''));
  write('frameSrc',(which==='live'?'':'求解原帧 ')+'#'+m.frame.id);
  $('main').classList.toggle('orbit',viewMode===6);
  $('reset').hidden=$('isolate').hidden=viewMode!==6;
  $('isolate').disabled=which==='live'&&!paused||(!box&&!shot?.surface?.found);
  $('isolate').classList.toggle('on',focus);
  $('proposal').hidden=which!=='live'||viewMode<2;
  $('palette').disabled=viewMode<4;
  $('lower').parentElement.hidden=viewMode<4;
  write('lower',viewMode===5?'96 px':'近 · 200 mm');
  write('upper',viewMode===5?'0 px':'3000 mm · 远');
  if(viewMode===6){cloud(s,shot);return;}
  if(viewMode<4)ctx.drawImage(feeds[viewMode],0,0);
  else{
    const p=s.p;
    if(viewMode===5){
      for(let i=0,j=4;i<N;i++,j+=7){
        const q=p[j]|p[j+1]<<8;heat[i]=q&&q<6144?hot[q]:bg;
      }
    }else{
      let used=0;
      for(let i=0,j=4;i<N;i++,j+=7){
        const q=p[j]|p[j+1]<<8;
        if(visibleCode(q,p[j+2])){heat[i]=depth[q];used++;}
        else heat[i]=bg;
      }
      write('mode',names[viewMode]+' · '+qualityTitles[quality]+' '+num(used*100/N,1)+'%');
    }
    ctx.putImageData(view,0,0);
  }
  const left=[2,4,5].includes(viewMode);
  if(!parcel&&overlay(m,viewMode))liveOutline(ctx,m.hw);
  if(shot?.guide&&(left||viewMode===3))showNearLayer(ctx,s,shot.guide,viewMode===3);
  if(box&&(left||viewMode===3))wire(ctx,viewMode===3?box.right:box.left);
  if(!box&&shot?.plane&&(left||viewMode===3))outline(ctx,viewMode===3?shot.plane.right:shot.plane.left);
  if(!shot?.plane&&shot?.surface?.found&&left){
    const [x,y,x1,y1]=shot.surface.roi;
    ctx.save();ctx.strokeStyle='#ffd878';ctx.setLineDash([5,4]);
    ctx.strokeRect(x,y,x1-x,y1-y);
    ctx.restore();
  }
  if(left)lineMarker(ctx,p=>[p.x+.5,p.y+.5]);
  if(selected&&left){
    const {x,y}=selected;
    ctx.save();
    ctx.strokeStyle='white';ctx.lineWidth=1.5;ctx.shadowColor='black';ctx.shadowBlur=2;
    ctx.beginPath();ctx.arc(x+.5,y+.5,8,0,Math.PI*2);
    ctx.moveTo(x-13,y+.5);ctx.lineTo(x+13,y+.5);ctx.moveTo(x+.5,y-13);ctx.lineTo(x+.5,y+13);
    ctx.stroke();ctx.restore();
  }
  write('hint',shot?.side_witness&&(left||viewMode===3)?'黄线为本帧测得的侧面 · 另一端待确认':shot?.guide&&left?'虚线是候选面范围 · 红点是近景实测点':shot?.guide&&viewMode===3?'虚线是同帧候选面投影':parcel&&left&&annotate?(box?'绿色为同帧纸盒线框 · 单击测距':shot?.plane?'黄色为实测正面 · 厚度待确认':'等待完整盒面'):shot?.kernel==='desk'&&left?'黄色虚线为本帧双目定位 · 青色角标为片上候选':
        shot?.label==='remeasured'&&(left||viewMode===3)?'绿色为当前帧重测线框':
        shot?.inherited_dimensions&&(left||viewMode===3)?'绿色为当前姿态 · 尺寸沿用参考帧':which==='live'&&shot?.plane&&(left||viewMode===3)?
    (left?'青色为片上候选 · 黄线为同帧平面投影':'黄线为同帧右目投影'):overlay(m,viewMode)?'青色角标为同帧候选 · 单击测距':viewMode===5?'显示全部有效视差码，低置信点不计量':left?
    (shot?.plane?'黄线为平面投影，厚度待观测':box?'绿色为拟合线框，虚线为可见面范围':'左校正坐标 · 单击测距 · 空格定格 / 恢复'):
    '原始及右目图像仅供观察，请在左校正图或深度图点选');
}
const reasonText={
 front_above_lid:'面上纹理超过所选顶边，请检查真实棱线',near_surface:'候选面附近有近景，请检查遮挡',occluded_carton:'轮廓附近有更近的物体，暂不报数',
 too_little_table:'可用桌面不足，请检查光照和取景',weak_rims:'可见边缘不够清楚',
 confirm_target:'正在用下一次独立观测确认目标',weak_contrast:'多个深度假设仍有冲突',
 weak_wall:'竖直侧面证据不足',unresolved_height:'物体与桌面的深度差太小',
 depth_conflict:'当前视差不支持该箱体',flat_or_unverified:'无法排除平面图案',
 desk_unsupported:'无法复核原桌面',no_closed_foreground:'未找到完整的前景轮廓',
 no_located_pose:'缺少可验证的箱体棱线',no_target:'未分离目标',no_component:'未分离目标',
 no_primary_fit:'缺少稳定的支撑面',empty:'画面内未找到目标',clipped_stereo:'边角未完整进入双目视野',
 no_proposal:'未找到完整目标',invalid_location:'当前定位无效',weak_support:'支撑证据不足',
 no_table:'无法区分桌面和目标',no_desk:'未分离支撑面',no_position:'未得到可见面位置',
 no_interior_component:'参考区内没有完整目标',unverified_seed:'缺少第二项几何证据'
};
const explain=k=>reasonText[k]||'当前证据不足';
function placement(s,a){
  if(sub)return;
  const m=s?.m;
  const g=m&&a?.plane?viewGuide(a.plane,m.cam,a.key===m.key?s.p:null):null;
  let cue='',edge='',title='摆位检查',action='让箱体完整入画，桌面四周留白。抬高双目支架并俯拍，让顶面和侧面同时可见。';
  if(!m)action='等待实测画面';
  else if(m.dim)action='原图过暗。请增加漫射光，确认左右镜头无遮挡。';
  else if(a?.label==='remeasured'){
    title='本帧重测三边　#'+m.frame.id;
    edge='参考桌面 #'+a.empty.id;
    action='保持桌面和相机固定。当前帧双目轮廓与原始视差均通过核查。';
    cue='内部深度一致 '+a.depth_proof.agree+' / '+a.depth_proof.trusted+' 点 · '+a.contour_steps+' 次迭代';
  }
  else if(a?.inherited_dimensions){
    title='只跟踪位置　#'+m.frame.id;
    edge='参考 #'+a.source_frame.id;
    action='在原桌面缓慢移动同一包裹。更换物体、底面或机位请停止跟踪，重新测量。';
    cue='左右核实棱线 '+a.verified_lines.join(' / ')+' 条 · 边缘偏差中位 '+num(a.residual_px,2)+' px';
  }else if(a?.box){
    title=(a.support?.selected==='quality'?'同帧复核 #':'已拟合 #')+a.frame.id;
    action='查看原帧上的八角线框，确认棱线与包裹对齐。用第二个角度复核遮挡边。';
    const r=a.box.rig_range_mm;
    if(r<500||r>3000)edge='中心超出 0.5–3 m';
  }else if(a?.kernel==='desk'&&a.surface?.found){
    title='可见区域 #'+a.frame.id;
    action='提取到高于桌面的目标。当前坐标来自可信表面，仍需箱体多面证据才能确定三边。';
    edge=a.proposal_iou===null?'片上未给框':a.proposal_iou<.5?'与片上候选范围有分歧':'与片上候选范围相符';
    cue='可见面距左目约 '+num(a.surface.range_mm,0)+' mm · 完整模型请用静置测量复核';
  }else if(g){
    title='单面 #'+a.frame.id;
    edge='双目最小留边 '+num(g.margin,0)+' px';
    const light=g.top.bright;
    const stripe=light.every(Number.isFinite)?' · 上沿高亮 '+list(light,0)+' %':'';
    cue='假设厚度增加 10 mm，上沿约展开 '+num(g.top.sweep,2)+' px'+stripe;
    if(g.margin<11)action='轮廓紧贴边界。先把箱体移向两目画面中央，保留完整四边。';
    else if(g.range<500)action='可见面距双目约 '+num(g.range,0)+' mm。请后移至 0.5 m 以外，抬高机位俯拍，或分两次测量。';
    else if(g.range>3000)action='可见面超过 3 m。请移近，让目标在两幅图中占据更多像素。';
    else if(light.some(v=>v!==null&&v>20))action='上沿高亮区域较多。避开直射反光，再检查棱线是否能分开。';
    else if(g.best.sweep<1)action='从两目看，厚度方向的投影都很短。请抬高机位向下俯拍，或分两次测量。';
    else if(g.top.sweep<1)action='上沿几乎重叠。请抬高支架向下俯拍，并保持两镜头相对位置不变。';
    else action='请将箱体斜摆露出相邻两面，移开手后静置。仍只有一面时可分两次测量。';
  }
  write('aim',title);write('margin',edge);write('action',action);write('angle',cue);
}
function report(s){
  const m=s.m,c=m.cam,shots=m.shots;
  const tracking=followNow(m),renewed=tracking?.label==='remeasured';
  const parcel=parcelNow(m),b=tracking||parcel||shots.rigid,box=b?.box;
  document.querySelector('.output').classList.toggle('inherited',!!tracking?.inherited_dimensions);
  const a=parcel||box?b:shots.fast?.surface?.found?shots.fast:b?.surface?.found?b:shots.fast||b;
  const plane=box?null:a?.plane, pos=a?.surface;
  placement(s,a);
  write('seq','#'+m.frame.id);
  write('invalid',num(m.invalid,2)+'%');write('trust',num(m.trusted,2)+'%');
  write('skew',num(m.dt,3)+' 行');write('crc',m.counts.crc||0);
  write('fps',num(m.fps,2));write('sensor',num(m.sensor_window_hz,2));
  write('light','平均亮度 '+list(m.luma,0));
  write('locTime',num(m.location_ms,2));write('alertTime',num(m.alert_ms,2));
  write('hostTime',num(a?.host_ms,1));write('modelCost',renewed?'单帧重测耗时':tracking?'单次姿态跟踪':'单次箱体求解');write('fitTime',num(b?.ms,tracking?1:0));
  write('cal','B '+num(c.baseline_mm,3)+' mm　f '+num(c.fx,2)+' px　E'+m.frame.epoch);
  write('severity',['通畅','注意','近距离','数据不足'][m.level]+(paused?' · 定格':''));
  Array.from($('zones').children).forEach((n,i)=>n.className='l'+(m.level===3?3:m.sectors[i]));
  const v=m.nearest;
  write('near',v?'原生最近点 Z '+num(v.z_mm)+' mm　('+v.u+', '+v.v+')':'当前没有原生有效视差');
  const hw=m.hw;
  write('hardware',m.loc_error?'片上定位异常':hw?
    '片上候选 #'+m.frame.id+'　框 ('+hw.x0+', '+hw.y0+') – ('+hw.x1+', '+hw.y1+')　XYZ '+[hw.x_mm,hw.y_mm,hw.z_mm].join(' / ')+' mm':
    '片上未给出完整候选');
  write('posId',a?'#'+a.frame.id:'');
  write('surface',box&&b?.desk_revision?'空桌 #'+b.empty.id+' · 本次视差一致 '+b.depth_proof.agree+' / '+b.depth_proof.trusted+' 点':b?.support?.selected==='quality'?'同帧高可信点重算 · 原始视差通过 '+b.depth_proof.agree+' / '+b.depth_proof.trusted+' 点':b?.engine==='binocular_lines'?'末帧'+({native:'原生',textured:'纹理分区',contrast:'对照分区'}[b.depth_proof.basis])+'视差一致 '+b.depth_proof.agree+' / '+b.depth_proof.trusted+' 点':b?.consensus?'末帧内部视差一致 '+b.depth_proof.agree+' / '+b.depth_proof.trusted+' 点':renewed?'本帧独立复核 '+b.depth_proof.agree+' / '+b.depth_proof.trusted+' 点':tracking?'本帧投影和视差复核通过，沿用参考尺寸':b?.views?'包裹内部视差一致 '+b.depth_proof.agree+' / '+b.depth_proof.trusted+' 点':b?.observations?'按第二面摆位建模，平均公共竖边 '+num(box.dims[2])+' mm':pos?.found?'可见面像素 ('+list(pos.uv,1)+')　XYZ '+list(pos.xyz)+' mm':
        a?explain(pos?.reason||a.reason):'正在检测可见面');
  write('center',box?'箱体中心 XYZ '+list(box.xyz)+' mm':'左相机坐标 X 向右、Y 向下、Z 向前');
  write('fitState',box&&b?.desk_revision?'工位自动':m.desk?.phase==='blocked'?'参照失效':m.desk?.phase==='on'?'等待包裹':b?.support?.selected==='quality'?'同帧复核':b?.engine==='binocular_lines'?'轮廓 · 8 帧':b?.consensus?'8 帧估计':renewed?'本帧重测':tracking?'跟踪 · 尺寸沿用':m.tracking?.phase==='lost'?'跟踪停止':m.tracking?'核对本帧':b?.views?(b.views.length===2?'转角复核':'空桌估计'):b?.observations?'双面估计':box?'几何估计':plane?'单面定位':a?.kernel==='desk'?'区域定位':m.dim?'光线不足':b?'暂不报尺寸':'求解中');
  write('distance',num(box?.rig_range_mm));write('vol',num(box?.volume_cm3/1000,3));
  ['len','wid','hei'].forEach((el,i)=>write(el,num(box?.dims[i])));
  mini(box,box||plane?a.key:'none',plane,!!parcel?.side_witness);
  const tag=plane||a?.kernel==='desk'?a:b;
  const t=tag?'#'+tag.frame.id+' · '+num(tag.age_ms/1000,1)+' 秒前　':'';
  write('modelId',m.errors.rigid&&!plane?'几何求解异常，已停止本次输出':
        box&&b?.desk_revision?t+'工位自动测量 · 待量尺':
        renewed?'三边与体积重测 #'+m.frame.id+' · 初始姿态 #'+tracking.source_frame.id:
        tracking?'尺寸与体积取自 #'+tracking.source_frame.id+' · 当前姿态 #'+m.frame.id:
        a?.kernel==='desk'?t+'区域定位，三边待确认':
        b?.support?.selected==='quality'?t+'原拟合未通过，高可信点重算 · 待量尺':
        b?.consensus?'静置 #'+b.consensus.samples[0].id+' 至 #'+b.frame.id+' · 末帧点读 · 待实物核验':
        b?.views?'空桌 #'+b.empty.id+' · 测量 #'+b.views.map(v=>v.id).join(' 与 #')+' · 待核验':
        b?.observations?'双面 #'+b.observations.map(v=>v.frame.id).join(' 与 #')+' · 相邻面估算':box?t+'同帧模型，待实物核验':plane?t+'仅测得轮廓投影。请转动箱体露出侧面。':b?t+explain(b.reason):'等待完整且静止的目标');
  if(b?.desk_engine==='desk_verified_v2'){
    if(box){
      const proof=b.depth_proof,basis=proof?.basis||'native';
      const label={native:'原生 Q6',textured:'有纹理的 Q6',contrast:'分区比较'}[basis];
      if(!label||!(proof.cells>=4)||!b.associated||b.inherited_dimensions!==false||
         b.accuracy_verified!==false||b.empty.id!==m.desk?.empty?.id||b.desk_revision!==m.desk?.revision||
         !['cal','epoch','generation'].every(k=>b.frame[k]===m.frame[k]&&b.associated_frame?.[k]===b.frame[k]))
        throw Error('desk confirmation');
      const counter=basis==='contrast'?' · '+proof.favored+' / '+proof.windows+' 区过半支持':
        ' · '+proof.agree+' / '+proof.trusted+' 点一致';
      write('surface','空桌 #'+b.empty.id+' · '+label+counter);
      write('modelId','#'+b.frame.id+' · '+(b.fit==='rich'?'双目联合精化':'重新定位')+' · '+label+' · 待量尺');
    }else if(b.reason==='confirm_target'){
      write('fitState','确认目标');write('modelId',explain(b.reason));
    }else if(reasonText[b.reason])write('modelId',explain(b.reason));
  }
  if(parcel){
    write('fitState',box?'纸盒 · 估计':plane?'已找到正面':m.dim?'光线不足':'寻找纸盒');
    write('modelId','#'+m.frame.id+'　'+(box?'本帧估计，待量尺复核':plane?'正面已定位，后沿证据不足':reasonText[parcel.reason]||'未确认完整盒面'));
    if(!box&&!plane&&['occluded_carton','blocked_end'].includes(parcel.reason)){
      write('fitState','遮挡待排除');
      write('aim','轮廓深度冲突');
      write('action','两眼都需要看清纸盒的左右边缘。请移开手或紧靠箱体的物体。');
    }
    if(parcel.guide){
      const h=parcel.guide;
      const zs=h.near.map(([x,y,q])=>{
        const p=point(x,y,s);
        if(p.q!==q||!p.xyz)throw Error('unbound foreground');
        return p.xyz[2];
      }).sort((a,b)=>a-b);
      write('fitState','遮挡待排除');
      write('aim','候选面前有近景');
      write('margin','近景深度约 '+Math.round(zs[zs.length>>1]/10)+' cm');
      write('action','红点标出挡在候选面前的视差样本。请从左校正图检查近物，保持两眼可见箱边。');
      write('modelId','#'+m.frame.id+'　轮廓不完整，三边暂不报数');
      write('surface','同帧平面支持 '+h.agrees+' / '+h.known+' 点');
    }
    if(box&&parcel.proposal==='upright_front'){
      write('modelId','#'+m.frame.id+'　正面与顶面复核 · 待量尺');
      write('surface','同帧 Q6 平面内点 '+parcel.wall.inliers+' · 顶面 '+parcel.checks.lid_fit.tiles+' 区');
    }
    if(box&&parcel.proposal==='upright_votes'){
      write('modelId','#'+m.frame.id+'　'+(parcel.return_face.confirmed?'相邻双面复核':'正面与顶面复核')+' · 待量尺');
      write('surface','同帧 Q6 平面内点 '+parcel.wall.inliers+' · 顶面 '+parcel.support_fit.lid_tiles+' 区');
    }
    if(!box&&!plane&&parcel.reason==='too_little_table'){
      write('fitState','桌面不足');
      write('aim','未确认支撑面');
      write('action','让两眼看见箱底周围的桌面，检查台灯、遮挡和画面亮度。');
    }
    const sides=parcel.edges?.length===2;
    write('modelCost',sides?'本帧双目边界复核':'本帧纸盒求解');
    if(box&&parcel.proposal==='q6_island'&&parcel.island?.accepted===1){
      write('modelId','#'+m.frame.id+'　Q6 区域定位 · 双目复核 · 待量尺');
    }else if(sides&&box)write('modelId','#'+m.frame.id+'　双目侧边复核 · 待量尺');
    if(box&&parcel.proposal==='independent_side'){
      write('modelId','#'+m.frame.id+'　侧棱与顶面复核 · 待量尺');
      write('surface','同帧侧棱 '+parcel.closure.samples+' 点 · 顶面 '+parcel.closure.tiles+' 区');
    }
    if(plane&&parcel.side_witness){
      const p=parcel.side_witness;
      write('fitState','已测侧面');
      write('modelId','#'+m.frame.id+'　侧面跨度 '+num(p.span)+' mm · 高 '+num(p.height)+' mm');
      write('aim',p.opposite.near>4?'另一端有近景':'另一端待确认');
      write('margin','侧面 Q6 支持 '+p.points+' 点');
      write('action','黄线内只测得一个侧面。请让两眼看清另一端，才能确定整箱长宽与体积。');
    }else if(plane){
      write('aim','已识别正面 · 等待厚度');
      write('action','正面已在两眼中定位。本帧未确认完整箱体，三边与体积暂不报数。');
    }
  }
  $('inspect').disabled=!!m.tracking||!(box||pos?.found)||paused;
  write('inspect',renewed?'连续重测中，可按空格定格':tracking?'同帧跟踪中，可按空格定格':box?'查看建模原帧与线框':plane?'查看原帧与单面轮廓':pos?.found?'查看定位原帧与范围':'等待目标定位');
  let tip='';
  if(paused)tip='已定格 #'+m.frame.id+'，画面、坐标与预警为该帧记录。点恢复返回实时流。';
  else if(m.dim)tip='双目原图过暗。请增加照明后再做尺寸核验。';
  else if(m.loc_error)tip='片上定位报告错误。本帧硬件坐标不可用。';
  else if(m.level===3)tip='有效深度点不足，硬件预警状态未知。';
  write('banner',tip);$('banner').hidden=!tip;
}
function status(){
  faceControls();parcelControls();
  write('live',paused?'已定格':online?(document.body.dataset.test?'合成测试':'硬件在线'):'等待输入');
  $('live').className='pill'+(paused?' warn':online?'':' mute');
  write('freeze',paused?'恢复':'定格');$('freeze').disabled=!shown;
  $('none').hidden=!!shown||!!holdSince;
  $('held').hidden=!holdSince;
  if(holdSince){write('live','接收暂停');$('live').className='pill warn';}
}
function erase(keep=false){
  if(paused)return;
  if(keep&&holdSince)return;
  if(keep&&shown){
    // Retain only pixels during a gap. Remove annotations, numbers and picking.
    holdSince=performance.now();
    const old=annotate;
    annotate=false;selected=null;endpoint=null;segment=null;
    if(shown.m.source==='live')draw();
    annotate=old;
    write('hint','等待下一对完整双目图像');write('frameSrc','上一帧 #'+shown.m.frame.id);
  }else{
    holdSince=0;
    for(const c of [...feeds,main])c.getContext('2d').clearRect(0,0,W,H);
  }
  if(shown){
    mini(null,'none');
    for(const k of ['sensor','fps','hz','fitHz','seq','invalid','trust','skew','crc','light','locTime','alertTime',
        'hostTime','fitTime','severity','near','hardware','posId','surface','center','distance','vol','len',
        'wid','hei','modelId','cal'])write(k,'—');
    for (const t of $('zones').children)t.className='';
    placement(null,null);
    document.querySelector('.output').classList.remove('inherited');
    write('modelCost','单次箱体求解');
    write('fitState','无数据');$('inspect').disabled=true;
  }
  online=false;shown=null;selected=null;focus=false;
  // Keep the last wire key across a brief gap. A repeated exposure is not a recovery.
  readings();status();$('banner').hidden=true;
}
function show(s){
  if(endpoint&&s!==endpoint.exposure){endpoint=null;segment=null;selected=null;readings();}
  if(quality===3&&!axial(s.m))quality=1;
  shown=s;online=true;holdSince=0;
  copyImages(s);draw();report(s);status();
  const now=performance.now();
  if(paused||document.hidden){resetRates();return;}
  const current=rates.observe(s,now);
  if(current){
    write('hz',num(current.draw,1));
    write('fitHz',current.fit===null?'—':num(current.fit,1));
  }else{
    write('hz','—');write('fitHz','—');
  }
}
function change(n){
  viewMode=n;
  document.querySelectorAll('nav [data-view]').forEach(b=>b.classList.toggle('on',+b.dataset.view===n));
  if(shown&&sub&&n<4)copyImages(shown);
  draw();
}
function pause(on){
  if(!shown||paused===on)return;
  lockEpoch++;paused=on;resetRates();
  if(!on){
    write('staticNote','');previous='';selected=null;focus=false;erase(true);
  }else{report(shown);status();}
  readings();
}
function centerView(){spinX=-.18;spinY=.18;zoom=1;panX=0;panY=0;draw();}
async function read(path){
  const res=await fetch(path,{cache:'no-store',headers:{'X-OmniStereo':'osc9-v11'},signal:AbortSignal.timeout(1400)});
  if(res.status===204)return undefined;
  if(!res.ok)throw Error('HTTP '+res.status);
  if(!res.headers.get('content-type').startsWith('application/octet-stream'))return null;
  return unpack(res);
}
async function unpack(res){
  const buffer=await res.arrayBuffer();
  const n=new DataView(buffer).getUint32(0,true),m=JSON.parse(new TextDecoder().decode(new Uint8Array(buffer,4,n)));
  const p=new Uint8Array(buffer,4+n);
  const compatible=axial(m)||(!m.confidence_layout&&[92,93,94,95,96,97].includes(m.frame.epoch));
  if(p.length!==7*N||!compatible||!m.frame.cal||m.cam.fx<=0)throw Error('frame metadata');
  if(m.source!=='live'&&m.shots[m.source]?.key!==m.key)throw Error('unaligned snapshot');
  followNow(m);parcelNow(m);
  return {m,p};
}
const wait=ms=>new Promise(resolve=>setTimeout(resolve,ms));
// Start one local read before painting the current exposure. Never build up
// a queue behind a slow renderer. A freeze or mode change invalidates the
// in-flight delivery, including its failure path.
function nextLive(){
  const epoch=lockEpoch,started=performance.now();
  const path='/live?align='+(annotate?1:0)+(cartons?'&carton=1':'')+'&after='+encodeURIComponent(previous);
  return read(path).then(s=>({epoch,started,s}),()=>({epoch,started,failed:true}));
}
async function run(){
  status();
  let pendingRead=null;
  while(true){
    if(paused){await wait(60);continue;}
    const {epoch,started,s,failed}=await (pendingRead||nextLive());
    pendingRead=null;
    if(paused||epoch!==lockEpoch)continue;
    try{
      if(failed)throw Error('live');
      if(s){
        // A suspended tab must not replay an old measurement on wake.
        if(performance.now()-started>=300)continue;
        previous=s.m.key;
        pendingRead=nextLive();
        lastArrival=performance.now();show(s);
      }else if(s===null){if(shown)erase(true);await wait(35);}
    }catch(err){
      if(!paused&&epoch===lockEpoch&&shown)erase(true);
      await wait(120);
    }
  }
}
let firstFace='',firstAt=0,pending=false;
const pairHints={
  busy:'正在处理上一组数据',unavailable:'等待实时输入',missing_frames:'需要连续 8 帧，请静置后重试',
  discontinuity:'这组帧有缺失，请重新采集',moved_surface:'表面不稳定，请放稳并移开手',
  insufficient_views:'需完整看到四边和背景，请改善照明',lost_last_face:'未稳定识别完整矩形面',
  turn_to_front:'请将这一面摆正，尽量居中，让两个镜头都正对它',
  duplicate_view:'这是同一帧，请换相邻面',similar_views:'两次轮廓太相近，无法确认已转到邻面',
  different_base:'请保持同一底面，勿倾斜箱子',different_support:'两次的底部高度不符，请勿抬起箱子',
  height_conflict:'公共竖边长度不一致，请检查两个面是否完整',different_profile:'相机配置或连接已变更，请重新采集',
  expired:'两次采集需间隔 1 秒到 3 分钟，请重试',unknown_capture:'记录已失效，请重新记录第一面',
  clipped_stereo:'有角点超出双目共同视野，请移远',eye_disagreement:'两目轮廓分歧，请调整姿态',
  dim:'照明不足，请补光',not_upright:'需要一个竖直正对相机的侧面',profile_change:'帧不连续，请静置重试'
};
let benchKey='',benchAt=0,canRotate=false;
const benchHints={
  duplicate_view:'两次采集重叠或图像重复。请确认位置已改变并静置。',
  incompatible_parcels:'两次独立测量的三边不相容。请确认同一箱体、底面不变、无遮挡。',
  different_contours:'两个角度的轮廓无法对应，请确认是同一箱体且没有遮挡。',joint_fit_failed:'两个视角无法组成稳定模型，请再换角度。',
  weak_background:'请使用有纹理的桌面，避免反光。',reference_changed:'相机或背景已变化，请重新拍空桌。',
  no_closed_foreground:'未分离到完整物体。',no_supported_pair:'双目未同时找到物体。',ambiguous_pair:'画面里有多个候选，请只保留一个包裹。',
  unregistered_desk:'桌面配准不稳定，请检查光照与纹理。',unconfirmed_planes:'有效视差不足，请调整摆位。',
  did_not_converge:'几何求解未收敛，本次不输出尺寸。',angle_difference:'请原地转动约 30°，不要转满 90°。',
  depth_conflict:'视差与箱体不一致。',partial:'箱体有部分出画。',expired:'空桌参照已过期，请重采。'
};
let autoNotice='';
function autoControls(){
  const desk=shown?.m.desk;
  const active=!!desk&&desk.phase!=='off';
  $('bench').dataset.auto=active?'on':'off';
  $('deskAuto').dataset.busy=active?'1':'0';
  $('deskAuto').disabled=pending||!online||paused||!!shown?.m.tracking||!!(!active&&(benchKey||firstFace));
  write('deskAuto',active?'停止自动测箱':'确认空桌，开始自动测箱');
  if(active){
    for(const id of ['static8','line8','empty','parcel','front','recheck'])$(id).disabled=true;
    const shot=shown.m.shots.rigid;
    const waiting=shot?.reason;
    let hint=shot?.box?'取走后再放下一件。':waiting==='moved_desk'||waiting==='reference_not_global'?
      '机位或照明有变化，请停止后重采空桌。':'请放一件包裹，松手后静置。';
    if(waiting==='confirm_target')hint='正在确认新目标，暂不显示三边。';
    if(desk.phase==='blocked')hint='参照失效。请先停止，再清空桌面重新开始。';
    if(desk.phase==='preparing')hint='核对双目空桌…';
    const mark=desk.phase==='on'?'空桌 #'+desk.empty.id+' · 剩余 '+desk.seconds+' 秒。':'';
    write('deskNote',mark+hint);
  }else write('deskNote',autoNotice||((benchKey||firstFace)?'先清除手动记录，再切换到自动测量。':''));
}
$('deskAuto').onclick=async()=>{
  if(paused||!online||pending)return;
  const end=shown?.m.desk&&shown.m.desk.phase!=='off';
  pending=true;autoNotice=end?'正在清除参照…':'保持桌面清空，正在验证…';
  faceControls();
  try{
    const r=await fetch(end?'/desk_end':'/desk_start',{method:'POST',cache:'no-store',
      headers:{'X-OmniStereo':'osc9-v11'},signal:AbortSignal.timeout(10000)});
    if(!r.ok)throw Error('request');
    const a=await r.json();
    const hints={desk_occupied:'桌上可能还有物体，请清空并露出支撑面。',missing_radiometry:'请先构建计量库再启动。',
      field_trial:'请等 15 秒记录结束。',desk_unavailable:'当前配置没有启用原生计量。',
      following:'请先结束跟踪。',moved_surface:'检测到运动，请退出画面后再试。'};
    autoNotice=a.ok?(end?'已停止，参照已清除。':''):hints[a.why]||benchHints[a.why]||
      '没有可靠的空桌平面。请向下俯拍有纹理的桌面，确认两台相机位置固定。';
  }catch{autoNotice='请求未完成，请核对工作站状态。';}
  finally{pending=false;faceControls();}
};
function benchControls(){
  $('empty').disabled=pending||!online||paused;
  $('parcel').disabled=pending||!online||paused||!benchKey;
  $('recheck').disabled=pending||!online||paused;
  $('recheck').hidden=!canRotate;$('forget').hidden=!benchKey;
  $('forget').disabled=pending;
}
function resetBench(note){
  benchKey='';benchAt=0;canRotate=false;write('benchNote',note);benchControls();
}
async function benchRequest(mode){
  if(pending)return;
  if(mode==='empty')resetBench('');
  if(mode==='parcel')canRotate=false;
  pending=true;faceControls();write('benchNote','正在核对当前观测…');
  const e=lockEpoch;
  try{
    const res=await fetch('/'+mode,{method:'POST',cache:'no-store',
      headers:{'X-OmniStereo':'osc9-v11','X-Observation':benchKey},signal:AbortSignal.timeout(14000)});
    if(!res.ok)throw Error('request');
    if(res.headers.get('content-type').startsWith('application/json')){
      const a=await res.json();
      if(!a.ok){
        if(['unknown_capture','expired','different_profile'].includes(a.why))resetBench('');
        write('benchNote',benchHints[a.why]||pairHints[a.why]||'无法可靠区分桌面和箱体。请调整光照和摆位。');
      }else if(mode==='parcel'&&a.pending_pose){
        canRotate=true;
        write('benchNote','首姿态 #'+a.frame+' 未收敛，未报尺寸。请转动同一个箱体，静置后点同箱复核。');
      }else if(mode==='empty'){
        benchKey=a.token;benchAt=performance.now();
        write('benchNote','空桌 #'+a.frame+' 已记录。请放上包裹，待画面静止后测量。');
      }else resetBench('已清除本次参照和首姿态。');
      return;
    }
    const s=await unpack(res),b=s.m.shots.rigid;
    if(!b?.empty||!b?.views||b.views.at(-1).id!==s.m.frame.id)throw Error('source');
    if(mode==='parcel'){
      canRotate=true;
      write('benchNote','首姿态已定格。可按空格恢复，原地转约 30°，静置后点同箱复核。');
    }else resetBench('两次摆位夹角约 '+num(b.view_change_deg,1)+'°。两次视差和轮廓均已复核。');
    if(e!==lockEpoch||paused)return;
    lockEpoch++;paused=true;selected=null;show(s);change(6);focus=true;centerView();readings();
  }catch(err){write('benchNote','未收到完整结果。请重试。');}
  finally{pending=false;faceControls();}
}
for(const k of ['empty','parcel','recheck','forget'])$(k).onclick=()=>benchRequest(k);
setInterval(()=>{if(!pending&&benchKey&&performance.now()-benchAt>180000)resetBench('参照已过期，请重采。');},1000);
function followControls(){
  const meta=shown?.m,state=meta?.tracking;
  const offer=paused&&meta?.source==='rigid'&&meta.track_offer;
  const disabled=paused&&meta?.source==='rigid'&&meta.cannot_follow;
  $('tracker').hidden=!(state||offer||disabled);
  $('tracking').hidden=!!disabled&&!offer&&!state;
  $('tracking').disabled=pending||!online;
  $('remeasure').hidden=!(offer&&meta.can_remeasure&&!state);
  $('remeasure').disabled=pending||!online;
  if(state){
    for(const id of ['empty','parcel','front','recheck','clear','forget'])$(id).disabled=true;
    const lost=state.phase==='lost';
    write('trackingHint',lost?'本次跟踪已停止。画面、深度或帧序不再连续，请重新测量。':
        (paused?'画面已定格。':'')+(state.mode==='measure'?'每帧重新测量三边，初始姿态来自 #'+state.seed+'。':
          '当前只更新位姿，尺寸和体积沿用 #'+state.seed+'。'));
    write('tracking',lost?'返回独立测量':state.mode==='measure'?'停止重测':'停止跟踪');
  }else if(offer){
    write('trackingHint',meta.can_remeasure?
       '保持同一包裹静止，30 秒内选择。重测会重新拟合三边，位置跟踪沿用本帧尺寸。':
       '需保持同一箱体静止。确认后可在原桌面缓慢平移或转动，沿用此帧尺寸。30 秒内有效。');
    write('tracking','确认同箱，开始跟踪位置');
  }else if(disabled)write('trackingHint','双目棱线或视差不足以连续跟踪此姿态。');
}
$('tracking').onclick=()=>startTrack(false);
$('remeasure').onclick=()=>startTrack(true);
async function startTrack(renew){
  if(pending||!shown)return;
  const m=shown.m,stop=!!m.tracking,e=lockEpoch;
  if(!stop&&!(paused&&m.source==='rigid'&&m.track_offer))return;
  pending=true;faceControls();
  try{
    const res=await fetch(stop?'/unfollow':renew?'/remeasure':'/follow',{method:'POST',cache:'no-store',
      headers:{'X-OmniStereo':'osc9-v11','X-Observation':stop?'':m.track_offer},signal:AbortSignal.timeout(2400)});
    if(!res.ok)throw Error('request');
    const result=await res.json();
    if(!result.ok||(!stop&&(result.seed!==m.frame.id||result.mode!==(renew?'measure':'pose'))))throw Error('stale');
    if(e===lockEpoch){
      if(paused)pause(false);
      else{lockEpoch++;erase();}
    }
  }catch(err){
    if(e===lockEpoch&&paused){
      delete m.track_offer;
      m.cannot_follow=true;
      write('trackingHint','本次请求未确认，请恢复实时画面。');
    }
  }finally{pending=false;faceControls();}
};
function faceControls(){
  benchControls();
  $('static8').disabled=pending||!online||paused||!!shown?.m.tracking;
  $('line8').disabled=$('static8').disabled||shown?.m.desk?.phase==='on';
  $('front').disabled=paused||!online||pending;
  $('clear').hidden=!firstFace;$('clear').disabled=pending;
  write('front',pending?'处理中…':firstFace?'确认同一盒子，记录邻面':'记录第一面');
  followControls();
  autoControls();
}
function forgetFace(note){
  firstFace='';firstAt=0;write('turnNote',note);faceControls();
}
function confirmedOptics(m,b){
  const obs=b.consensus,last=m.frame,samples=obs.samples;
  const same=(a,d)=>['cal','epoch','generation','id','tick','crc'].every(k=>a?.[k]===d[k]);
  const checks=obs.checks;
  const validCheck=(r,j)=>{
    if(!same(r.frame,j?samples[7]:samples[0])||r.exterior?.length!==2||
       !r.exterior.every(e=>e.known>=12&&e.near>=0&&e.near<=4)||!r.solid)return false;
    const v=r.visibility,n=v?.rows,d=r.depth_proof;
    if(!(n>=4&&n<=25&&3*Math.max(v.outside_l,v.outside_r)<n&&
         4*Math.max(v.left,v.right)<n&&v.cross*3<n&&v.interior*10<n*17&&
         d?.cells>=4&&d.trusted>=24&&d.agree>0&&d.agree<=d.trusted))return false;
    if(d.basis==='native')return 2*d.agree>d.trusted&&['point','wall','patches'].includes(r.solid.kind);
    if(d.basis==='textured')return r.solid.kind==='wall'&&2*d.agree>d.trusted&&d.refined?.cells>=4&&
       3*d.refined.agree>=2*d.refined.trusted&&d.spatial?.occupied>=6;
    return d.basis==='contrast'&&d.native_pass===false&&r.solid.kind==='wall'&&d.windows>=12&&
      d.tests?.length===3&&d.tests.every(t=>t.gap>2*t.scatter&&2*t.wins>d.windows);
  };
  return b.engine==='binocular_lines'&&same(b.frame,last)&&same(samples[7],last)&&
    m.source==='rigid'&&b.box.accuracy_verified===false&&m.loc_ok&&!m.loc_error&&!m.dim&&
    b.key===m.key&&obs.optical==='mean_gray'&&obs.peak>=0&&obs.peak<=1&&
    obs.vertex_px>=0&&obs.vertex_px<=2&&obs.disparity_px>=0&&obs.disparity_px<=.5&&
    samples.every((f,i)=>!i||((t)=>t>675000n&&t<1215000n)(
       BigInt.asUintN(64,BigInt(f.tick)-BigInt(samples[i-1].tick))))&&
    obs.delta_mm?.length===3&&obs.delta_mm.every((v,i)=>Number.isFinite(v)&&v>=0&&
      Math.abs(v-Math.abs(obs.last_dims[i]-b.box.dims[i]))<.00001)&&
    obs.independent?.length===2&&obs.independent.every(f=>f.converged===true&&
       f.gains?.length===2&&f.gains.every(g=>g>0))&&checks?.length===3&&checks.every(validCheck)&&
    ['cells','trusted','agree','basis'].every(k=>b.depth_proof[k]===checks[2].depth_proof[k]);
}
$('line8').hidden=document.body.dataset.precision!=='lines';
$('line8').onclick=()=>staticShot(true);
$('static8').onclick=()=>staticShot(false);
async function staticShot(precise){
  if(pending||paused||!online||shown?.m.tracking)return;
  const e=lockEpoch,parcel=!precise&&cartons&&shown?.m.carton_static===true;
  pending=true;faceControls();
  write('staticNote',precise?'请保持静止，正在独立拟合双目轮廓并核对首末帧…':parcel?'正在核对八次曝光的棱线和视差…':'保持静止，正在核对八帧和当前画面…');
  try{
    const headers={'X-OmniStereo':'osc9-v11'};
    if(precise)headers['X-Observation']='lines';
    else if(parcel)headers['X-Observation']='carton';
    const res=await fetch('/static8',{method:'POST',cache:'no-store',headers,signal:AbortSignal.timeout(14000)});
    if(!res.ok)throw Error('static request');
    if(res.headers.get('content-type')?.startsWith('application/json')){
      const a=await res.json();
      const hints={precise_unavailable:'当前工作站未启用轮廓精测。',
        no_paired_proposal:'两眼未找到同一个完整轮廓，请检查背景与遮挡。',
        insufficient_relief:'尚不能分清物体和桌面，暂不报尺寸。',
        flat_or_unverified:'未获得足够立体证据，请露出顶面和侧面。',
        blocked_end:'侧边附近有近物或缺少可信视差，暂不报尺寸。',
        occluded_carton:'盒子附近有遮挡，请检查两眼的画面。',
        moved_surface:'八帧内画面或光照变化较大，请静置重测。',
        plain_support:'桌面纹理不足，可在盒子下垫有字的纸。',
        too_little_table:'双目无法确认桌面，请让底部四周保留桌面。',
        did_not_converge:'两眼轮廓尚未稳定，请换一个角度。',
        discontinuity:'连续帧不完整，请稍后重测。',expired:'测量已超时，请重试。',field_trial:'15 秒记录进行中，请稍后再测。',
        carton_unavailable:'当前工作站没有启用纸盒精测。',missing_last_model:'末帧后沿未确认。请露出顶面和背景，静置重测。',
        few_cartons:'八帧中完整箱体不足六次。请摆稳并露出顶面。',unstable_carton:'棱线位置不稳定，请放稳纸盒。',
        ambiguous_consensus:'八帧中有两种可能的形状，请换个角度。',different_faces:'可见面不一致，请保持纸盒静止。',
        unverified_rear:'后沿缺少末帧视差支持。请露出顶面和背景。',
        following:'请先停止位置跟踪。',locator_error:'片上定位异常，请核对接收状态。'};
      if(e===lockEpoch&&!paused)write('staticNote',hints[a.why]||pairHints[a.why]||benchHints[a.why]||
        '静置测量未能确认三边。请同时露出箱体顶面、侧面和桌面。');
      return;
    }
    const s=await unpack(res),b=s.m.shots.rigid,obs=b?.consensus,g=obs?.samples,end=g?.at(-1),id=s.m.frame;
    if(!b?.box||b.single_frame!==false||b.inherited_dimensions!==false||
       obs?.selection!==(precise?'independent_lines':parcel?'carton_rigid':'q6_only')||g?.length!==8||
       !g.every((r,i)=>r.cal===id.cal&&r.epoch===id.epoch&&r.generation===id.generation&&
          ((id.id-r.id)>>>0)===7-i)||end.tick!==id.tick||end.crc!==id.crc||b.depth_proof?.cells<4||
          !b.depth_proof||b.accuracy_verified!==false)throw Error('unaligned snapshot');
    if(precise&&!confirmedOptics(s.m,b))throw Error('invalid line support');
    if(parcel){
      const ix=obs.indices;
      if(b.engine!=='carton_rigid'||!Array.isArray(ix)||ix.length<6||ix.at(-1)!==7||
          obs.independent!==ix.length||!ix.every((k,i)=>Number.isInteger(k)&&k>=0&&(!i||k>ix[i-1]))||
          !(obs.selected_proof?.cells>=4)||!(b.lid?.rear_cells>=2)||
          !Array.isArray(obs.span_mm)||obs.span_mm.length!==3||!obs.span_mm.every(d=>Number.isFinite(d)&&d>=0))
          throw Error('invalid carton votes');
    }
    if(e!==lockEpoch||paused||!online||shown?.m.tracking)return;
    lockEpoch++;paused=true;selected=null;show(s);change(6);focus=true;centerView();readings();
    const review=b.reason||b.checks?.length?'边缘或稳定性有限，建议用空桌或另一姿态复核。':'请检查八角线框。';
    write('staticNote',precise?'首末帧视差通过。独立末帧与八帧估计相差 '+list(obs.delta_mm,2)+
      ' mm，仅反映重复性。':parcel?obs.independent+' / 8 帧一致，跨度 '+num(obs.capture_ms,0)+' ms。长宽高极差 '+
      list(obs.span_mm,1)+' mm，仅反映重复性。':'采集跨度 '+num(obs.capture_ms,0)+' ms，使用 '+
      obs.retained.toLocaleString('zh-CN')+' 个一致点。'+review);
  }catch(err){
    if(e===lockEpoch&&!paused)write('staticNote','未收到同一组曝光对应的完整结果。');
  }finally{pending=false;faceControls();}
};
async function pairRequest(mode){
  if(pending)return;
  pending=true;faceControls();
  const e=lockEpoch;
  try{
    const res=await fetch('/'+mode,{method:'POST',cache:'no-store',
      headers:{'X-OmniStereo':'osc9-v11','X-Observation':firstFace},signal:AbortSignal.timeout(12000)});
    if(!res.ok)throw Error('pair failed');
    if(res.headers.get('content-type').startsWith('application/json')){
      const reply=await res.json();
      if(!reply.ok){
        if(['unknown_capture','expired','different_profile'].includes(reply.why))forgetFace('');
        write('turnNote',pairHints[reply.why]||'未能确认，请重新摆好同一盒子后再试。');
      }else if(mode==='clear')forgetFace('已清除第一面');
      else{
        firstFace=reply.token;firstAt=performance.now();
        write('turnNote','第一面 #'+reply.frame+' 已记录。原地转 90°，同一底面，邻面正对镜头，静置后确认。');
      }
      return;
    }
    const s=await unpack(res);
    if(!s.m.shots.rigid?.observations||s.m.shots.rigid.single_frame!==false)throw Error('unlinked');
    forgetFace('双面估计已定格。隐藏轮廓由相邻面推算，非单帧实测。');
    if(e!==lockEpoch||paused)return;
    lockEpoch++;paused=true;selected=null;show(s);change(6);focus=true;centerView();readings();
  }catch(err){write('turnNote','未收到完整回复，请重试。');}
  finally{pending=false;faceControls();}
}
$('front').onclick=()=>pairRequest(firstFace?'adjacent':'front');
$('clear').onclick=()=>pairRequest('clear');
setInterval(()=>{
  if(!pending&&firstFace&&performance.now()-firstAt>180000)forgetFace('已过 3 分钟，请重录。');
},1000);
$('inspect').onclick=async()=>{
  if(paused||!shown)return;
  const e=lockEpoch;
  if(parcelNow(shown.m)){
    pause(true);change(2);return;
  }
  const {rigid:b,fast:a}=shown.m.shots;
  const which=(b?.box||(!a?.surface?.found&&b?.surface?.found))?'rigid':'fast';
  try{
    const s=await read('/'+which);
    if(e!==lockEpoch||paused)return;
    if(s){
      lockEpoch++;paused=true;selected=null;
      show(s);
      if(s.m.shots.rigid?.desk_revision&&s.m.shots.rigid.box){
        change(6);focus=true;centerView();
      }else change(2);
      readings();
    }
  }catch(err){if(!paused)erase();}
};
$('freeze').onclick=()=>pause(!paused);
$('quality').onclick=()=>{
  if(![4,6].includes(viewMode)||!shown)return;
  quality=(quality+1)%(axial(shown.m)?masks.length:3);draw();readings();
};
$('palette').onclick=()=>{palette=(palette+1)%palettes.length;if(shown)lut(shown.m.cam);draw();};
$('gain').onclick=()=>{exposure=(exposure+1)%3;write('gain',['原始亮度','显示增亮','暗部增强'][exposure]);if(shown)copyImages(shown);draw();};
$('reset').onclick=centerView;
$('isolate').onclick=()=>{focus=!focus;centerView();};
function parcelControls(){
  const multi=cartons&&(shown?.m.carton_static===true||shown?.m.shots?.rigid?.engine==='carton_rigid');
  write('static8',multi?'纸盒静置精测 · 8 帧':'静置测量 · 8 帧');
  $('static8').title=multi?'至少六次独立的纸盒测量一致，末帧必须通过。点云与读数使用原始末帧。':'不需空桌。保留末帧图像，按连续八帧硬件视差一致性测量。';
  $('cartonMode').setAttribute('aria-pressed',String(cartons));
  $('cartonMode').classList.toggle('on',cartons);
  $('cartonMode').disabled=paused||pending;
}
$('cartonMode').onclick=()=>{
  if(paused||pending)return;
  cartons=!cartons;lockEpoch++;previous='';resetRates();parcelControls();
};
$('pop').onclick=()=>window.open('/?cloud&carton='+(cartons?1:0),'_blank','noopener');
document.querySelectorAll('[data-view]').forEach(b=>b.onclick=()=>change(+b.dataset.view));
main.addEventListener('pointerdown',e=>{
  if(!shown)return;
  if(viewMode===6){
    drag={x:e.clientX,y:e.clientY,key:e.pointerId};main.setPointerCapture(e.pointerId);return;
  }
  if(![2,4,5].includes(viewMode))return;
  const r=main.getBoundingClientRect(),x=Math.floor(W*(e.clientX-r.left)/r.width),y=Math.floor(H*(e.clientY-r.top)/r.height);
  if(x<0||x>=W||y<0||y>=H)return;
  if(!paused)pause(true);selected=point(x,y,shown);readings();draw();
});
main.addEventListener('pointermove',e=>{
  if(!drag||viewMode!==6)return;
  const dx=e.clientX-drag.x,dy=e.clientY-drag.y;
  if(e.shiftKey){panX+=dx;panY+=dy;}
  else{spinY+=dx*.008;spinX+=dy*.008;}
  drag.x=e.clientX;drag.y=e.clientY;draw();
});
for(const name of ['pointerup','pointercancel','lostpointercapture'])main.addEventListener(name,()=>drag=null);
main.addEventListener('wheel',e=>{
  if(viewMode!==6)return;
  e.preventDefault();zoom=Math.min(14,Math.max(.09,zoom*Math.exp(-e.deltaY*.0012)));draw();
},{passive:false});
document.addEventListener('keydown',e=>{
  if(e.repeat||e.altKey||e.ctrlKey||e.metaKey)return;
  if(e.code==='Space'){e.preventDefault();pause(!paused);}
  if(e.key==='Escape')pause(false);
  if('1234'.includes(e.key))change([4,5,2,6][+e.key-1]);
});
setInterval(()=>{
  if(paused)return;
  const now=performance.now();
  if(online&&now-lastArrival>430)erase(true);
  if(holdSince&&now-holdSince>4000)erase();
},90);
change(viewMode);run();
