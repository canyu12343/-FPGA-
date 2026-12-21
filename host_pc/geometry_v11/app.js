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
let palette=0, exposure=0, viewMode=sub?6:4, paused=false, lockEpoch=0;
let shown=null, online=false, previous='', lastArrival=0, focus=false, selected=null;
let spinX=-.18,spinY=.18,zoom=1,drag=null,panX=0,panY=0, lastCam='';
let frames=[],lastModelKey='',lastShown=0;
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
function zmm(q,c){return c.fx*c.baseline_mm/(q/64-c.d_cx);}
function xyz(x,y,q,c){
  const z=zmm(q,c);
  return [(x-c.cx)*z/c.fx,(y-c.cy)*z/c.fy,z];
}
function point(x,y,s){
  const i=7*(y*W+x),p=s.p,q=p[i+4]+256*p[i+5],c=p[i+6],cal=s.m.cam;
  return {x,y,q,c,xyz:trustworthy(q,c)?xyz(x,y,q,cal):null};
}
function readings(){
  const a=selected;
  write('pixel',a?'('+a.x+', '+a.y+')  #'+shown.m.frame.id:'左校正坐标');
  write('d',a&&a.q>0&&a.q<6144?num(a.q/64,3):'—');
  write('z',a&&a.xyz?num(a.xyz[2]):'—');
  write('clickXYZ',a?(a.xyz?'XYZ  '+list(a.xyz)+' mm':'无可信深度，不补点'):'仅使用当前像素的原始 Q6');
  write('guide',a?'Q6  '+a.q+'　置信标志 0x'+a.c.toString(16).padStart(2,'0'):'在深度图或左校正图点选，可锁定当前帧。');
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
function mini(box,key){
  if(key===lastModelKey)return;
  lastModelKey=key;
  const canvas=$('model'),c=canvas.getContext('2d');
  c.clearRect(0,0,canvas.width,canvas.height);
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
      if(!trustworthy(q,p[j+6]))continue;
      const t=zmm(q,cal);
      if(t>4500)continue;
      const x=(u-cal.cx)*t/cal.fx-ox,y=(v-cal.cy)*t/cal.fy-oy,z=t-oz;
      if(crop&&(Math.abs(x)>radius*.9||Math.abs(y)>radius*.9||Math.abs(z)>radius*.9))continue;
      const a=ca*x+sa*z,b=ca*z-sa*x,dy=cb*y-sb*b,dz=sb*y+cb*b;
      const i=Math.round(cx+scale*a),k=Math.round(cy+scale*dy);
      if(i<0||i>=W-1||k<0||k>=H-1)continue;
      const m=i+k*W;
      if(zbuf[m]<=dz)continue;
      zbuf[m]=dz;pts++;
      heat[m]=heat[m+1]=heat[m+W]=heat[m+W+1]=depth[q];
    }
  }
  ctx.putImageData(view,0,0);
  if(box)wire(ctx,box.corners.map(([x,y,z])=>{
    x-=ox;y-=oy;z-=oz;
    return [cx+scale*(ca*x+sa*z),cy+scale*(cb*y-sb*(ca*z-sa*x))];
  }));
  ctx.fillStyle='#afcbdf';ctx.font='12px Consolas';
  const mm=Math.pow(10,Math.floor(Math.log10(110/scale)));
  ctx.fillRect(20,455,mm*scale,2);
  ctx.fillText(num(mm,mm<1?1:0)+' mm',20,449);
  write('hint','拖动旋转 · 滚轮缩放 · Shift 平移　采样 '+step+' px');
}
function draw(){
  const s=shown;if(!s)return;
  const m=s.m, which=m.source;
  const shot=which==='rigid'||which==='fast'?m.shots[which]:null;
  const box=shot?.box;
  write('mode',names[viewMode]);
  write('frameSrc',(which==='live'?'':'求解原帧 ')+'#'+m.frame.id);
  $('main').classList.toggle('orbit',viewMode===6);
  $('reset').hidden=$('isolate').hidden=viewMode!==6;
  $('isolate').disabled=!box&&!shot?.surface?.found;
  $('isolate').classList.toggle('on',focus);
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
      for(let i=0,j=4;i<N;i++,j+=7){
        const q=p[j]|p[j+1]<<8;heat[i]=trustworthy(q,p[j+2])?depth[q]:bg;
      }
    }
    ctx.putImageData(view,0,0);
  }
  const left=[2,4,5].includes(viewMode);
  if(box&&(left||viewMode===3))wire(ctx,viewMode===3?box.right:box.left);
  if(shot?.surface?.found&&left){
    const [x,y,x1,y1]=shot.surface.roi;
    ctx.save();ctx.strokeStyle='#ffd878';ctx.setLineDash([5,4]);
    ctx.strokeRect(x,y,x1-x,y1-y);
    ctx.restore();
  }
  if(selected&&left){
    const {x,y}=selected;
    ctx.save();
    ctx.strokeStyle='white';ctx.lineWidth=1.5;ctx.shadowColor='black';ctx.shadowBlur=2;
    ctx.beginPath();ctx.arc(x+.5,y+.5,8,0,Math.PI*2);
    ctx.moveTo(x-13,y+.5);ctx.lineTo(x+13,y+.5);ctx.moveTo(x+.5,y-13);ctx.lineTo(x+.5,y+13);
    ctx.stroke();ctx.restore();
  }
  write('hint',viewMode===5?'显示全部有效视差码，低置信点不计量':left?
    (box?'绿色为拟合线框，虚线为可见面范围':'左校正坐标 · 单击测距 · 空格定格 / 恢复'):
    '原始及右目图像仅供观察，请在左校正图或深度图点选');
}
const reasonText={
 no_located_pose:'缺少可验证的箱体棱线',no_target:'未分离目标',no_component:'未分离目标',
 no_primary_fit:'缺少稳定的支撑面',empty:'画面内未找到目标',clipped_stereo:'边角未完整进入双目视野',
 no_proposal:'未找到完整目标',invalid_location:'当前定位无效',weak_support:'支撑证据不足',
 no_table:'无法区分桌面和目标',no_desk:'未分离支撑面',no_position:'未得到可见面位置',
 no_interior_component:'参考区内没有完整目标',unverified_seed:'缺少第二项几何证据'
};
const explain=k=>reasonText[k]||'当前证据不足';
function report(s){
  const m=s.m,c=m.cam,shots=m.shots;
  const a=shots.fast||shots.rigid, pos=a?.surface, b=shots.rigid, box=b?.box;
  write('seq','#'+m.frame.id);
  write('invalid',num(m.invalid,2)+'%');write('trust',num(m.trusted,2)+'%');
  write('skew',num(m.dt,3)+' 行');write('crc',m.counts.crc||0);
  write('fps',num(m.fps,2));write('sensor',num(m.sensor_window_hz,2));
  write('light','平均亮度 '+list(m.luma,0));
  write('locTime',num(m.location_ms,2));write('alertTime',num(m.alert_ms,2));
  write('hostTime',num(a?.host_ms,1));write('fitTime',num(b?.ms,0));
  write('cal','B '+num(c.baseline_mm,3)+' mm　f '+num(c.fx,2)+' px　E'+m.frame.epoch);
  write('severity',['通畅','注意','近距离','数据不足'][m.level]+(paused?' · 定格':''));
  Array.from($('zones').children).forEach((n,i)=>n.className='l'+(m.level===3?3:m.sectors[i]));
  const v=m.nearest;
  write('near',v?'最近可信像素 Z '+num(v.z_mm)+' mm　('+v.u+', '+v.v+')':'当前没有可信视差');
  const hw=m.hw;
  write('hardware',m.loc_error?'片上定位异常':hw?
    '片上候选 #'+m.frame.id+'　框 ('+hw.x0+', '+hw.y0+') – ('+hw.x1+', '+hw.y1+')　XYZ '+[hw.x_mm,hw.y_mm,hw.z_mm].join(' / ')+' mm':
    '片上未给出完整候选');
  write('posId',a?'#'+a.frame.id:'');
  write('surface',pos?.found?'可见面像素 ('+list(pos.uv,1)+')　XYZ '+list(pos.xyz)+' mm':
        a?explain(pos?.reason||a.reason):'正在检测可见面');
  write('center',box?'箱体中心 XYZ '+list(box.xyz)+' mm':'左相机坐标 X 向右、Y 向下、Z 向前');
  write('fitState',box?'几何估计':m.dim?'光线不足':b?'暂不报尺寸':'求解中');
  write('distance',num(box?.rig_range_mm));write('vol',num(box?.volume_cm3/1000,3));
  ['len','wid','hei'].forEach((el,i)=>write(el,num(box?.dims[i])));
  mini(box,box?b.key:'none');
  const t=b?'#'+b.frame.id+' · '+num(b.age_ms/1000,1)+' 秒前　':'';
  write('modelId',m.errors.rigid?'几何求解异常，已停止本次输出':
        box?t+'同帧模型，待实物核验':b?t+explain(b.reason):'等待完整且静止的目标');
  $('inspect').disabled=!(box||pos?.found)||paused;
  write('inspect',box?'查看建模原帧与线框':pos?.found?'查看定位原帧与范围':'等待目标定位');
  let tip='';
  if(paused)tip='已定格 #'+m.frame.id+'，画面、坐标与预警为该帧记录。点恢复返回实时流。';
  else if(m.dim)tip='双目原图过暗。请增加照明后再做尺寸核验。';
  else if(m.loc_error)tip='片上定位报告错误。本帧硬件坐标不可用。';
  else if(m.level===3)tip='有效深度点不足，硬件预警状态未知。';
  write('banner',tip);$('banner').hidden=!tip;
}
function status(){
  write('live',paused?'已定格':online?(document.body.dataset.test?'合成测试':'硬件在线'):'等待输入');
  $('live').className='pill'+(paused?' warn':online?'':' mute');
  write('freeze',paused?'恢复':'定格');$('freeze').disabled=!shown;
  $('none').hidden=!!shown;
}
function erase(){
  if(paused)return;
  if(shown){
    for (const c of [...feeds,main])c.getContext('2d').clearRect(0,0,W,H);
    mini(null,'none');
    for(const k of ['sensor','fps','hz','seq','invalid','trust','skew','crc','light','locTime','alertTime',
        'hostTime','fitTime','severity','near','hardware','posId','surface','center','distance','vol','len',
        'wid','hei','modelId','cal'])write(k,'—');
    for (const t of $('zones').children)t.className='';
    write('fitState','无数据');$('inspect').disabled=true;
  }
  online=false;shown=null;previous='';selected=null;frames=[];focus=false;
  readings();status();$('banner').hidden=true;
}
function show(s){
  shown=s;online=true;
  copyImages(s);draw();report(s);status();
  const now=performance.now();
  if(!paused){
    if(!lastShown||now-lastShown>1000)frames=[];
    lastShown=now;frames.push(now);if(frames.length>45)frames.shift();
    write('hz',frames.length>1?num((frames.length-1)*1000/(now-frames[0])):'—');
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
  lockEpoch++;paused=on;
  if(!on){
    selected=null;focus=false;erase();
  }else{report(shown);status();}
  readings();
}
function centerView(){spinX=-.18;spinY=.18;zoom=1;panX=0;panY=0;draw();}
async function read(path){
  const res=await fetch(path,{cache:'no-store',headers:{'X-OmniStereo':'E92'},signal:AbortSignal.timeout(1400)});
  if(res.status===204)return undefined;
  if(!res.ok)throw Error('HTTP '+res.status);
  if(!res.headers.get('content-type').startsWith('application/octet-stream'))return null;
  const buffer=await res.arrayBuffer();
  const n=new DataView(buffer).getUint32(0,true),m=JSON.parse(new TextDecoder().decode(new Uint8Array(buffer,4,n)));
  const p=new Uint8Array(buffer,4+n);
  if(p.length!==7*N||m.frame.epoch!==92||!m.frame.cal||m.cam.fx<=0)throw Error('frame metadata');
  if(m.source!=='live'&&m.shots[m.source]?.key!==m.key)throw Error('unaligned snapshot');
  return {m,p};
}
const wait=ms=>new Promise(resolve=>setTimeout(resolve,ms));
async function run(){
  status();
  while(true){
    if(paused){await wait(60);continue;}
    const e=lockEpoch;
    try{
      const s=await read('/live?after='+encodeURIComponent(previous));
      if(paused||e!==lockEpoch)continue;
      if(s){
        previous=s.m.key;
        lastArrival=performance.now();show(s);
      }else if(s===null){erase();await wait(115);}
    }catch(err){
      if(!paused&&e===lockEpoch)erase();
      await wait(400);
    }
  }
}
$('inspect').onclick=async()=>{
  if(paused||!shown)return;
  const e=lockEpoch;
  const which=shown.m.shots.rigid?.box?'rigid':'fast';
  try{
    const s=await read('/'+which);
    if(e!==lockEpoch||paused)return;
    if(s){
      lockEpoch++;paused=true;selected=null;
      show(s);change(2);readings();
    }
  }catch(err){if(!paused)erase();}
};
$('freeze').onclick=()=>pause(!paused);
$('palette').onclick=()=>{palette=(palette+1)%palettes.length;if(shown)lut(shown.m.cam);draw();};
$('gain').onclick=()=>{exposure=(exposure+1)%3;write('gain',['原始亮度','显示增亮','暗部增强'][exposure]);if(shown)copyImages(shown);draw();};
$('reset').onclick=centerView;
$('isolate').onclick=()=>{focus=!focus;centerView();};
$('pop').onclick=()=>window.open('/?cloud','_blank','noopener');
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
setInterval(()=>{if(!paused&&online&&performance.now()-lastArrival>430)erase();},90);
change(viewMode);run();
