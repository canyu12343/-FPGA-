'use strict';
// Operator-only measurements. No changes to live results or recorded scores.
window.LocalRuler=(()=>{
 const $=id=>document.getElementById(id), txt=(id,value)=>{$(id).textContent=value};
 const root=$('ruler'),canvas=$('ruImage'),chart=$('ruShape');
 const aqua='#70f3dd',gold='#ffd17d',blue='#8cc6ff',white='#f1f7ff';
 const ink=[gold,aqua,blue,'#ffa994'];
 const labels={corner:['箱角','邻点','邻点','竖边'],face:['左上','右上','右下','左下']};
 const guide={
  corner:['点一个能同时看见三条棱的箱角。优先选顶面靠近镜头的一角。',
    '沿第一条箱底或箱顶的棱，点它的另一端。不要点竖边。',
    '回到 1 号点，沿与第 2 点不同的另一条底棱或顶棱，点它的另一端。',
    '从 1 号点沿竖直棱找到另一端。1 号在箱顶就点箱底，在箱底就点箱顶。',
    '确认三条线都从同一个点出发，且贴着真实棱线。拖动点可修改，方向键可微调。'],
  face:['点矩形的左上角。只量这个可见矩形，包含印刷图案的边框也可以。',
    '沿矩形上沿点右上角。','沿矩形右边点右下角。','点左下角，四点围成同一个平面内的矩形。',
    '四条线应围住同一矩形。拖动点可修改，方向键可微调。不会估计厚度。']};
 const reason={
  missing_frames:'没有收齐连续 8 帧。请检查网口和主机负载后重新取景。',discontinuity:'帧序有间断，请重新取景。',
  poor_signal:'光线太暗，请补光后重新取景。',moved_surface:'8 秒内未等到静止画面。请保持箱子、镜头和背景不动，再取景。',
  guide_pixels:'角点靠近画面外沿。请保留一圈背景。',guide_expired:'选定帧已过期或采集发生变化。请重新取景。',
  guide_no_hint:'没有可靠的自动建议，请手动点四个位置。',guide_vertical:'第四点要在第一点的竖直棱上。',
  guide_short:'两点太近，靠近目标或换一个更清楚的角度。',guide_arms:'第一点需要连着三条可分辨的边。',
  guide_order:'请按左上、右上、右下、左下的顺序点。',guide_floor_crossing:'无法同时解释四点与支撑面，检查竖边。',
  guide_two_planes:'缺相邻面的原生深度。请多露出一面，或选择量面内矩形。',
  guide_alignment:'四点与正交关系不符，请按顺序重新点。',guide_moved:'两眼找到的棱线离所选位置太远。请重新点角点。',
  guide_unconfirmed_edges:'双眼没有确认足够的棱线，请选更清楚的角。',guide_sheet:'一个平面也能解释这些深度，请勿据此读厚度。',
  guide_unstable:'连续曝光或最后一帧未证实所选平面。',guide_not_flat:'所选区域有层次或遮挡，请核对四角。',
  guide_limit:'模型对选点过于敏感，请靠近目标再测。',guide_clipped:'物体需要完整出现在两眼画面中。',
  closer_border:'有更近的物体紧贴选区，可能遮住真实边界。请移开遮挡后重试。',
  guide_checksum:'曝光身份或整帧校验不符，已撤下结果。请重新取景。',
  guide_format:'返回值缺少本次测量证据，已撤下结果。请重新核对。',
  guide_unverified:'连续画面不足，请重新取景。',nearer_layer:'选区内有更近的遮挡物，请核对取景。',
  unpaired_border:'左右两眼无法同时确认矩形边缘，请调整拍摄角度。',
  guide_quarters:'平面上的有效点分布不完整。',guide_plane_sigma:'平面深度噪声太大。',guide_sparse_rectangle:'有效深度太少。',
  weak_optical_border:'没有找到足够清楚的双目边界。',ambiguous_border:'有两条边相互竞争，请避开附近的文字或细线。',
  busy:'正在处理另一组，请稍后重试。',guide_archive:'回放原帧还没就绪。',guide_offline:'硬件未连接。'};
 const clamp=(x,a,b)=>Math.max(a,Math.min(b,x));
 const tag=document.createElement('canvas');tag.width=640;tag.height=480;
 const table=new Uint32Array(256);
 for(let i=0;i<256;i++){let n=i;for(let j=0;j<8;j++)n=(n>>>1)^((n&1)?0xedb88320:0);table[i]=n}
 const checksum=buf=>{let n=-1;for(let i=0;i<buf.length;i++)n=table[(n^buf[i])&255]^(n>>>8);return (~n)>>>0};
 const mask='#0a121c', pair=[0,1,2,3];
 const boxEdges=[];
 for(let i=0;i<8;i++)for(const flag of [1,2,4])if(!(i&flag))boxEdges.push([i,i+flag]);
 const faceEdges=[[0,1],[1,2],[2,3],[3,0]];
 function path(g,a,b,c,w,dash=[]){
   g.strokeStyle=c;g.lineWidth=w;g.setLineDash(dash);
   g.beginPath();g.moveTo(...a);g.lineTo(...b);g.stroke();g.setLineDash([]);
 }
 function dot(g,x,y,index,big=false){
   g.fillStyle=ink[index];g.strokeStyle=mask;g.lineWidth=1.4;
   g.beginPath();g.arc(x,y,big?11:9,0,2*Math.PI);g.fill();g.stroke();
   g.fillStyle='#091728';g.textAlign='center';g.textBaseline='middle';
   g.font='bold 12px Consolas,monospace';g.fillText(String(index+1),x,y+.5);
 }
 let serial=0,kind='corner',marks=[],picked=0,current=null,job=false,drag=-1,hover=null;
 let measured=null,flip=false,read=null,closeAction=null,source=null,timer=null,deadline=0;
 let yaw=-.5,pitch=.34,rotation=null;
 const clearLayer=()=>tag.getContext('2d').clearRect(0,0,640,480);
 function note(t,warn=false){
   $('ruPrompt').dataset.note=warn?'warn':'ok';txt('ruPrompt',t);
 }
 function background(){
   if(!current){clearLayer();return}
   const raw=current.raw,ctx=tag.getContext('2d'),rgba=ctx.createImageData(640,480);
   for(let k=flip?3:2,i=0;k<raw.length;k+=7,i+=4){
     rgba.data[i]=rgba.data[i+1]=rgba.data[i+2]=raw[k];rgba.data[i+3]=255;
   }
   ctx.putImageData(rgba,0,0);
 }
 function draw(){
   const g=canvas.getContext('2d');g.setTransform(2,0,0,2,0,0);
   g.fillStyle=mask;g.fillRect(0,0,640,480);
   if(!current)return;
   g.drawImage(tag,0,0);g.lineJoin='round';g.lineCap='round';
   const address=a=>a.map(x=>x+.5);
   if(measured){
     const p=measured[flip?'right':'left'].map(address);
     const edges=kind==='face'?faceEdges:boxEdges;
     edges.forEach(([i,j],z)=>{
       const visible=kind==='face'||measured.visible.includes(z);
       if(visible)path(g,p[i],p[j],'#031428b0',3.7);
       path(g,p[i],p[j],visible?aqua:'#cee6faac',visible?1.8:1.15,visible?[]:[5,5]);
     });
   }
   if(!flip){
     for(let k=1;k<marks.length;k++){
       const a=kind==='corner'?0:k-1;
       path(g,address(marks[a]),address(marks[k]),gold,1.5,[4,3]);
     }
     if(kind==='face'&&marks.length===4)path(g,address(marks[3]),address(marks[0]),gold,1.5,[4,3]);
     marks.forEach((p,i)=>{
       const [x,y]=address(p),dx=x<320?-16:16,dy=y<240?-16:16;
       g.fillStyle=ink[i];g.strokeStyle=mask;g.lineWidth=1.3;
       g.beginPath();g.arc(x,y,3.,0,Math.PI*2);g.fill();g.stroke();
       if(!measured||picked===i||hover){
         const u=clamp(x+dx,12,627),v=clamp(y+dy,12,467);
         path(g,[x,y],[u,v],ink[i],1);dot(g,u,v,i,picked===i);
       }
     });
   }
   if(hover&&!flip&&!job){
     const [x,y]=address(hover),a=x<320?552:88,b=y<240?388:92;
     g.strokeStyle=white;g.lineWidth=1.4;g.fillStyle=mask;
     g.beginPath();g.arc(a,b,66,0,Math.PI*2);g.fill();g.stroke();
     g.save();g.clip();g.imageSmoothingEnabled=false;
     g.drawImage(tag,x-16.5,y-16.5,33,33,a-66,b-66,132,132);
     for(const d of [-1,1]){
       path(g,[a+d*5,b],[a+d*21,b],aqua,1.45);
       path(g,[a,b+d*5],[a,b+d*21],aqua,1.45);
     }
     g.restore();
   }
 }
 function drawModel(){
   const g=chart.getContext('2d');g.setTransform(2,0,0,2,0,0);g.clearRect(0,0,320,162);
   g.lineCap='round';g.lineJoin='round';
   chart.dataset.orbit=String(!!measured);
   if(!measured){
     const p=kind==='corner'?[[154,67],[62,39],[212,32],[154,132],[121,13],[62,104],[212,97]]:
       [[57,23],[263,23],[263,134],[57,134]];
     const segments=kind==='corner'?[[0,1],[0,2],[0,3],[1,4],[2,4],[1,5],[5,3],[2,6],[6,3]]:faceEdges;
     if(kind==='corner'){
       for(const [face,shade] of [[[0,1,4,2],'#20445a'],[[0,2,6,3],'#153043'],[[0,1,5,3],'#1f394a']]){
          g.fillStyle=shade;g.beginPath();for(const k of face)g.lineTo(...p[k]);g.fill();
       }
     }
     segments.forEach(([i,j],k)=>path(g,p[i],p[j],k<(kind==='corner'?3:4)?ink[j]:'#467189',1.7));
     pair.forEach(i=>dot(g,...p[i],i,i===marks.length));return;
   }
   const pts=measured.corners;
   const center=measured.xyz;
   const maxR=Math.max(1,...pts.map(a=>Math.hypot(...a.map((n,i)=>n-center[i]))));
   const rot=pts.map(a=>{
     const [x,y,z]=a.map((n,i)=>(n-center[i])*71/maxR);
     const u=x*Math.cos(yaw)+z*Math.sin(yaw),v=z*Math.cos(yaw)-x*Math.sin(yaw);
     return [160+u,80+y*Math.cos(pitch)-v*Math.sin(pitch),y*Math.sin(pitch)+v*Math.cos(pitch)];
   });
   const faces=kind==='face'?[[0,1,2,3]]:[[0,2,6,4],[1,3,7,5],[0,1,5,4],[2,3,7,6],[0,1,3,2],[4,5,7,6]];
   const mean=indices=>indices.reduce((s,k)=>s+rot[k][2],0)/indices.length;
   const p=rot.map(u=>u.slice(0,2));
   const foreground=new Set();
   for(const d of [...faces].sort((a,b)=>mean(b)-mean(a))){
     if(mean(d)>0.01&&faces.length>1)continue;
     g.fillStyle=['#295572','#28726d','#205072','#22517b','#24415b','#214263'][faces.indexOf(d)];
     g.beginPath();
     d.forEach((i,a)=>{
        g.lineTo(...p[i]);
        const j=d[(a+1)%4];foreground.add(Math.min(i,j)*8+Math.max(i,j));
     });g.closePath();g.fill();
   }
   (kind==='face'?faceEdges:boxEdges).forEach(([a,b])=>{
     const near=foreground.has(Math.min(a,b)*8+Math.max(a,b));
     path(g,p[a],p[b],near?aqua:'#b1cbde94',near?1.5:1,near?[]:[4,5]);
   });
   g.font='12px "Segoe UI",sans-serif';g.fillStyle='#a8bfd4';g.textAlign='left';g.textBaseline='bottom';
   g.fillText('拖动旋转',9,155);
 }
 function values(){
   const target=$('ruValue');target.replaceChildren();
   if(!measured)return;
   function cell(title,value,wide=false){
     const div=document.createElement('div');if(wide)div.className='wide';
     const cap=document.createElement('small'),v=document.createElement('b');
     cap.textContent=title;v.textContent=value;div.append(cap,v);target.append(div);
   }
   const f=x=>x.toFixed(1);
   if(kind==='corner'){
     measured.dims.forEach((v,i)=>cell(['长 mm','宽 mm','高 mm'][i],f(v)));
     cell('体积 L   ·   双目中点到箱心 mm',(measured.volume_cm3/1000).toFixed(3)+'  /  '+f(measured.rig_range_mm),true);
   }else{
     const [a,b]=measured.observed;
     cell('横边 mm',f(a));cell('竖边 mm',f(b));cell('支持帧',measured.verified_frames+'/8');
   }
   cell((kind==='face'?'面心':'箱心')+' XYZ  ·  左目坐标 mm',measured.xyz.map(f).join('  '),true);
 }
 function controls(){
   const enabled=!!current&&!job;
   $('ruImage').setAttribute('aria-disabled',String(!enabled||flip));
   $('ruMeasure').disabled=!enabled||marks.length!==4||flip;
   $('ruUndo').disabled=$('ruClear').disabled=!enabled||!marks.length||flip;
   $('ruHint').disabled=!enabled||flip;
   $('ruNew').disabled=job;$('ruToggle').hidden=!measured;
   txt('ruToggle',flip?'返回左目选点':'核对右目投影');
   txt('ruLabel',measured?(kind==='corner'?'辅助测量 · 三维模型':'可见矩形 · 单面'):'选点顺序');
   txt('ruStep',marks.length+' / 4');
   txt('ruHow',measured?(kind==='corner'?'左右投影中实线为可见棱，虚线为推断棱。':'仅量选中图案或平面，不能确定进深。'):
       guide[kind][marks.length]);
   txt('ruCoord',flip?'右目校正 · 投影':hover?'像素  '+hover.join(', '):'左目校正 · 第 8 帧');
   for(const b of $('ruKinds').children){
     b.classList.toggle('active',b.dataset.ruler===kind);
     b.setAttribute('aria-pressed',String(b.dataset.ruler===kind));b.disabled=job;
   }
   $('ruTags').replaceChildren(...labels[kind].map((v,i)=>{
     const b=document.createElement('button');
     b.textContent=(i+1)+' '+v;b.disabled=!enabled||i>=marks.length||flip;
     b.classList.toggle('active',i===picked);
     b.onclick=()=>{picked=i;canvas.focus({preventScroll:true});controls()};
     return b;
   }));
   txt('ruFlag',job?'处理中':measured?'辅助结果':current?'待核对':'未取景');
   values();drawModel();draw();
 }
 function invalidate(){
   measured=null;hover=null;flip=false;drag=-1;rotation=null;
   background();
   note('青色表示双目拟合，黄色虚线表示选点。每次修改都要重新核对。');
 }
 function reset(){
   marks=[];picked=0;invalidate();controls();
 }
 function pixel(e){
   const r=canvas.getBoundingClientRect();
   return [clamp(Math.floor((e.clientX-r.left)*640/r.width),0,639),
           clamp(Math.floor((e.clientY-r.top)*480/r.height),0,479)];
 }
 function move(e){
   if(!current||job||flip)return;
   hover=pixel(e);
   if(drag!==-1&&canvas.hasPointerCapture(e.pointerId)){
      marks[drag]=[...hover];
   }
   txt('ruCoord','像素  '+hover.join(', '));draw();
 }
 canvas.onpointermove=move;
 canvas.onpointerdown=e=>{
   if(!current||job||flip||!e.isPrimary||e.button!==0)return;
   const p=pixel(e),r=canvas.getBoundingClientRect();
   const dist=marks.map(([x,y])=>Math.hypot(x-p[0],y-p[1]));
   const nearest=Math.min(...dist);
   if(nearest<=clamp(8*640/r.width,4,10)){
     picked=dist.indexOf(nearest);
   }else if(marks.length<4){picked=marks.length;marks.push(p)}
   else return;
   invalidate();drag=picked;canvas.setPointerCapture(e.pointerId);marks[picked]=p;hover=p;
   controls();canvas.focus({preventScroll:true});
 };
 canvas.onpointerup=e=>{if(e.isPrimary){drag=-1;hover=null;controls()}};
 canvas.onpointerleave=()=>{hover=null;draw()};
 canvas.onpointercancel=()=>{hover=null;drag=-1;draw()};
 canvas.onkeydown=e=>{
   if(!current||job||flip||!marks.length)return;
   const d={ArrowLeft:[-1,0],ArrowRight:[1,0],ArrowUp:[0,-1],ArrowDown:[0,1]}[e.key];
   if(!d)return;
   e.preventDefault();invalidate();
   marks[picked]=marks[picked].map((u,i)=>clamp(u+d[i],0,[639,479][i]));
   hover=marks[picked];controls();
 };
 chart.onpointerdown=e=>{
   if(!measured||!e.isPrimary)return;
   chart.setPointerCapture(e.pointerId);rotation=[yaw,pitch,e.clientX,e.clientY];
 };
 chart.onpointermove=e=>{
   if(!rotation||!chart.hasPointerCapture(e.pointerId))return;
   yaw=rotation[0]+(e.clientX-rotation[2])*.016;
   pitch=rotation[1]+(e.clientY-rotation[3])*.016;
   drawModel();
 };
 chart.onlostpointercapture=()=>{rotation=null};
 function drop(m){
   if(!m?.token||!read)return;
   read('/ruler/release',{method:'POST',headers:{'X-Guide':m.token}},2700).catch(()=>{});
 }
 function discard(){
   serial++;clearTimeout(timer);drop(current?.m);current=null;job=false;deadline=0;
   reset();clearLayer();
 }
 function failure(err){
   if(err?.name==='AbortError')return note('处理超时，检查主机负载后稍后重试。',true);
   const value=err?.message;
   if(value==='guide_expired'){discard()}
   note(reason[value]||('本次未能确认。核对顺序、支撑面和两眼画面。'+
         (/^[a-z0-9_]{1,50}$/.test(value)?' 〔'+value+'〕':'')),true);
 }
 async function capture(){
   if(!root.open||job)return;
   discard();
   const me=serial,review=source!==null;
   job=true;controls();
   txt('ruSource',review?'准备回放原始 8 帧':'等一组新的静止画面');
   txt('ruNew',review?'重新读取':'重新取景');
   note(review?'只读取当前开发组，不切到摄像头。':'请保持相机、箱子和背景静止。检测到移动会自动等下一组连续 8 帧，最多 8 秒。');
   try{
     const data=await read('/ruler/open/'+(review?source.index:'camera'),{method:'POST'},30000);
     if(serial!==me){drop(data?.m);return}
     const m=data?.m;
     if(m?.phase==='rejected')throw Error(m.reason);
     if(m?.phase!=='frozen'||m.live!==false||m.frames!==8||m.accuracy_verified!==false||
          !/^[0-9a-f]{32}$/.test(m.token)||m.lifetime!==180||
          m.origin!==(review?'development':'inspection')||
          (review&&(m.index!==source.index||m.sensor_crc!==source.crc))||
          (!review&&(![m.first,m.last,m.motion_skips].every(x=>Number.isInteger(x)&&x>=0&&x<=4294967295)||
                       ((m.last-m.first)>>>0)!==7))||
          !data.raw||checksum(data.raw)!==m.sensor_crc){drop(m);throw Error('guide_checksum')}
     current=data;deadline=performance.now()+m.lifetime*1000;
     timer=setTimeout(()=>{if(serial===me)failure(Error('guide_expired'))},m.lifetime*1000);
     txt('ruSource',(review?'开发实拍 · 第 '+(m.index+1)+' 组':'真板定格 · #'+m.first+' 至 #'+m.last)+' · E'+m.epoch);
     reset();note((!review&&m.motion_skips?'已跳过 '+m.motion_skips+' 组有移动的画面。':'')+
                    '请在左侧校正图选点。可以点「自动选点」再用鼠标修正。');
   }catch(e){
     if(me===serial){txt('ruSource','未取到本组');failure(e)}
   }finally{if(me===serial){job=false;controls()}}
 }
 const isPoints=a=>Array.isArray(a)&&a.length===4&&a.every(p=>Array.isArray(p)&&p.length===2&&
      p.every((x,i)=>Number.isInteger(x)&&x>=0&&x<=(i?479:639)));
 function validResult(t){
   const table=(v,n,m)=>Array.isArray(v)&&v.length===n&&v.every(a=>
       Array.isArray(a)&&a.length===m&&a.every(Number.isFinite));
   const count=kind==='face'?4:8;
   return t?.guided===true&&t.automatic===false&&t.accuracy_verified===false&&
     table(t.corners,count,3)&&table(t.left,count,2)&&table(t.right,count,2)&&table([t.xyz],1,3)&&
     (kind==='face'?t.thickness_observed===false&&t.dims===undefined&&table([t.observed],1,2)&&t.observed.every(d=>d>0)&&
       Number.isInteger(t.verified_frames)&&t.verified_frames>=6&&t.verified_frames<=8&&Number.isFinite(t.last_error_px):
       table([t.dims],1,3)&&t.dims.every(d=>d>0)&&Number.isFinite(t.volume_cm3)&&Number.isFinite(t.rig_range_mm)&&
       Array.isArray(t.visible)&&t.visible.every(z=>Number.isInteger(z)&&z>=0&&z<12)&&
       Number.isFinite(t.proof?.pixel_error)&&Array.isArray(t.proof?.probe?.faces));
 }
 async function compute(hint){
   if(job||!current||flip||(!hint&&marks.length!==4))return;
   invalidate();job=true;controls();
   note(hint?'正在用同一组的深度和轮廓搜索可见角点…':'正在核对双目边线和原生 Q6…');
   const me=serial,action=(hint?'hint-':'')+kind,headers={'X-Guide':current.m.token};
   if(!hint)headers['X-Pixels']=marks.flat().join(',');
   try{
     const response=await read('/ruler/'+action,{method:'POST',headers},30000);
     if(me!==serial)return;
     const a=response?.m;
     if(a?.phase==='rejected')throw Error(a.reason);
     if(performance.now()>deadline)throw Error('guide_expired');
     if(!a||a.live!==false||a.origin!==current.m.origin||a.token!==current.m.token||
        a.sensor_crc!==current.m.sensor_crc||a.automatic!==false||a.action!==action||!isPoints(a.marks))
       throw Error('guide_checksum');
     if(hint){
        if(a.phase!=='suggested'||a.result)throw Error('guide_format');
        marks=a.marks;picked=0;
        note('这是自动提出的起点。检查四个编号，拖到真实位置后再核对。');
     }else{
        if(a.phase!=='measured'||a.marks.flat().join(',')!==headers['X-Pixels']||!validResult(a.result))
           throw Error('guide_format');
        measured=a.result;yaw=-.38;pitch=.28;
        const suffix='用时 '+Math.round(a.elapsed_ms)+' ms。';
        if(kind==='corner'){
           const p=measured.proof;
           note('有 '+p.probe.faces.length+' 个面得到深度支持。边线偏差中位 '+p.pixel_error.toFixed(2)+' px。'+suffix);
        }else{
           note('末帧视差残差中位 '+measured.last_error_px.toFixed(2)+' px。四角仅代表可见边界。'+suffix);
        }
     }
   }catch(e){if(me===serial)failure(e)}
   finally{if(me===serial){job=false;controls()}}
 }
 $('ruNew').onclick=capture;
 $('ruMeasure').onclick=()=>compute(false);
 $('ruHint').onclick=()=>compute(true);
 $('ruToggle').onclick=()=>{
   if(!measured||job)return;
   flip=!flip;hover=null;background();controls();
 };
 $('ruClear').onclick=reset;
 $('ruUndo').onclick=()=>{if(job||!marks.length||flip)return;marks.pop();picked=Math.max(0,marks.length-1);invalidate();controls()};
 for(const b of $('ruKinds').children)b.onclick=()=>{
   if(job||b.dataset.ruler===kind)return;kind=b.dataset.ruler;reset();
 };
 $('ruClose').onclick=()=>root.close();
 root.addEventListener('close',()=>{
    discard();txt('ruSource','');
    const done=closeAction;closeAction=null;read=null;source=null;done?.();
 });
 function open(request,origin,leave){
    if(root.open)return;
    read=request;source=origin;closeAction=leave;kind='corner';
    reset();root.showModal();capture();
 }
 return Object.freeze({open});
})();
