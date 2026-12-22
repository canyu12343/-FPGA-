'use strict';
// The proof is a one-exposure browser calculation, independent of 3D fitting.
// Only calibrated left pixels have measured disparities. A right-eye marker
// always denotes reprojection, never a separate match or depth reading.
window.LocatorProof=(()=>{
 const crcTable=[Uint32Array.from({length:256},(_,n)=>{
   for(let j=0;j<8;j++)n=(n>>>1)^((n&1)?0xedb88320:0);
   return n>>>0;
 })];
 for(let i=1;i<8;i++)crcTable.push(crcTable[i-1].map(x=>(x>>>8)^crcTable[0][x&255]));
 function checksum(bytes){
   // Slice by eight. Address bytes directly, including non-aligned views.
   const [a,b,c,d,e,f,g,h]=crcTable;
   let crc=-1,k=0;
   for(;k+7<bytes.length;k+=8){
     crc=h[(crc^bytes[k])&255]^g[((crc>>>8)^bytes[k+1])&255]^
         f[((crc>>>16)^bytes[k+2])&255]^e[(crc>>>24)^bytes[k+3]]^
         d[bytes[k+4]]^c[bytes[k+5]]^b[bytes[k+6]]^a[bytes[k+7]];
   }
   for(;k<bytes.length;k++)crc=(crc>>>8)^a[(crc^bytes[k])&255];
   return (crc^-1)>>>0;
 }
 const el=(tag,text='',cls='')=>{
   const n=document.createElement(tag);
   if(text!=='')n.textContent=text;
   if(cls)n.className=cls;
   return n;
 };
 const vec=(q,k=1)=>q.map(n=>n.toFixed(k)).join('  /  ');
 const proj=(c,p,i)=>[(p[0]-c.baseline_mm*i)*c.fx/p[2]+c.cx-c.d_cx*i,
                        p[1]*c.fy/p[2]+c.cy];
 const dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0);
 const delta=(a,b)=>a.map((x,i)=>x-b[i]);
 const cross=([a,b,c],[d,e,f])=>[b*f-c*e,c*d-a*f,a*e-b*d];
 function margin(boundary,xy){
   const d=boundary.map((p,i)=>{
     const [x,y]=delta(boundary[(i+1)%4],p),[u,v]=delta(xy,p);
     return (x*v-y*u)/Math.hypot(x,y);
   });
   return Math.max(Math.min(...d),-Math.max(...d));
 }
 function scan(raw,uv,axial,cam,face){
   const [x,y]=uv.map(Math.round);
   if(x<0||y<0||x>=640||y>=480)return null;
   let n=0,code=null,axis,scale;
   const errors=[];
   if(face){
     const [a,b,,d]=face.corners;
     axis=cross(delta(b,a),delta(d,a));
     scale=cam.fx*cam.baseline_mm/dot(axis,a);
   }
   for(let r=Math.max(0,y-6);r<=Math.min(479,y+6);r++)
    for(let c=Math.max(0,x-6);c<=Math.min(639,x+6);c++){
     const off=7*(r*640+c),f=raw[off+6],q=raw[off+4]|raw[off+5]<<8;
     if(q<=0||q>=6144||(f&18)!==2||(axial&&!(f&1)))continue;
     if(r===y&&c===x)code=q;
     n++;
     if(face){
       const ray=[(c-cam.cx)/cam.fx,(r-cam.cy)/cam.fy,1];
       errors.push(Math.abs(q/64.-cam.d_cx-scale*dot(ray,axis)));
     }
   }
   errors.sort((a,b)=>a-b);
   const median=errors.length>=8 ? .5*(errors[n>>1]+errors[(n-1)>>1]) : null;
   return {n,code,median,axial,x,y};
 }
 function inspect({m,box,plane,raw}){
   if(!m.live||m.origin!=='hardware'||m.accuracy_verified!==false||raw.length!==7*640*480||
      checksum(raw)!==m.frame.crc)throw Error('frame');
   const hw=m.loc_ok&&!m.loc_error?m.hw:null,cam=m.cam;
   const obj=box||plane;
   if(box&&(!m.solid?.box?.fresh||m.frame.id!==m.solid.frame||m.frame.crc!==m.solid.crc))
     throw Error('model');
   const point=hw?[hw.x_mm,hw.y_mm,hw.z_mm]:null;
   if(point&&(!point.every(Number.isFinite)||point[2]<=0))throw Error('chip');
   const chip=point?[0,1].map(i=>proj(cam,point,i)):null;
   const center=obj?[0,1].map(i=>proj(cam,obj.xyz,i)):null;
   const both=chip&&plane&&!box?[margin(plane.left,chip[0]),margin(plane.right,chip[1])]:null;
   const measured=chip?scan(raw,chip[0],m.confidence_layout==='axes_r4_q6_v11',cam,box?null:plane):null;
   return {obj,chip,center,both,point,hw,measured};
 }
 function outline(ctx,pts,color,thick=2,pattern=[]){
   ctx.beginPath();ctx.moveTo(...pts[0]);for(const xy of pts.slice(1))ctx.lineTo(...xy);
   ctx.setLineDash(pattern);
   ctx.lineWidth=thick+2;ctx.strokeStyle='#061119d0';ctx.stroke();
   ctx.lineWidth=thick;ctx.strokeStyle=color;ctx.stroke();ctx.setLineDash([]);
 }
 function render(s,a,eye){
   const section=el('div','','eyeProof'),canvas=el('canvas');
   canvas.width=640;canvas.height=480;
   const label=eye?'右目校正 · 坐标重投影':'左目校正 · 片上区域';
   canvas.setAttribute('aria-label',label);
   const ctx=canvas.getContext('2d',{alpha:false}),p=ctx.createImageData(640,480);
   for(let i=2+eye,j=0;j<p.data.length;j+=4,i+=7){
     p.data[j]=p.data[j+1]=p.data[j+2]=s.raw[i];p.data[j+3]=255;
   }
   ctx.putImageData(p,0,0);
   ctx.translate(.5,.5);
   if(a.hw&&!eye){
     const {x0,y0,x1,y1}=a.hw;
     outline(ctx,[[x0,y0],[x1,y0],[x1,y1],[x0,y1],[x0,y0]],'#ffbe67',2,[7,5]);
   }
   if(a.obj){
     const pts=eye?a.obj.right:a.obj.left;
     if(s.box){
       for(let k=0;k<8;k++)for(const t of [1,2,4]){
         if(k&t)continue;
         const c=a.obj.corners,observer=[s.m.cam.baseline_mm*eye,0,0];
         const hidden=[1,2,4].filter(b=>b!==t).every(b=>dot(delta(c[k],c[k^b]),delta(observer,c[k]))<0);
         outline(ctx,[pts[k],pts[k^t]],'#47ffdf',2,hidden?[4,5]:[]);
       }
     }else outline(ctx,[...pts,pts[0]],'#47ffdf',2);
     const [x,y]=a.center[eye];
     outline(ctx,[[x-10,y],[x+10,y]],'#47ffdf',3);
     outline(ctx,[[x,y-10],[x,y+10]],'#47ffdf',3);
   }
   if(a.chip){
     const [x,y]=a.chip[eye];
     ctx.beginPath();ctx.arc(x,y,6,0,Math.PI*2);
     ctx.lineWidth=6;ctx.strokeStyle='#13181a';ctx.stroke();
     ctx.lineWidth=3;ctx.strokeStyle='#ffbe67';ctx.stroke();
   }
   section.append(canvas,el('span',label));
   return section;
 }
 function panel(s){
   const {m,box}=s,a=inspect(s);
   const n=el('section','','locationProof');
   n.dataset.exposure=m.frame.id;
   const top=el('div','','proofHead');
   const digest=m.frame.crc.toString(16).toUpperCase().padStart(8,'0');
   top.append(el('span','点击时定格 · E'+m.frame.epoch+' · 640 × 480'),
              el('b','CRC32 一致  '+digest,'checksum'));
   const sides=el('div','','proofImages');
   sides.append(render(s,a,0),render(s,a,1));
   const table=el('div','','proofData');
   const unit=box?'估计箱心':'可见面中心';
   function row(label,l,r,xyz,cls){
     const tr=el('div','','proofRow '+cls);
     tr.append(el('span',label),el('span',l),el('span',r),el('span',xyz));table.append(tr);
   }
   row('定位来源','左目 u / v','右目 u / v','左相机 X / Y / Z · mm','headers');
   const coords=(p,i)=>p?vec(p[i]):'—';
   row('○ 片上候选',coords(a.chip,0),coords(a.chip,1),a.hw?vec(a.point,0):'—','seed');
   row('＋ '+(a.obj?unit:'主机测量'),coords(a.center,0),coords(a.center,1),
         a.obj?vec(a.obj.xyz):'—','fitted');
   const details=el('div','','proofReadings');
   const push=(name,value)=>{const p=el('div');p.append(el('span',name),el('b',value));details.append(p)};
   push('采集至片上定位',Number.isFinite(m.location_ms)?m.location_ms.toFixed(2)+' ms':'—');
   push('深度至预警',Number.isFinite(m.alert_ms)?m.alert_ms.toFixed(2)+' ms':'—');
   const obs=a.measured;
   if(obs){
     push('橙圈中心视差',obs.code===null?'未通过筛选':(obs.code/64.).toFixed(3)+' px');
     push('邻域'+(obs.axial?'双轴支持':'原生可信'),obs.n+' 点');
   }
   const lines=[];
   if(!a.hw)lines.push(m.loc_ok&&!m.loc_error?'本帧片上定位记录有效，未返回候选。':'片上定位无效。');
   else if(!a.obj)lines.push('本帧只有片上候选，主机没有足够证据重建表面。');
   else if(a.both){
     lines.push(Math.min(...a.both)>=0?'橙点在两眼的面内。':'至少一眼的橙点落在面外，请检查定位。');
     if(obs?.median!=null)lines.push('13 × 13 邻域与拟合面的视差残差中位数 '+obs.median.toFixed(3)+' px。');
     else lines.push('邻域可用点不足，暂不计算残差。');
   }
   if(s.xyz){
     lines.push('FPGA 传来 '+s.xyz.count.toLocaleString('en-US')+' 个有效三维点。逐点核对像素和视差，最大全轴量化差 '+
       s.xyz.worst.toFixed(3)+' mm，仅反映数字换算。');
   }
   if(a.hw)lines.push('橙圈来自连通区域汇总，中心像素可能无效。');
   lines.push(box?'青色虚线为推断边。两种中心含义不同。':'只有可见面时不估计箱心。');
   lines.push('本页核对同帧几何关系，不能代替尺量。');
   n.append(top,sides,table,details,el('p',lines.join('')));
   return n;
 }
 return Object.freeze({inspect,panel,checksum});
})();
