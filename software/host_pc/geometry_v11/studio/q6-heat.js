'use strict';
// Presentation only. Never replace, interpolate or edit camera measurements.
// Each LUT is constant across frames. Local mode is explicitly seeded and locked.
window.Q6Heat=(()=>{
 const blank=0xff18110c;
 const original=(q,c)=>q>0&&q<6144&&(c&0x52)===0x42;
 const masks=[new Uint8Array(256),new Uint8Array(256)];
 for(let c=0;c<256;c++){
   masks[0][c]=1;
   masks[1][c]=+original(1,c);
 }
 function focus(pkt,pin){
   const {m,raw,box,plane}=pkt;
   const cam=m.cam,fb=cam.fx*cam.baseline_mm;
   const anchor=pin?.[pin.length-1]?.uv;
   if(anchor){
     const k=(anchor[1]*640+anchor[0])*7;
     const q=raw[k+4]|(raw[k+5]<<8);
     if(original(q,raw[k+6])&&q/64>cam.d_cx)return {px:q/64,from:'选点'};
   }
   for(const [obj,from] of [[box,'箱心'],[plane,'面心']]){
     const z=obj?.xyz?.[2],px=fb/z+cam.d_cx;
     if(z>0&&Number.isFinite(z)&&px>0&&px<96)return {px,from};
   }
   // Fallback is explicitly a central-image sample. This does not locate a box.
   const values=[];
   for(let y=160;y<320;y+=4)for(let x=220;x<420;x+=4){
     const k=(y*640+x)*7,q=raw[k+4]|(raw[k+5]<<8);
     if(original(q,raw[k+6])&&q/64>cam.d_cx)values.push(q);
   }
   if(values.length<128)return null;
   values.sort((a,b)=>a-b);
   return {px:values[values.length>>1]/64,from:'画面中央'};
 }
 function scale(cam,mode,lock){
   const fb=cam.fx*cam.baseline_mm,dc=cam.d_cx;
   if(!Number.isFinite(fb)||!(fb>0)||!Number.isFinite(dc))
     throw Error('深度色阶缺少相机参数');
   const disp=mode==='disp';
   let lo=disp?0:200,hi=disp?96:3600;
   if(lock){
     // Symmetric in inverse depth, with a floor so a tiny subpixel
     // difference never consumes an entire color ramp.
     const v=lock.px-dc,step=Math.max(.625,.18*v);
     if(!(v>0&&lock.px>0&&lock.px<96))throw Error('局部色阶中心无效');
     const a=Math.max(1/64,lock.px-step),b=Math.min(96,lock.px+step);
     lo=disp?a:fb/(b-dc);
     hi=disp?b:fb/Math.max(1/64,a-dc,.25*v);
   }
   return {lo,hi,disp,fb,dc};
 }
 function mapper(cam,mode,lock,ramp){
   const {lo,hi,disp,fb,dc}=scale(cam,mode,lock);
   const lut=new Uint32Array(6144);
   lut.fill(blank);
   const steps=ramp.length-1,span=disp?1:Math.log(hi/lo);
   for(let q=1;q<6144;q++){
     const d=q/64-dc;
     if(!disp&&d<=0)continue;
     const t=disp?(q/64-lo)/(hi-lo):Math.log(hi*d/fb)/span;
     lut[q]=ramp[Math.max(0,Math.min(steps,Math.round(t*steps)))];
   }
   const label=v=>disp?v.toFixed(lock?2:0)+' px':(v/1000).toFixed(lock?2:1)+' m';
   return {left:(disp?'≤':'≥')+label(disp?lo:hi),
           right:(disp?'≥':'≤')+label(disp?hi:lo),lut};
 }
 function fill(src,pixels,lut,trusted){
   let total=0;
   const mask=masks[trusted?1:0];
   for(let i=0,k=0;i<pixels.length;i++,k+=7){
     const q=src[k+4]|(src[k+5]<<8);
     const color=q<6144&&mask[src[k+6]]?lut[q]:blank;
     pixels[i]=color;
     total+=color!==blank;
   }
   return total;
 }
 // Signed millimetres above a fitted bottom plane. Bit zero in the
 // cuboid corner index is vertical. Never derive a height from the mask,
 // the ruler or a rendered face. The sign follows image Y pointing down.
 function relief(cam,corners){
   if(!Array.isArray(corners)||corners.length!==8||
      corners.some(p=>!Array.isArray(p)||p.length!==3||!p.every(Number.isFinite)))return null;
   const {fx,fy,cx,cy,baseline_mm:B,d_cx:dc}=cam;
   if(![fx,fy,cx,cy,B,dc].every(Number.isFinite)||Math.min(fx,fy,B)<=0)return null;
   const a=corners[0],b=corners[1],e=b.map((v,i)=>v-a[i]);
   const L=Math.hypot(...e);
   if(!(L>0)||Math.abs(e[1])<.5*L)return null;
   const base=e[1]<0?a:b;
   const [nx,ny,nz]=e.map(x=>x*(e[1]<0?1:-1)/L);
   const plane=nx*base[0]+ny*base[1]+nz*base[2];
   const alongX=nx/fx,alongY=ny/fy,offset=nz-cx*alongX-cy*alongY,fb=fx*B;
   return (u,v,q)=>{
     if(!(q>0&&q<6144&&q/64>dc))return NaN;
     return fb*(alongX*u+alongY*v+offset)/(q/64-dc)-plane;
   };
 }
 function paintRelief(src,pixels,at,ramp){
   let n=0;
   const end=ramp.length-1;
   for(let i=0,k=0;i<pixels.length;i++,k+=7){
     const q=src[k+4]|(src[k+5]<<8);
     const mm=original(q,src[k+6])?at(i%640,(i/640)|0,q):NaN;
     const ok=Number.isFinite(mm);
     pixels[i]=ok?ramp[Math.max(0,Math.min(end,Math.round(mm*end/400)))]:blank;
     n+=ok;
   }
   return n;
 }
 return Object.freeze({focus,mapper,scale,original,fill,blank,relief,paintRelief});
})();
