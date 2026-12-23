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
 return Object.freeze({focus,mapper,scale,original,fill,blank});
})();
