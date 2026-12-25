'use strict';
// This page-local tool holds two sensor pixels while the exposure is frozen.
// The direct line always uses both native Q6 values. The separate, planar
// estimate may refuse and never replaces the pixel, cloud or automatic model.
const Caliper=(()=>{
  function code(x,y,buf){
    const i=7*(y*640+x);
    const q=buf[i+4]+256*buf[i+5],c=buf[i+6];
    return q>0&&q<6144&&(c&18)===2?{q,c}:null;
  }
  function project(x,y,q,cam){
    const d=q/64-cam.d_cx;
    if(!(d>0))return null;
    const z=cam.fx*cam.baseline_mm/d;
    const p=[(x-cam.cx)*z/cam.fx,(y-cam.cy)*z/cam.fy,z];
    return z>0&&p.every(Number.isFinite)?p:null;
  }
  function sample(buf,cam,x,y){
    if(!Number.isInteger(x)||!Number.isInteger(y)||x<0||x>=640||y<0||y>=480||
       !buf||buf.length!==640*480*7||!(cam?.fx>0&&cam.fy>0&&cam.baseline_mm>0))return null;
    const v=code(x,y,buf);
    if(!v)return null;
    const p=project(x,y,v.q,cam);
    if(!p)return null;
    const near=project(x,y,v.q+1,cam),far=project(x,y,v.q-1,cam);
    const step=near&&far?Math.max(far[2]-p[2],p[2]-near[2]):null;
    return {x,y,...v,p,step};
  }
  const norm=(v)=>Math.hypot(...v);
  const delta=(a,b)=>b.map((t,k)=>t-a[k]);
  function median(a){
    a.sort((u,v)=>u-v);
    return (a[(a.length-1)>>1]+a[a.length>>1])*.5;
  }
  function line(samples,weights){
    let wt=0,wx=0,wy=0;
    for(let i=0;i<samples.length;i++){
      const [x,y]=samples[i],w=weights[i];
      wt+=w;wx+=w*x;wy+=w*y;
    }
    if(wt<4)return null;
    const X=wx/wt,Y=wy/wt;
    let xx=0,xy=0,yy=0,vx=0,vy=0,v=0;
    for(let i=0;i<samples.length;i++){
      const [u,t,q]=samples[i],x=u-X,y=t-Y,w=weights[i];
      xx+=w*x*x;xy+=w*x*y;yy+=w*y*y;vx+=w*x*q;vy+=w*y*q;v+=w*q;
    }
    const det=xx*yy-xy*xy;
    if(!(det>1e-3&&(xx+yy)**2<250*det))return null;
    const a=(yy*vx-xy*vy)/det,b=(xx*vy-xy*vx)/det;
    return [a,b,v/wt-X*a-Y*b];
  }
  function patch(s,buf,cam){
    // A plane is affine in calibrated disparity. Use disjoint 5x5 blocks
    // around, but not including, the picked centre. Require all quadrants.
    if((s.c&64)===0)return null;
    const obs=[];
    for(let j=-2;j<=2;j++)for(let i=-2;i<=2;i++){
      if(i===0&&j===0)continue;
      const group=[];
      for(let v=-2;v<=2;v++)for(let u=-2;u<=2;u++){
        const x=s.x+5*i+u,y=s.y+5*j+v;
        if(x<0||y<0||x>=640||y>=480)continue;
        const r=code(x,y,buf);
        if(r&&(r.c&64))group.push([x-s.x,y-s.y,r.q]);
      }
      if(group.length<12)continue;
      group.sort((a,b)=>a[2]-b[2]);
      obs.push(group[group.length>>1]);
    }
    if(obs.length<12)return null;
    let plane=[0,0,median(obs.map(t=>t[2]))];
    let e;
    for(let step=0;step<5;step++){
      e=obs.map(([x,y,q])=>Math.abs(q-plane[0]*x-plane[1]*y-plane[2]));
      const band=Math.max(3,4.685*1.4826*median(e.slice()));
      plane=line(obs,e.map(r=>r<band?(1-(r/band)**2)**2:0));
      if(!plane)return null;
    }
    const [a,b,c]=plane;
    if(!(c>0&&c<6144&&Math.abs(c-s.q)<=16))return null;
    let quad=0;
    const err=[];
    for(const [x,y,q] of obs){
      const r=Math.abs(q-a*x-b*y-c);
      if(r>12)continue;
      err.push(r);
      if(Math.abs(x)>2&&Math.abs(y)>2)quad|=1<<((x>0?2:0)+(y>0?1:0));
    }
    const p=project(s.x,s.y,c,cam);
    if(!p||quad!==15||err.length<Math.max(12,.8*obs.length)||median(err)>6)return null;
    return {p,support:err.length,mad:median(err)/64,q:c};
  }
  function measure(buf,cam,a,b){
    if(!a||!b||a.x===b.x&&a.y===b.y)return null;
    const first=sample(buf,cam,a.x,a.y),second=sample(buf,cam,b.x,b.y);
    if(!first||!second)return null;
    const change=delta(first.p,second.p);
    const l=patch(first,buf,cam),r=patch(second,buf,cam);
    const fitted=l&&r?{first:l,second:r,length:norm(delta(l.p,r.p))}:null;
    return {first,second,change,length:norm(change),fitted};
  }
  function onFace(cam,surface,a){
    if(!surface||surface.thickness_observed!==false||surface.corners?.length!==4||
        !Number.isInteger(a?.x)||!Number.isInteger(a.y)||!(cam?.fx>0&&cam.fy>0&&cam.baseline_mm>0)||
        !(surface.n>0&&surface.sigma_px>=0&&surface.sigma_px<.5))return null;
    if(![surface.xyz,surface.normal,...surface.corners].every(r=>r?.length===3&&r.every(Number.isFinite)))return null;
    const {x,y}=a;
    const dot=(u,v)=>u.reduce((s,t,j)=>s+t*v[j],0);
    const {normal:n,xyz:o}=surface;
    if(Math.abs(norm(n)-1)>.001||surface.corners.some(r=>r[2]<=0||Math.abs(dot(n,delta(r,o)))>.02))return null;
    const ray=[(x-cam.cx)/cam.fx,(y-cam.cy)/cam.fy,1];
    const z=dot(n,o)/dot(n,ray),q=64*(cam.fx*cam.baseline_mm/z+cam.d_cx);
    if(!(z>0&&q>0&&q<6144&&Number.isFinite(z)))return null;
    const point=ray.map(t=>t*z);
    for(const e of [0,1]){
      const image=([X,Y,Z])=>[cam.fx*(X-e*cam.baseline_mm)/Z+cam.cx-e*cam.d_cx,cam.fy*Y/Z+cam.cy];
      const [u,v]=image(point);
      if(!(u>=0&&u<=639&&v>=0&&v<=479))return null;
      const face=surface.corners.map(image);
      const cross=face.map(([i,j],k)=>{
        const [r,t]=face[(k+1)%4],dx=r-i,dy=t-j;
        return ((u-i)*dy-(v-j)*dx)/Math.hypot(dx,dy);
      });
      if(!cross.every(d=>d>=2)&&!cross.every(d=>d<=-2))return null;
    }
    return {x,y,q,p:point};
  }
  function faceLine(buf,cam,surface,a,b){
    if(!buf||buf.length!==640*480*7||!a||!b||a.x===b.x&&a.y===b.y)return null;
    const first=onFace(cam,surface,a),second=onFace(cam,surface,b);
    if(!first||!second)return null;
    // Check measured pixels along the segment, not only near a textured end.
    // The endpoints may be untextured. Never fill those source pixels.
    const used=new Set(),accepted=new Set(),bands=new Set();
    const step=Math.max(1,Math.ceil(Math.hypot(a.x-b.x,a.y-b.y)/4));
    const n=surface.normal,o=surface.xyz,d=n.reduce((v,x,k)=>v+x*o[k],0);
    const bound=Math.max(.25,3*surface.sigma_px);
    let possible=0;
    for(let j=0;j<=step;j++){
      const t=j/step,block=Math.min(2,Math.floor(t*3));
      let hits=0,conflicts=0;
      for(let v=-5;v<=5;v++)for(let u=-5;u<=5;u++){
        const x=Math.round(a.x+t*(b.x-a.x))+u,y=Math.round(a.y+t*(b.y-a.y))+v;
        if(x<0||x>=640||y<0||y>=480)continue;
        const i=640*y+x;
        used.add(i);
        const value=code(x,y,buf);
        if(!value||!(value.c&64))continue;
        possible++;
        const inv=(n[0]*(x-cam.cx)/cam.fx+n[1]*(y-cam.cy)/cam.fy+n[2])/d;
        const diff=Math.abs(cam.fx*cam.baseline_mm*inv+cam.d_cx-value.q/64);
        if(diff<=bound){hits++;accepted.add(i);}
        else conflicts++;
      }
      if(hits>=12&&hits>=3*conflicts)bands.add(block);
      if(conflicts>=12&&conflicts>=hits)return null;
    }
    if(!possible||bands.size<3||accepted.size<.20*used.size)return null;
    return {first,second,length:norm(delta(first.p,second.p)),support:accepted.size};
  }
  return Object.freeze({sample,measure,onFace,faceLine});
})();
if(typeof module!=='undefined'&&module.exports)module.exports=Caliper;
