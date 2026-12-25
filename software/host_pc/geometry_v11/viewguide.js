'use strict';
// Pure presentation. A hypothetical translation probes the visibility of an
// adjoining face. It never writes a dimension, disparity, or pose.
function viewGuide(plane,cam,pixels){
  if(!plane||plane.corners?.length!==4||!cam)return null;
  const {fx,fy,cx,cy,baseline_mm:B,d_cx:delta}=cam;
  const corners=plane.corners;
  const dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0);
  const minus=(a,b)=>a.map((x,i)=>x-b[i]);
  const mean=(a,b)=>a.map((x,i)=>(x+b[i])/2);
  const [a,b,c,d]=corners;
  const center=mean(mean(a,b),mean(c,d)),u=minus(b,a),v=minus(d,a);
  const n=u.map((_,k)=>u[(k+1)%3]*v[(k+2)%3]-u[(k+2)%3]*v[(k+1)%3]);
  const length=Math.hypot(...n);
  if(!Number.isFinite(length)||length<1e-6||center[2]<=0)return null;
  const sign=dot(n,center)<0?-1:1;
  const axis=n.map(x=>sign*x/length);
  const project=([x,y,z],eye)=>[fx*(x-eye*B)/z+cx-eye*delta,fy*y/z+cy];
  const shift=a=>a.map((v,i)=>v+axis[i]*10);
  const ranges=[];
  let margin=Infinity;
  for(let i=0;i<4;i++){
    const r=corners[i],t=corners[(i+1)%4];
    if(r[2]<=0)return null;
    const eyes=[0,1].map(eye=>{
      const p=project(r,eye),q=project(t,eye),ctr=project(center,eye);
      const next=project(shift(mean(r,t)),eye);
      const [dx,dy]=minus(q,p),len=Math.hypot(dx,dy);
      const dir=[dy/len,-dx/len];
      if(dot(dir,minus(ctr,p))>0){dir[0]*=-1;dir[1]*=-1}
      margin=Math.min(margin,p[0],639-p[0],p[1],479-p[1]);
      const outward=dot(dir,minus(next,p));
      // Fraction near saturation in the *rectified* strip. No display LUT.
      // Do not compare an old geometric solution with the current image.
      let n=0,high=0;
      if(pixels?.length===640*480*7){
        for(let j=0;j<64;j++){
          const f=.2+.6*(j+.5)/64;
          for(let h=0;h<11;h++){
            const x=Math.round(p[0]+dx*f-h*dir[0]),y=Math.round(p[1]+dy*f-h*dir[1]);
            if(x<0||x>=640||y<0||y>=480)continue;
            high+=pixels[(x+640*y)*7+2+eye]>=248?1:0;n++;
          }
        }
      }
      return {dir,outward,bright:n?100*high/n:null};
    });
    const [x,y]=eyes[0].dir;
    ranges.push({top:-y,dir:Math.abs(x)>Math.abs(y)?(x<0?'左':'右'):(y<0?'上':'下'),
                 sweep:Math.max(0,Math.min(...eyes.map(e=>e.outward))),
                 bright:eyes.map(e=>e.bright)});
  }
  if(!Number.isFinite(margin)||ranges.some(o=>!Number.isFinite(o.sweep)))return null;
  const top=ranges.reduce((a,b)=>a.top>b.top?a:b);
  const best=ranges.reduce((a,b)=>a.sweep>b.sweep?a:b);
  return {best,top,margin,z:center[2],range:Math.hypot(center[0]-B/2,center[1],center[2])};
}
if(typeof module!=="undefined")module.exports={viewGuide};
