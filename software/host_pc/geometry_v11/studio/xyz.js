'use strict';
// Side plane verified in its own units. All rendered coordinates are read
// from the board's big-endian records. Optical reconstruction here is an
// independent consistency check against the unmodified dense Q6 samples.
window.XYZSlots=(()=>{
  const count=1599*8;
  const fail=()=>{throw Error('板端三维点与本帧不一致')};
  const probes=Int32Array.of(9,15,3,21);
  function verifyRim(r,w,n,c){
    if(!r||!['top','bottom'].includes(r.edge)||
       Object.keys(r).sort().join(',')!=='edge,left,right')fail();
    const offset=n.reduce((s,v,i)=>s+v*w.xyz_mm[i],0);
    if(!(offset>0))fail();
    for(const [pts,pixel] of [[r.left,w.uv],[r.right,w.right]]){
      if(!Array.isArray(pts)||pts.length!==2||!pts.every(p=>Array.isArray(p)&&p.length===2&&
         p.every(Number.isFinite)&&p[0]>=6&&p[0]<634&&p[1]>=6&&p[1]<474))fail();
      const [[x,y],[u,v]]=pts,dx=u-x,dy=v-y;
      if(dx<=0||Math.hypot(dx,dy)<5||
         (r.edge==='top'?1:-1)*(dx*(pixel[1]-y)-dy*(pixel[0]-x))<=0)fail();
    }
    for(let i=0;i<2;i++){
      const [x,y]=r.left[i],[u,v]=r.right[i],d=x-u;
      const pred=c.fx*c.baseline_mm*(n[0]*(x-c.cx)/c.fx+n[1]*(y-c.cy)/c.fy+n[2])/offset;
      if(!(Math.abs(y-v)<1.e-5&&d>0&&Math.abs(d-pred)<.7))fail();
    }
  }
  function surface(m,raw,v){
    const p=m.surface;
    if(p===undefined)return null;
    if(!p||typeof p.available!=='boolean'||!(p.elapsed_ms>=0&&Number.isFinite(p.elapsed_ms)))fail();
    if('rim' in p&&(!p.available||p.source!=='patch'))fail();
    if(!p.available){
      if(p.record||p.token||p.source)fail();
      return null;
    }
    const t=m.frame,w=p.record,id=w?.ordinal;
    if(!m.loc_ok||m.loc_error||m.dark||m.dim||m.weak_eye||!(Math.abs(m.dt)<=1.)||
       m.confidence_layout!=='axes_r4_q6_v11'||p.cloud_crc!==m.xyz8.crc||
       ['id','crc','tick','cal','epoch','generation'].some(k=>t[k]===undefined||p.token?.[k]!==t[k])||
       !Number.isSafeInteger(id)||id<0||id>=count)fail();
    const off=id*8,s=v.getUint8(off),flags=v.getUint8(off+1);
    const packet=Math.floor(id/8),j=192*packet+s,x=j%640,y=Math.floor(j/640);
    const d=raw[7*j+4]+256*raw[7*j+5],c=m.cam;
    if(s>=192||(flags&211)!==195||flags!==raw[7*j+6]||w.packet!==packet||w.slot!==s||
       w.q6!==d||d<128||d>=6144||w.flags!==flags||w.uv?.[0]!==x||w.uv?.[1]!==y||
       w.right?.[0]!==x-d/64||w.right?.[1]!==y||w.xyz_mm?.length!==3||
       w.xyz_mm[0]!==v.getInt16(off+2)/4||w.xyz_mm[1]!==v.getInt16(off+4)/4||
       w.xyz_mm[2]!==v.getUint16(off+6)/4||!Number.isSafeInteger(w.support)||
       !Number.isSafeInteger(w.considered)||w.support<8||w.support>w.considered||
       !Number.isFinite(w.residual_px)||!Number.isFinite(w.spread_px))fail();
    if(p.source==='standing'||p.source==='patch'){
      const b=p.component?.window;
      if(m.solid?.state==='live'||m.tracking?.stable||!Number.isSafeInteger(p.votes)||
         p.votes<3||p.votes>5||!Array.isArray(b)||b.length!==4||!b.every(Number.isSafeInteger)||
         b[0]<0||b[1]<0||b[2]>=640||b[3]>=480||x<b[0]||x>b[2]||y<b[1]||y>b[3])fail();
      if(p.source==='standing'){
        if(!Number.isSafeInteger(p.optical_votes)||p.optical_votes<2||p.optical_votes>p.votes||
           p.edges?.length!==2||new Set(p.edges.map(e=>e.side)).size!==2||
           p.edges.some(e=>!['left','right'].includes(e.side)||
             ![e.rows,e.inner,e.outer].every(Number.isSafeInteger)||e.rows<8||e.rows>17||
             e.inner>e.rows||e.outer>e.rows||e.inner<.4*e.rows||e.outer<.3*e.rows))fail();
      }else{
        const a=p.edge_counts,n=p.normal;
        if(!m.hw||!Array.isArray(a)||a.length!==3||!a.every(Number.isSafeInteger)||a[2]<8||a[2]>19||
           a.slice(0,2).some(v=>v<.38*a[2]||v>a[2])||!Number.isFinite(p.correlation)||
           p.correlation<=.68||p.correlation>1.000001||n?.length!==3||!n.every(Number.isFinite)||
           Math.abs(Math.hypot(...n)-1.)>.001||Math.abs(n[1])>=.55||n[2]<=.35||w.support<9||
           w.support<.70*w.considered||w.spread_px>=.14||Math.abs(w.residual_px)>.24)fail();
        if('rim' in p)verifyRim(p.rim,w,n,c);
      }
    }else{
      const solid=m.solid;
      let obj;
      if(p.source==='plane'&&m.tracking?.stable&&m.tracking.votes>=3&&solid?.state!=='live')
        obj=m.tracking.plane;
      if(p.source==='box'&&solid?.state==='live'&&solid.box?.fresh&&solid.frame===t.id&&
         solid.crc===t.crc&&solid.support>=2)obj=solid.box;
      if(!obj||w.face?.length!==4||new Set(w.face).size!==4||!(w.clearance_px>=3.99))fail();
      const poly=w.face.map(i=>obj.corners[i]);
      for(let e=0;e<2;e++){
        const coords=poly.map(([a,b,z])=>[c.fx*(a-e*c.baseline_mm)/z+c.cx,c.fy*b/z+c.cy]);
        const uv=e?w.right:w.uv;
        const side=coords.map(([a,b],i)=>{
           const [h,k]=coords[(i+1)%4],u=h-a,r=k-b;
           return (u*(uv[1]-b)-r*(uv[0]-a))/Math.hypot(u,r);
        });
        if(!(Math.min(...side)>=3.99||Math.max(...side)<=-3.99))fail();
      }
    }
    return w;
  }
  function inspect(m,raw,bytes){
    const c=m.cam,s=m.xyz8;
    if(!s||s.version!==1||m.frame?.epoch!==99||s.slots!==count||!m.live||
       m.origin!=='hardware'||s.frame!==m.frame.id||s.raw_crc!==m.frame.crc||
       raw.byteLength!==640*480*7||bytes.byteLength!==count*8||
       LocatorProof.checksum(bytes)!==s.crc||LocatorProof.checksum(raw)!==s.raw_crc||
       c.fx!==c.fy||c.d_cx!==0||
       !(c.fx>0&&c.baseline_mm>0&&c.cx>0&&c.cy>0))fail();
    const v=new DataView(bytes.buffer,bytes.byteOffset,bytes.byteLength);
    let n=0,worst=0,supported=0;
    for(let j=0;j<count;j++){
      const t=j*8,slot=bytes[t],base=j*24;
      let pick=-1,best=-1,disp=0;
      for(let i=0;i<4;i++){
        const pos=base+probes[i],k=pos*7;
        const d=raw[k+4]+256*raw[k+5],f=raw[k+6];
        if(d<128||d>=6144||(f&18)!==2)continue;
        const rank=(f&1)*4+(f>>>6);
        if(rank>best){best=rank;pick=pos;disp=d}
      }
      if(pick<0){
        if(v.getUint32(t)!==0xff000000||v.getUint32(t+4)!==0)fail();
        continue;
      }
      if(slot!==pick%192||bytes[t+1]!==raw[pick*7+6])fail();
      const x=v.getInt16(t+2)*.25,y=v.getInt16(t+4)*.25,z=v.getUint16(t+6)*.25;
      const f=c.baseline_mm*64/disp;
      worst=Math.max(worst,Math.abs(x-f*(pick%640-c.cx)),Math.abs(y-f*(Math.floor(pick/640)-c.cy)),
                   Math.abs(z-f*c.fx));
      n++;
      supported+=bytes[t+1]&1;
    }
    if(n!==s.valid||!(worst<=.14))fail();
    return {v,count:n,worst,supported,crc:s.crc,frame:s.frame,surface:surface(m,raw,v)};
  }
  return Object.freeze({inspect});
})();
