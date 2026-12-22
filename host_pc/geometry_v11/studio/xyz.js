'use strict';
// Side plane verified in its own units. All rendered coordinates are read
// from the board's big-endian records. Optical reconstruction here is an
// independent consistency check against the unmodified dense Q6 samples.
window.XYZSlots=(()=>{
  const count=1599*8;
  const fail=()=>{throw Error('板端三维点与本帧不一致')};
  const probes=Int32Array.of(9,15,3,21);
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
    return {v,count:n,worst,supported,crc:s.crc,frame:s.frame};
  }
  return Object.freeze({inspect});
})();
