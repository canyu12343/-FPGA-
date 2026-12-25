'use strict';
// Same validator for ordinary fetch, archive reads and the optional live worker.
window.FramePacket=(()=>{
  function decode(bytes,advance){
     if(!(bytes instanceof ArrayBuffer)||bytes.byteLength<4)throw Error('数据包不完整');
     const size=new DataView(bytes).getUint32(0,true);
     const N=640*480*7;
     if(size>128000||bytes.byteLength<4+size+N)throw Error('格式校验失败');
     const m=JSON.parse(new TextDecoder().decode(new Uint8Array(bytes,4,size)));
     const withXYZ=m.live===true&&m.origin==='hardware'&&m.frame?.epoch===99;
     if(bytes.byteLength!==4+size+N+(withXYZ?1599*64:0)||!!m.xyz8!==withXYZ)throw Error('三维数据格式不匹配');
     const raw=new Uint8Array(bytes,4+size,N);
     if(m.live!==true&&m.live!==false)throw Error('数据来源未知');
     if(m.live){
       if(m.origin!=='hardware'||!m.key||typeof m.key!=='string'||
          !Number.isFinite(m.age_ms)||m.age_ms<0||!Number.isSafeInteger(m.frame?.id))
         throw Error('实时标识不完整');
     }else if(!['inspection','development'].includes(m.origin))throw Error('数据来源冲突');
     if(advance)advance(m);
     const xyz=withXYZ?XYZSlots.inspect(m,raw,new Uint8Array(bytes,4+size+N)):null;
     if(!m.cam||!Number.isFinite(m.cam.fx)||m.accuracy_verified!==false)throw Error('缺少可信标定');
     return {m,raw,xyz};
  }
  return Object.freeze({decode});
})();
