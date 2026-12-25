'use strict';
// A window namespace for the same three unmodified browser validators.
// No DOM or camera APIs are used. The server accepts loopback requests only.
self.window=self;
importScripts('/location-proof.js','/xyz.js','/frame-packet.js');
const headers={'X-OmniStereo':'studio-v11'};
let pending=null,running=false;
const when=()=>performance.timeOrigin+performance.now();

function load(after){
  const abort=new AbortController(),start=when();
  const timer=setTimeout(()=>abort.abort(),700);
  const answer=(async()=>{
    try{
      const response=await fetch('/live?after='+encodeURIComponent(after),
          {mode:'same-origin',cache:'no-store',redirect:'error',headers,signal:abort.signal});
      if(!response.ok)throw Error('HTTP '+response.status);
      if(response.status===204)return {};
      if(!response.headers.get('content-type')?.includes('octet-stream')){
        const m=await response.json();
        if(m.live!==false)throw Error('缺少像素');
        return {packet:{m}};
      }
      return {bytes:await response.arrayBuffer()};
    }catch(error){return {error:error.message}}
    finally{clearTimeout(timer)}
  })();
  return {after,start,answer,abort};
}

function clear(){
  if(pending)pending.abort.abort();
  pending=null;
}
self.onmessage=async({data})=>{
  const {token,after}=data;
  if(running||typeof after!=='string'||!Number.isSafeInteger(token))throw Error('读取次序错误');
  running=true;
  try{
    if(pending?.after!==after)clear();
    const slot=pending||load(after);
    pending=null;
    let {packet,error,bytes}=await slot.answer;
    if(error)throw Error(error);
    if(bytes){
      packet=FramePacket.decode(bytes,m=>{
        if(!m.live||m.key===after)throw Error('时序不匹配');
        // Never display the next payload until it has been verified, even
        // when its HTTP transfer overlaps verification of this one.
        pending=load(m.key);
      });
    }
    self.postMessage({token,packet,start:slot.start},bytes?[bytes]:[]);
  }catch(error){
    clear();
    self.postMessage({token,error:error.message});
  }finally{running=false}
};
