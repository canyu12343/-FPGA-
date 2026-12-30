'use strict';
// Remember at most the unarmed successor's early E99 *header*. This module
// never fetches, decodes, admits, paints or extends the lifetime of a frame.
const DrawRelay=(()=>{
  const key=/^[0-9a-f]{8}-[0-9a-f]{16}-[0-9a-f]{8}$/;
  const us=ms=>Math.round(ms*1000);
  const tag=n=>Number.isSafeInteger(n)&&n>=0;
  function newer(previous,current,adjacent){
    if(!key.test(previous)||!key.test(current))return false;
    const number=k=>parseInt(k.slice(0,8),16);
    const tick=k=>BigInt('0x'+k.slice(9,25));
    const step=(number(current)-number(previous))>>>0;
    const dt=BigInt.asUintN(64,tick(current)-tick(previous));
    return (adjacent?step===1:step>0&&step<0x80000000)&&dt>0n&&dt<(1n<<63n);
  }
  function create(mode,now){
    if(!['watch','1'].includes(mode)||typeof now!=='function')throw Error('invalid relay mode');
    const counts={mode,earlyHeaders:0,eligible:0,launched:0,completed:0,blocked:0};
    let saved,advanced,lastKey,sample;
    function reset(){
      saved=new WeakMap();
      advanced=new WeakSet();
      lastKey=sample=null;
    }
    reset();

    function remember(read,hint,resume){
      if(!read.lead||read.armed||read.abandoned||read.next||saved.has(read))return;
      counts.earlyHeaders++;
      if(!newer(read.after,hint,true))return;
      saved.set(read,{hint,resume,header:now(),arm:null,previousEnd:null});
    }
    function drop(read){
      if(read){saved.delete(read);advanced.delete(read)}
    }
    function promote(read,owner,after,withdrawAt){
      const row=saved.get(read);
      if(!row||row.arm!==null)return;
      const t=now();
      if(!read.armed||read.next||read.abandoned||read.owner!==owner||read.after!==after||
         !(read.start<=row.header&&row.header<=t&&t-read.start<withdrawAt)){
        saved.delete(read);
        return;
      }
      const resume=row.resume;
      row.resume=null;
      row.arm=t;
      counts.eligible++;
      if(mode!=='1')return;
      // Re-enter the original advance closure after admission. It checks
      // currentLive, ownership, last and the one-successor limit again.
      resume();
      if(read.next){
        if(read.next.armed||read.next.owner!==owner||read.next.after!==row.hint)
          throw Error('relay successor ownership');
        advanced.add(read.next);
        counts.launched++;
      }
    }
    function forward(read,packet,previous){
      // Only an early GET needs this additional fence. Empty and reset
      // responses still go to the original controller unchanged.
      if(!advanced.has(read)||!packet?.m?.live)return true;
      const a=previous?.m,b=packet.m;
      const ok=a?.key===read.after&&a?.frame?.epoch===99&&b.frame?.epoch===99&&
        tag(a.frame.generation)&&tag(a.frame.cal)&&tag(a.rx_generation)&&
        a.frame.generation===b.frame.generation&&a.frame.cal===b.frame.cal&&
        a.rx_generation===b.rx_generation&&newer(a.key,b.key,false);
      if(!ok)counts.blocked++;
      return !!ok;
    }
    function painted(read,packet,next,entered){
      const armed=saved.get(next);
      if(armed&&armed.arm!==null)armed.previousEnd=now();
      const row=saved.get(read);
      lastKey=sample=null;
      if(!row||row.previousEnd===null||row.hint!==packet.m.key||next.after!==row.hint||
         !packet.perf)return;
      const verified=packet.perf[2];
      // Read these timings only for a subsequently admitted, painted packet.
      // The next request may have started before verification finished.
      lastKey=packet.m.key;
      sample=Object.freeze([packet.m.frame.id,us(row.arm-row.header),
        us(row.previousEnd-row.arm),us(next.start-row.arm),
        us(verified-next.start),us(entered-verified)]);
      counts.completed++;
    }
    const stats=shownKey=>({...counts,sample:lastKey===shownKey?sample:null});
    return Object.freeze({remember,promote,forward,painted,drop,reset,stats});
  }
  return Object.freeze({create});
})();
