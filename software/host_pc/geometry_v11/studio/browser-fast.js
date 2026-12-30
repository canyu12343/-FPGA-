'use strict';
const BrowserFastBody=(()=>{
  const RAW=640*480*7, XYZ=1599*64, PREFIX=4+RAW+XYZ, LIMIT=128000;
  const TIERS=Object.freeze([8192,16384,32768,65536,LIMIT]);
  const KEY=/^[0-9a-f]{8}-[0-9a-f]{16}-[0-9a-f]{8}$/;
  function requireThat(ok,message){
    if(!ok){const e=Error(message);e.name='SlabValidationError';throw e}
  }
  function abortError(){return new DOMException('Retired live read','AbortError')}
  function move(buffer){
    const next=typeof buffer.transfer==='function'?buffer.transfer():
      structuredClone(buffer,{transfer:[buffer]});
    requireThat(buffer.byteLength===0,'buffer not detached');
    return next;
  }
  function checked(response,after){
    const field=name=>response.headers.get(name);
    requireThat(response.status===200&&response.body&&!response.body.locked&&
      field('Content-Type')==='application/octet-stream'&&
      [null,'identity'].includes(field('Content-Encoding')),'unsupported response');
    const key=field('X-OmniStereo-Frame'),digits=field('Content-Length');
    requireThat(typeof key==='string'&&KEY.test(key)&&key!==after,'invalid or duplicate key');
    requireThat(typeof digits==='string'&&/^[1-9][0-9]{6}$/.test(digits),'invalid length');
    const bytes=Number(digits),json=bytes-PREFIX;
    requireThat(json>=2&&json<=LIMIT,'outside envelope');
    // Fixed mode requires a negotiated sender. JSON trailing spaces count
    // towards the actual length field. Do not rewrite or pad received bytes.
    requireThat(TIERS.includes(json),'not a fixed envelope');
    return {bytes,json,key};
  }
  function complete(packet,size,buffer){
    const m=packet.m;
    requireThat(m.live===true&&m.origin==='hardware'&&m.key===size.key&&m.frame.epoch===99&&
      m.frame.id===parseInt(m.key.slice(0,8),16)&&m.frame.crc===parseInt(m.key.slice(-8),16)&&
      packet.raw.buffer===buffer&&packet.raw.byteOffset===4+size.json&&packet.raw.byteLength===RAW&&
      packet.xyz.v.buffer===buffer&&packet.xyz.v.byteOffset===4+size.json+RAW&&
      packet.xyz.v.byteLength===XYZ,'frame binding mismatch');
  }
  function cancel(stream){
    try{void stream?.cancel().catch(()=>{})}catch{}
  }

  // The original FramePacket.decode, not a second implementation. A returned
  // offer owns memory only. The original age, generation, view and paint checks
  // must all succeed before accepting that offer. Do not auto-accept on read.
  function create(decode){
    requireThat(typeof decode==='function','invalid mode');
    const slots=Array.from({length:3},()=>({free:true,buffer:null}));
    const counts={reads:0,offers:0,claims:0,dropped:0,failures:0,full:0,high:0,
      allocations:0,allocatedBytes:0,chunks:0,aborts:0,receivedBytes:0};
    const busy=()=>slots.reduce((n,s)=>n+Number(!s.free),0);
    const stats=()=>({...counts,busy:busy(),retained:slots.reduce((n,s)=>n+(s.buffer?.byteLength||0),0)});
    function reserve(bytes){
      const slot=slots.find(s=>s.free&&s.buffer?.byteLength===bytes)||
                 slots.find(s=>s.free&&!s.buffer)||slots.find(s=>s.free);
      if(!slot){counts.full++;throw Error('no free slot')}
      slot.free=false;
      counts.high=Math.max(counts.high,busy());
      return slot;
    }
    function storage(slot,length){
      let data=slot.buffer;
      slot.buffer=null;
      if(!data||data.byteLength!==length){
        data=new ArrayBuffer(length);
        counts.allocations++;counts.allocatedBytes+=length;
      }
      return data;
    }
    // Last release revokes ALL old typed arrays. No existing view can ever
    // silently refer to a more recent frame, even after repeated slot reuse.
    function retire(slot,data){
      try{slot.buffer=move(data)}
      catch{slot.buffer=null} // fail closed: abandon storage, never alias it
      slot.free=true;
    }
    function offer(slot,buffer,packet,signal){
      let open=true,pins=0;
      function detach(){
        if(!open)return false;
        signal.removeEventListener('abort',discard);
        open=false;
        return true;
      }
      function discard(){
        if(!detach())return false;
        counts.dropped++;
        retire(slot,buffer);
        return true;
      }
      function pin(){
        ++pins;
        let owned=true;
        function get(){requireThat(owned,'view released');return packet}
        return Object.freeze({
          get packet(){return get()},
          retain(){get();return pin()},
          release(){
            if(!owned)return false;
            owned=false;
            if(--pins===0)retire(slot,buffer);
            return true;
          }
        });
      }
      signal.addEventListener('abort',discard,{once:true});
      return Object.freeze({
        get packet(){requireThat(open,'offer withdrawn');return packet},
        discard,
        claim(){
          requireThat(!signal.aborted&&detach(),'offer withdrawn');
          counts.claims++;
          return pin();
        }
      });
    }
    async function read(response,{signal,after='',bodyReady}={}){
      counts.reads++;
      let slot,reader;
      const stop=()=>cancel(reader);
      try{
        requireThat(signal&&typeof signal.addEventListener==='function','abort signal required');
        if(signal.aborted)throw abortError();
        const spec=checked(response,after);
        slot=reserve(spec.bytes);
        reader=response.body.getReader({mode:'byob'});
        signal.addEventListener('abort',stop,{once:true});
        let data=storage(slot,spec.bytes),cursor=0;
        while(cursor<spec.bytes){
          const need=spec.bytes-cursor;
          const view=new Uint8Array(data,cursor,need);
          const {done,value}=await reader.read(view,{min:need});
          if(signal.aborted)throw abortError();
          requireThat(!done&&value instanceof Uint8Array&&value.byteLength>0&&
            value.byteOffset===cursor&&value.byteLength<=need&&
            value.buffer.byteLength===spec.bytes&&data.byteLength===0,'short or displaced body');
          data=value.buffer;
          cursor+=value.byteLength;
          counts.chunks++;
        }
        // A valid prefix must not mask trailing bytes or an unresolved stream.
        const eof=await reader.read(new Uint8Array(1));
        if(signal.aborted)throw abortError();
        requireThat(eof.done&&eof.value?.byteLength===0,'trailing data');
        requireThat(new DataView(data).getUint32(0,true)===spec.json,'wrong JSON length');
        counts.receivedBytes+=cursor;
        bodyReady?.();
        if(signal.aborted)throw abortError();
        const packet=decode(data);
        complete(packet,spec,data);
        if(signal.aborted)throw abortError();
        counts.offers++;
        return offer(slot,data,packet,signal);
      }catch(e){
        if(signal?.aborted)counts.aborts++;
        else counts.failures++;
        if(slot){slot.buffer=null;slot.free=true}
        cancel(reader||response?.body);
        if(signal?.aborted)throw abortError();
        throw e;
      }finally{
        signal?.removeEventListener?.('abort',stop);
        reader?.releaseLock();
      }
    }
    return Object.freeze({read,stats});
  }
  // The UI owns a lease only after successful admission. During synchronous
  // replacement the old owner is retained until BOTH canvas and Space have
  // switched. A new generation drops offers only, never a frozen exposure.
  function live(decode){
    const pool=create(decode),pending=new Map(),visible=new Set();
    let enabled=typeof ReadableStreamBYOBReader==='function'&&
        (typeof ArrayBuffer.prototype.transfer==='function'||typeof structuredClone==='function');
    function negotiate(response,read){
      if(!read?.slab)return false;
      const declared=response.headers.get('X-OmniStereo-Slab');
      try{
        requireThat(declared===null||declared==='fixed-v1','unknown envelope version');
        if(declared===null){
          // Older servers can also serve E98 without the XYZ suffix. Only
          // the original decoder decides which layout is valid for the frame.
          const n=response.headers.get('Content-Length');
          requireThat(response.status===200&&typeof n==='string'&&/^[1-9][0-9]{6}$/.test(n)&&
            Number(n)>=RAW+6&&Number(n)<=PREFIX+LIMIT&&
            [null,'identity'].includes(response.headers.get('Content-Encoding')),
            'invalid legacy envelope');
        }else checked(response,read.after);
      }catch(error){cancel(response.body);throw error}
      // The server or browser may be legacy. Fall back only BEFORE reading
      // a byte. A CRC failure or saturation must never revive another frame.
      if(declared===null){enabled=false;return false}
      try{
        const test=response.body.getReader({mode:'byob'});
        test.releaseLock();
      }catch(error){
        enabled=false;
        if(response.body.locked||response.bodyUsed)throw error;
        return false;
      }
      return true;
    }
    async function receive(response,read,signal,bodyReady){
      const token=await pool.read(response,{after:read.after,signal,bodyReady});
      if(signal.aborted||read.abandoned||pending.has(read)){
        token.discard();
        throw abortError();
      }
      read.slabVerified=true;
      pending.set(read,token);
      return token.packet;
    }
    function admit(read,packet){
      const next=pending.get(read);
      requireThat(!read.slabVerified||next,'retired offer');
      if(!next)return;
      requireThat(next.packet===packet,'wrong offer');
      visible.add(next.claim());
      pending.delete(read);
    }
    function keep(raw){
      for(const lease of visible)if(lease.packet.raw!==raw){
        lease.release();
        visible.delete(lease);
      }
    }
    function drop(read){
      pending.get(read)?.discard();
      pending.delete(read);
    }
    function retire(){for(const read of pending.keys())drop(read)}
    return Object.freeze({negotiate,receive,admit,keep,drop,retire,get enabled(){return enabled},
      stats:()=>({...pool.stats(),enabled,pending:pending.size,visible:visible.size})});
  }
  return Object.freeze({live});
})();
