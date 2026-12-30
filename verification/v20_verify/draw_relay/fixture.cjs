'use strict';
// Controllable HTTP arrivals and tasks around the actual scheduler in memory.
// No real fetch, UI, clock, hardware, worker process or RAF.
const assert=require('node:assert/strict');
const {section,source}=require('./patch_check.cjs');
const factory=new Function('env',[
 "'use strict';",
 'const {performance,config,fetch,setTimeout,clearTimeout,requestAnimationFrame,cancelAnimationFrame,MessageChannel,FramePacket,client,document}=env;',
 'const canvas={classList:{contains:()=>false}},Space={revokeInk(){}},stationXYZ=true;',
 'let archive=false,cloud=false,frozen=false,snapshot=false,shown=null,last="",turning=null,repeatState=null;',
 'const $=()=>({open:false}); function status(){} function set(){} function canRotate(){return false}',
 source('browser-fast.js'),source('draw-relay.js'),
 section('let generation=','const canvas='),
 section('const headers=','const colors='),
 section('function offline(','function freeze('),
 section('function currentLive(','setInterval(()=>'),
 'function show(packet){env.paint(packet);shown=packet;slabs?.keep(shown.raw)}',
 'function clear(){shown=null;slabs?.keep(null)}',
 section('if(lead&&stationXYZ&&client.physical&&client.draw_relay','targetSearch?.refresh();'),
 'return {tick,transport,stop(){frozen=true;newContext()},state(){return {generation,last,seen,accepted,headerReads,verifyFailures,',
 'shown:shown?.m.frame.id,age:age(),blocked:!!paintTurn,pending:ctrl.size,stats:drawRelay?.stats(shown?.m.key),slab:slabs?.stats()}}};'
].join('\n'));
const flush=()=>new Promise(resolve=>setImmediate(resolve));
const hex=(n,width)=>n.toString(16).padStart(width,'0');
const key=id=>hex(id,8)+'-'+hex(20*(id+1),16)+'-0000002a';
function fixture(mode='1',{cost=0,slab=false,lead=true,fail=-1}={}){
  let serial=0,now=1000;
  const requests=[],painted=[],tasks=[],timers=new Map(),raf=new Map(),seen=[];
  function later(fn,ms,...args){
    const id=++serial;
    timers.set(id,{time:now+ms,fn,args});return id;
  }
  async function at(ms){
    const goal=1000+ms;
    for(let n=0;n<50;n++){
      await flush();
      const job=[...timers].sort((a,b)=>a[1].time-b[1].time)[0];
      if(!job||job[1].time>Math.max(goal,now)){now=Math.max(goal,now);return}
      const [id,{fn,args,time}]=job;
      timers.delete(id);now=Math.max(now,time);fn(...args);
    }
    throw Error('timer spin');
  }
  function fetch(url,{signal}){
    let post,payload;
    const response=new Promise(ok=>{post=ok});
    const body=new Promise(ok=>{payload=ok});
    const read={at:now-1000,url,signal,post,
      header(id){post({ok:true,status:200,arrayBuffer:()=>body,headers:{
        get:name=>name==='content-type'?'application/octet-stream':key(id)}})},
      send(id,extra={}){
        this.header(id);
        payload({raw:true,m:{key:key(id),live:true,origin:'hardware',age_ms:6,held_ms:0,
          frame:{epoch:99,id,crc:42,cal:3,generation:1},rx_generation:8,tracking:{stable:true},...extra}});
      },
      reset(){post({ok:true,status:200,headers:{get:()=> 'application/json'},json:async()=>({live:false})})},
      empty(){post({ok:true,status:204})}
    };
    requests.push(read);
    return response;
  }
  class Channel{
    constructor(){
      this.port1={close(){}};
      this.port2={close(){},postMessage:()=>tasks.push(this.port1.onmessage)};
    }
  }
  const api=factory({performance:{now:()=>now},fetch,client:{physical:true,draw_relay:mode},
    document:{hidden:false},MessageChannel:Channel,setTimeout:later,clearTimeout:id=>timers.delete(id),
    requestAnimationFrame:fn=>{raf.set(++serial,fn);return serial},cancelAnimationFrame:id=>raf.delete(id),
    config:new URLSearchParams('pipeline=1&lead='+Number(lead)+'&slab='+Number(slab)),
    FramePacket:{decode:slab?require('../../v19_verify/browser_fast_test.cjs').decoder():
      (packet,advance)=>{advance?.(packet.m);if(packet.m.bad)throw Error('rejected payload');return packet}},
    paint(packet){
      const id=packet.m.frame.id;
      if(id===fail)throw Error('paint rejected');
      painted.push(id);
      if(painted.length===1)now+=cost;
    }});
  void api.tick();
  async function refresh(ms){
    await at(ms);
    const pending=Array.from(raf.values());raf.clear();
    for(const fn of pending){fn(now);await flush()}
    const id=api.state().shown;
    if(id!==undefined&&id!==seen.at(-1)?.id)seen.push({id,ms:now-1000});
    // Other rAF observers in this rendering turn must see the older canvas.
    while(tasks.length){tasks.shift()();await flush()}
    return id;
  }
  return {...api,requests,painted,at,refresh,seen,flush};
}
module.exports={fixture,flush,key,hex};
