// Fail-closed regression of both transfer paths. All inputs are procedural.
'use strict';
const assert=require('node:assert/strict'),path=require('node:path'),{crc32}=require('node:zlib');
const app=path.resolve(__dirname,'../../software/host_pc/geometry_v11/studio');
global.self=global;
global.importScripts=(...paths)=>{
  for(const src of paths){
    assert.match(src,/^\/[a-z-]+\.js$/);
    require(path.join(app,src.slice(1)));
  }
};
const points=new Uint8Array(1599*64),raster=new Uint8Array(640*480*7);
for(let i=0;i<points.length;i+=8)points[i]=255;
function valid(id){
  const crc=crc32(raster);
  return {origin:'hardware',live:true,frame:{epoch:99,id,crc},key:'frame'+id,age_ms:3,
    accuracy_verified:false,cam:{cx:320,cy:240,fx:600,fy:600,d_cx:0,baseline_mm:30},
    xyz8:{version:1,slots:points.length/8,frame:id,valid:0,raw_crc:crc,crc:crc32(points)}};
}
function encode(m,extra=true){
  const meta=Buffer.from(JSON.stringify(m)),size=Buffer.alloc(4);
  size.writeUInt32LE(meta.byteLength);
  return Buffer.concat(extra?[size,meta,raster,points]:[size,meta,raster]).buffer;
}
let reply,queue=[];
const reads=[];
global.fetch=async(url,parameters)=>{
  assert.equal(parameters.mode,'same-origin');
  assert.equal(parameters.cache,'no-store');
  assert.equal(parameters.headers['X-OmniStereo'],'studio-v11');
  reads.push(url);
  const next=queue.shift();
  assert(next,'unexpected speculative read');
  return new Response(next.data??null,{status:next.status||200,
    headers:{'content-type':next.type||'application/octet-stream'}});
};
global.postMessage=(val,transfer)=>{
  assert.equal(reply,undefined);
  reply=structuredClone(val,{transfer});
};
require(path.join(app,'live-reader.js'));
let token=0;
async function request(after){
  reply=undefined;
  await self.onmessage({data:{after,token:++token}});
  assert.equal(reply.token,token);
  return reply;
}
async function run(){
  const original=valid(12);
  assert.equal(FramePacket.decode(encode(original)).xyz.frame,12);
  for(const bad of [{key:''},{frame:{}},{age_ms:-1},{age_ms:'4'},{origin:'development'},
           {live:false},{xyz8:null},{cam:null},{accuracy_verified:true},{live:'true'}]){
    assert.throws(()=>FramePacket.decode(encode({...original,...bad})));
  }
  for(const origin of ['inspection','development']){
    const p=FramePacket.decode(encode({origin,cam:original.cam,live:false,accuracy_verified:false},false));
    assert.equal(p.m.origin,origin);
    assert.equal(p.xyz,null);
  }
  for(const part of [0,1,3,4,18,65000,640*480*7,encode(original).byteLength-1]){
    assert.throws(()=>FramePacket.decode(encode(original).slice(0,part)));
  }
  for(const offset of [1,points.length+9,points.length+7*640*480]){
    const corrupt=encode(valid(13)),u=new Uint8Array(corrupt);
    u[u.length-offset]^=1;
    assert.throws(()=>FramePacket.decode(corrupt));
    // The worker can already be receiving 14 as it discovers an error in 13.
    // Discard both and request 15 from the last acknowledged key, 12.
    queue=[{data:encode(original)},{data:corrupt},{data:encode(valid(14))},
           {data:encode(valid(15))},{status:204}];
    const good=await request('');
    assert.equal(good.packet.xyz.frame,12);
    assert.equal(good.packet.raw.buffer,good.packet.xyz.v.buffer);
    assert.equal(good.packet.raw.length,raster.length);
    const failed=await request('frame12');
    assert(failed.error&&!failed.packet);
    const back=await request('frame12');
    assert.equal(back.packet.xyz.frame,15);
    const none=await request('frame15');
    assert(!none.packet&&!none.error);
    assert.deepEqual(reads.splice(0),['','frame12','frame13','frame12','frame15'].map(x=>'/live?after='+x));
    assert(!queue.length);
  }
  queue=[{data:encode(valid(5))},{type:'application/json',data:JSON.stringify({live:false})},{status:503}];
  assert((await request('frame5')).error);
  assert.equal((await request('frame5')).packet.m.live,false);
  assert((await request('')).error);
  console.log('PASS headers, lengths, luma, XYZ, transfer, stale, error and recovery');
}
run().catch(e=>{console.error(e);process.exitCode=1});
