// Independent protocol and CRC regression. No browser and no live data.
'use strict';
const assert=require('node:assert/strict'),{crc32}=require('node:zlib'),path=require('node:path');
global.window=global;
const app=path.resolve(__dirname,'../../software/host_pc/geometry_v11/studio');
require(path.join(app,'location-proof.js'));
require(path.join(app,'xyz.js'));
const N=640*480, bytes=new Uint8Array(7*N+17);
for(let i=0;i<bytes.length;i++)bytes[i]=(i*117+(i>>3)*71+(i>>7))&255;
let count=0;
for(let j=0;j<9;j++){
 for(const n of [...Array(80).keys(),501,640,65536-1,1599*64,7*N,7*N+1]){
   const x=bytes.subarray(j,j+n);
   assert.equal(LocatorProof.checksum(x),crc32(x));count++;
 }
}
// Alter an unprobed luma byte without touching the untouched disparities,
// addresses, flags or side-plane CRC. The image association must still fail.
const pixels=new Uint8Array(7*N),points=new Uint8Array(1599*64);
for(let k=0;k<points.length;k+=8)points[k]=255;
const frame={id:14,crc:crc32(pixels),epoch:99};
const m={frame,origin:'hardware',live:true,cam:{cx:320,cy:240,fx:600,fy:600,d_cx:0,baseline_mm:30},
         xyz8:{raw_crc:frame.crc,frame:frame.id,slots:12792,valid:0,version:1,crc:crc32(points)}};
assert.equal(XYZSlots.inspect(m,pixels,points).count,0);
for(const k of [0,1,N*2+5,N*7-7,N*7-6,N*7-4]){
 pixels[k]^=1;
 assert.throws(()=>XYZSlots.inspect(m,pixels,points));
 pixels[k]^=1;
}
console.log('PASS',count,'whole and misaligned checksums plus six luma changes');
