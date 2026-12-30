'use strict';
// Three generated E99 packets reused read-only. Never sent to a server.
const assert = require('node:assert/strict');
const {readFileSync} = require('node:fs');
const {join} = require('node:path');
const {crc32} = require('node:zlib');
const source = file => readFileSync(join(__dirname, '../../../software/host_pc/geometry_v11/studio', file),
  'utf8').replaceAll('\r\n', '\n').replaceAll("'hardware'", "'generated'");
const w = {};
new Function('window', source('location-proof.js'))(w);
new Function('window','LocatorProof', source('xyz.js'))(w, w.LocatorProof);
new Function('window','XYZSlots', source('frame-packet.js'))(w, w.XYZSlots);
const hex = (n, len=8) => n.toString(16).padStart(len,'0');

function packet(id) {
  const slots=1599*8, size=2048, n=640*480*7;
  const data=new ArrayBuffer(4+size+n+slots*8), raw=new Uint8Array(data,4+size,n);
  const xyz=new Uint8Array(data,4+size+n), v=new DataView(data,xyz.byteOffset);
  // Quarter-mm XYZ for 16 px disparity, plus distinct generated left intensities.
  const cam={fx:600,fy:600,cx:320,cy:240,d_cx:0,baseline_mm:32};
  for(let j=0;j<slots;j++) {
    const i=24*j+9,t=8*j;
    raw[7*i+2]=(i+id)&255; raw[7*i+5]=4; raw[7*i+6]=195;
    xyz[t]=i%192; xyz[t+1]=195;
    v.setInt16(t+2,8*(i%640-320)); v.setInt16(t+4,8*(Math.floor(i/640)-240));
    v.setUint16(t+6,8*600);
  }
  const crc=crc32(raw), key=hex(id)+'-'+hex(id*200,16)+'-'+hex(crc);
  const m={live:true,origin:'generated',key,cam,accuracy_verified:false,age_ms:4,held_ms:0,
    capture_class:42,rx_generation:1,frame:{epoch:99,id,crc,cal:5,generation:3},
    xyz8:{version:1,slots,frame:id,raw_crc:crc,crc:crc32(xyz),valid:slots},
    tracking:{stable:true},solid:{state:'live',box:{fresh:true},frame:id,crc,initial:1}};
  new DataView(data).setUint32(0,size,true);
  const meta=Buffer.from(JSON.stringify(m)); assert(meta.length<=size);
  new Uint8Array(data,4,size).fill(32).set(meta);
  return {data,key,crc};
}
module.exports={source,packet,decode:w.FramePacket.decode};
