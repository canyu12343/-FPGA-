'use strict';
// One E99 record at the chosen slot. All other groups must be canonical voids.
const assert=require('node:assert/strict'),{crc32}=require('node:zlib'),path=require('node:path');
global.window=global;
const app=path.resolve(__dirname,'../../software/host_pc/geometry_v11/studio');
require(path.join(app,'location-proof.js'));
require(path.join(app,'xyz.js'));
const raw=new Uint8Array(7*640*480),chip=new Uint8Array(1599*64),v=new DataView(chip.buffer);
for(let k=0;k<chip.length;k+=8)chip[k]=255;
const x=321,y=240,j=y*640+x,ordinal=Math.floor(j/24),packet=Math.floor(ordinal/8);
assert.equal(j%24,9);
raw[7*j+4]=128;raw[7*j+5]=7;raw[7*j+6]=195;
chip[8*ordinal]=j%192;chip[8*ordinal+1]=195;
v.setInt16(8*ordinal+2,4);v.setUint16(8*ordinal+6,2400);
const frame={id:14,crc:crc32(raw),tick:'944819130001',cal:444,generation:4,epoch:99};
const cam={cx:320,cy:240,fx:600,fy:600,d_cx:0,baseline_mm:30};
const xyz8={raw_crc:frame.crc,frame:frame.id,slots:12792,valid:1,version:1,crc:crc32(chip)};
const tracking={stable:true,votes:4,plane:{corners:[[-40,-40,600],[40,-40,600],[40,40,600],[-40,40,600]]}};
const record={ordinal,slot:j%192,packet,uv:[x,y],right:[x-30,y],q6:1920,flags:195,xyz_mm:[1,0,600],
    support:11,considered:13,residual_px:0,spread_px:.1,face:[0,1,2,3],clearance_px:39};
const surface={available:true,record,token:{...frame},cloud_crc:xyz8.crc,source:'plane',elapsed_ms:2};
const m={frame,cam,xyz8,tracking,surface,confidence_layout:'axes_r4_q6_v11',dt:0,dark:false,dim:false,
   origin:'hardware',loc_ok:true,loc_error:false,live:true};
const rejected=(origin,f)=>{
  const meta=structuredClone(origin);
  f(meta,meta.surface.record,meta.surface);
  assert.throws(()=>XYZSlots.inspect(meta,raw,chip));
  faults++;
};
let faults=0;
assert.deepEqual(XYZSlots.inspect(m,raw,chip).surface,record);
assert.equal(XYZSlots.inspect({...m,surface:undefined},raw,chip).surface,null);
assert.equal(XYZSlots.inspect({...m,surface:{available:false,reason:'off',elapsed_ms:0}},raw,chip).surface,null);
for(const key in frame)rejected(m,(_,r,s)=>s.token[key]+=1);
for(const key of ['q6','ordinal','packet','slot','flags'])rejected(m,(_,r)=>r[key]++);
for(const key of ['xyz_mm','uv','right'])
  for(let u in record[key])rejected(m,(_,r)=>r[key][u]++);
for(const f of [a=>a.loc_ok=false,a=>a.dark=true,a=>a.dim=true,a=>a.loc_error=true,a=>a.dt=2,
 a=>a.tracking.votes=2,a=>a.tracking.stable=false,a=>a.tracking.plane.corners[0]=[39,-39,600],
 (a,r,s)=>s.cloud_crc++,(a,r,s)=>s.available=false,(a,r,s)=>s.elapsed_ms=-1,(a,r)=>r.face[1]=3,
 (a,r)=>r.support=7,(a,r)=>r.clearance_px=1,(a,r)=>r.considered=9,(a,r)=>r.spread_px=NaN,
 a=>a.solid={state:'live'},(a,r,s)=>s.source='standing'])rejected(m,f);
const b=structuredClone(m);
const face=b.tracking.plane.corners;
b.solid={state:'live',support:2,frame:14,crc:b.frame.crc,box:{fresh:true,
  corners:[...face,...face.map(([x,y])=>[x,y,720])]}};
b.surface.source='box';
assert.equal(XYZSlots.inspect(b,raw,chip).surface.ordinal,ordinal);
for(const f of [a=>a.solid.support=1,a=>a.solid.frame++,a=>a.solid.crc++,a=>a.solid.box.fresh=false])
  rejected(b,f);
const c=structuredClone(m);
c.tracking={stable:false};
Object.assign(c.surface,{source:'standing',component:{window:[220,190,408,288]},
   votes:3,optical_votes:2,edges:['left','right'].map(side=>({side,rows:17,inner:12,outer:11}))});
assert.equal(XYZSlots.inspect(c,raw,chip).surface.ordinal,ordinal);
for(const f of [(a,r,s)=>s.component.window[2]=319,(a,r,s)=>s.votes=2,(a,r,s)=>s.optical_votes=1,
  (a,r,s)=>s.edges.length=0,(a,r,s)=>s.edges[0].outer=2,a=>a.tracking.stable=true])
  rejected(c,f);
for(const f of [(a,r,s)=>s.edges.pop(),(a,r,s)=>s.edges[0].side='right',(a,r,s)=>s.votes=3.4])
  rejected(c,f);
const p=structuredClone(c);
p.hw={x0:300,x1:330,y0:218,y1:264,z_mm:600};
delete p.surface.edges;delete p.surface.optical_votes;
Object.assign(p.surface,{source:'patch',normal:[0,0,1],correlation:.94,edge_counts:[11,14,19]});
assert.equal(XYZSlots.inspect(p,raw,chip).surface.ordinal,ordinal);
for(const f of [a=>delete a.hw,(a,r,s)=>s.normal[0]=.2,(a,r,s)=>s.correlation=.3,
   (a,r,s)=>s.edge_counts[1]=4,(a,r)=>r.spread_px=.2,(a,r)=>r.support=9,
   (a,r,s)=>s.votes=2,(a,r,s)=>s.component.window[1]=250])rejected(p,f);
const partial=structuredClone(p);
partial.surface.rim={edge:'top',left:[[222,170],[410,171]],right:[[192,170],[380,171]]};
assert.equal(XYZSlots.inspect(partial,raw,chip).surface.ordinal,ordinal);
for(const f of [(a,r,s)=>s.rim.edge='bottom',(a,r,s)=>s.rim.edge='x',
    (a,r,s)=>s.rim.dims=[4,5,1],(a,r,s)=>s.rim.right[0][1]++,
    (a,r,s)=>s.rim.left[0][0]-=2,(a,r,s)=>s.rim.right[1][0]=Infinity,
    (a,r,s)=>s.rim.left.reverse(),(a,r,s)=>delete s.rim.right])rejected(partial,f);
rejected(m,(a,r,s)=>s.rim=partial.surface.rim);
console.log('PASS plane, cuboid, isolated foreground, patch, void and legacy descriptors;',faults,'tamper cases');
