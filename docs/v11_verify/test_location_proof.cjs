// Every input in this fixture is synthetic. No actual browser connection.
'use strict';
const assert = require('node:assert/strict');
const {crc32}=require('node:zlib');
const {chromium}=require('playwright'),fs=require('fs'),path=require('path');
(async()=>{
const b=await chromium.launch({channel:'msedge',headless:true});
try{
const ctx=await b.newContext({viewport:{width:1440,height:900}});
const h=path.resolve(__dirname,'../../host_pc/geometry_v11/studio');
const cam={fx:600,fy:600,cx:320,cy:240,baseline_mm:30,d_cx:0};
let frame=200;
const raw=Buffer.alloc(640*480*7);
for(let j=0;j<480;j++)for(let i=0;i<640;i++){
 const k=(j*640+i)*7;
 for(const o of [0,1]){
  const v=(i+o*30>175&&i+o*30<465&&j>151&&j<329)?42+((i+o*30)%55<1)*47:113+Math.floor(i*.05+j*.09);
  raw[k+o]=raw[k+o+2]=v;
 }
 raw.writeUInt16LE((raw[k]<102?30:11)*64,k+4);raw[k+6]=195;
}
const crc=crc32(raw),hw={x0:204,y0:158,x1:379,y1:280,x_mm:-60,y_mm:-25,z_mm:600};
const corners=[[-145,-89,600],[145,-89,600],[145,89,600],[-145,89,600]];
const proj=n=>corners.map(([x,y,z])=>[x+320-n*30,y+240]);
const plane={corners,xyz:[0,0,600],normal:[0,0,1],observed:[290,178],left:proj(0),right:proj(1)};
await ctx.route('**/*',async r=>{
 const url=new URL(r.request().url()),a=url.pathname;
 if(url.host!=='127.0.0.1:18900')return r.abort();
 if(['/','/studio.css','/space.js','/studio.js','/location-proof.js'].includes(a))
   return r.fulfill({body:fs.readFileSync(path.join(h,a==='/'?'index.html':a.slice(1))),contentType:a.endsWith('js')?'text/javascript':a==='/'?'text/html':'text/css'});
 if(a==='/about')return r.fulfill({json:{name:'OmniStereo-Studio',physical:true,catalog:false}});
 if(a==='/live'){
   await new Promise(x=>setTimeout(x,40));
   let m={frame:{id:frame++,epoch:98,crc},key:'k'+frame,tracking:{plane,stable:true},location_ms:33.52,loc_ok:true,loc_error:false,hw,confidence_layout:'axes_r4_q6_v11',
     accuracy_verified:false,cam,origin:'hardware',age_ms:31,live:true,invalid:10.3,trusted:64.52,alert_ms:31,dt:.13,
     rates:{sensor:30,processed:30,faces:29,intact:30,counts:{missing:2}},sectors:[0,1,2,2,0]};
   const json=Buffer.from(JSON.stringify(m));
   const len=Buffer.alloc(4);len.writeUInt32LE(json.length);
   return r.fulfill({body:Buffer.concat([len,json,raw]),contentType:'application/octet-stream'});
 }
 return r.fulfill({status:204});
});

const page=await ctx.newPage();
const errors=[];
page.on('pageerror',e=>errors.push(e.message));
await page.goto('http://127.0.0.1:18900/');
await page.waitForFunction(()=>window.studioStatus?.().seen>0,{},{timeout:10000});
const result=await page.evaluate(({cam,plane,hw,crc})=>{
 const raw=new Uint8Array(640*480*7);
 for(let r=0;r<480;r++)for(let c=0;c<640;c++){
   const k=(r*640+c)*7;
   for(let o=0;o<2;o++)raw[k+o]=raw[k+o+2]=(c+o*30>175&&c+o*30<465&&r>151&&r<329)?42+((c+o*30)%55<1)*47:113+Math.floor(c*.05+r*.09);
   const q=raw[k]<102?30:11;raw[k+4]=(q&3)<<6;raw[k+5]=q>>2;raw[k+6]=195;
 }
 const m={cam,origin:'hardware',live:true,accuracy_verified:false,frame:{id:1,crc},
   loc_ok:true,hw,confidence_layout:'axes_r4_q6_v11'};
 const p=window.LocatorProof;
 const a=p.inspect({m,plane,raw});
 const chipFree=p.inspect({m:{...m,hw:null},plane,raw});
 const patchFree=p.inspect({m,raw});
 const outside=p.inspect({m:{...m,hw:{...hw,x_mm:188}},plane,raw});
 let caught=0;
 for(const f of [()=>p.inspect({m:{...m,origin:'archive'},plane,raw}),
                  ()=>p.inspect({m,raw,box:{fresh:true}}),
                  ()=>{raw[6]^=1;return p.inspect({m,plane,raw})}]){
   try{f()}catch{caught++}
 }
 return {chip:a.chip,face:a.center,test:a.measured,noChip:chipFree.chip===null,
        noPatch:patchFree.center===null,miss:outside.both.some(x=>x<0),caught};
},{cam,plane,hw,crc});
assert.deepEqual(result.chip,[[260,215],[230,215]]);
assert.deepEqual(result.face,[[320,240],[290,240]]);
assert.equal(result.test.n,169);
assert.equal(result.test.median,0);
assert.equal(result.test.code,1920);
assert(result.noChip&&result.noPatch&&result.miss&&result.caught===3);
for(const [width,height] of [[1440,900],[1280,720],[1024,768],[390,844]]){
 await page.setViewportSize({width,height});await page.waitForTimeout(200);
 await page.click('#chipCompare');
 await page.waitForSelector('#sheet .locationProof',{timeout:3500});
 const r=await page.evaluate(()=>{
  const p=document.querySelector('.locationProof'),d=document.getElementById('sheet');
  return {width:document.documentElement.scrollWidth,body:d.scrollWidth-d.clientWidth,proof:p.scrollWidth-p.clientWidth,
          labels:p.querySelector('.seed').textContent,views:p.querySelectorAll('canvas').length};
 });
 console.log(width,r);
 assert(r.width<=width+2&&r.body<2&&r.proof<2&&r.views===2&&r.labels.includes('260.0'));
 if(process.argv.includes('--local-fixture')&&width===1440){
    await page.evaluate(()=>{document.getElementById('sheetTitle').textContent='合成图验证 · 定位对照'});
    await page.locator('#sheet').screenshot({path:path.resolve(h,'../../../.sim_out/v11/proof_fixture.png')});
 }
 await page.keyboard.press('Escape');
 await page.waitForFunction(()=>!document.querySelector('.locationProof'));
}
assert.deepEqual(errors,[]);
console.log('PASS projection, missing observations, CRC and four window sizes');
}finally{await b.close()}
})().catch(e=>{console.error(e);process.exitCode=1});
