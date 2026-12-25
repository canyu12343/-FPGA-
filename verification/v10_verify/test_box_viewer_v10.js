// Run the *exact* viewer routines, replacing only the DOM, clock and network.
'use strict';
const fs=require('node:fs'),path=require('node:path'),vm=require('node:vm');
const html=fs.readFileSync(path.join(__dirname,'../../software/host_pc/geometry_v10/box_live_v10.html'),'utf8');
const script=html.split('<script>')[1].split('</script>')[0];
const ids=Object.fromEntries([...html.matchAll(/ id="([^"]+)"/g)].map(a=>[a[1],element()]));
function element(){
 const ctx=new Proxy({createImageData:(w,h)=>({data:new Uint8ClampedArray(w*h*4)})},{get:(o,k)=>o[k]||(()=>{})});
 return {getContext:()=>ctx,classList:{toggle(){}},textContent:''};
}
const env={console,TextDecoder,TextEncoder,AbortController,clearTimeout(){},document:{getElementById:id=>ids[id],createElement:element,hidden:true},idle:[],setInterval:f=>env.idle.push(f),setTimeout(){},clock:200,performance:{now:()=>env.clock},assert:require('node:assert/strict')};
const tests=String.raw`
const tick=900000n,startTick=1n<<55n,buf=new Uint8Array(153600);
function data(i,w=4.95,h=2.5){
 globalThis.clock=200+50*i;
 return {uid:1+i,tick:String(startTick+tick*BigInt(i)),run:1,epoch:8,seq:500+i,code:'058AF3F0',seen:'16:21:30',fit:20,rx:29,ms:8,metric:false,dim:false,glare:false,loc_error:false,face:{
  n:225,side:null,disp:34.,res:.17,coverage:.8,upright:1,alignment:1,f:594,span:[170,85],
  points:[[320,240,2120]],poly:[[0,0],[1,0],[1,1],[0,1]],rpoly:[[0,0],[1,0],[1,1],[0,1]],center:[300,220],
  lengths:[w,h],axis:[0,0,1],corners:[[0,0,17],[w,0,17],[w,h,17],[0,h,17]],edges:[2,2,2,2]}};
}
const show=i=>paint(data(i),buf);
for(let i=0;i<4;i++)show(i);
assert.equal(scan,null);
show(4);
assert.ok(scan);assert.equal(scan.count,5);
$('take').onclick();
assert.ok(memory);assert.equal(scan,null);
for(let j=5;j<=16;j++)show(j);
assert.ok(!m.face.full);
for(let j=17;j<=24;j++)paint(data(j,1.25),buf);
assert.equal(m.face.full,true);assert.equal(m.face.fromPair,true);
assert.equal($('size').textContent,'1.98 ∶ 1.00 ∶ 0.50');
const s=scan,v=memory;
assert.equal(pairFit(v,{...s,run:2},false).match,undefined);
assert.equal(pairFit(v,{...s,epoch:9},false).match,undefined);
assert.equal(pairFit(v,{...s,seq:v.seq,firstTick:v.tick},false).match,undefined);
assert.equal(pairFit(v,{...s,time:v.time+130000},false).match,undefined);
assert.equal(pairFit(v,{...s,dir:[.5,.866,0]},false).match,undefined);
assert.equal(pairFit(v,{...s,h:v.h*1.12},false).match,undefined);
assert.equal(pairFit(v,{...s,w:v.w*.97},false).match,undefined);
assert.equal(pairFit(v,{...s,w:2.5,h:1.25},false).reason,'axis');
assert.equal(pairFit(v,{...s,w:2.5,h:1.25},true).match.z,4.95);
assert.equal(pairFit(v,{...s,w:2.5,h:2.5},true).reason,'ambiguous');
assert.equal(stableFrame([],null),null);
let oo=observation(m,clock),pile=[];
for(let k=0;k<8;k++)assert.equal(stableFrame(pile,oo),null);
for(let bad of [{n:10},{coverage:.5},{alignment:.5},{res:.9},{clipped:true},{edges:[0,0,2,2]}])
 assert.equal(observation({...m,face:{...m.face,...bad}},clock),null);
assert.equal(observation({...m,dim:true},clock),null);
const pre=m;
paint({...m,uid:m.uid+2},buf);assert.equal(m,pre);
$('toggle').onclick();assert.equal(hold,true);clock+=3000;document.hidden=false;idle[0]();assert.equal(m,pre);
$('toggle').onclick();assert.equal(hold,false);assert.equal(m,null);assert.equal(memory,null);
const full=data(88);
full.face.side={k:0,back:true,points:[],distance:1.25,n:48};
paint(full,buf);assert.equal(m.face.full,true);assert.ok(!m.face.fromPair);
$('points').onclick();$('texture').onclick();$('face').onclick();$('reset').onclick();
$('left').onclick();$('right').onclick();$('outline').onclick();
clock+=900;idle[0]();assert.equal(m,null);
assert.ok(tiles.every(t=>t.tag===null&&t.img.data.every(v=>v===0)));
assert.ok(pixels.every(t=>t[2].data.every(v=>v===0)));
assert.ok(!scriptText.includes('m.first'));
console.log('PASS exact viewer, two poses, direction, ambiguity, freshness, duplicate/crop/flat, static and controls');
`;
env.scriptText=script;
const network=String.raw`
(async ()=>{
 clear('start');document.hidden=false;
 const first=data(120);
 first.face.extra=[{k:1,back:true,n:500,points:[[330,255,2150]],distance:2}];
 first.face.side={k:0,back:true,n:750,points:[[330,210,2250]],distance:2};
 first.face.ground=true;first.face.static=false;
 first.face.optics={fx:594,fy:594,cx:320,cy:240,dc:0};
 Object.assign(first,{precision:true,preview:true,inspect:false});
 const feed=(obj,invalid=0)=>async (url,opts)=>{
  assert.ok(url.startsWith(obj.inspect?'/inspect/':'/scene/'));
  assert.equal(opts.method,'POST');assert.equal(opts.cache,'no-store');
  const json=new TextEncoder().encode(JSON.stringify(obj)),pos=4+json.length;
  const b=new ArrayBuffer(pos+153600+68480);
  new DataView(b).setUint32(0,json.length,true);new Uint8Array(b,4,json.length).set(json);
  new Uint8Array(b,pos,153600).fill(155);
  const g=new Uint16Array(34240);g.fill(2080);g[0]=invalid;
  new Uint8Array(b,pos+153600).set(new Uint8Array(g.buffer));
  return {status:200,arrayBuffer:async ()=>b}
 };
 globalThis.fetch=feed(first,6144);
 assert.equal(await receive('scene',generation),false);assert.equal(m,null);
 for(let mod of [{metric:true},{inspect:false,tick:'bad'},{preview:false},{ms:999}]){
  globalThis.fetch=feed({...first,...mod});
  assert.equal(await receive('scene',generation),false);assert.equal(m,null)
 }
 globalThis.fetch=feed(first);
 assert.equal(await receive('scene',generation),true);
 assert.ok(m.face.full&&m.face.extra.length===1);
 assert.equal($('inspect').disabled,false);
 $('right').onclick();$('world').onclick();assert.ok(plotPixels.some(x=>x!==0));
 assert.equal($('world').textContent,'看模型');assert.equal($('texture').disabled,true);
 $('world').onclick();assert.ok(plotPixels.every(x=>!x));
 assert.equal($('texture').disabled,false);
 const shot={...first,...data(125),face:{...first.face,static:true},fit:1512.,inspect:true};
 globalThis.fetch=feed(shot);
 await $('inspect').onclick();
 assert.ok(hold&&m.inspect&&m.face.static&&m.seq===625);
 assert.equal($('state').textContent,'已定格 · 全分辨率拟合');
 const grid=m.grid;
 clock+=1600;idle[0]();assert.equal(m.seq,625);
 $('toggle').onclick();assert.ok(!hold&&!m&&grid.every(x=>x===0));
 globalThis.fetch=feed({...first,...data(158),face:null});
 assert.equal(await receive('scene',generation),true);
 assert.equal($('world').disabled,true);assert.ok(plotPixels.some(x=>x!==0));
 clock+=1000;idle[0]();assert.ok(!m&&plotPixels.every(x=>!x));
 assert.ok(pixels.every(t=>t[2].data.every(v=>v===0)));
 assert.ok(tiles.every(t=>t.img.data.every(v=>v===0)));
 globalThis.fetch=feed({...first,...data(181)});
 const pending=receive('scene',generation);
 document.hidden=true;document.onvisibilitychange();
 assert.ok(!(await pending)&&!m);
 console.log('PASS scene/inspect, three panels, depth plot, stale clears and race with hidden page')
})()
`;
Promise.resolve(vm.runInNewContext(script+'\n'+tests+'\n'+network,env,{timeout:6000}))
 .catch(e=>{console.error(e);process.exitCode=1});
