// Loopback only. Decode and verify the actual binary body. No page or paint.
'use strict';
const http=require('node:http'),path=require('node:path'),fs=require('node:fs');
const assert=require('node:assert/strict');
const input=require('node:readline').createInterface({input:process.stdin,crlfDelay:Infinity});
const clock=()=>performance.now();
const recv=()=>new Promise(r=>input.once('line',r));
function validators(){
  const dir=path.resolve(__dirname,'../../../software/host_pc/geometry_v11/studio');
  global.window=global;
  for(const name of ['location-proof','xyz','frame-packet']){
    const code=fs.readFileSync(path.join(dir,name+'.js'),'utf8');
    assert.ok(code.includes("'hardware'"));
    // Same discriminator as LabWeb. Never fetch code from a live station.
    Function(code.replaceAll("'hardware'","'generated'"))();
  }
}
async function run(){
  validators();
  const cfg=JSON.parse(await recv());
  assert.ok(Number.isInteger(cfg.port)&&cfg.port>=1024&&cfg.port<=65535&&
    /^[a-f0-9]{48}$/.test(cfg.nonce)&&!cfg.slab&&cfg.relay==='0'&&cfg.probes.length===64);
  const agent=new http.Agent({keepAlive:true,maxSockets:1});
  function get(route){
    return new Promise((resolve,reject)=>{
      const request=http.get({host:'127.0.0.1',port:cfg.port,path:route,agent,
        headers:{'X-Generated-Only':cfg.nonce,'X-OmniStereo':'studio-v11'}},r=>{
        const first=clock();
        const size=Number(r.headers['content-length']??0);
        if(![200,204].includes(r.statusCode)||!Number.isSafeInteger(size)||size<0||size>2400000){
          request.destroy(Error('unexpected response'));return;
        }
        const buffer=new Uint8Array(size);
        let pos=0;
        r.on('error',reject);
        r.on('data',x=>{
          if(pos+x.length>size){r.destroy(Error('overrun'));return}
          buffer.set(x,pos);pos+=x.length;
        });
        r.on('end',()=>{
          if(!r.complete||pos!==size){reject(Error('short response'));return}
          resolve({body:buffer.buffer,hint:r.headers['x-omnistereo-frame'],first,ready:clock(),
            status:r.statusCode,mime:r.headers['content-type']?.split(';')[0]});
        });
      });
      request.setTimeout(3000,()=>request.destroy(Error('timeout')));
      request.on('error',reject);
    });
  }
  async function json(route){
    const out=await get(route);
    assert.equal(out.status,200);
    return JSON.parse(new TextDecoder().decode(out.body));
  }
  async function sync(){
    const rows=[];
    for(let i=0;i<8;i++){
      const then=clock(),{qpc,session}=await json('/bench-clock');
      rows.push([then,clock(),qpc,session]);
    }
    return rows;
  }
  try{
    const about=await json('/about');
    assert.ok(about.name==='Synthetic-Motion-Test'&&about.simulated===true&&about.physical===false&&
      about.catalog===false&&about.draw_relay==='0');
    const before=await sync(), rows=[];
    let finished=false,after='',last=0,empty=0,offline=0;
    const end=recv().then(line=>{assert.equal(line,'DONE');finished=true});
    process.stdout.write('READY\n');
    while(!finished){
      const {body,hint,first,ready,status,mime}=await get('/live?after='+encodeURIComponent(after)+'&lead=1');
      if(status===204){empty++;continue}
      if(mime==='application/json'){
        // Stream.head() explicitly reports a missing or expired exposure.
        // Preserve cursor and wall time. A real fault must stop this test.
        assert.ok(!hint && body.byteLength<=512);
        assert.deepEqual(JSON.parse(new TextDecoder().decode(body)),
          {live:false,origin:'generated',fault:false});
        offline++;
        await new Promise(resolve=>setTimeout(resolve,8));
        continue;
      }
      assert.equal(mime,'application/octet-stream');
      const {m,xyz,raw}=FramePacket.decode(body);
      const f=m.frame;
      assert.ok(m.live&&m.origin==='generated'&&f.id>last&&f.epoch===99&&hint===m.key&&
        xyz.frame===f.id&&xyz.count>0&&xyz.supported>0&&xyz.worst<=.14);
      last=f.id;after=hint;
      const words=[0,0];
      for(let j=0;j<64;j++){
        const [index,base]=cfg.probes[j],k=7*index,q=raw[k+4]+256*raw[k+5];
        assert.ok((q===base||q===base+4)&&(raw[k+6]&0x53)===0x43);
        if(q!==base)words[j>>>5]|=1<<(j&31);
      }
      const solid=m.solid;
      const modeled=solid?.state==='live';
      if(modeled)assert.ok(solid.frame===f.id&&solid.crc===f.crc&&solid.box.fresh&&
        solid.support>=2&&solid.initial!==f.id&&solid.box.dims.length===3&&
        solid.box.dims.every(v=>Number.isFinite(v)&&v>0));
      else assert.ok(!solid?.box);
      const done=clock();
      rows.push([f.id,f.crc,m.key,xyz.crc,f.cal,f.generation,m.rx_generation,
        xyz.count,words[0]>>>0,words[1]>>>0,first,ready,done,modeled,m.age_ms]);
    }
    await end;
    return {before,after:await sync(),empty,offline,rows,peak_kib:process.resourceUsage().maxRSS};
  }finally{agent.destroy()}
}
run().then(data=>process.stdout.write(JSON.stringify(data)+'\n')).catch(error=>{
  console.error('local verification failed',error.stack.split('\n').slice(0,4).join('\n'));
  process.exitCode=1;
}).finally(()=>input.close());
