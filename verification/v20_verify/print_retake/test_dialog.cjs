// Same loop as the parcel desk. Only HTTP replies and sensor packets are generated.
'use strict';
const {readFileSync}=require('node:fs'),vm=require('node:vm'),path=require('node:path');
const assert=require('node:assert/strict');
const fixture=path.resolve(__dirname,'../logistics/test_turn_dispatch.cjs');
const code=readFileSync(fixture,'utf8'),end=code.lastIndexOf('(async()=>{');
assert.ok(end>0);
const init=vm.compileFunction(code.slice(0,end)+
  'return {s,$,book,press,action,turning,feed,rpc,faults,reviewStart,currentPanel,'+
  'packets:()=>packets,note:()=>lastMessage,wait:d=>{now+=d}}',
  ['require','__dirname'],{filename:fixture});
async function exercise(mode){
  const p=init(require,path.dirname(fixture)),{s,$,press,action,turning,feed,book,packets}=p;
  const parent=s.request;
  const search=await p.reviewStart();
  let discarded,again=0,b=0;
  s.request=async(route,opt)=>{
    const reply=await parent(route,opt);
    if(route.startsWith('/observation?')&&discarded&&packets().length===2){
      if(mode==='replay')reply.m.frames[3].crc=discarded.frames[6].crc;
      if(mode==='clock')reply.m.frames[0].tick=discarded.frame.tick;
    }
    if(route==='/repeat'&&packets().length===2){
      b++;
      if(!discarded){
        discarded=packets().pop();
        const event={phase:'retake',reason:'print_gap',request:discarded.request,total:1,
          retained:packets()[0].frame.id,discarded:discarded.frame.id,crc:discarded.frame.crc,
          repeat_only:true,metric_authorized:false,accuracy_verified:false};
        if(mode==='token')event.next='other';
        if(mode==='request')event.request=packets()[0].request;
        if(mode==='old')event.retained++;
        if(mode==='wrong')event.crc++;
        if(mode==='metric')event.metric_authorized=true;
        if(mode==='expired')p.wait(180001);
        return {m:event};
      }
      if(mode==='twice')return {m:{phase:'rejected',reason:'print_gap_twice'}};
    }
    return reply;
  };
  press(mode==='ordinary'?'确认同一只箱':'印刷纸箱');
  await feed(0,53);
  assert.equal(s.repeatState?.total,1);
  const ticket=s.repeatState.next;
  await feed(1,34);
  assert.ok(discarded);
  const cancel=['ordinary','request','wrong','token','old','expired','metric'].includes(mode);
  if(!cancel){
    assert.ok($('sheet').open&&action('确认原箱，补拍第二停'),p.note());
    assert.ok(turning()&&turning().prior.length===1);
    assert.equal(s.repeatState.next,ticket);
    assert.equal(turning().proofs.length,1);
    const confirm=action('确认原箱，补拍第二停');
    await feed(1,5);
    assert.equal(packets().length,1);
    if(mode==='decline')press('结束本组');
    else if(mode==='timeout'){p.wait(15001);confirm.click()}
    else if(mode==='changed'){await feed(2,2);confirm.click()}
    else{
      confirm.click();
      assert.ok(!$('sheet').open&&turning());
      const requests=p.rpc.length;
      await feed(1,8);
      assert.equal(p.rpc.length,requests,'newly confirmed B must settle again');
      await feed(1,32);
      if(mode==='ok'){
        assert.equal(s.repeatState?.total,2,p.note());
        assert.notEqual(s.repeatState.next,ticket);
        assert.notEqual(s.repeatState.frames[1],discarded.frame.id);
        await feed(2,40);
        assert.equal(s.repeatState?.total,3,p.note());
        press('按复测值分拣');
        assert.ok(!p.currentPanel().querySelector('.go').disabled);
        p.currentPanel().querySelector('.go').click();
        again=1;
      }
    }
  }
  assert.equal(turning(),null,mode);
  assert.equal(b,['ok','twice'].includes(mode)?2:1);
  assert.deepEqual(p.faults,[]);
  const rows=book.list();
  assert.equal(rows.length,again,mode);
  if(mode==='ok'){
    const row=rows[0];
    assert.equal(row.frames.split('|').length,24);
    assert.equal(row.revision.keys.length,16);
    assert.equal(search.length,2);
    // Every included exposure has its own ID + CRC, including rollover-safe time.
    for(const f of discarded.frames)assert.ok(!row.frames.includes(String(f.crc)));
    for(const group of packets())for(const f of group.frames)assert.ok(row.frames.includes(String(f.crc)));
  }else assert.ok(!s.repeatState);
}
(async()=>{
  const modes=['ok','decline','timeout','changed','twice','replay','clock','ordinary',
               'request','wrong','token','old','expired','metric'];
  for(const mode of modes)await exercise(mode);
  console.log('PASS printed retake',modes.length,'cases, 1 ledger row, 0 repeated exposures');
})().catch(e=>{console.error(e);process.exitCode=1});
