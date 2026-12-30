'use strict';
// Observe the requests of the actual turn controller. Only the synthetic
// server's forecast response is varied. Never open a browser or a socket.
const assert=require('node:assert/strict');
const {walk}=require('../flow_check/test_focus_flow.cjs');

async function track(mode){
  const seen=[],expected=mode==='normal'?'':'长';
  function configure(s){
    s.client.axis_guidance=mode!=='disabled';
    const upstream=s.request;
    s.request=async(url,opt)=>{
      const response=await upstream(url,opt);
      if(url!=='/repeat'){
        assert.equal(opt?.headers?.['X-View-Axis'],undefined);
        return response;
      }
      const headers=opt.headers;
      seen.push([response.m.total,headers['X-View-Axis'],Object.keys(headers).sort()]);
      if(response.m.total===2 && (mode==='bad'||mode==='changed')){
        response.m.view_priority={axes:mode==='bad'?'W':'L',stop:3,
          forecast:true,metric_authorized:false};
      }
      return response;
    };
  }
  await walk(expected?431:450,expected,{configure,refuse:mode==='bad'});
  assert.equal(seen.length,mode==='bad'?2:3);
  for(const [n,axis,keys] of seen){
    const use=n===2 && expected && mode!=='disabled';
    assert.equal(axis,use?'L':undefined);
    assert.deepEqual(keys,['X-Observation','X-Series','X-Upright',...(use?['X-View-Axis']:[])]);
  }
}
(async()=>{
  for(const mode of ['disabled','normal','preserve','bad','changed'])await track(mode);
  console.log('PASS disabled, normal, preserve, wrong reply withdrawn, axis-only B request');
})().catch(e=>{console.error(e);process.exitCode=1});
