'use strict';
// Inspect deployed entry points directly. No patch application or browser.
const assert=require('node:assert/strict');
const fs=require('node:fs'),path=require('node:path'),vm=require('node:vm');
const root=path.resolve(__dirname,'../../..');
const read=p=>fs.readFileSync(path.join(root,p),'utf8').replaceAll('\r\n','\n');
const source=name=>read('software/host_pc/geometry_v11/studio/'+name);
const studio=source('studio.js'),server=source('server.py'),index=source('index.html');
const present=read('verification/v19_verify/present.cjs');
new vm.Script(studio);
new vm.Script(present);
assert(index.includes('src="/draw-relay.js" defer')&&
  index.indexOf('/draw-relay.js')<index.indexOf('/studio.js'));
assert(server.includes('"draw-relay.js": ("draw-relay.js", "text/javascript")')&&
  server.includes('PG200_DRAW_RELAY')&&server.includes('draw_relay=self.server.draw_relay'));
assert(studio.includes('drawRelay?.promote(')&&studio.includes('drawRelay?.stats('));
assert(present.includes('out.drawRelay.samples.push(')&&present.includes('out.drawRelay.end='));
function section(start,end){
  const a=studio.indexOf(start),b=studio.indexOf(end,a+1);
  assert(a>=0&&b>a,'missing production reader '+start);
  return studio.slice(a,b);
}
module.exports={section,source};
