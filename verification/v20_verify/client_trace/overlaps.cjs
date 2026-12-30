'use strict';
// Consume an already-validated *original* chain_lab finishLab() record in memory.
// Partial or ambiguous triples are excluded. Timing coincidence is not causality.
function overlaps(page,lo=-Infinity,hi=Infinity) {
  if (page.slab||!(lo<hi))throw Error('expected non-slab baseline and page clock bounds');
  const decoded=new Map(),seen=new Map();
  for (const row of page.decode)decoded.set(row[0],decoded.has(row[0])?null:row);
  for (const [t,id,crc] of page.frames)seen.set(id,[t,crc]);
  let comparable=0,coincident=0,verifyMs=0;
  const sample=[];
  for(let i=2;i<page.paint.length;i++) {
    const [a,ca,,aPainted]=page.paint[i-2], [b,cb,bEntered]=page.paint[i-1],
      [c,cc,cEntered]=page.paint[i];
    const [shown,crc]=seen.get(a)||[],B=decoded.get(b),C=decoded.get(c);
    if(!(lo<=shown&&shown<hi&&crc===ca&&a<b&&b<c&&B&&C&&B[1]===cb&&C[1]===cc&&
         aPainted<=shown&&B[4]<=bEntered&&C[4]<=cEntered))continue;
    comparable++;
    // B's verification and A's show ended before C occupied the main thread.
    // The next paint had not yet begun when A was seen.
    if(!(Math.max(aPainted,B[4])<C[3]&&C[3]<C[4]&&C[4]<=shown&&shown<=bEntered))continue;
    coincident++; verifyMs+=C[4]-C[3];
    if(sample.length<8)sample.push({a,b,c,thirdVerifyMs:C[4]-C[3],toRafMs:shown-C[4]});
  }
  return {comparable,coincident,verifyMs,sample};
}
module.exports={overlaps};
