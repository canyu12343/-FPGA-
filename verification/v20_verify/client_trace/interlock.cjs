'use strict';
// In-memory trial on the generated page only. Preserve all HTTP and paint gates.
const assert = require('node:assert/strict');
const once = (s, old, next) => {
  assert.equal(s.split(old).length, 2, 'studio entry point changed: '+old);
  return s.replace(old, next);
};
function experiment(source) {
  assert(source.includes("packet.m.origin==='generated'")&&!source.includes("'hardware'"),
    'generated chain only');
  // Existing turn promise, timer, abort and release. No second waiter/timer.
  const wait = 'function waitTurn(turn){\n   return new Promise(resolve=>{';
  source = once(source, wait, wait.replace('return new', 'return turn.wait=new'));
  const body = 'if(!pooled){bytes=await bound(r.arrayBuffer());bodyReady()}';
  return once(source, body, body+`
     // C can complete while B waits for A's animation frame. Let A and
     // then B go first. No delay to the GET, reset path, or slab reader.
     if(!pooled&&hint!==null&&reader&&!reader.armed&&paintTurn?.wait){
       const ok=await bound(paintTurn.wait);
       if(!ok||abort.signal.aborted||reader.abandoned||!reader.armed||
          reader.owner!==generation||reader.after!==last||!currentLive())throw abortError();
     }`);
}
module.exports = {experiment};
