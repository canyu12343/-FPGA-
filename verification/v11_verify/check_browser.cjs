// Local ephemeral test server only. Production sessions use no synthetic loader.
'use strict';
const {chromium}=require('playwright'), assert=require('node:assert/strict');
const url=process.argv[2], synthetic=process.argv[3]==='--synthetic';
assert.match(url,/^http:\/\/127\.0\.0\.1:\d{4,5}$/);
assert(synthetic?new URL(url).port!=='18613':url==='http://127.0.0.1:18613');
(async()=>{
  const browser=await chromium.launch({channel:'msedge',headless:true,
    args:['--disable-background-networking','--disable-sync','--disable-extensions']});
  try{
    const page=await browser.newPage({viewport:{width:1540,height:900}});
    const problems=[];
    page.on('pageerror',e=>problems.push(e.message));
    await page.goto(url,{waitUntil:'domcontentloaded'});
    await page.waitForFunction(w=>document.querySelector('#live').textContent===w,synthetic?'合成测试':'硬件在线',{timeout:18000});
    if(synthetic){
      await page.waitForFunction(()=>document.querySelector('#len').textContent!=='—');
      assert.equal(await page.locator('#len').textContent(),'168.0');
      assert((await page.textContent('#aim')).includes('已拟合 #'));
      // The fixture deliberately emits only one unique exposure. Lock it while
      // decoding ten packets and painting a full-page fixture on a loaded PC.
      // Never extend the production freshness deadline to cover test time.
      await page.evaluate(()=>{if(!online||paused||!shown)throw Error('missing active sample');pause(true);});
      const profiles=await page.evaluate(async()=>{
        const outcomes=[];
        for(const epoch of [92,93,94,95,96,97,1,0,98,99]){
          const m={...shown.m,frame:{...shown.m.frame,epoch}};
          const h=new TextEncoder().encode(JSON.stringify(m)),size=new Uint32Array([h.length]);
          try{
            await unpack(new Response(new Blob([size,h,shown.p])));
            outcomes.push(epoch);
          }catch(e){if(!/frame metadata/.test(e.message))throw e;}
        }
        return outcomes;
      });
      assert.deepEqual(profiles,[92,93,94,95,96,97]);
      const marker=await page.evaluate(()=>{
        const m=shown.m;
        const rigid={...m.shots.rigid,support:{original:'no_supported_fit',selected:'quality'},
          depth_proof:{cells:6,agree:100,trusted:111}};
        report({...shown,m:{...m,shots:{...m.shots,rigid}}});
        const labels=['fitState','aim','surface','modelId'].map(x=>document.getElementById(x).textContent);
        report(shown);
        return labels;
      });
      assert.equal(marker[0],'同帧复核');
      assert(marker[1].includes('同帧复核 #')&&marker[2].includes('100 / 111')&&marker[3].includes('待量尺'));
      const matching=await page.evaluate(()=>{
        const m={...shown.m,exact_surface:true,source:'live'};
        function bind(change={}){
          return !!surfaceNow({...m,shots:{fast:{key:m.key,frame:{...m.frame,...change}}}});
        }
        return [bind(),...['id','cal','epoch','generation','crc','tick'].map(k=>bind({[k]:-1}))];
      });
      assert.deepEqual(matching,[true,false,false,false,false,false,false]);
      if(process.env.CHECK_TEST_LAYOUT==='1'){
        const a=await page.evaluate(()=>[shown.m.frame.cal,shown.m.frame.crc,shown.m.frame.tick]);
        // CRC of the synthetic fixture with three disjoint confidence columns.
        assert.deepEqual(a,[2669364899,950558690,'4321']);
        await page.screenshot({path:'.sim_out/v11/synthetic_test.png',fullPage:true});
      }
      await page.evaluate(()=>pause(false));
      await page.waitForFunction(()=>!paused&&online&&shown?.m?.source==='live');
    }else{
      // Numeric DOM assertions only. Never screenshot, trace, record, or export the camera feed.
      await page.waitForTimeout(3100);
      if(process.env.CHECK_ROI==='1'){
        await page.waitForFunction(()=>online&&overlay(shown.m,4),null,{timeout:12000});
        const local=await page.evaluate(()=>{
          const m=shown.m;
          return [0,1,2,3,4,5,6].map(i=>overlay(m,i)).concat(
            overlay({...m,source:'rigid'},4),overlay({...m,hw_visible:false},4));
        });
        assert.deepEqual(local,[false,false,true,false,true,true,false,false,false]);
        await page.click('#proposal');
        assert(await page.evaluate(()=>!annotate&&!overlay(shown.m,4)));
        await page.click('#proposal');
        assert(await page.evaluate(()=>annotate));
        console.log('PASS current-frame FPGA proposal, left-raster coordinates, switch');
        if(process.env.CHECK_CURRENT==='1'){
          await page.waitForFunction(()=>!!surfaceNow(shown.m)?.plane,null,{timeout:10000});
          const proof=await page.evaluate(()=>{
            const m=shown.m,s=surfaceNow(m);
            return [m.frame.id,s.frame.id,s.plane.corners.length,s.kernel,m.key===s.key];
          });
          assert(proof[0]===proof[1]&&proof[2]===4&&proof[3]==='native'&&proof[4]);
          console.log('PASS exact surface from delivered image',proof);
        }
      }
      if(process.env.CHECK_TURN==='1'){
        await page.locator('#turn summary').click();
        await page.click('#front');
        await page.waitForFunction(()=>!pending);
        console.log('first response',await page.locator('#turnNote').textContent());
        assert(await page.evaluate(()=>firstFace.length>0));
        console.log('first front verified');
        await page.waitForTimeout(1300);
        // No motion of the real target. The repeat must not be accepted.
        await page.click('#front');
        await page.waitForFunction(()=>!pending);
        assert(await page.evaluate(()=>!paused&&firstFace.length>0));
        console.log('repeat control',await page.locator('#turnNote').textContent());
        await page.click('#clear');
        await page.waitForFunction(()=>!pending&&!firstFace);
        await page.locator('#turn summary').click();
      }
    }
    const fields=await page.evaluate(()=>['seq','fps','hz','skew','invalid','trust','alertTime','locTime'].map(k=>document.getElementById(k).textContent));
    assert(fields[0].startsWith('#'));
    console.log('dashboard fields',JSON.stringify(fields));
    const rect=await page.locator('#main').boundingBox();
    const x=rect.x+rect.width*.501,y=rect.y+rect.height*.501;
    await page.mouse.click(x,y);
    assert.equal(await page.locator('#live').textContent(),'已定格');
    const q=await page.evaluate(()=>{
      const s=selected,k=7*(s.y*640+s.x);
      return s.q===(shown.p[k+4]|shown.p[k+5]<<8)&&document.querySelector('#pixel').textContent.includes('#'+shown.m.frame.id)
        && (!s.xyz || Math.abs(s.xyz[2]-shown.m.cam.fx*shown.m.cam.baseline_mm/(s.q/64-shown.m.cam.d_cx))<1.e-8);
    });
    assert(q);
    const overlayTest=await page.evaluate(()=>{
      const read=()=>[selected.q,selected.c,selected.x,selected.y,$('d').textContent,
             $('z').textContent,shown.m.key,$('near').textContent,$('severity').textContent];
      const reference=JSON.stringify(read());
      const reports=[];
      if(viewMode!==4||!paused)throw Error('freeze mismatch');
      for(const mode of [1,2,0]){
        if(quality!==mode)throw Error('default display filter');
        const p=shown.p;
        let visible=0;
        for(let j=0,k=4;j<640*480;j++,k+=7){
          const q=p[k]|(p[k+1]<<8),flags=p[k+2];
          const usable=q>0&&q<6144&&(flags&18)===2;
          const keep=usable&&(mode===0||(mode===1?!!(flags&64):(flags&192)===192));
          if(keep)visible++;
          if(heat[j]!==((keep?depth[q]:bg)>>>0))throw Error('mask, palette or depth drift');
        }
        if(JSON.stringify(read())!==reference)throw Error('selection or hardware altered');
        const percent=(visible*100/(640*480)).toFixed(1)+'%';
        if(!$('mode').textContent.includes(percent))throw Error('coverage');
        reports.push(visible);
        $('quality').click();
      }
      if(quality!==1||JSON.stringify(read())!==reference)throw Error('filter cycle');
      for(const code of [0,1,2345,6143,6144,65535]){
        for(let flags=0;flags<256;flags++){
          const eligible=code>0&&code<6144&&(flags&18)===2;
          if(visibleCode(code,flags)!==(eligible&&!!(flags&64)))throw Error('confidence contract');
        }
      }
      return reports;
    });
    assert(overlayTest[2]>=overlayTest[0]&&overlayTest[0]>=overlayTest[1]);
    if(synthetic)assert(overlayTest[2]>overlayTest[0]&&overlayTest[0]>overlayTest[1]&&overlayTest[1]>0);
    console.log('same exposure coverage and raw readout',overlayTest);
    const picks=await page.evaluate(()=>{
      let a=null,b=null;
      for(let y=160;y<320;y+=3){
        for(let x=155;x<485;x+=3){
          const hit=point(x,y,shown);
          if(!hit.xyz||!(hit.c&64))continue;
          if(!a)a=[x,y];
          if(a&&x>a[0]+105){b=[x,y];break;}
        }
        if(b)break;
        a=null;
      }
      if(!b)throw Error("not enough actual points");
      return [a,b];
    });
    const hit=async([u,v])=>{
      await page.locator('#main').scrollIntoViewIfNeeded();
      const r=await page.locator('#main').boundingBox();
      await page.mouse.click(r.x+r.width*(u+.5)/640,r.y+r.height*(v+.5)/480);
    };
    await hit(picks[0]);await page.click('#caliper');await hit(picks[1]);
    const segmentProof=await page.evaluate(()=>{
      if(!paused||!segment||endpoint?.exposure!==shown||$('lineNote').hidden||
         !$('lineLength').textContent.endsWith('#'+shown.m.frame.id))throw Error('crossed caliper');
      const p=[segment.first,segment.second].map(({x,y})=>{
        const idx=7*(640*y+x),q=shown.p[idx+4]+256*shown.p[idx+5],c=shown.m.cam;
        const baseline=c.baseline_mm/(q/64-c.d_cx);
        return [(x-c.cx)*baseline,(y-c.cy)*baseline*c.fx/c.fy,c.fx*baseline];
      });
      const dist=Math.sqrt(p[0].reduce((sum,z,i)=>sum+(z-p[1][i])**2,0));
      return {frame:shown.m.frame.id,line:segment.length,agree:Math.abs(dist-segment.length)<1.e-7};
    });
    assert(segmentProof.agree&&segmentProof.line>0);
    await page.click('nav [data-view="6"]');
    assert.equal(await page.evaluate(()=>segment?.length),segmentProof.line);
    await page.click('nav [data-view="4"]');
    await page.click('#caliper');
    assert(await page.evaluate(()=>!endpoint&&!segment&&$('lineNote').hidden));
    await page.click('#caliper');
    assert(await page.evaluate(()=>!!endpoint));
    await page.click('#freeze');
    await page.waitForFunction(()=>!paused&&online&&!endpoint&&!segment&&$('lineNote').hidden);
    await page.click('#freeze');
    assert(await page.evaluate(()=>!selected&&!endpoint&&!segment&&$('caliper').disabled));
    console.log('PASS two measured points, event and cloud binding, clearing',segmentProof);
    await page.locator('nav [data-view="5"]').click();
    assert(await page.locator('#quality').isHidden());
    const rawOK=await page.evaluate(()=>{
      const p=shown.p;
      for(let j=0,k=4;j<640*480;j++,k+=7){
        const q=p[k]|(p[k+1]<<8);
        if(heat[j]!==((q>0&&q<6144?hot[q]:bg)>>>0))return false;
      }
      return true;
    });
    assert(rawOK);
    await page.locator('nav [data-view="4"]').click();
    await page.locator('#palette').click();
    await page.locator('nav [data-view="6"]').click();
    await page.mouse.move(x,y);await page.mouse.down();await page.mouse.move(x-34,y-56);await page.mouse.up();
    await page.mouse.wheel(0,-120);
    await page.waitForFunction(()=>spinY!==.18&&zoom>1);
    await page.click('#reset');
    if(synthetic){
      await page.click('#freeze');
      await page.waitForFunction(()=>!document.querySelector('#inspect').disabled);
      await page.click('#inspect');
      await page.waitForFunction(()=>paused&&shown.m.source==='rigid'&&shown.m.shots.rigid.key===shown.m.key);
      await page.locator('nav [data-view="6"]').click();
      await page.click('#isolate');
      assert(await page.evaluate(()=>focus===true));
      await page.click('#freeze');
    }else{
      await page.click('#freeze');
      await page.waitForFunction(()=>!paused&&online);
      if(process.env.CHECK_SURFACE==='1'){
        await page.waitForFunction(()=>shown?.m.shots.fast?.plane||shown?.m.shots.rigid?.plane||shown?.m.shots.rigid?.box);
        await page.click('#inspect');
        await page.waitForFunction(()=>paused&&shown.m.shots[shown.m.source]?.key===shown.m.key);
        const scan=await page.evaluate(()=>{
          const x=shown.m.shots[shown.m.source];
          return {frame:x.frame.id,plane:!!x.plane,printedVolume:$('vol').textContent,
            range:x.surface?.xyz?.[2],corners:(x.plane||x.box).corners.length,frameLock:shown.m.key===x.key};
        });
        if(scan.plane)assert.equal(scan.printedVolume,'—');
        assert.equal(scan.corners,scan.plane?4:8);assert(scan.frameLock);
        console.log('bound geometry',scan);
        const guide=await page.evaluate(()=>['aim','margin','action','angle'].map(k=>$(k).textContent));
        assert(guide[0].endsWith('#'+scan.frame)&&guide[2].length>6);
        if(scan.plane){
          assert(guide[1].includes('留边')&&guide[3].includes('上沿高亮'));
          assert(!guide.join('').includes('NaN'));
        }
        console.log('placement',guide);
        await page.locator('nav [data-view="6"]').click();
        await page.click('#isolate');
        assert(await page.evaluate(()=>focus===true));
        await page.click('#freeze');
      }
      const side=await browser.newPage({viewport:{width:1280,height:900}});
      side.on('pageerror',e=>problems.push(e.message));
      await side.goto(url+'/?cloud',{waitUntil:'domcontentloaded'});
      await side.waitForFunction(()=>online&&viewMode===6);
      await page.waitForTimeout(4000);
      console.log('two window updates',await page.textContent('#hz'),await side.textContent('#hz'));
      await side.close();
    }
    await page.setViewportSize({width:1280,height:768});
    assert(await page.evaluate(()=>document.documentElement.scrollWidth<=innerWidth+1));
    assert.deepEqual(problems,[]);
    console.log('PASS same-frame click / palette / cloud rotation, zoom, reset / snapshot / layout');
  }finally{await browser.close();}
})().catch(e=>{console.error(e.stack);process.exitCode=1;});
