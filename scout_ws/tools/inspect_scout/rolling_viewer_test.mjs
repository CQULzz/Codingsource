// Offline regression for this file only. Node >=18 and local Chromium. No web server or network.
import {spawn} from 'node:child_process';
import fs from 'node:fs';
import {fileURLToPath,pathToFileURL} from 'node:url';
import {once} from 'node:events';
import {setTimeout as delay} from 'node:timers/promises';
import {createHash} from 'node:crypto';
import assert from 'node:assert/strict';
const out=fileURLToPath(new URL('../../evidence/visual/',import.meta.url));
const file=out+'rolling_viewer.html';
const dir=fs.mkdtempSync(out+'.rolling-test-');
process.chdir(dir);
const shortTmp='/proc/'+process.pid+'/cwd';
const args=['--headless','--disable-gpu','--disable-dev-shm-usage','--disable-crash-reporter','--disable-extensions','--no-first-run','--no-default-browser-check','--disable-background-networking','--disable-component-update','--disable-sync','--no-proxy-server','--host-resolver-rules=MAP * ~NOTFOUND','--remote-debugging-pipe','--user-data-dir='+dir+'/profile','about:blank'];
const browser=spawn(process.env.CHROME_BIN||'google-chrome',args,{env:{...process.env,HOME:dir,XDG_CONFIG_HOME:dir,XDG_DATA_HOME:dir,XDG_CACHE_HOME:dir,TMPDIR:shortTmp},stdio:['ignore','ignore','pipe','pipe','pipe']});
let id=0,buf='',session,err='',live=true;
let waiting=new Map();const errors=[],resources=[],tests=[];
for(let fd of [3,4])browser.stdio[fd].on("error",e=>{err+=e.message});
browser.stderr.on('data',b=>{err+=b.toString()});
browser.on('exit',()=>{live=false;for(const {reject} of waiting.values())reject(Error(err.slice(0,1200)));waiting.clear()});
browser.on('error',e=>{console.error(e);process.exitCode=1});
function send(method,params={},attached=true){
  return new Promise((resolve,reject)=>{
    if(!live){reject(Error(err.slice(0,1200)));return}
    const data={id:++id,method,params};if(session&&attached)data.sessionId=session;
    waiting.set(id,{resolve,reject});browser.stdio[3].write(JSON.stringify(data)+'\0')
  })
}
browser.stdio[4].setEncoding('utf8');browser.stdio[4].on('data',chunk=>{
  buf+=chunk;let at;
  while((at=buf.indexOf('\0'))>=0){
    const r=JSON.parse(buf.slice(0,at));buf=buf.slice(at+1);
    if(r.id&&waiting.has(r.id)){const {resolve,reject}=waiting.get(r.id);waiting.delete(r.id);if(r.error)reject(Error(JSON.stringify(r.error)));else resolve(r.result)}
    if(r.method==='Runtime.exceptionThrown')errors.push(r.params.exceptionDetails.text);
    if(r.method==='Network.requestWillBeSent')resources.push(r.params.request.url)
  }
});
const ev=async expression=>{let r=await send('Runtime.evaluate',{expression,returnByValue:true,awaitPromise:true});if(r.exceptionDetails)throw Error(JSON.stringify(r.exceptionDetails).slice(0,1000));return r.result.value};
const dims=(width,height)=>send('Emulation.setDeviceMetricsOverride',{width,height,deviceScaleFactor:1,mobile:false});
const click=id=>ev("el('"+id+"').click()");
const jump=n=>ev('document.querySelector(\'[data-v="'+n+'"]\').click()');
const shot=async name=>{if(!process.argv.includes('--proof'))return;let a=await send('Page.captureScreenshot',{format:'png'});fs.writeFileSync(out+'.rolling-'+name+'.png',Buffer.from(a.data,'base64'))};
const audit=JSON.parse(fs.readFileSync(out+'rolling_viewer_audit.json','utf8'));
const mode=k=>ev("document.querySelector('[data-mode="+k+"]').click()");
const key=async key=>{for(const type of ['keyDown','keyUp'])await send('Input.dispatchKeyEvent',{type,key,code:key})};
const state=()=>ev("({v,mode,which,title:el('title').textContent,prev:el('prevText').innerText,now:el('nowText').innerText,come:el('incoming').textContent,go:el('outgoing').textContent,route:el('routeInfo').textContent,first:el('back').disabled,last:el('next').disabled,slider:+el('seek').value,check:crc(raw[at(v).map]),old:!el('showOld').disabled})");
async function check(n){
 const r=await state();assert.equal(r.v,n);assert.equal(r.first,n===474);assert.equal(r.last,n===1201);assert.equal(r.old,n===502||n===506);
 assert.equal(r.slider,n);assert.equal(r.check,audit.frames[n-1].map_crc);return r;
}
const endTimer=setTimeout(()=>{console.error('Browser check timed out');browser.kill()},110000);
try{
 const version=(await send('Browser.getVersion')).product;
 const {targetId}=await send('Target.createTarget',{url:'about:blank'});
 session=(await send('Target.attachToTarget',{targetId,flatten:true})).sessionId;
 await send('Runtime.enable');await send('Network.enable');await send('Page.enable');
 await dims(1440,1080);await send('Page.navigate',{url:pathToFileURL(file).href});
 for(let j=0;j<100;j++){await delay(65);if(await ev("document.readyState==='complete'&&document.getElementById('fail')?.hidden"))break}
 await shot('start');assert.equal(await ev("el('fail').hidden"),true,await ev("el('fail').innerText"));
 const initial=await check(502);
 assert.ok(initial.prev.includes('0.99990463')&&initial.now.includes('无分')&&initial.go.includes('倒行'));
 await mode('A');await shot('gate');await click('back');assert.equal((await check(501)).mode,'A');await click('next');await check(502);
 await mode('car');await shot('car');await mode('fit');
 for(const n of [475,489,501,502,505,506,507,1201,502]){await jump(n);tests.push(await check(n));if([475,506,1201].includes(n))await shot(n)}
 await jump(506);await mode('B');await shot('gateB');await click('back');await check(505);await click('next');await check(506);await mode('fit');
 const t=tests[5];assert.ok(t.prev.includes('0.99990463')&&t.now.includes('无分')&&t.come.includes('倒行')&&t.go==='零运动'&&t.route.includes('为空'));
 assert.equal(t.which,1);assert.equal(tests[7].go,'无下一拍');
 await jump(505);await key('ArrowLeft');await check(504);assert.equal(await ev("el('flag').textContent.includes('本帧有新观测')"),true);
 await key('ArrowRight');await check(505);await key('End');await check(1201);await key('Home');await check(474);await click('back');await check(474);
 await click('segment');await check(508);await click('back');await check(507);await click('next');await check(508);await click('segment');await check(506);
 await jump(502);
 const toggles=[];
 for(const name of ['showPlan','showTail','showOld']){
   let before=await ev('map.toDataURL().length');await click(name);let after=await ev('map.toDataURL().length');assert.notEqual(before,after);
   await click(name);assert.equal(before,await ev('map.toDataURL().length'));toggles.push(name)
 }
 const rect=await ev("(()=>{const p=map.getBoundingClientRect();return [p.x+p.width/2,p.y+p.height/2]})()");
 const mouse=(type,x,y,buttons,deltaY=0)=>send('Input.dispatchMouseEvent',{type,x,y,button:'left',buttons,clickCount:1,deltaY,deltaX:0});
 const oldScale=await ev('trans.s');await mouse('mouseWheel',...rect,0,-160);await delay(120);assert.ok(await ev('trans.s')>oldScale);
 const cx=await ev('trans.x');await mouse('mousePressed',...rect,1);await mouse('mouseMoved',rect[0]-78,rect[1]+31,1);await mouse('mouseReleased',rect[0]-78,rect[1]+31,0);await delay(75);assert.ok(await ev('trans.x')>cx);
 await mode('fit');assert.equal(await ev('trans.s'),oldScale);
 const slider=await ev("(()=>{const p=el('seek').getBoundingClientRect();return [p.x,p.y+p.height/2,p.width]})()");
 const scr=(type,p,n)=>mouse(type,slider[0]+p*slider[2],slider[1],n);
 await scr('mousePressed',.1,1);await scr('mouseMoved',.75,1);await scr('mouseReleased',.75,0);
 const va=(await state()).v;await scr('mousePressed',.75,1);await scr('mouseMoved',.04,1);await scr('mouseReleased',.04,0);
 const vb=(await state()).v;assert.ok(va>496&&vb<479);
 const frames=await ev("(()=>{let rows=[];for(const f of F){go(f.v);const a=at(v);rows.push([v,crc(raw[a.map]),a.area,a.delta,a.pose,a.path.length,a.next,a.gates.map((g,i)=>[g.inside,g.score,raster(a,...D.keys[i])]),+el('seek').value])}return rows})()");
 assert.equal(frames.length,728);
 for(const q of frames){
   const n=q[0],row=audit.frames[n-1];assert.deepEqual(q.slice(0,7),[n,row.map_crc,row.cell_counts,row.delta,row.pose,row.path,row.actual]);
   assert.deepEqual(q[7],audit.gate_series[n-1].map(g=>[g.inside,g.score,g.score===null?2:1]));assert.equal(q[8],n);
 }
 const layouts=[];
 for(const [w,h] of [[1536,960],[1280,800],[1024,768],[768,1024],[390,844],[320,720]]){
   await dims(w,h);await jump(502);await delay(120);
   const record=await ev(`(()=>{let b=document.documentElement,a=trans,hit=[],overflow=[];
   for(const e of document.querySelectorAll('button,.lens,.ltext,.keyrow,.transport,.tools,.focusChoice,.maphead,.jumps,header,.legend,.summary,.panel,.note,.audit,footer')){
    if(e.scrollWidth>e.clientWidth+1)overflow.push(e.className||e.tagName);
    const z=[...e.children].filter(x=>x.offsetWidth&&x.offsetHeight).map(z=>z.getBoundingClientRect());
    for(let i=0;i<z.length;i++)for(let j=0;j<i;j++){const p=z[i],q=z[j];if(Math.min(p.right,q.right)>Math.max(p.left,q.left)+1&&Math.min(p.bottom,q.bottom)>Math.max(p.top,q.top)+1)hit.push(e.className||e.tagName)}
   }
   let margin=Infinity;
   for(const t of [475,489,502,506]){const f=at(t);for(const p of [...f.path,...(D.trips[f.source]?.tail||[]),...(f.loss?.head||[]),...(D.trips[f.loss?.old]?.tail||[]),f.pose]){
     let x=a.ox+p[0]*a.s,y=a.oy-p[1]*a.s;margin=Math.min(margin,x,y,a.w-x,a.h-y-23);
   }}
   return {width:b.clientWidth,content:b.scrollWidth,overlaps:hit,overflow,scale_px_per_m:a.s,minimum_route_margin_px:margin}})()`);
   layouts.push(record);assert.ok(record.width>=record.content&&!record.overlaps.length&&!record.overflow.length&&record.minimum_route_margin_px>3,JSON.stringify(record));
   if([1280,1024,390].includes(w))await shot(w+'wide')
 }
 assert.deepEqual(errors,[]);assert.ok(resources.every(z=>z===pathToFileURL(file).href));
 const sha=createHash('sha256').update(fs.readFileSync(file)).digest('hex');assert.equal(sha,audit.html_sha256);
 const result={browser:version,html_sha256:sha,observations:audit.observations,displayed_frames:frames.length,crc_and_data_checked:frames.length,direct_file_open:true,network_requests:0,runtime_errors:errors,
  initial,tests,real_pointer_drag_versions:[va,vb],wheel_and_drag:true,toggles,terminal_no_action:true,turns_and_stops:true,layouts};
 fs.writeFileSync(out+'rolling_viewer_browser.json',JSON.stringify(result,null,1)+'\n');
 console.log(version,sha,'frames',frames.length,'drag',va,vb,'layouts',layouts.map(q=>q.width));
}finally{
 clearTimeout(endTimer);
 if(live){await send('Browser.close',{},false).catch(()=>{});if(live)await Promise.race([once(browser,'exit'),delay(5000)])}
 if(live)browser.kill();
 process.chdir(out);fs.rmSync(dir,{recursive:true,force:true,maxRetries:3})
}
