// Offline regression for this file only. Node >=18 and local Chromium. No web server or network.
import {spawn} from 'node:child_process';
import fs from 'node:fs';
import {fileURLToPath,pathToFileURL} from 'node:url';
import {once} from 'node:events';
import {setTimeout as delay} from 'node:timers/promises';
import {createHash} from 'node:crypto';
import assert from 'node:assert/strict';
const out=fileURLToPath(new URL('../../evidence/visual/',import.meta.url));
const file=out+'indoor391_viewer.html';
const dir=fs.mkdtempSync(out+'.indoor-test-');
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
const shot=async name=>{if(!process.argv.includes('--proof'))return;let a=await send('Page.captureScreenshot',{format:'png'});fs.writeFileSync(out+'.indoor-'+name+'.png',Buffer.from(a.data,'base64'))};
const state=()=>ev("({v,info:el('stageTitle').textContent,plan:el('planState').textContent,range:el('seek').value,atStart:el('back').disabled,atEnd:el('next').disabled,delta:crc(),playing:timer!==null,error:el('error').textContent})");
const check=async n=>{const s=await state();assert.equal(s.error,'');assert.equal(s.v,n);assert.equal(+s.range,n);assert.equal(s.atStart,n===1);assert.equal(s.atEnd,n===391);assert.equal(s.delta,audit.frames[n-1].cell_crc32);return s};
const audit=JSON.parse(fs.readFileSync(out+'indoor391_viewer_audit.json','utf8'));
const endTimer=setTimeout(()=>{console.error('Browser check timed out');browser.kill()},110000);
try{
 const version=(await send('Browser.getVersion')).product;
 const {targetId}=await send('Target.createTarget',{url:'about:blank'});
 session=(await send('Target.attachToTarget',{targetId,flatten:true})).sessionId;
 await send('Runtime.enable');await send('Network.enable');await send('Page.enable');
 await dims(1440,1250);
 await send('Page.navigate',{url:pathToFileURL(file).href});
 for(let j=0;j<100;j++){await delay(75);if(await ev("document.readyState==='complete'&&!!document.getElementById('seek')"))break}
 const first=await check(1);assert.equal(first.playing,false);await shot('first');
 for(const n of [22,85,103,196,314,391,1,85]){await jump(n);tests.push(await check(n))}
 await shot('v85');
 await ev("seek(83);el('pauseAt').checked=true");await click('play');await delay(530);assert.equal((await check(85)).playing,false);await click('pauseAt');
 assert.equal(await ev("F[v-1].menu===2&&D.menus[2].selected===2&&el('menuCount').textContent.includes('5 / 6')"),true);
 await click('showDrive');await click('showPrior');
 assert.equal(await ev("el('directLegend').textContent==='直测支撑'&&el('blankLegend').textContent==='无直测且未否决'"),true);
 await click('showDrive');await click('showPrior');
 const mapPoint=await ev("(()=>{const a=map.getBoundingClientRect(),t=transform;return [a.x+t.ox+3.84*t.s,a.y+t.oy-.96*t.s]})()");
 for(const type of ['mousePressed','mouseReleased'])await send('Input.dispatchMouseEvent',{type,x:mapPoint[0],y:mapPoint[1],button:'left',buttons:type==='mousePressed'?1:0,clickCount:1});
 assert.equal(await ev("el('picker').textContent.includes('已固定')&&el('picker').textContent.includes('未驶')&&el('picker').textContent.includes('在本帧计划扫体内')"),true);
 await jump(196);assert.equal(await ev("el('picker').textContent.includes('已驶')"),true);
 await jump(85);assert.equal(await ev("el('picker').textContent.includes('未驶')"),true);
 await send('Input.dispatchKeyEvent',{type:'keyDown',key:'Escape'});assert.equal(await ev('fixed===null'),true);
 await click('back');await check(84);await click('next');await check(85);
 await click('follow');await click('showBody');await click('showSample');
 await click('compare');await ev("el('scoreBox').open=true");await delay(120);await shot('detail');
 await click('reset');await ev("el('scoreBox').open=false");
 await click('showBody');await click('showSample');await jump(196);await shot('v196');await jump(314);await shot('v314');
 await jump(391);assert.equal(await ev("el('target').textContent.includes('未到站')&&el('pathCount').textContent.includes('39 /')&&el('planState').textContent.includes('未执行')&&el('series').children.length===4&&el('series').textContent.includes('114.3088')"),true);
 await shot('last');await ev("el('curve').scrollIntoView({block:'center'})");await delay(90);await shot('curves');
 await ev("el('curve').click()");assert.equal((await state()).v,1);await jump(391);await ev("window.scrollTo(0,0)");
 await click('play');await delay(430);await click('play');const paused=await state();assert.ok(paused.v>1&&paused.v<40&&!paused.playing);await delay(210);assert.equal((await state()).v,paused.v);
 const seekRect=await ev("(()=>{const a=el('seek').getBoundingClientRect();return [a.x,a.y+a.height/2,a.width]})()");
 const mouse=(type,fraction,buttons)=>send('Input.dispatchMouseEvent',{type,x:seekRect[0]+seekRect[2]*fraction,y:seekRect[1],button:'left',buttons,clickCount:1});
 await mouse('mousePressed',.06,1);await mouse('mouseMoved',.83,1);await mouse('mouseReleased',.83,0);const drag1=await state();
 await mouse('mousePressed',.83,1);await mouse('mouseMoved',.24,1);await mouse('mouseReleased',.24,0);const drag2=await state();
 assert.ok(drag1.v>300&&drag2.v<120&&drag2.v>65&&!drag2.playing);
 await check(drag2.v);
 const frames=await ev("(()=>{let a=[];for(let j=1;j<=391;j++){show(j);a.push([v,crc(),F[j-1].counts.direct,F[j-1].plan?.path.length??null,cover.reduce((a,n)=>a+n,0),F[j-1].plan?.bodyCount||0]);}for(let k of [177,1,85,103,314,2,391,1])show(k);return a})()");
 assert.equal(frames.length,391);for(let i=0;i<391;i++){const a=audit.frames[i],b=frames[i];assert.deepEqual(b.slice(0,4),[i+1,a.cell_crc32,a.counts.direct,a.path_poses]);assert.equal(b[4],b[5])}
 const layouts=[];
 for(let [w,h] of [[1536,960],[1280,800],[1024,768],[768,1024],[390,844],[320,720]]){
   await dims(w,h);await jump(196);await delay(125);
   const d=await ev("(()=>{const a=document.documentElement,b=map.getBoundingClientRect(),t=transform;let collision=[];for(let node of document.querySelectorAll('.metric,.title,.track,.maphead,.legend,.jump,.switches,.tools')){let boxes=[...node.children].filter(e=>e.offsetWidth&&e.offsetHeight).map(e=>e.getBoundingClientRect());for(let i=0;i<boxes.length;i++)for(let j=0;j<i;j++){let p=boxes[i],q=boxes[j];if(Math.min(p.right,q.right)-Math.max(p.left,q.left)>1&&Math.min(p.bottom,q.bottom)-Math.max(p.top,q.top)>1)collision.push(node.className)}}return {width:a.clientWidth,content:a.scrollWidth,collisions:collision,sx:(t.x1-t.x0)/(W*S),sy:(t.y1-t.y0)/(H*S),clip:[t.x0,t.y0,b.width-t.x1,b.height-t.y1],overflow:[...document.querySelectorAll('.metric,button,dd,.reading,.picker,.sub,.word')].filter(e=>e.clientWidth&&e.scrollWidth>e.clientWidth+1).map(e=>e.className)}})()");
   layouts.push(d);assert.ok(d.width>=d.content&&Math.abs(d.sx-d.sy)<1e-6&&Math.min(...d.clip)>0&&!d.overflow.length&&!d.collisions.length,JSON.stringify(d));
   if(w===390||w===1024)await shot(w)
 }
 await ev("seek(389)");await click('play');await delay(750);assert.equal((await check(391)).playing,false);
 assert.deepEqual(errors,[]);assert.ok(resources.every(z=>z===pathToFileURL(file).href));
 const sha=createHash('sha256').update(fs.readFileSync(file)).digest('hex');assert.equal(sha,audit.html_sha256);
 const result={browser:version,html_sha256:sha,observations:frames.length,direct_file_open:true,network_requests:0,runtime_errors:errors,
  first,tests,real_pointer_drag_versions:[drag1.v,drag2.v],pause_verified:true,stop_at_391:true,reverse_seek:true,pinned_cell_v85_196_85:'undriven / driven / undriven',toggle_legends:true,terminal_path_not_executed:true,pause_at_reselection:true,layouts};
 fs.writeFileSync(out+'indoor391_viewer_browser.json',JSON.stringify(result,null,1)+'\n');
 console.log(version,sha,'frames',frames.length,'drag',drag1.v,drag2.v,'layouts',layouts.map(q=>q.width))
}finally{
 clearTimeout(endTimer);
 if(live){await send('Browser.close',{},false).catch(()=>{});if(live)await Promise.race([once(browser,'exit'),delay(5000)])}
 if(live)browser.kill();
 process.chdir(out);fs.rmSync(dir,{recursive:true,force:true,maxRetries:3})
}
