// Offline regression for this file only. Node >=18 and local Chromium. No web server or network.
import {spawn} from 'node:child_process';
import fs from 'node:fs';
import {fileURLToPath,pathToFileURL} from 'node:url';
import {once} from 'node:events';
import {setTimeout as delay} from 'node:timers/promises';
import {createHash} from 'node:crypto';
import assert from 'node:assert/strict';
const out=fileURLToPath(new URL('../../evidence/visual/',import.meta.url));
const file=out+'oct86_viewer.html';
const dir=fs.mkdtempSync(out+'.oct86-test-');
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
const shot=async name=>{if(!process.argv.includes('--proof'))return;let a=await send('Page.captureScreenshot',{format:'png'});fs.writeFileSync(out+'.oct86-'+name+'.png',Buffer.from(a.data,'base64'))};
const audit=JSON.parse(fs.readFileSync(out+'oct86_viewer_audit.json','utf8'));
const endTimer=setTimeout(()=>{console.error('Browser check timed out');browser.kill()},200000);
async function ready(n){for(let j=0;j<140;j++){const q=await ev("typeof viewData!=='undefined'&&[viewData,el('error').textContent]");if(q&&q[1])throw Error(q[1]);if(q&&q[0]===n)return;await delay(35)}throw Error('No frame '+n+' '+JSON.stringify(errors))}
async function jumpTo(n){await ev('seek('+n+')');await ready(n)}
const state=()=>ev("({v,ref,atStart:el('back').disabled,atEnd:el('next').disabled,now:now?.k,then:then?.k||null,mask:crc(now.u),values:now.data?.crc,notice:el('layerMsg').textContent,detail:el('samples').textContent,position:selected(F[v-1]),mode,held:fixed,playing})");
async function check(n){await ready(n);let s=await state(),a=audit.frames[n-1];assert.equal(s.v,n);assert.equal(s.now,n);assert.equal(s.then,n-1||null);assert.equal(s.atStart,n===1);assert.equal(s.atEnd,n===358);assert.equal(s.mask,a.mask_crc);assert.equal(s.values,a.floats_crc);assert.equal(s.notice,'');return s}
async function change(name,value){await ev("el('"+name+"').value='"+value+"';el('"+name+"').dispatchEvent(new Event('change'))")}
const navigate=async p=>{await send('Page.navigate',{url:pathToFileURL(p).href});for(let i=0;i<120;i++){await delay(70);if(await ev("document.readyState==='complete'&&!!document.getElementById('seek')&&location.href==="+JSON.stringify(pathToFileURL(p).href)))break}await ready(23)};
try{
 const version=(await send('Browser.getVersion')).product;
 const {targetId}=await send('Target.createTarget',{url:'about:blank'});
 session=(await send('Target.attachToTarget',{targetId,flatten:true})).sessionId;
 await send('Runtime.enable');await send('Network.enable');await send('Page.enable');await dims(1440,1100);await navigate(file);
 const first=await check(23);assert.ok(!first.playing&&first.detail.includes('当前质量否决'));await shot('v23');
 await click('original');assert.ok((await ev("el('explain').textContent")).includes('512 / 513'));await click('auto');
 await change('layer','h');await shot('h');await change('layer','state');
 const point=await ev("(()=>{let b=map.getBoundingClientRect(),t=transform;return [b.x+t.ox+27*S*t.s,b.y+t.oy+73*S*t.s]})()");
 for(const type of ['mousePressed','mouseReleased'])await send('Input.dispatchMouseEvent',{type,x:point[0],y:point[1],button:'left',buttons:type==='mousePressed'?1:0,clickCount:1});
 assert.deepEqual((await state()).held,[27,-73]);const pinned=[];
 for(let n of [22,23,24,358,1,22]){
    await jump(n);let d=await check(n);assert.deepEqual(d.held,[27,-73]);
    pinned.push(await ev("(()=>{let q=selected(F[v-1]),i=maskAt(F[v-1],q);return [v,i,now.u[i]??null,val(now,i,-1),val(now,i,0)]})()"))}
 assert.equal(pinned[0][1],124*241+148);assert.equal(pinned[1][1],120*241+148);assert.equal(pinned[0][3],pinned[1][3]);assert.equal(pinned[1][4],null);assert.ok(pinned[0][4]>0);assert.deepEqual(pinned[0],pinned.at(-1));assert.equal(pinned[3][1],-1);
 await send('Input.dispatchKeyEvent',{type:'keyDown',key:'Escape'});assert.equal((await state()).held,null);
 await click('next');await check(23);await click('next');await check(24);await shot('v24');assert.ok(await ev("el('whyOld').textContent.includes('两格')&&el('explain').textContent.includes('持锁')"));
 await click('original');assert.ok(await ev("el('whyOld').textContent.includes('没有完整提案')"));await click('auto');
 await click('back');await check(23);await jumpTo(31);assert.ok(await ev("el('evt').textContent.includes('解锁')"));
 await jumpTo(43);for(let k=0;k<8;k++){await ev('el("dirs").children['+k+'].click()');assert.equal(await ev("el('layer').value"),String(k))}
 await change('layer',5);await click('gates');await shot('v43');assert.ok(await ev("el('cellGate').textContent.includes('0.327534')"));
 await change('refsel',22);await ready(43);assert.equal((await state()).ref,22);await change('refsel',0);await ready(43);await click('gates');await change('layer','state');
 await jumpTo(358);await change('zoom','world');await shot('end');await change('zoom','page');await change('zoom','near');
 if(process.argv.includes('--quick')){console.log(version,first,pinned,errors);process.exitCode=errors.length?1:0}
 else{
 for(const n of [1,19,20,21,22,23,24,31,41,43,125,147,290,291,358]){await jumpTo(n);tests.push(await check(n))}
 await jumpTo(22);await click('stopAt');await click('play');await delay(650);assert.equal((await check(23)).playing,false);await click('stopAt');
 await jumpTo(357);await click('play');await delay(950);assert.equal((await check(358)).playing,false);
 await click('play');await delay(820);await click('play');const paused=await state();assert.ok(!paused.playing&&paused.v>=1&&paused.v<30);await delay(300);assert.equal((await state()).v,paused.v);
 const rect=await ev("(()=>{let b=el('seek').getBoundingClientRect();return [b.x,b.y+b.height/2,b.width]})()");
 const mouse=(type,f,buttons)=>send('Input.dispatchMouseEvent',{type,x:rect[0]+f*rect[2],y:rect[1],button:'left',buttons,clickCount:1});
 const drag=[];for(let [a,b] of [[.11,.86],[.86,.16]]){await mouse('mousePressed',a,1);await mouse('mouseMoved',b,1);await mouse('mouseReleased',b,0);const n=await ev("v");await check(n);drag.push(n)}
 assert.ok(drag[0]>300&&drag[1]<80&&drag[1]>30);
 const layouts=[];for(let [w,h] of [[1536,960],[1280,800],[1024,768],[768,1024],[390,844],[320,720]]){
   await dims(w,h);await jumpTo(23);await delay(95);
   let d=await ev("(()=>{let a=document.documentElement,t=transform,b=map.getBoundingClientRect();let collisions=[];for(let node of document.querySelectorAll('.row,.tools,.jump,.line,.legend,.bar,.state,.readings,.scoregrid')){let r=[...node.children].filter(e=>e.offsetWidth&&e.offsetHeight).map(e=>e.getBoundingClientRect());for(let i=0;i<r.length;i++)for(let j=0;j<i;j++){let p=r[i],q=r[j];if(Math.min(p.right,q.right)-Math.max(p.left,q.left)>1&&Math.min(p.bottom,q.bottom)-Math.max(p.top,q.top)>1)collisions.push(node.className)}}return {width:a.clientWidth,content:a.scrollWidth,collisions,scale:t.s,clip:[t.x0,t.y0,b.width-t.x1,b.height-t.y1],overflow:[...document.querySelectorAll('.panel,button,.reading,.notes,.small,.detail')].filter(e=>e.clientWidth&&e.scrollWidth>e.clientWidth+2).map(e=>e.id||e.className)}})()");
   layouts.push(d);assert.ok(d.width>=d.content&&Math.min(...d.clip)>0&&!d.collisions.length&&!d.overflow.length,JSON.stringify(d));if(w===390||w===1024||w===1280)await shot(w)}
 await dims(1280,900);
 const frames=await ev("(async()=>{let out=[];for(let k=1;k<=358;k++){await show(k);const f=F[k-1];if(viewData!==k||now?.data?.k!==k||el('layerMsg').textContent||then&&then.k!==k-1)throw Error('Bad frame '+k);out.push([k,crc(now.u),now.data.crc,now.rank.reduce((a,v)=>a+(v>=0),0),f.original.path.length,f.auto.path.length,now.data.floats.length]);}return out})()");
 for(let i=0;i<358;i++){let q=audit.frames[i];assert.deepEqual(frames[i],[i+1,q.mask_crc,q.floats_crc,q.valid,...q.local,241*241+q.valid*8])}
 await ev('Promise.all([show(1),show(41),show(125),show(291),show(23)])');await check(23);
 const only=dir+'/standalone.html';fs.copyFileSync(file,only);await navigate(only);for(const n of [20,21,22,23,24]){await jumpTo(n);await check(n)}
 await jumpTo(19);const refMissing=await state();assert.ok(refMissing.notice.includes('v18')&&refMissing.values);await jumpTo(41);const missing=await state();assert.ok(missing.notice.includes('v41')&&!missing.values&&missing.mask===audit.frames[40].mask_crc);await change('layer','h');await shot('missing');await jumpTo(23);await check(23);
 const remote=resources.filter(s=>!s.startsWith('file:'));assert.deepEqual(remote,[]);assert.deepEqual(errors,[]);
 const sha=createHash('sha256').update(fs.readFileSync(file)).digest('hex');assert.equal(sha,audit.html_sha256);
 const result={browser:version,html_sha256:sha,observations:frames.length,all_masks_and_floats_crc:true,direct_file_open:true,external_requests:remote,runtime_errors:errors,local_paths:new Set(resources).size,
  first,tests,pinned,drag,reverse_seek:true,rapid_seek:true,pause_at_change:true,stop_at_last:true,layouts,entry_alone:{v20_to_24_with_previous:true,refMissing,missing,recovery:true}};
 fs.writeFileSync(out+'oct86_viewer_browser.json',JSON.stringify(result,null,1)+'\n');
 console.log(version,sha,frames.length,drag,layouts.map(z=>z.width))}
}finally{
 clearTimeout(endTimer);
 if(live){await send('Browser.close',{},false).catch(()=>{});if(live)await Promise.race([once(browser,'exit'),delay(5000)])}
 if(live)browser.kill();
 process.chdir(out);fs.rmSync(dir,{recursive:true,force:true,maxRetries:3})
}
