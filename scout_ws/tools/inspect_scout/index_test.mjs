// Node >=18, Linux, local Chromium. Run with --proof for local viewport checks.
// Only a new, private headless process is controlled, via its own anonymous pipes.
import {spawn} from 'node:child_process';
import fs from 'node:fs';
import path from 'node:path';
import {fileURLToPath,pathToFileURL} from 'node:url';
import {setTimeout as delay} from 'node:timers/promises';
import {createHash} from 'node:crypto';
import assert from 'node:assert/strict';

const out=fileURLToPath(new URL('../../evidence/visual/',import.meta.url));
const file=path.join(out,'index.html'), url=pathToFileURL(file).href;
const sha=()=>createHash('sha256').update(fs.readFileSync(file)).digest('hex');
const html_sha256=sha(), root=fs.realpathSync(out)+path.sep;
const proof=process.argv.includes('--proof');
const detour=process.argv.includes('--detour'), pairLayouts=[],pivotLayouts=[],crossVisits=[];
const sixVisits=[],coldLoads=[], requests=[];
const launchVisits=[],goalVisits=[];
const docs=['../../README.md','../SCOUT_DEMO.md'].map(f=>fs.readFileSync(new URL(f,import.meta.url),'utf8'));
const guideFile=path.join(out,'launch_guide.html');
assert.ok(fs.readFileSync(guideFile).equals(fs.readFileSync(new URL('./launch_guide.html',import.meta.url))));
const guideHash=createHash('sha256').update(fs.readFileSync(guideFile)).digest('hex');
const dir=fs.mkdtempSync('/tmp/scout-index-');
const chrome=process.env.CHROME_BIN||'google-chrome';
const flags=['--headless','--disable-gpu','--disable-dev-shm-usage','--disable-crash-reporter',
  '--disable-breakpad','--disable-extensions','--no-first-run','--no-default-browser-check',
  '--disable-background-networking','--disable-component-update','--disable-sync',
  '--disable-domain-reliability','--no-proxy-server','--host-resolver-rules=MAP * ~NOTFOUND',
  '--remote-debugging-pipe','--user-data-dir='+dir+'/profile','about:blank'];
const browser=spawn('nice',['-n','19','ionice','-c','3',chrome,...flags],{
  cwd:dir,stdio:['ignore','ignore','pipe','pipe','pipe'],
  env:{PATH:process.env.PATH,LANG:process.env.LANG||'C.UTF-8',HOME:dir,TMPDIR:dir,
    XDG_RUNTIME_DIR:dir,XDG_CONFIG_HOME:dir,XDG_DATA_HOME:dir,XDG_CACHE_HOME:dir,
    DBUS_SESSION_BUS_ADDRESS:'disabled:'}
});
let live=true,id=0,buf='',err='',session;
const pending=new Map(), errors=[], remote=new Set(), files=new Set(), layouts=[];
const stopped=new Promise(resolve=>{
  const finish=reason=>{
    live=false;
    for(const p of pending.values())p.reject(Error(reason+' '+err.slice(-1000)));
    pending.clear();resolve();
  };
  browser.once('error',e=>finish(e.message));
  browser.once('exit',(code,sig)=>finish('Chromium exit '+(sig||code)));
});
for(const fd of [3,4])browser.stdio[fd].on('error',e=>{err+=e.message});
browser.stderr.on('data',b=>{err=(err+b.toString()).slice(-4000)});
function send(method,params={},attached=true){
  if(!live)return Promise.reject(Error('Chromium stopped. '+err));
  const data={id:++id,method,params};
  if(attached&&session)data.sessionId=session;
  return new Promise((resolve,reject)=>{
    const timer=setTimeout(()=>{pending.delete(data.id);reject(Error('CDP timeout '+method))},20000);
    pending.set(data.id,{resolve:r=>{clearTimeout(timer);resolve(r)},reject:e=>{clearTimeout(timer);reject(e)}});
    browser.stdio[3].write(JSON.stringify(data)+'\0');
  });
}
browser.stdio[4].setEncoding('utf8');
browser.stdio[4].on('data',chunk=>{
  buf+=chunk;let at;
  while((at=buf.indexOf('\0'))>=0){
    const r=JSON.parse(buf.slice(0,at));buf=buf.slice(at+1);
    const p=pending.get(r.id);
    if(p){pending.delete(r.id);if(r.error)p.reject(Error(JSON.stringify(r.error)));else p.resolve(r.result)}
    if(r.method==='Runtime.exceptionThrown'){
      const d=r.params.exceptionDetails;errors.push(d.exception?.description||d.text);
    }
    if(r.method==='Network.requestWillBeSent'||r.method==='Network.webSocketCreated'){
      const u=r.params.request?.url||r.params.url;
      if(u.startsWith('file:'))requests.push(u);
      if(!/^(file:|about:blank|data:|blob:(null|file:))/.test(u))remote.add(u);
    }
  }
});
const ev=async expression=>{
  const r=await send('Runtime.evaluate',{expression,returnByValue:true,awaitPromise:true});
  if(r.exceptionDetails)throw Error(r.exceptionDetails.exception?.description||r.exceptionDetails.text);
  return r.result.value;
};
async function until(expression,why){
  const end=Date.now()+15000;
  while(Date.now()<end){
    try{if(await ev(expression))return}
    catch(e){if(!/context.*(destroyed|found)|navigat|Inspected target/i.test(e.message))throw e}
    await delay(45);
  }
  throw Error(why+' at '+await ev('location.href'));
}
function local(rel){
  assert.ok(rel&&rel===rel.trim()&&!/^(?:[a-z][a-z0-9+.-]*:|[\\/#?])/i.test(rel),'Expected relative file: '+rel);
  const u=new URL(rel,url);
  assert.ok(u.protocol==='file:'&&!u.host,rel);
  const f=fs.realpathSync(fileURLToPath(u)), stat=fs.statSync(f);
  assert.ok(f.startsWith(root)&&stat.isFile()&&stat.size>0,'Missing or external file '+rel);
  files.add(path.relative(root,f));
  return u.href;
}
// Run in the inspected page. The viewport can crop an image deliberately.
// Check its rendered scale, not the aspect ratio of the clipping rectangle.
async function snapshot(){
  const q=s=>document.querySelector(s), all=s=>Array.from(document.querySelectorAll(s));
  const img=q('main#stage .preview img');
  await img.decode();await document.fonts.ready;
  window.scrollTo({left:0,top:0,behavior:'instant'});
  await new Promise(resolve=>requestAnimationFrame(()=>requestAnimationFrame(resolve)));
  const rect=e=>{const {left,top,right,bottom,width,height}=e.getBoundingClientRect();
    return {left,top,right,bottom,width,height}};
  const link=a=>({href:a.getAttribute('href'),target:a.getAttribute('target')||'',
    download:a.hasAttribute('download'),resolved:a.href});
  const a=q('#open'),b=q('#figure'),r=rect(img),box=rect(img.closest('.preview'));
  const x=rect(a),y=rect(b),css=getComputedStyle(img);
  const overlap=(p,t)=>Math.min(p.right,t.right)>Math.max(p.left,t.left)&&Math.min(p.bottom,t.bottom)>Math.max(p.top,t.top);
  const nav=all('nav#topics a[href^="#"]');
  return {href:location.href,topics:nav.map(n=>n.getAttribute('href')),
    selected:nav.filter(n=>n.getAttribute('aria-current')==='page').map(n=>n.getAttribute('href')),
    stageCount:all('main#stage').length,h1Count:all('main#stage h1').length,
    title:q('main#stage h1').innerText.trim().replace(/\s+/g,' '),previews:all('main#stage .preview img').length,
    preview:img.getAttribute('src'),original:img.currentSrc,source:[img.naturalWidth,img.naturalHeight],
    rendered:[r.width,r.height],objectFit:css.objectFit,
    visible:overlap(r,box)&&css.visibility==='visible'&&+css.opacity>0,
    view:[innerWidth,innerHeight],client:document.documentElement.clientWidth,
    content:Math.max(document.documentElement.scrollWidth,document.body.scrollWidth),
    primary:x,secondary:y,overlap:overlap(x,y),open:link(a),figure:link(b),
    more:all('#more a').map(link),links:all('a[href]').map(link),
    goalVisible:!!q('#goal09')?.getClientRects().length,sixVisible:!!q('#six')?.getClientRects().length,
    launch:link(q('#launch')),archive:q('#kind').textContent,
    base:!!q('base[href],base[target]')};
}
const nav='nav#topics a[href^="#"]';
const getTopics=()=>ev('Array.from(document.querySelectorAll('+JSON.stringify(nav)+'),a=>a.getAttribute("href"))');
let topics;
const expected=new Map();
async function check(i,w,h){
  const topic=topics[i],tag=w+' '+topic;
  await until('document.readyState==="complete" && document.querySelector("main#stage .preview img") && document.querySelector(\'nav#topics [aria-current="page"]\')?.getAttribute("href")==='+JSON.stringify(topic),tag+' not selected');
  const s=await ev('('+snapshot.toString()+')()');
  assert.deepEqual(s.topics,topics,tag);assert.deepEqual(s.selected,[topic],tag);
  assert.equal(s.goalVisible,topic==='#replay',tag+' goal comparison link');
  assert.equal(s.sixVisible,topic==='#paths',tag+' six-method section');
  assert.equal(s.launch.href,'launch_guide.html'+topic,tag+' command page');
  assert.ok(s.archive.startsWith('归档 · '),tag+' offline label');
  assert.ok(s.href===url+topic||(i===0&&s.href===url),tag+' wrong URL '+s.href);
  assert.equal(s.stageCount,1,tag);assert.equal(s.h1Count,1,tag);assert.equal(s.previews,1,tag);
  assert.ok(s.title&&!s.base,tag);assert.deepEqual(s.view,[w,h],tag);
  assert.ok(s.content<=s.client,tag+' overflow '+s.content+' / '+s.client);
  const [nw,nh]=s.source,[rw,rh]=s.rendered;
  assert.ok(s.visible&&nw&&nh&&rw>0&&rh>0,tag+' invisible preview');
  assert.ok(s.objectFit!=='fill'||Math.abs(rw*nh-rh*nw)<=Math.max(nw,nh)*1.5,tag+' stretched preview');
  assert.equal(local(s.preview),s.original,tag+' non-original preview');
  for(const a of [...s.links,s.open,s.figure,...s.more]){
    assert.ok(!a.download&&['','_self'].includes(a.target.toLowerCase()),tag+' link target '+a.href);
    if(topics.includes(a.href))assert.equal(a.resolved,url+a.href,tag);
    else assert.equal(local(a.href),a.resolved,tag);
  }
  for(const a of [s.open,s.figure,...s.more])local(a.href);
  assert.equal(s.original,s.figure.resolved,tag+' figure differs from preview');
  for(const p of [s.primary,s.secondary])assert.ok(p.width>0&&p.height>0&&p.left>=-0.5&&p.right<=s.client+0.5,tag+' button outside');
  assert.equal(s.overlap,false,tag+' buttons overlap');
  if(w>=1280&&h>=800)assert.ok(s.primary.top>=0&&s.primary.bottom<=h,tag+' open below fold '+s.primary.bottom);
  const key={title:s.title,preview:s.preview,open:s.open.href,figure:s.figure.href,more:s.more.map(a=>a.href)};
  if(expected.has(topic))assert.deepEqual(key,expected.get(topic),tag+' inconsistent panel');
  else expected.set(topic,key);
  return s;
}
async function click(selector,index=0){
  // Dispatch real pointer events so that overlays and broken hit targets fail.
  const pos=await ev(`(async()=>{
    const a=document.querySelectorAll(${JSON.stringify(selector)})[${index}];
    a.scrollIntoView({block:'center',inline:'center',behavior:'instant'});
    await new Promise(resolve=>requestAnimationFrame(()=>requestAnimationFrame(resolve)));
    const r=a.getBoundingClientRect(),x=(r.left+r.right)/2,y=(r.top+r.bottom)/2;
    return {x,y,hit:a.contains(document.elementFromPoint(x,y))};
  })()`);
  assert.ok(pos.hit,'Obstructed '+selector+' '+index);
  for(const type of ['mousePressed','mouseReleased'])await send('Input.dispatchMouseEvent',
    {type,x:pos.x,y:pos.y,button:'left',buttons:type==='mousePressed'?1:0,clickCount:1});
}
async function roundtrip(selector,target){
  const previous=await ev('location.href');
  const history=await send('Page.getNavigationHistory'),entry=history.entries[history.currentIndex];
  await click(selector);
  await until('location.href==='+JSON.stringify(target)+' && document.readyState==="complete"','Navigation failed '+target);
  const mime=await ev('document.contentType');
  if(mime==='image/png')await ev('document.images[0].decode().then(()=>true)');
  else assert.equal(mime,'text/html',target);
  assert.ok(await ev('document.body?.childElementCount>0 && !document.querySelector("#main-frame-error")'),target);
  await send('Page.navigateToHistoryEntry',{entryId:entry.id});
  await until('location.href==='+JSON.stringify(previous)+' && document.readyState==="complete"','Back failed '+previous);
  return mime;
}

async function capturePair(w,label){
  if(!proof)return;
  const png=await send('Page.captureScreenshot',{format:'png',captureBeyondViewport:false});
  fs.writeFileSync(out+'pivot391_prep/'+label+'_'+w+'.png',Buffer.from(png.data,'base64'));
}

async function checkLaunch(w,h,i){
  const topic=topics[i],key=topic.slice(1),target=local('launch_guide.html'+topic);
  const capture=async label=>{
    const shot=await send('Page.captureScreenshot',{format:'png',captureBeyondViewport:false});
    fs.writeFileSync(out+'launch_'+label+'_'+w+'.png',Buffer.from(shot.data,'base64'));
  };
  if(!i)await capture('home');
  const start=requests.length;
  await click('#launch');
  await until('location.href==='+JSON.stringify(target)+' && document.readyState==="complete" && !!document.querySelector("details[open]")','Command guide '+topic);
  const view=await ev(`(async()=>{
    await document.fonts.ready;
    const list=[...document.querySelectorAll('details')],panels=list.filter(d=>d.open);
    const cmds=[...document.querySelectorAll('pre')].map(n=>n.textContent);
    return {selected:panels.map(p=>p.dataset.topic),first:list.sort((a,b)=>a.offsetTop-b.offsetTop)[0].dataset.topic,
      point:panels[0].querySelector('summary').textContent,cmds,visible:panels[0].querySelectorAll('pre').length,
      links:[...document.links].map(a=>a.href),client:document.documentElement.clientWidth,content:document.documentElement.scrollWidth,
      resources:performance.getEntriesByType('resource').map(r=>r.name),executables:document.querySelectorAll('button,form,iframe,object,embed').length}
  })()`);
  assert.deepEqual(view.selected,[key]);assert.equal(view.first,key);
  assert.equal(view.visible,{paths:1,replay:2,explore:1,return:5,slope:1,failure:0}[key]);
  assert.equal(view.executables,0);assert.deepEqual(view.resources,[]);
  assert.ok(view.content<=view.client && view.links.every(u=>u===url+topic));
  const loads=requests.slice(start).map(u=>u.split('#')[0]);
  assert.deepEqual(loads,[target.split('#')[0]]);
  assert.equal(view.cmds.length,11);
  for(const line of view.cmds)assert.ok(docs.some(d=>d.includes(line)),line+' is missing from the public project instructions');
  if(key==='replay'||key==='return')await capture(key);
  if(!i){
    for(const other of topics.slice(1)){
      const name=other.slice(1);
      await click('details[data-topic="'+name+'"] summary');
      assert.ok(await ev('document.querySelector(\'details[data-topic="'+name+'"]\').open'));
    }
    assert.ok(await ev('document.documentElement.scrollWidth<=document.documentElement.clientWidth'));
  }
  await click('header .back');
  await until('location.href==='+JSON.stringify(url+topic)+' && document.readyState==="complete"','Command page return '+topic);
  launchVisits.push({viewport:[w,h],topic,heading:view.point,selected:view.first,commands:view.visible,client:view.client,
    content:view.content,guideLoads:loads.length,checkedAgainstDocs:view.cmds.length,returned:true});
}

async function checkSix(w,h) {
  const base='tunnel193_six/',visits=[];
  const capture=async label=>{
    if(!proof)return;
    const s=await send('Page.captureScreenshot',{format:'png',captureBeyondViewport:false});
    fs.writeFileSync(out+base+label+'_'+w+'.png',Buffer.from(s.data,'base64'));
  };
  await ev('document.querySelector("#six").scrollIntoView({block:"center",behavior:"instant"})');
  await capture('paths');
  for(const name of ['six.png','six_detail.png']){
    const rel=base+name;
    assert.equal(await roundtrip('#six a[href="'+rel+'"]',local(rel)),'image/png');
    visits.push(name);
  }
  const guide=local(base+'guide.html');
  const n=requests.length;
  await click('#six a[href="'+base+'guide.html"]');
  await until('location.href==='+JSON.stringify(guide)+' && document.readyState==="complete" && !!document.querySelector("table")','Guide navigation');
  const view=await ev(`(async()=>{
    await document.fonts.ready;
    const rows=Array.from(document.querySelectorAll("tbody tr"),r=>Array.from(r.cells,c=>c.textContent.trim()));
    return {rows,client:document.documentElement.clientWidth,content:document.documentElement.scrollWidth,links:Array.from(document.links,a=>a.href),images:document.images.length}
  })()`);
  assert.ok(view.content<=view.client&&view.images===0);
  assert.equal(view.rows.length,6);
  assert.deepEqual(requests.slice(n),[guide],'Guide should read just one HTML file');
  const raw=JSON.parse(fs.readFileSync(out+base+'six.json','utf8')).arms;
  const keys=['baseline','repair','full_grid','direct_hybrid','planar_mean','planar_mean_ps16'];
  for(const [i,key] of keys.entries()){
    const r=raw[key].summary;
    assert.deepEqual(view.rows[i].slice(1),[String(r.ticks),(r.ticks/10).toFixed(1),r.wall_launch_s.toFixed(3),r.travel_m.toFixed(4),String(r.spin)]);
  }
  for(const href of view.links){
    if(href===url+'#paths')continue;
    assert.equal(local(path.relative(out,fileURLToPath(href))),href);
  }
  await capture('guide');
  for(const name of ['six.png','six_detail.png']){
    assert.equal(await roundtrip('header a[href="'+name+'"]',local(base+name)),'image/png');
    visits.push('guide/'+name);
  }
  await click('header nav a:first-child');
  await until('location.href==='+JSON.stringify(url+'#paths')+' && document.readyState==="complete"','Guide return');
  sixVisits.push({viewport:[w,h],visits,client:view.client,content:view.content,rows:view.rows.length,guideLoads:1,returned:true});
}
async function checkGoal09(w,h){
  const dest=local('goal09/index.html'), rows=[];
  const capture=async label=>{
    const shot=await send('Page.captureScreenshot',{format:'png',captureBeyondViewport:false});
    fs.writeFileSync(out+'goal09/'+label+'_'+w+'.png',Buffer.from(shot.data,'base64'));
  };
  await capture('entry');
  await click('#goal09');
  await until('location.href==='+JSON.stringify(dest)+' && document.readyState==="complete" && !!document.querySelector("#accepted")','Goal 09 link');
  const inspect=async()=>{
    const r=await ev(`(async()=>{
      await document.fonts.ready;
      await Promise.all([...document.images].map(i=>i.decode()));
      await new Promise(r=>requestAnimationFrame(()=>requestAnimationFrame(r)));
      const main=document.querySelector('#main');
      const rect=e=>e.getBoundingClientRect();
      const cards=[...document.querySelectorAll('.card')].filter(c=>c.getClientRects().length).map(c=>{
        const frame=rect(c.querySelector('.viewport')),i=c.querySelector('img'),img=rect(i);
        return {id:c.id,src:i.getAttribute('src'),nat:[i.naturalWidth,i.naturalHeight],scale:img.width/1310,sy:img.height/860,
          view:[(frame.left-img.left)*1310/img.width,(frame.top-img.top)*860/img.height,frame.width*1310/img.width,frame.height*860/img.height],
          scaleBar:rect(c.querySelector('.scale i')).width*1310/img.width,
          left:frame.left,right:frame.right,top:frame.top,bottom:frame.bottom};
      });
      return {items:cards,zoom:main.dataset.zoom,mode:main.dataset.mode,width:document.documentElement.scrollWidth,
        client:document.documentElement.clientWidth,links:[...document.links].map(a=>a.href)};
    })()`);
    assert.ok(r.width<=r.client,'Goal 09 overflow');
    const roi={body:[720,349,183.4,120.4],close:[730,382,131,86],all:[0,0,1310,860]}[r.zoom];
    assert.equal(r.items.length,r.mode==='all'?3:1);
    for(const item of r.items){
      assert.deepEqual(item.nat,[1310,860]);assert.ok(Math.abs(item.scale-item.sy)<.0001);
      assert.ok(Math.abs(item.scale-r.items[0].scale)<.0003);
      assert.ok(item.left>=0&&item.right<=r.client+1);
      assert.ok(item.view.every((x,j)=>Math.abs(x-roi[j])<.12),JSON.stringify(item));
      assert.ok(Math.abs(item.scaleBar-(r.zoom==='all'?65:13))<.12);
    }
    if(r.items.length===3){
      for(const [i,item] of r.items.slice(1).entries()){
        if(w>860)assert.ok(item.left>r.items[i].right&&Math.abs(item.top-r.items[i].top)<1);
        else assert.ok(item.top>r.items[i].bottom);
      }
    }
    for(const href of r.links){
      if(href===url+'#replay')continue;
      assert.equal(local(path.relative(out,fileURLToPath(href))),href);
    }
    rows.push({mode:r.mode,zoom:r.zoom,cards:r.items.map(x=>x.id),pixels:r.items[0].view,content:r.width,client:r.client});
    return r;
  };
  const initial=await inspect();
  assert.equal(initial.mode,w>860?'all':'one');
  await capture('compare');
  await click('[data-m="all"]');
  for(const z of ['all','close','body']){
    await click('[data-z="'+z+'"]');
    const r=await inspect();assert.equal(r.zoom,z);
    if(z==='close'&&w>860)await capture('close');
  }
  await click('[data-m="one"]');
  await click('[data-z="close"]');
  const visits=[];
  for(const [i,id] of ['initial','accepted','refused'].entries()){
    await click('[data-i="'+i+'"]');
    const r=await inspect();assert.equal(r.items[0].id,id);
    if(w<860&&i===1)await capture('close');
  }
  await click('[data-m="all"]');
  for(const id of ['initial','accepted','refused']){
    const selector='#'+id+' .viewport',target=await ev('document.querySelector('+JSON.stringify(selector)+').href');
    assert.equal(await roundtrip(selector,target),'image/png');visits.push(path.basename(fileURLToPath(target)));
    if(await ev('document.querySelector("#main").dataset.mode==="one"'))await click('[data-m="all"]');
  }
  for(const id of ['path','scope','source']){
    if(!await ev('document.getElementById("'+id+'").open'))await click('#'+id+' summary');
  }
  await inspect();
  assert.equal(await ev('document.querySelectorAll("details[open]").length'),3);
  assert.equal(await roundtrip('#old',local('goal09/08_before.png')),'image/png');visits.push('08_before.png');
  await click('#back');
  await until('location.href==='+JSON.stringify(url+'#replay')+' && document.readyState==="complete"','Replay return');
  goalVisits.push({viewport:[w,h],rows,visits,returned:true});
}

async function checkPivot(w,h) {
  const page=local('pivot391_prep/pivot_rviz.html');
  await capturePair(w,'homepage');
  await click('#open');
  await until('location.href==='+JSON.stringify(page)+' && document.readyState==="complete" && !!document.querySelector("#pivot-515")','Three-run page did not open');
  const view=await ev(`(async()=>{
    await document.fonts.ready;
    await Promise.all(Array.from(document.images,i=>i.decode()));
    const dims=Array.from(document.images,i=>{const r=i.getBoundingClientRect();return [i.naturalWidth,i.naturalHeight,r.x,r.y,r.width,r.height]});
    return {dims,links:Array.from(document.links,a=>a.href),content:document.documentElement.scrollWidth,client:document.documentElement.clientWidth}
  })()`);
  assert.ok(view.content<=view.client && view.dims.length===7);
  assert.ok(view.dims.every(([nw,nh,x,y,ww,hh])=>nw===1310 && nh===860 && x>=0 && x+ww<=view.client+1 && Math.abs(ww*nh-hh*nw)<1500));
  if(w>=960)assert.ok(view.dims[0][2]<view.dims[1][2] && view.dims[1][2]<view.dims[2][2]);
  else assert.ok(view.dims[0][3]<view.dims[1][3] && view.dims[1][3]<view.dims[2][3]);
  for(const href of view.links){
    const loc=new URL(href);assert.equal(loc.protocol,'file:');
    const f=fs.realpathSync(fileURLToPath(loc));assert.ok(f.startsWith(root)&&fs.statSync(f).size>0);
    if(f!==file)files.add(path.relative(root,f));
  }
  await capturePair(w,'pivot_rviz');
  const visits=[];
  for(const sel of ['#pivot-380 a','#pivot-455 a','#pivot-515 a','header nav a:nth-child(2)']){
    const target=await ev('document.querySelector('+JSON.stringify(sel)+').href');
    assert.equal(await roundtrip(sel,target),'image/png');visits.push(path.basename(fileURLToPath(target)));
  }
  await click('header nav a:first-child');
  await until('location.href==='+JSON.stringify(url+'#return')+' && document.readyState==="complete"','Pivot home failed');
  pivotLayouts.push({viewport:[w,h],content:view.content,client:view.client,visits,images:view.dims.length,returned:true});
}

async function checkPair(w,h){
  const page=local('return380_prep/detour_rviz.html');
  await click('#more a[href="return380_prep/detour_rviz.html"]');
  await until('location.href==='+JSON.stringify(page)+' && document.readyState==="complete" && !!document.querySelector("#new-380")','New RViz page did not open');
  const pair=await ev(`(async()=>{
    await document.fonts.ready;
    const img=[...document.images];
    for(const i of img.slice(0,2))await i.decode();
    const geom=e=>{let {left,top,right,bottom,width,height}=e.getBoundingClientRect();return {left,top,right,bottom,width,height}};
    const pre=img.slice(0,2).map(geom);
    const links=[...document.querySelectorAll('a[href]')].map(a=>a.href);
    return {pre,links,content:document.documentElement.scrollWidth,client:document.documentElement.clientWidth,
    current:location.href,anchors:links.filter(a=>a.split('#')[0]===location.href&&a.includes('#')).every(a=>!!document.getElementById(a.split('#')[1]))}
  })()`);
  assert.ok(pair.client>=pair.content && pair.anchors,'RViz page overflow or missing anchor');
  for (const href of pair.links) {
    const u=new URL(href);
    assert.equal(u.protocol,'file:');
    const f=fs.realpathSync(fileURLToPath(u));
    assert.ok(f.startsWith(root)&&fs.statSync(f).size>0);
    if(f!==file)files.add(path.relative(root,f));
  }
  let [a,b]=pair.pre;
  assert.ok(a.width>0 && b.width>0 && a.left>=0 && b.right<=pair.client+1);
  if(w>=900)assert.ok(a.right<b.left && Math.abs(a.top-b.top)<1);
  else assert.ok(a.bottom<b.top);
  await capturePair(w,'rviz_compare');
  for(let j=0;j<4;j++) await click('details > summary',j);
  const expanded=await ev(`(async()=>{
    for(const i of document.images){i.loading='eager';await i.decode()}
    return {sources:[...document.images].map(i=>i.getAttribute('src')),open:document.querySelectorAll('details[open]').length,
      allImages:[...document.images].every(i=>i.naturalWidth===1310 && i.naturalHeight===860 && Math.abs(i.width*860-i.height*1310)<1560),
      width:document.documentElement.scrollWidth,client:document.documentElement.clientWidth};
  })()`);
  assert.ok(expanded.width<=expanded.client&&expanded.allImages&&expanded.open===4&&new Set(expanded.sources).size===11);
  const visits=[];
  for(const sel of ['#old-380 .photo','#new-380 .photo','#old-440 .photo','#new-746 .photo','.links a:first-child','.links a:nth-child(2)','.links a:nth-child(3)']){
    const target=await ev('document.querySelector('+JSON.stringify(sel)+').href');
    assert.equal(await roundtrip(sel,target),'image/png');
    visits.push(path.basename(fileURLToPath(target)));
  }
  await click('header nav a:first-child');
  await until('location.href==='+JSON.stringify(url+'#return')+' && document.readyState==="complete"','New return to topic');
  pairLayouts.push({viewport:[w,h],pair:pair.pre,client:pair.client,content:pair.content,expanded,visits,returned:true});
}

const timer=setTimeout(()=>{console.error('Index check timed out');browser.kill()},180000);
const stop=()=>{if(live)browser.kill()};
process.once('SIGINT',stop);process.once('SIGTERM',stop);
try{
  const version=(await send('Browser.getVersion')).product;
  const {targetId}=await send('Target.createTarget',{url:'about:blank'});
  session=(await send('Target.attachToTarget',{targetId,flatten:true})).sessionId;
  await send('Runtime.enable');await send('Page.enable');await send('Network.enable');
  await send('Network.setBlockedURLs',{urls:['http:*','https:*','ftp:*','ws:*','wss:*']});
  await send('Network.emulateNetworkConditions',{offline:true,latency:0,downloadThroughput:0,uploadThroughput:0});
  for(const [w,h] of [[1440,900],[1280,800],[1024,768],[390,844]]){
    await send('Page.navigate',{url:'about:blank'});
    await until('location.href==="about:blank" && document.readyState==="complete"','Reset failed');
    await send('Emulation.setDeviceMetricsOverride',{width:w,height:h,deviceScaleFactor:1,mobile:false});
    const initial=requests.length;
    await send('Page.navigate',{url});
    await until(JSON.stringify([url,url+'#paths'])+'.includes(location.href) && document.readyState==="complete" && !!document.querySelector("nav#topics")','Index load failed');
    const ids=await getTopics();
    assert.equal(ids.length,6);assert.equal(new Set(ids).size,6);assert.equal(ids[0],'#paths');
    assert.ok(ids.every(t=>/^#[a-z0-9_-]+$/i.test(t)));
    topics??=ids;assert.deepEqual(ids,topics);
    const landing=await check(0,w,h);
    assert.deepEqual(requests.slice(initial),[url,landing.original],'Unnecessary landing request');
    coldLoads.push({w,topic:'default',assets:['index.html',landing.preview]});
    for(let i=0;i<topics.length;i++){
      await click(nav,i);
      const s=await check(i,w,h);
      if([1440,390].includes(w)){await checkLaunch(w,h,i);await check(i,w,h)}
      if(topics[i]==='#replay'&&[1440,390].includes(w)){await checkGoal09(w,h);await check(i,w,h)}
      if(!i&&[1440,390].includes(w)){await checkSix(w,h);await check(i,w,h)}
      if(proof&&((!i&&[1440,390].includes(w))||(w===1280&&i))){
        const png=await send('Page.captureScreenshot',{format:'png',captureBeyondViewport:false});
        fs.writeFileSync(out+'.index-'+w+(i?'-'+i:'')+'.png',Buffer.from(png.data,'base64'));
      }
      if(detour&&topics[i]==='#return'&&[1440,390].includes(w)){await checkPivot(w,h);await check(i,w,h);await checkPair(w,h);await check(i,w,h)}
      if(detour&&topics[i]==='#explore'&&[1440,390].includes(w)){
        for(const fig of ['cross391.png','cross391_mechanism.png']){
          const rel='cross391_prep/'+fig;
          assert.equal(await roundtrip('#more a[href="'+rel+'"]',local(rel)),'image/png');
          crossVisits.push({w,fig});await check(i,w,h);
        }
      }
      const which=w===1440?'open':'figure';
      const mime=await roundtrip('#'+which,s[which].resolved);
      await check(i,w,h);
      layouts.push({viewport:s.view,topic:topics[i],title:s.title,source:s.source,rendered:s.rendered,
        objectFit:s.objectFit,client:s.client,content:s.content,primary:s.primary,secondary:s.secondary,
        overlap:s.overlap,clicked:which,mime,returned:true});
    }
    assert.equal(new Set([...expected.values()].map(v=>v.title)).size,6,'Repeated topic title');
    assert.equal(new Set([...expected.values()].map(v=>v.preview)).size,6,'Repeated preview');
  }
  // A fresh file:// load at a deep link must not first fetch the default Tunnel image.
  for(const topic of topics){
    await send('Page.navigate',{url:'about:blank'});
    await until('location.href==="about:blank" && document.readyState==="complete"','Cold reset');
    const n=requests.length;
    await send('Page.navigate',{url:url+topic});
    const s=await check(topics.indexOf(topic),390,844);
    const loads=requests.slice(n).map(u=>u.split('#')[0]);
    assert.deepEqual(loads,[url,s.original],topic+' fetched unneeded assets');
    coldLoads.push({w:390,topic,assets:['index.html',s.preview]});
  }
  assert.equal(sha(),html_sha256,'Index changed during test');
  assert.deepEqual([...remote],[]);assert.deepEqual(errors,[]);
  fs.writeFileSync(out+'index_browser.json',JSON.stringify({browser:version,html_sha256,direct_file_open:true,
    network_requests:remote.size,runtime_errors:errors,relative_files:[...files].sort(),
    topics:Object.fromEntries(expected),roundtrips:layouts.length,pairLayouts,pivotLayouts,crossVisits,sixVisits,coldLoads,launchVisits,goalVisits,guideHash,layouts},null,1)+'\n');
  console.log(version,html_sha256,layouts.length,'local round trips,',files.size,'files');
}finally{
  clearTimeout(timer);
  if(live)await send('Browser.close',{},false).catch(()=>{});
  if(live)await Promise.race([stopped,delay(3000,undefined,{ref:false})]);
  if(live){browser.kill('SIGKILL');await stopped}
  process.off('SIGINT',stop);process.off('SIGTERM',stop);
  fs.rmSync(dir,{recursive:true,force:true,maxRetries:5,retryDelay:100});
}
