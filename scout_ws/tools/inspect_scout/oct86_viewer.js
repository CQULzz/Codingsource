'use strict';
const el=id=>document.getElementById(id),text=(id,t)=>el(id).textContent=t;
const {F,inline}=JSON.parse(el('evidence').textContent),N=F.length,W=241,C=W*W,S=.04;
const names=['东','东北','北','西北','西','西南','南','东南'],arrows=['→','↗','↑','↖','←','↙','↓','↘'];
const evtName={locked:'锁定目标',reselected:'同帧换站',released:'解锁待选',held:'持有目标',search:'搜索目标'};
const statusName={verified:'完整计划',unsupported_pose:'姿态支撑不足',unsafe_ingress:'接入未通过',no_verified_hub:'无核准站点',hybrid_budget:'Hybrid 预算耗尽',edge_budget:'连边预算耗尽',no_candidate:'无可用候选'};
const stateColor={verified:'#08796e',unsupported_pose:'#ce925a',unsafe_ingress:'#ab5864',no_verified_hub:'#bdcbd3',hybrid_budget:'#7477b8',edge_budget:'#7477b8',no_candidate:'#bdcbd3'};
const pinColors=['#e9edef','#bee6da','#94bfd7','#f6bd80','#d35e44','#995781','#453e56','#e0cea3'];
const labels=['未知','直测未驶','直测已驶','直测缺分','当前质量否决','历史否决','硬障记录','有分但历史否决'];
const hz=['#4855a3','#9dbccf','#fcf2cc','#f0b869','#b65a3a'],hzStop=[-.15,-.05,.03,.22,1.85];
const prob=['#a24735','#f4c681','#f6f1de','#83c6bb','#176874'],pStop=[0,.35,.5,.7,1];
const clr=s=>[1,3,5].map(i=>parseInt(s.slice(i,i+2),16)), clamp=(a,l,h)=>Math.max(l,Math.min(h,a));
function mix(val,colors,stops){let j=0;while(j<stops.length-2&&val>stops[j+1])j++;
 const a=clr(colors[j]),b=clr(colors[j+1]),s=clamp((val-stops[j])/(stops[j+1]-stops[j]),0,1);return a.map((n,i)=>Math.round(n+s*(b[i]-n)))}
const palette=pinColors.map(clr),pLut=Array.from({length:1001},(_,i)=>mix(i/1000,prob,pStop)),hLut=Array.from({length:2001},(_,i)=>mix(i/1000-.15,hz,hzStop));
const fmt=(x,n=2)=>Number.isFinite(x)?x.toFixed(n):'—',xy=(p,d=2)=>p?'('+fmt(p[0],d)+', '+fmt(p[1],d)+')':'无',cell=q=>'('+q[0]+', '+q[1]+')',rad=a=>fmt(a*180/Math.PI,1)+'°';
const has=(f)=> (f&7)===3,eq=(p,q)=>p&&q&&p[0]===q[0]&&p[1]===q[1];
const maskAt=(r,q)=>{let i=q[0]-r.c[0]+120,j=r.c[1]-q[1]+120;return Math.min(i,j)<0||Math.max(i,j)>=W?-1:j*W+i};
function mapClass(f,dr=true){return f&32?6:f&4?4:f&64?5:!(f&1)?0:!(f&2)?3:(dr&&f&128)?2:1}
function desc(f){return f&8?'当前硬障':f&4?'当前质量否决':f&1?(has(f)?'直测有分':'直测缺分'):'未知'}
const colorKey=(col,txt)=>'<span><i class="sw" style="background:'+col+'"></i>'+txt+'</span>';
const addOpt=(id,v,label)=>el(id).add(new Option(label,String(v)));
const map=el('map'),buf=document.createElement('canvas');buf.width=buf.height=W;
const ctx=buf.getContext('2d'),pixels=ctx.createImageData(W,W);
let v=23,mode='auto',fixed=null,ref=22,transform=null,timer=null,playing=false,seq=0,now=null,then=null,viewData=null;
const mem=new Map(),masks=new Map(),requests=new Map();
const cached=(cache,k,fn,n)=>{if(cache.has(k)){let t=cache.get(k);cache.delete(k);cache.set(k,t);return t}
 let p=fn();cache.set(k,p);if(cache.size>n)cache.delete(cache.keys().next().value);return p};
const crcT=Array.from({length:256},(_,i)=>{let y=i;for(let j=0;j<8;j++)y=(y>>>1)^((y&1)?0xedb88320:0);return y});
function crc(bytes){let c=-1;for(let i=0;i<bytes.length;i++)c=(c>>>8)^crcT[(c^bytes[i])&255];return ((c^-1)>>>0).toString(16).padStart(8,'0')}
async function inflate(str,sum,n){
 const bin=atob(str),u=new Uint8Array(bin.length);for(let i=0;i<bin.length;i++)u[i]=bin.charCodeAt(i);
 const stream=new Blob([u]).stream().pipeThrough(new DecompressionStream('deflate'));
 const b=new Uint8Array(await new Response(stream).arrayBuffer());if(b.length!==n||crc(b)!==sum)throw Error('长度或校验码不符');return b
}
function getMask(k){if(!k)return null;const r=F[k-1];return cached(masks,k,async()=>{const u=await inflate(r.mask,r.mc,C);let j=0;
 const rank=new Int32Array(C).fill(-1);for(let i=0;i<C;i++)if(has(u[i]))rank[i]=j++;
 if(j!==r.n)throw Error('方向层格数不符');return {u,rank,k}},24)}
// Classic local scripts work from file URLs without fetching file:// through XHR or modules.
window.octoberLayer=(k,s)=>{const r=requests.get(k);if(r&&document.currentScript===r.node)r.data=s};
function source(k){if(inline[k])return Promise.resolve(inline[k]);
 if(requests.has(k))return requests.get(k).promise;
 const node=document.createElement('script'),entry={node,data:null};node.src='oct86_layers/v'+String(k).padStart(4,'0')+'.js';
 entry.promise=new Promise((resolve,reject)=>{function finish(){node.remove();requests.delete(k);
   if(entry.data)resolve(entry.data);else reject(Error('缺少本地数值分块'))}
  node.onload=node.onerror=finish});requests.set(k,entry);document.head.appendChild(node);return entry.promise}
async function decode(k){const r=F[k-1],n=C+r.n*8;let b=await inflate(await source(k),r.dc,n*4);
 const copy=new Uint8Array(4*n);for(let i=0;i<n;i++){const j=i*4;copy[j]=b[i];copy[j+1]=b[i+n];copy[j+2]=b[i+n*2];copy[j+3]=b[i+n*3]}
 const floats=new Float32Array(copy.buffer);return {k,floats,crc:r.dc}}
function getFloat(k){if(!k)return null;return cached(mem,k,()=>decode(k).catch(e=>({k,error:e.message})),6)}
function val(page,i,k){if(!page||!page.data?.floats||i<0)return NaN;if(k<0)return page.data.floats[i];
 const rank=page.rank[i];return rank<0?NaN:page.data.floats[C+k*F[page.k-1].n+rank]}
function oldAt(r){return mode==='auto'||r.v<=23?r.old:null}
function pointers(r){let out=[];const add=(q,t,k)=>{if(q&&!out.some(z=>eq(z.q,q)))out.push({q:q.slice(0,2),t,k})};
 const pl=r[mode],why=pl.why,old=oldAt(r);if(mode==='auto')add(pl.event.first_missing,'旧站缺格');
 if(old){for(const q of old.missing.slice(0,3))add(q,'前路缺格');for(const a of old.failed_gates.slice(0,2))add(a[0],'前路低分',a[0][2])}
 if(why)add(why[1],'本帧判据',why[0]==='direction'?why[1][2]:null);
 if(r.v>=19&&r.v<=23)add([27,-73],'核对原站');
 if(!out.length&&pl.path.length&&r.reads.length)add(r.reads[0],'本帧读格',r.reads[0][2]);return out}
function selected(r){return fixed||pointers(r)[0]?.q||r.c}
function fit(canvas){const b=canvas.getBoundingClientRect(),w=b.width,h=b.height,d=Math.min(devicePixelRatio||1,2);
 const x=Math.round(w*d),y=Math.round(h*d);if(canvas.width!==x||canvas.height!==y){canvas.width=x;canvas.height=y}
 const g=canvas.getContext('2d');g.setTransform(d,0,0,d,0,0);g.clearRect(0,0,w,h);return {g,w,h}}
function poly(g,path,X,Y,col,width,dash=[]){if(!path?.length)return;g.save();g.strokeStyle=col;g.lineWidth=width;g.setLineDash(dash);g.lineJoin='round';g.lineCap='round';g.beginPath();for(let i=0;i<path.length;i++){let x=X(path[i][0]),y=Y(path[i][1]);if(!i)g.moveTo(x,y);else g.lineTo(x,y)}g.stroke();g.restore()}
function mark(g,x,y,r,col,shape='circle',fill='#fff'){g.save();g.lineWidth=2;g.strokeStyle=col;g.fillStyle=fill;g.beginPath();
 if(shape==='circle')g.arc(x,y,r,0,Math.PI*2);else if(shape==='cross'){g.moveTo(x-r,y-r);g.lineTo(x+r,y+r);g.moveTo(x+r,y-r);g.lineTo(x-r,y+r)}
 else{g.moveTo(x,y-r);g.lineTo(x+r,y);g.lineTo(x,y+r);g.lineTo(x-r,y);g.closePath()}if(fill&&shape!=='cross')g.fill();g.stroke();g.restore()}
function arrow(g,x,y,a,len,col){g.save();g.translate(x,y);g.rotate(-a);g.lineWidth=3;g.strokeStyle=col;g.fillStyle=col;g.beginPath();g.moveTo(0,0);g.lineTo(len-6,0);g.stroke();g.beginPath();g.moveTo(len,0);g.lineTo(len-9,5.5);g.lineTo(len-9,-5.5);g.closePath();g.fill();g.restore()}
function raster(){
 const z=el('layer').value,k=Number(z),drive=el('driven').checked;let legend=[],a=pixels.data;
 if(z==='state')legend=labels.slice(0,7).map((label,i)=>!drive&&i===2?'':colorKey(pinColors[i],i===1&&!drive?'直测有分':label));
 else if(z==='h')legend=['<span>h / m　−0.15 <i class="scale" style="background:linear-gradient(90deg,#4855a3,#9dbccf 5%,#fcf2cc 9%,#f0b869 18.5%,#b65a3a)"></i> 1.85</span>',colorKey(pinColors[0],'高程缺失'),'暖色表示较高，非通行等级'];
 else legend=['<span>分数　0 <i class="scale" style="background:linear-gradient(90deg,#a24735,#f4c681 35%,#f6f1de 50%,#83c6bb 70%,#176874)"></i> 1</span>',colorKey(pinColors[0],'未知'),colorKey(pinColors[3],'直测缺分'),colorKey(pinColors[4],'质量否决'),colorKey(pinColors[6],'硬障记录')];
 el('legend').innerHTML=legend.join('');
 if(!now||z!=='state'&&!now.data?.floats)return false;
 const count=F[v-1].n;for(let i=0;i<C;i++){const f=now.u[i],idx=mapClass(f,drive);let color=palette[idx];
   if(z==='h'){const h=now.data.floats[i];color=Number.isFinite(h)?hLut[clamp(Math.round((h+.15)*1000),0,2000)]:palette[0]}
   else if(z!=='state'&&now.rank[i]>=0)color=pLut[Math.round(1000*now.data.floats[C+k*count+now.rank[i]])];
   const j=i*4;a[j]=color[0];a[j+1]=color[1];a[j+2]=color[2];a[j+3]=255}
 ctx.putImageData(pixels,0,0);return true
}
function draw(){
 const r=F[v-1],a=r[mode],{g,w,h}=fit(map),z=el('zoom').value,x0=w<420?35:47,y0=19,x1=w-14,y1=h-34,A=x1-x0,B=y1-y0;
 let [cx,cy]=r.c.map(i=>i*S),s=Math.min(A,B)/9.72,step=2;
 if(z==='near'){s=Math.min(A,B)/4.18;step=Math.min(A,B)<360?1:.5;if(v>=19&&v<=24){cx=.25;cy=-2.68}}
 if(z==='world'){s=Math.min(A/17,B/28);cx=2.9;cy=-3.5;step=5}
 const ox=(x0+x1)/2-s*cx,oy=(y0+y1)/2+s*cy,X=x=>ox+x*s,Y=y=>oy-y*s;
 transform={ox,oy,s,x0,y0,x1,y1,v};const ok=raster();
 const l=X((r.c[0]-120.5)*S),t=Y((r.c[1]+120.5)*S),side=W*S*s;
 g.save();g.beginPath();g.rect(x0,y0,A,B);g.clip();g.fillStyle='#d9e2e6';g.fillRect(x0,y0,A,B);
 if(ok){g.imageSmoothingEnabled=false;g.drawImage(buf,l,t,side,side)}
 g.strokeStyle='#738b99';g.lineWidth=1;g.strokeRect(l,t,side,side);
 const lines=(left,right,f,sign=1)=>{const lo=Math.ceil(left/step),hi=Math.floor(right/step);for(let i=lo;i<=hi;i++)f(i*step)};
 const minX=(x0-ox)/s,maxX=(x1-ox)/s,minY=(oy-y1)/s,maxY=(oy-y0)/s;
 g.lineWidth=.8;g.strokeStyle='rgba(37,70,88,.17)';g.beginPath();lines(minX,maxX,n=>{g.moveTo(X(n),y0);g.lineTo(X(n),y1)});
 lines(minY,maxY,n=>{g.moveTo(x0,Y(n));g.lineTo(x1,Y(n))});g.stroke();
 let track=F.slice(0,v).map(t=>t.pose),p=r.pose;
 if(el('trace').checked){poly(g,track,X,Y,'#fff',5.5);poly(g,track,X,Y,'#155ca5',3.3)}
 const old=oldAt(r),prior=v>1?F[v-2][mode]:null;
 if(el('prior').checked&&old&&prior?.path.length){
  poly(g,prior.path,X,Y,'#a35b21',2.8,[2,5]);mark(g,X(prior.goal[0]),Y(prior.goal[1]),6,'#a35b21','diamond',null)}
 if(el('body').checked){const [x,y,theta]=p;g.save();g.translate(X(x),Y(y));g.rotate(-theta);
  g.fillStyle='rgba(255,255,255,.43)';g.strokeStyle='#14344a';g.lineWidth=2.2;g.fillRect(-.485*s,-.37*s,.97*s,.74*s);g.strokeRect(-.485*s,-.37*s,.97*s,.74*s);g.restore()}
 if(el('plan').checked){if(a.path.length){poly(g,a.path,X,Y,'#ffffff',5.5,[8,5]);poly(g,a.path,X,Y,'#6b3297',3.4,[8,5]);
  for(const u of a.hubs)mark(g,X(u[0]),Y(u[1]),4,'#70328b')}
  if(a.goal){let [x,y,d]=a.goal;mark(g,X(x),Y(y),6.5,'#66338a','diamond',a.path.length?'#fff':'#ede2f3');arrow(g,X(x),Y(y),d,18,'#66338a')}}
 if(el('gates').checked&&a.path.length)for(let [i,j,k,cut] of r.reads){g.fillStyle=cut===65?'#672074':'#16404e';g.fillRect(X(i*S)-2,Y(j*S)-2,4,4)}
 if(el('prior').checked&&old&&!old.valid){for(let q of old.missing)mark(g,X(q[0]*S),Y(q[1]*S),4.5,'#921d28','cross');
 for(let [q] of old.failed_gates)mark(g,X(q[0]*S),Y(q[1]*S),3,'#743424','cross')}
 mark(g,X(p[0]),Y(p[1]),3.8,'#fff','circle','#184c88');
 if(el('body').checked)arrow(g,X(p[0]),Y(p[1]),p[2],clamp(.43*s,16,55),'#c44712');
 const q=selected(r),u=X(q[0]*S),j=Y(q[1]*S),radius=Math.max(7,s*.04);
 if(maskAt(r,q)>=0){g.strokeStyle='#fff';g.lineWidth=4;g.beginPath();g.arc(u,j,radius,0,Math.PI*2);g.stroke();g.lineWidth=2;g.strokeStyle='#1c2b37';g.stroke()}
 g.restore();g.font='11px "Noto Sans CJK SC",sans-serif';g.fillStyle='#435e71';g.strokeStyle='#a2b5bf';g.lineWidth=1;g.strokeRect(x0,y0,A,B);
 g.textAlign='center';lines(minX,maxX,n=>{if(X(n)<x1-6)g.fillText(n,X(n),y1+15)});
 g.textAlign='right';lines(minY,maxY,n=>{if(Y(n)>y0+5)g.fillText(n,x0-6,Y(n)+4)});
 g.fillText('东 X / m',x1,y1+30);g.textAlign='left';g.fillText('北 Y / m',4,13);
 if(!ok){g.textAlign='center';g.font='14px sans-serif';g.fillStyle='#65380e';g.fillText(now?.data?.error?'当前数值块不可用':'正在读取本帧…',(x0+x1)/2,y0+23)}
 mini(track,r);inspectCell()
}
function mini(track,r){let {g,w,h}=fit(el('mini')),s=Math.min((w-4)/17,(h-4)/28),X=x=>w/2+(x-2.9)*s,Y=y=>h/2-(y+3.5)*s;
 g.fillStyle='#f0f5f6';g.fillRect(0,0,w,h);g.strokeStyle='#7894a0';g.strokeRect(X(r.c[0]*S-4.82),Y(r.c[1]*S+4.82),9.64*s,9.64*s);
 poly(g,track,X,Y,'#185ba5',1.8);mark(g,X(r.pose[0]),Y(r.pose[1]),2.5,'#bbe3ee','circle','#184b84')}
function inspectCell(){
 const r=F[v-1],q=selected(r),pages=[now,then],parts=[],precise=[];
 const i=maskAt(r,q),t=transform,x=t.ox+q[0]*S*t.s,y=t.oy-q[1]*S*t.s;
 text('pin',(fixed?'已固定':'证据格')+' '+cell(q)+'　'+xy(q.map(n=>n*S))+' m'+(i<0?' · 当前窗外':x<t.x0||x>t.x1||y<t.y0||y>t.y1?' · 近景外':'　点地图可改选'));
 for(let j=0;j<2;j++){const a=pages[j],k=j?ref:v,head=k?'v'+k+(j?' 参照':' 当前'):'无上一帧';
 let body='';if(k){const ix=maskAt(F[k-1],q);
 if(ix<0)body='超出本帧 HT 窗口';else if(!a)body='正在读取';else{
  const f=a.u[ix],h=val(a,ix,-1),hstr=!a.data?'加载中':a.data.error?'缺块':Number.isFinite(h)?fmt(h,5)+' m':'无高程';
  body=desc(f)+' · '+(f&128?'已驶':'未驶')+'<br>h '+hstr+'<br>'+(f&32?'硬障已记录':f&64?'任务否决':f&1?'有效支撑':'无实测支撑')+' · '+(f&16?'本次新测':'无新测');
  let flags=['me / ph','v','ob','hard','fresh','累计硬障','有效否决','累计已驶'].map((s,n)=>s+'='+((f>>n)&1)).join(' ');
  precise.push('v'+k+'　'+flags+'\n'+(!a.data?.floats?'本帧浮点数未载入':'h = '+(Number.isFinite(h)?h:'缺失')+' m\n'+names.map((_,n)=>'s'+n+' = '+(has(f)?val(a,ix,n):'缺分')).join('　')))}}
 parts.push('<div class="reading"><b>'+head+'</b>'+body+'</div>')}
 el('samples').innerHTML=parts.join('');text('values',precise.join('\n\n'));
 text('scoreTitle','八方向分　当前 / 参照　·　— 缺分　窗外与缺块单列');
 const buttons=el('dirs').children;
 for(let k=0;k<8;k++){const b=buttons[k];b.setAttribute('aria-pressed',String(el('layer').value===String(k)));
 for(let j=0;j<2;j++){const a=pages[j],slot=b.children[j+1],z=j?ref:v,ix=z?maskAt(F[z-1],q):-1,value=val(a,ix,k);
 slot.style.setProperty('--val',Number.isFinite(value)?value*100+'%':'0%');
 slot.textContent=!z?'无':ix<0?'窗外':!a?'…':a.rank[ix]<0?'—':!a.data?'…':a.data.error?'缺块':fmt(value,5)}}
 const gateText=(k)=>k[2]+' · '+fmt(k[3]/100);
 const reads=r[mode].path.length?r.reads.filter(k=>eq(k,q)):[],old=oldAt(r),bad=old?.failed_gates.filter(([k])=>eq(k,q))||[];
 const parts1=[];
 if(reads.length)parts1.push('当帧提案前缘读取 '+reads.map(z=>'s'+gateText(z)).join('，')+'（方向 · 门槛）');
 if(old?.missing.some(c=>eq(c,q)))parts1.push('此格属于前帧提案的缺支撑格');
 if(bad.length)parts1.push('前路换图复读 '+bad.map(([k,a])=>'s'+k[2]+'  '+fmt(a[1][3],6)+' < '+fmt(k[3]/100)).join('，'));
 if(!parts1.length)parts1.push('未标为当帧提案读点或前路失效格。平移门槛 0.50，转向门槛 0.65。');
 text('cellGate',parts1.join('。'))
}
function timeline(){
 let {g,w,h}=fit(el('strip')),d=w/N;g.fillStyle='#edf1f2';g.fillRect(0,38,w,14);
 for(let i=0;i<N;i++){let r=F[i],x=i*d;
 for(let [j,a] of [r.original,r.auto].entries()){g.fillStyle=stateColor[a.state];g.fillRect(x,2+j*18,d+.3,14)}
 const ev=r.auto.event.event;if(['reselected','released','locked'].includes(ev)){g.fillStyle=ev==='released'?'#3f1c51':'#ffe096';g.fillRect(x,20,Math.max(1.5,d),6)}
 if(r.old&&!r.old.valid){g.fillStyle='#843865';g.fillRect(x,38,Math.max(d+.25,1),14)}}
 const x=(v-.5)*d;g.strokeStyle='#fff';g.lineWidth=4;g.beginPath();g.moveTo(x,0);g.lineTo(x,h);g.stroke();g.strokeStyle='#132f46';g.lineWidth=1.8;g.stroke()
}
function sayWhy(a){if(!a)return '';const [reason,q]=a;return '，'+({unknown:'未知格',obstacle:'否决格',direction:'方向门'}[reason]||reason)+' '+cell(q)+(reason==='direction'?' · s'+q[2]+' '+fmt(q[3],5)+' < '+fmt(q[4]/100):'')}
function showInfo(){
 const r=F[v-1],a=r[mode],e=r.auto.event,auto=mode==='auto',old=oldAt(r),p=r.pose;
 text('frame','v'+v);text('time',fmt(r.t,3)+' s');el('seek').value=v;el('back').disabled=v===1;el('next').disabled=v===N;
 text('mapTitle',(auto?'自动重选':'原锁定')+' · v'+v);text('evt',auto?evtName[e.event]:v<20?'尚未锁定':v===20?'首次锁定':'保持 v20 目标');
 text('geo','实录车心 '+xy(p,3)+' m　车头 '+rad(p[2])+'　累计 '+fmt(r.km,3)+' m');
 text('stamp','扫描头戳 '+r.ns+' ns　·　HT 中心格 '+cell(r.c)+'　·　4 cm / 格');
 text('area','当前页八向有分 '+r.n.toLocaleString()+' 格　·　任务图有效支撑 '+r.direct.toLocaleString()+' 格，其中未驶 '+r.untraversed.toLocaleString()+' 格');
 for(let id of ['original','auto']){const b=el(id),pl=r[id],ok=pl.path.length>0;
 b.setAttribute('aria-pressed',String(id===mode));b.innerHTML='<span class="sub">'+(id==='original'?'原锁定 · 原始 CDR':'自动重选 · 安装版回调')+'</span><b class="'+(ok?'pass':'warn')+'">'+statusName[pl.state]+'</b><span class="sub"><span>'+(pl.goal?'目标 '+xy(pl.goal)+' m':'未锁定目标')+'</span><span>'+(ok?pl.path.length+' 姿态 · '+fmt(pl.meters,3)+' m':'无当帧路径')+'　撤边 '+(pl.changes.withdrawn||0)+'</span></span>'}
 let reason=auto?(e.reason?'旧站停车支撑 '+r.stop.supported+' / '+r.stop.cells+' 格。'+(e.event==='reselected'?'旧查询拒绝后同帧改锁。':'旧查询拒绝后解除目标。'):evtName[e.event]+'。'):(v<20?'尚无已锁定目标。':'目标沿用 v20，未切换站点。');
 if(auto&&v===24)reason='新站停车支撑完整，继续持锁。本帧 Hybrid 搜索耗尽预算，未输出路径。';
 else if(!auto&&v===23)reason='原目标停车支撑 512 / 513 格，缺 (27, −73)。实姿与根支撑完整，本帧未进入 A* 或 Hybrid 搜索。';
 else if(a.why)reason+='本帧'+statusName[a.state]+sayWhy(a.why)+'。';
 else if(a.path.length)reason+='规划终姿 '+rad(a.goal[2])+'，未控制实车。';
 else reason+='本帧'+statusName[a.state]+'。';
 text('explain',reason);
 let o='';if(old){o='v'+(v-1)+' 提案换图复读　'+(old.valid?'支撑与方向门仍通过。':
   old.missing.length+' / '+old.required+' 格缺支撑，'+old.failed_gates.length+' / '+old.readers+' 项方向低于门槛。');
 if(v===23)o+='缺格在车身扫体内，不是方向读点。';if(auto&&v===24)o+='两格均为质量否决。'}
 if(!old&&v>1)o='前一帧没有完整提案，无旧路可复读。';
 text('whyOld',o);el('whyOld').hidden=!o;
 const loc=el('locate');loc.replaceChildren();
 for(let z of pointers(r)){let b=document.createElement('button');b.textContent=z.t+' '+cell(z.q);b.onclick=()=>{fixed=z.q;if(z.k!=null)el('layer').value=z.k;draw()};loc.append(b)}
 let more=['输入　'+(auto?'vehicle_install_02 · baseline':'原六话题同戳记录'),'状态　'+a.state,
 '目标 [x, y, yaw]　'+(a.goal?JSON.stringify(a.goal):'无'),'全局路点（m 与 rad）　'+(a.hubs.length?a.hubs.map(q=>xy(q,4)+' '+fmt(q[2],6)).join(' → '):'空'),
 '局部姿态数　'+a.path.length+'　动作　'+(a.word||'空'),'前缀　'+(a.prefix||'空')+'　当前判据　'+JSON.stringify(a.why),
 '本帧边变化　'+JSON.stringify(a.changes),auto?'安装版回调墙钟　'+fmt(a.clock,3)+' ms（不含 DDS）':'原档放行至签收　'+fmt(r.ack,3)+' ms'];
 if(auto){more.push('选点　'+JSON.stringify(e));if(a.withdrawn.length)more.push('撤边原始反馈　'+JSON.stringify(a.withdrawn))}
 else more.push('搜索统计　'+JSON.stringify(a.stats));
 if(a.path.length)more.push('局部姿态 [x, y, yaw]　m 与 rad\n'+a.path.map((u,i)=>(i+1)+'　'+u.map(x=>fmt(x,6)).join('　')).join('\n'));
 text('detail',more.join('\n'));el('events').value=['search','held'].includes(e.event)?'':String(v);
 for(let b of el('jumps').children)b.setAttribute('aria-current',String(+b.dataset.v===v));
 timeline()
}
function msg(){
 const bad=[];for(let p of [now,then])if(p?.data?.error)bad.push('v'+p.k+' '+p.data.error);
 text('layerMsg',bad.length?bad.join('，')+'。该帧仅显示旗标与路线，h 和分值不补取。请将 oct86_layers 与入口放在一起。':'')
}
async function show(n){
 const ticket=++seq;v=clamp(Math.round(n),1,N);now=null;then=null;viewData=null;
 text('error','');text('layerMsg','');
 let pref=+el('refsel').value;if(pref>=v){el('refsel').value='0';pref=0}
 for(let t of el('refsel').options)if(+t.value)t.disabled=+t.value>=v;
 ref=pref||v-1;showInfo();draw();
 try{
  const [f,g]=await Promise.all([getMask(v),getMask(ref)]);if(ticket!==seq)return;
  now={...f};then=g?{...g}:null;draw();
  const [z,b]=await Promise.all([getFloat(v),getFloat(ref)]);if(ticket!==seq)return;
  now.data=z;if(then)then.data=b;viewData=v;msg();draw()
 }catch(e){if(ticket!==seq)return;pause();text('error','当前地图无法解码，请使用支持 DecompressionStream 的新版浏览器。'+e.message)}
}
function pause(){playing=false;clearTimeout(timer);timer=null;text('play','播放')}
function seek(n){pause();return show(n)}
function run(){
 if(!playing)return;if(v===N){pause();return}
 const ms=(F[v].t-F[v-1].t)*1000/+el('speed').value;
 timer=setTimeout(async()=>{const ticket=seq+1;await show(v+1);if(ticket!==seq||!playing)return;
 if(v===N||el('stopAt').checked&&['reselected','released','locked'].includes(F[v-1].auto.event.event))pause();else run()},ms)}
async function play(){if(playing)return pause();if(v===N)await seek(1);playing=true;text('play','暂停');run()}
function init(){
 ['原锁定 3 帧','自动重选 120 帧'].forEach((label,j)=>el(j?'auto':'original').setAttribute('aria-label',label+'完整计划，切换地图'));
 for(let k=0;k<8;k++){addOpt('layer',k,'s'+k+' '+arrows[k]+' '+names[k]);let b=document.createElement('button');b.className='dir';b.innerHTML='<b>s'+k+' '+arrows[k]+'</b><span></span><span class="pre"></span>';
 b.setAttribute('aria-label','切换至 s'+k+' '+names[k]);b.onclick=()=>{el('layer').value=k;draw()};el('dirs').append(b)}
 for(let k of [1,19,20,21,22,23,24,31,41,43,291,358]){let b=document.createElement('button');b.dataset.v=k;b.textContent=k===1?'首帧':k===358?'末帧':'v'+k;b.onclick=()=>seek(k);el('jumps').append(b)}
 for(let r of F){let e=r.auto.event.event;
 if(!['held','search'].includes(e))addOpt('events',r.v,'v'+r.v+' '+evtName[e]);
 if(r.v<N)addOpt('refsel',r.v,'对比 v'+r.v)}
 el('timelineLegend').innerHTML=[['#08796e','完整计划'],['#ab5864','接入拒绝'],['#ce925a','姿态缺支撑'],['#7477b8','搜索预算'],['#bdcbd3','无候选或无核准站'],['#ffe096','锁定或换站'],['#3f1c51','解锁'],['#843865','前路失效']].map(z=>colorKey(...z)).join('');
 for(let id of ['original','auto'])el(id).onclick=()=>{mode=id;showInfo();draw()};
 el('focus').onclick=()=>{fixed=null;draw()};el('refsel').onchange=()=>seek(v);
 el('play').onclick=play;el('back').onclick=()=>seek(v-1);el('next').onclick=()=>seek(v+1);
 el('events').onchange=e=>{if(e.target.value)seek(+e.target.value)};
 el('seek').oninput=e=>seek(+e.target.value);
 el('strip').onclick=e=>{const b=e.target.getBoundingClientRect();seek(1+Math.floor(N*(e.clientX-b.left)/b.width))};
 for(let id of ['trace','body','plan','prior','gates','driven','layer','zoom'])el(id).onchange=draw;
 map.onclick=e=>{const b=map.getBoundingClientRect(),x=e.clientX-b.left,y=e.clientY-b.top,t=transform;
 if(x<t.x0||x>t.x1||y<t.y0||y>t.y1)return;
 const q=[Math.round((x-t.ox)/t.s/S),Math.round((t.oy-y)/t.s/S)];fixed=eq(fixed,q)?null:q;draw()};
 window.addEventListener('keydown',e=>{if(e.altKey||e.ctrlKey||e.metaKey||e.target.tagName==='SELECT')return;
 if(e.key==='Escape'){fixed=null;draw();return}
 if(e.key===' '&&e.target.tagName==='BUTTON')return;
 const key={'ArrowLeft':v-1,'ArrowRight':v+1,Home:1,End:N};if(e.key in key){e.preventDefault();seek(key[e.key])}else if(e.key===' '){e.preventDefault();play()}});
 window.addEventListener('resize',()=>{timeline();draw()});
 show(23)
}
init();
