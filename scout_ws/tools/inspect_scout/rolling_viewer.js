'use strict';
const el=id=>document.getElementById(id),all=s=>[...document.querySelectorAll(s)];
const D=JSON.parse(el('evidence').textContent),F=D.F,at=n=>F[n-474],S=D.cell;
const [L,R,B,T]=D.bounds,W=R-L+1,H=T-B+1;
const map=el('map'),C=['#e7edef','#b8ded1','#f6d79e','#576c7b','#c5c8db'];
const colors=['其余','直测有分','直测无分','否决','仅历史实测'],list=['A','B'];
const ink='#17394f',blue='#105bc9',green='#006c5f',orange='#ad5000',old='#95465f',purple='#74429a';
const clamp=(x,a,b)=>Math.min(b,Math.max(a,x)),num=(x,n=2)=>(Math.abs(x)<1e-8?0:x).toFixed(n).replace('-','−');
const xy=(p,n=2)=>'('+num(p[0],n)+', '+num(p[1],n)+')',qxy=q=>xy(q,0);
const label=(id,text)=>el(id).textContent=text,buttons=(sel,x)=>all('[data-'+sel+']').forEach(t=>t.setAttribute('aria-pressed',String(t.dataset[sel]===String(x))));
const rasters=[],raw=[],pal=C.map(c=>[1,3,5].map(i=>parseInt(c.slice(i,i+2),16)));
let v=502,which=0,mode='fit',view=null,trans=null,drag=null,ready=false;
const table=Array.from({length:256},(_,i)=>{let x=i;for(let j=0;j<8;j++)x=(x>>>1)^((x&1)?0xedb88320:0);return x>>>0});
function crc(bytes){let x=0xffffffff;for(const b of bytes)x=(x>>>8)^table[(x^b)&255];return (x^0xffffffff)>>>0}
async function unpack(m,i){
 const bytes=Uint8Array.from(atob(m.data),c=>c.charCodeAt(0));
 const stream=new Blob([bytes]).stream().pipeThrough(new DecompressionStream('deflate'));
 const a=new Uint8Array(await new Response(stream).arrayBuffer());
 if(a.length!==W*H||crc(a)!==m.crc)throw Error('地图校验失败');
 const tile=document.createElement('canvas');tile.width=W;tile.height=H;
 const c=tile.getContext('2d'),im=c.createImageData(W,H);
 for(let j=0;j<a.length;j++){const rgb=pal[a[j]];for(let k=0;k<3;k++)im.data[4*j+k]=rgb[k];im.data[4*j+3]=255}
 c.putImageData(im,0,0);rasters[i]=tile;raw[i]=a;
}
function raster(f,x,y){return x>=L&&x<=R&&y<=T&&y>=B?raw[f.map][(T-y)*W+x-L]:null}
function canvas(node){
 const r=node.getBoundingClientRect(),w=r.width,h=r.height,d=Math.min(3,Math.max(1,devicePixelRatio||1));
 node.width=Math.max(1,Math.round(w*d));node.height=Math.max(1,Math.round(h*d));
 const c=node.getContext('2d');c.scale(node.width/w,node.height/h);c.lineJoin='round';c.lineCap='round';return [c,w,h]
}
function line(c,p,q,color,width=1,dash=[]){
 c.save();c.beginPath();c.moveTo(...p);c.lineTo(...q);c.lineWidth=width;c.strokeStyle=color;c.setLineDash(dash);c.stroke();c.restore()
}
function circle(c,x,y,r,color,outline='#fff',width=1.8){
 c.beginPath();c.arc(x,y,r,0,Math.PI*2);c.fillStyle=color;c.fill();c.lineWidth=width;c.strokeStyle=outline;c.stroke()
}
function arrow(c,p,q,color,lineWidth=2,size=7){
 const a=Math.atan2(q[1]-p[1],q[0]-p[0]);line(c,p,q,color,lineWidth);
 c.save();c.translate(...q);c.rotate(a);c.fillStyle=color;c.beginPath();c.moveTo(0,0);c.lineTo(-size,-size*.57);c.lineTo(-size,size*.57);c.closePath();c.fill();c.restore()
}
const font=' "Noto Sans CJK SC","Microsoft YaHei",sans-serif';
function tag(c,x,y,text,color=ink,bg='#ffffffef',size=12){
 c.save();c.font='600 '+size+'px'+font;const w=c.measureText(text).width+12;
 c.fillStyle=bg;c.beginPath();c.roundRect(x-w/2,y-10,w,20,4);c.fill();c.fillStyle=color;c.textAlign='center';c.textBaseline='middle';c.fillText(text,x,y);c.restore()
}
function rect(c,x,y,width,height,color,fill,dash=[],lw=2){
 c.save();c.setLineDash(dash);if(fill){c.fillStyle=fill;c.fillRect(x,y,width,height)}c.strokeStyle=color;c.lineWidth=lw;c.strokeRect(x,y,width,height);c.restore()
}
function draw(){
 if(!ready)return;
 const f=at(v),trip=D.trips[f.source],loss=f.loss,discard=loss?D.trips[loss.old]:null;
 const [c,w,h]=canvas(map),small=w<550,px=small?8:16,top=small?19:23,bottom=28;
 const base=Math.min((w-2*px)/14.8,(h-top-bottom)/4.62);
 let x=-3.32,y=-.73,s=base;
 if(mode==='car'){x=-9.29;y=-.96;s=Math.min((w-34)/2.82,(h-57)/1.68)}
 if(mode==='A'||mode==='B'){const q=D.keys[which];x=q[0]*S+.21;y=q[1]*S;s=Math.min((w-22)/1.66,(h-53)/1.15)}
 if(mode==='manual'){({x,y,s}=view);s=clamp(s,base*.65,900)}
 const ox=w/2-x*s,oy=(top+h-bottom)/2+y*s;
 const X=a=>ox+a*s,Y=b=>oy-b*s,P=p=>[X(p[0]),Y(p[1])];
 trans={x,y,s,ox,oy,w,h,base};const step=S*s;
 c.fillStyle='#f4f7f8';c.fillRect(0,0,w,h);
 for(let i=-h;i<w;i+=12)line(c,[i,0],[i+h,h],'#e2eaec');
 c.imageSmoothingEnabled=false;
 const left=X((L-.5)*S),right=X((R+.5)*S),tt=Y((T+.5)*S),bt=Y((B-.5)*S);
 c.drawImage(rasters[f.map],left,tt,W*step,H*step);
 const east=X((f.centre[0]+120.5)*S),west=X((f.centre[0]-120.5)*S);
 const north=Y((f.centre[1]+120.5)*S),south=Y((f.centre[1]-120.5)*S);
 c.save();c.beginPath();c.rect(left,tt,right-left,bt-tt);c.clip();
 c.fillStyle='#ffffff40';c.fillRect(east,tt,right-east,bt-tt);
 if(step>=7){
   for(let i=L;i<=R+1;i++){const p=X((i-.5)*S);if(p>=0&&p<=w)line(c,[p,0],[p,h],'#233d501f',.8)}
   for(let i=B;i<=T+1;i++){const p=Y((i-.5)*S);if(p>=0&&p<=h)line(c,[0,p],[w,p],'#233d501f',.8)}
 }
 c.restore();
 const gx=s<47?4:s<105?2:s<205?1:s<485?.5:.2;
 for(let a=Math.ceil(-ox/s/gx);a<=(w-ox)/s/gx;a++){
   const p=X(a*gx);line(c,[p,0],[p,h-23],'#24516620',.8)
 }
 rect(c,west,north,east-west,south-north,purple,null,[6,5],1.8);
 if(east>49&&east<w-49)tag(c,east,16,'窗东界',purple);
 function stroke(path,col,lw,dash=[],halo=2){
   if(path.length<2)return;
   c.save();c.beginPath();c.moveTo(...P(path[0]));for(const p of path.slice(1))c.lineTo(...P(p));
   c.setLineDash(dash);
   if(halo){c.lineWidth=lw+halo;c.strokeStyle='#fffffff2';c.stroke()}
   c.lineWidth=lw;c.strokeStyle=col;c.stroke();c.restore()
 }
 function marker(xy,remote,col){
   const [u,t]=P(xy);c.save();c.translate(u,t);if(remote)c.rotate(Math.PI/4);
   rect(c,-4.3,-4.3,8.6,8.6,col,'#fff',[],2.3);c.restore()
 }
 const showOld=loss&&el('showOld').checked,plan=el('showPlan').checked&&trip,tail=el('showTail').checked&&trip;
 if(showOld){
   stroke(loss.head,old,3.2,[2,5]);if(el('showTail').checked)stroke(discard.tail,old,2.8,[9,5,2,5]);
   marker(loss.head.at(-1),false,old);
   if(!tail&&el('showTail').checked)marker(discard.tail.at(-1),true,old);
 }
 if(tail){stroke(trip.tail,orange,3,[8,6]);marker(trip.tail.at(-1),true,orange)}
 if(plan){stroke(f.path,green,3.8);marker(f.path.at(-1),false,green)}
 if(mode==='fit'){
   const route=tail?trip:showOld&&el('showTail').checked?discard:null;
   if(route){const [u,t]=P(route.tail.at(-1));tag(c,u,t-23,tail?'远站':'原远站',tail?orange:old)}
   const k=plan?f.path.at(-1):showOld?loss.head.at(-1):null;
   if(k&&!small){const [u,t]=P(k);const dx=mode==='fit'?65:40;
     line(c,[u+4,t-3],[u+dx-26,t-24],plan?green:old,1.3);tag(c,u+dx,t-24,plan?'切点':'原切点',plan?green:old)
   }
 }
 const poses=F.slice(1,v-474+1).map(z=>z.pose),[u,t]=P(f.pose),ang=-f.pose[2];
 c.save();c.translate(u,t);c.rotate(ang);
 rect(c,-D.body[0]*s,-D.body[1]*s,D.body[0]*2*s,D.body[1]*2*s,ink,'#f7fbffcc',[],2.1);
 const head=D.body[0]*s,half=D.body[1]*s;
 const arrowOffset=f.distance>0?half*.51:0;
 arrow(c,[-head*.38,arrowOffset],[head*.84,arrowOffset],ink,clamp(.032*s,1.8,4),clamp(s*.13,4.5,15));c.restore();
 if(poses.length){stroke(poses,blue,clamp(s*.04,4,8));circle(c,...P(D.origin),clamp(s*.026,3,6),blue)}
 circle(c,u,t,clamp(s*.034,3.5,6),blue);
 if(mode==='fit'||mode==='car'){
   const cy=t-Math.max(half,head)-17;
   if(cy>23)tag(c,u,cy,mode==='car'?'实姿 · 车头 '+heading(f.pose[2]):(f.distance>0?'车头向西':'实姿'),ink);
   if(mode==='car'&&f.distance>.0001){
     const start=P(D.origin)[0],a=t+half+15;
     arrow(c,[start,a],[u,a],blue,2,7);
     if(a+20<h-21)tag(c,(u+start)/2,a+17,'已倒行 '+num(f.distance)+' m',blue);
   }
 }
 for(let i=0;i<2;i++){
   const q=D.keys[i],b=f.gates[i],[a,d]=P(q.map(z=>z*S)),selected=i===which;
   const color=b.score==null?'#ad3335':'#4e3d77',lift=i===0?1:-1;
   if(a<-2||a>w+2||d<0||d>h)continue;
   const radius=Math.max(2.5,step*.49);
   rect(c,a-radius,d-radius,radius*2,radius*2,color,step<6?color:'#ffffff25',[],2);
   const markY=d+lift*(radius+20);line(c,[a,d+lift*radius],[a,markY],color,1.5);
   circle(c,a,markY,selected?10:8,selected?color:'#fff',selected?'#fff':color,1.7);
   c.save();c.font='bold 12px'+font;c.fillStyle=selected?'#fff':color;c.textBaseline='middle';c.textAlign='center';c.fillText(list[i],a,markY);c.restore()
 }
 if((mode==='A'||mode==='B')&&v>=(which===0?475:502)){
   const a=D.keys[which],q=a.map((k,i)=>(k-D.offset[i])*S),[p,r]=P(q),read=P(a.map(z=>z*S));
   const side=which===0?-1:1;
   arrow(c,[p,r+side*16],[read[0],r+side*16],purple,1.6,6);circle(c,p,r,5,'#fff',purple,2);
   tag(c,(p+read[0])/2,r+side*38,'读格偏西 0.48 m',purple);tag(c,p,r-side*29,'尾段假设车心',purple);
 }
 c.fillStyle='#f9fbfcf2';c.fillRect(0,h-23,w,23);line(c,[0,h-23],[w,h-23],'#b5c7cd');
 c.textBaseline='middle';c.font='11px'+font;c.textAlign='center';c.fillStyle='#3b5461';
 for(let a=Math.ceil(-ox/s/gx);a<=(w-ox)/s/gx;a++){
   const p=X(a*gx);if(p>26&&p<w-58){line(c,[p,h-23],[p,h-19],'#859ea9');c.fillText(num(a*gx,gx>=1?0:1),p,h-10)}
 }
 c.fillText('X / m',w-27,h-11);
 arrow(c,[w-25,45],[w-25,22],ink,1.7,6);tag(c,w-25,13,'北',ink,'#ffffffe0',11);
 const scale=[.04,.08,.1,.2,.5,1,2,4].filter(a=>s*a<=Math.min(100,w*.21)).at(-1)||.04;
 const z=scale*s;c.fillStyle='#ffffffe8';c.fillRect(7,7,Math.max(z+16,55),33);
 line(c,[14,32],[14+z,32],ink,2);for(const p of [14,14+z])line(c,[p,28],[p,35],ink,1.5);
 c.textAlign='left';c.fillStyle=ink;c.fillText(scale+' m',14,19);
}
function lens(id,f){
 const [c,w,h]=canvas(el(id+'Lens')),text=el(id+'Text');
 if(!f){text.innerHTML='<b>展示起点</b><span>上帧在展示区间以外</span>';return}
 const q=D.keys[which],g=f.gates[which],u=w/2,t=h/2,step=Math.min((w-3)/9,(h-4)/7);
 c.imageSmoothingEnabled=false;
 const east=u+(g.edge-q[0]+.5)*step;
 for(let j=-3;j<=3;j++)for(let i=-4;i<=4;i++){
   const x=u+(i-.5)*step,y=t+(j-.5)*step;
   const r=raster(f,q[0]+i,q[1]-j);
   c.fillStyle=C[r];c.fillRect(x,y,step+.25,step+.25);
   if(i+q[0]>g.edge){c.fillStyle='#ffffff48';c.fillRect(x,y,step+.25,step+.25)}
   rect(c,x,y,step,step,'#30475b29',null,[],.5)
 }
 if(east>=u-4.5*step&&east<=u+4.5*step)line(c,[east,t-3.5*step],[east,t+3.5*step],purple,2.5,[4,3]);
 const color=g.score===null?'#a33235':ink;
 rect(c,u-step*.42,t-step*.42,step*.84,step*.84,color,null,[],1.8);
 if(g.score===null){
   for(const d of [-1,1])line(c,[u-step*.22,t-d*step*.22],[u+step*.22,t+d*step*.22],color,1.5)
 }else circle(c,u,t,step*.165,color,color,1);
 const s=g.score===null?'s4 无分':'s4 '+num(g.score,8);
 const where=g.inside?'窗内 '+qxy(g.ij):'窗外 · 沿用旧分';
 text.innerHTML='<strong>v'+f.v+'　'+list[which]+'</strong><span>'+where+'</span><b class="'+(g.score===null?'idle':'green')+'">'+s+'</b><span>'+(g.inside?'地面实测 · 无否决':'原分来自 v'+g.last)+'</span>'
}
function readGates(){
 buttons('gate',which);const f=at(v),g=f.gates[which],key=D.keys[which];
 lens('prev',at(v-1));lens('now',f);
 let s='<b>'+list[which]+' 格 '+xy(key.map(x=>x*S))+' m</b>　';
 if(!g.inside)s+='本帧最东列 x = '+g.edge+'。读格仍在窗外，当前任务图沿用 v'+g.last+' 的原始分，未由本帧重新观测。';
 else s+='实测与高度支撑均保留，<strong>八向均无分</strong>。'+(g.flags.fresh?'本帧有新观测，仍未恢复分数。':'本帧无新观测。')+'最近有效原分在 v'+g.last+'，任务图保留到 v'+g.valid+'。';
 el('flag').innerHTML=s+' 车头朝西时，平移要求 s4 ≥ 0.50。';
 const b=g.flags,names=['me','ph','v','fresh','ob','hard','expired'];
 label('facts','v'+v+'　'+list[which]+' 格 '+qxy(key)+'　'+(b?names.map(k=>k+' = '+Number(b[k])).join('，')+'。':'本帧 HT 窗外，无当前原层旗标。')+'原始最近有效 s4 = '+g.lastScore+'。本帧状态 '+f.status+'，局部 Path '+f.path.length+' 姿。'+(f.flags.length?'执行回执 '+f.flags.map(x=>x.join(' / ')).join('、')+'。':''));
}
function heading(h){
 const d=Math.round(h*180/Math.PI);
 if(Math.abs(d)===180)return '西 180°';
 if(d===-90)return '南 −90°';return '西南侧 '+num(d,0)+'°'
}
function cmd(u){
 if(!u)return '无下一拍';
 const [d,a]=u;
 if(Math.abs(a)>1e-8)return (a<0?'右转 ':'左转 ')+num(Math.abs(a),3)+' rad';
 if(Math.abs(d)>1e-8)return (d<0?'倒行 ':'前进 ')+num(Math.abs(d)*100,0)+' cm';
 return '零运动'
}
function describe(f){
 const z=D.trips[f.source],loss=f.loss,stop=v>=506,end=v===1201;
 let title,story,brief='';
 if(v===474){title='上一站的末姿';story='原路径只余一个姿态。下一拍零运动，等待到站确认。'}
 else if(v===475){title='到达第七站，发出首段';story='先确认上一站到达，再向同一隧道的远端选点。近段含终停共 150 拍，先原地右转。远站只用于评估。'}
 else if(v<489){title='原地转向，车心未移动';story='已完成 '+(v-475)+' 拍右转。地图中车头方向取自本帧里程，近段仍沿隧道向东。'}
 else if(v===489){title='车头向西，开始向东倒行';story='已完成 14 拍转动。v489 发出首个倒行控制，v490 才读回首个 4 cm 平移。'}
 else if(v<=501){title=v===501?'A 格仍在图窗外':'沿原近段倒行';story=v===501?'A 比本帧最东一列再偏东 1 格。地图仍保留 v351 的方向分，下一拍继续倒行 4 cm。':'当前路径沿原切点方向延续。窗外的 A、B 仍沿用此前的任务图分数。'}
 else if(v===502){title='A 格缺分，同帧换路';story='A 重新入窗，原未下发尾段缺一项方向分。系统撤销旧方案，保留远站并改选近段。下一拍仍倒行 4 cm。'}
 else if(v<506){title=v===505?'B 格距图窗还差一列':v===504?'A 格刷新，仍无方向分':'沿重选后的近段倒行';
 story=v===505?'B 仍可读到 v347 的旧分。重选后的近段已走 3 拍，下一拍再倒行 4 cm。':v===504?'A 的 fresh 变为 1，地面有更新，方向层仍无有效分。重选后的近段继续执行。':'新路在前方转弯，当前控制仍为直线倒行。车辆尚未到达改线位置。'}
 else if(v===506){title='B 格缺分，没有可发路径';story='本帧读回上一拍最后 4 cm 倒行。B 入窗后，第二条未发尾段也缺分。原意向撤销，本帧路径为空，下一拍零运动。'}
 else if(end){title='终帧锁止，未到切点';story='从 v506 至 v1200 共 695 次无可发路径，连续 69.5 s 静止。v1201 只有末次回读，无新控制间隔。'}
 else {title=v===507?'首次读回静止':'持续静止，无旧路执行';story='自 v506 起已读回 '+(v-506)+' 个零运动间隔，共 '+num((v-506)/10,1)+' s。两格仍有直接支撑，方向分均未恢复。'}
 label('title',title);label('story',story);el('note').classList.toggle('alert',!!loss);
 label('stateLabel','v'+v+'　/　'+(end?'终态锁止':stop?'空路径':v===474?'到站前一拍':(v===f.source?'派发':'复核')+' · 第 '+f.version+' 次决策'));
 label('came','v'+(v-1)+' → '+v+' 回读');label('go',end?'终帧后':'v'+v+' → '+(v+1)+' 控制');
 label('incoming',cmd(f.ingress));label('outgoing',cmd(f.next));label('pose',xy(f.pose));label('yaw',heading(f.pose[2]));
 label('driven',v<475?'尚未开始':num(f.distance)+' m');label('area',num(f.area*D.cell**2,4)+' m² / +'+f.delta+' 格');
 label('routeInfo',f.path.length?'本帧 '+f.path.length+' 姿 · '+num(f.length,3)+' m':'本帧 Path 为空 · 0 姿');
 for(const [k,on,l] of [['showPlan',!!z,'linePlan'],['showTail',!!(z||loss),'lineTail'],['showOld',!!loss,'lineOld']]){
   el(k).disabled=!on;el(l).classList.toggle('mute',!on||!el(k).checked)
 }
 el('lineTail').classList.toggle('mute',!z||!el('showTail').checked);
 el('lineOld').lastChild.textContent=loss?'已撤 v'+loss.old+' · 点线近段 / 点划线尾段':'撤销前方案';
 if(loss){
   const a=loss.headCheck,b=loss.tailCheck;
   brief='<h3>撤销前的 v'+loss.old+' 方案</h3><p>用 v'+v+' 的任务图重读原路，近段和未下发尾段分开核验。</p>'+
   '<div class="result"><strong>余下近段</strong><b class="green">'+a.readers+' / '+a.readers+' 项通过</b><small>'+a.cells+' 格直测 · 余 '+num(a.metres,v===506?6:2)+' m</small></div>'+
   '<div class="result warn"><strong>未发尾段</strong><b class="idle">'+(b.readers-1)+' / '+b.readers+' 项通过</b><small>'+b.cells+' 格直测 · 仅 '+list[loss.gate]+' 缺 1 项分</small></div>'+
   '<p>缺分读格距实车 '+num(loss.toPose,v===506?3:2)+' m，距原切点 '+num(loss.toCut)+' m。对应尾段动作 '+loss.atoms.join('、')+'（从 0 计）。</p>'+
   '<div class="subgroup"><h3>'+(z?'改选后的近段':'重搜结果另计')+'</h3><p>'+(z?'新切点 '+xy(f.path.at(-1))+' m。原近段余 '+loss.headTicks+' 拍。重选近段 '+z.ticks+' 拍，未发尾段 '+z.left+' 拍。预计近段新增 0 格，整路 '+z.gain+' 格。':'原近段尚余 '+loss.headTicks+' 拍，含终停。重搜记录证据不足、搜索预算与时间预算限制，未形成新路径。')+'</p></div>'
 }else if(z){
   brief='<h3>v'+z.start+' 发出的近段</h3><div class="keyrow"><span>切点 XY / m</span><b>'+xy(f.path.at(-1))+'</b></div><div class="keyrow"><span>未发远站 XY / m</span><b>'+xy(z.tail.at(-1))+'</b></div><div class="keyrow"><span>近段 / 尾段预算</span><b>'+z.ticks+' / '+z.left+' 拍</b></div>'+
   '<div class="keyrow"><span>本段已走</span><b>'+(v-z.start)+' 拍 · '+num(f.distance-at(z.start).distance)+' m</b></div>'+
   '<div class="subgroup"><h3>派发时的条件预测</h3><p>近段 '+z.local+' 格，整路 '+z.gain+' 格，远站 '+z.remoteGain+' 格。近段含切点确认，整路连走计 '+z.total+' 拍。三项不能相加，预测未计为实增。</p></div>'
 }else if(stop){
   brief='<h3>实际执行到哪里</h3><div class="keyrow"><span>首次派发 · 27 拍</span><b>转 14 拍，倒行 0.52 m</b></div><div class="keyrow"><span>改选后 · 4 拍</span><b>倒行 0.16 m</b></div><div class="keyrow"><span>读回后持续静止</span><b>'+num((v-506)/10,1)+' s</b></div><div class="subgroup"><h3>两次都未抵达切点</h3><p>同一远站的两条未发尾段先后缺分。未发现实际沿旧路继续行驶。累计实测最后增长在 v'+D.lastGrowth+'，这段没有新增。</p></div>'
 }else brief='<h3>复盘起点</h3><p>当前只剩上一站末姿。选 v475 查看新的派发，再逐帧核读回与控制。</p>';
 el('check').innerHTML=brief
}
function pickerIntro(){label('picker','当前车心 '+xy(at(v).pose)+' m　·　每格 4 cm　·　悬停读格，点上方按钮放大') }
function render(){
 if(!ready)return;const f=at(v);buttons('v',v);buttons('mode',mode);
 el('version').value=v;label('timer',num(f.time,1)+' s');el('back').disabled=v===474;el('next').disabled=v===1201;
 const late=v>507,a=late?508:474,b=late?1201:507,seek=el('seek');
 seek.min=a;seek.max=b;seek.value=v;label('lo','v'+a);label('hi','v'+b);
 label('segment',late?'回转折段':'看静止段');
 describe(f);pickerIntro();draw();readGates()
}
function go(n){
 if(!Number.isFinite(n))return;
 v=clamp(Math.round(n),474,1201);
 if(mode!=='A'&&mode!=='B'&&mode!=='manual')which=v>=505?1:0;
 render()
}
function focusView(k){mode=k;if(k==='A'||k==='B')which=list.indexOf(k);render()}
function zoom(factor,u=trans.w/2,t=trans.h/2){
 const a=trans,s=clamp(a.s*factor,a.base*.65,900);
 const x=clamp((u-a.ox)/a.s-(u-a.w/2)/s,L*S,R*S),y=clamp((a.oy-t)/a.s+(t-(a.oy+a.y*a.s))/s,B*S,T*S);
 view={x,y,s};mode='manual';buttons('mode',mode);draw()
}
function bind(){
 all('[data-v]').forEach(b=>b.onclick=()=>{focusView('fit');go(+b.dataset.v)});
 all('[data-mode]').forEach(b=>b.onclick=()=>focusView(b.dataset.mode));
 all('[data-gate]').forEach(b=>b.onclick=()=>{which=+b.dataset.gate;if(mode==='A'||mode==='B')mode=list[which];render()});
 for(const id of ['showPlan','showTail','showOld'])el(id).onchange=render;
 el('back').onclick=()=>go(v-1);el('next').onclick=()=>go(v+1);el('seek').oninput=e=>go(+e.target.value);
 el('version').onchange=e=>go(e.target.value===''?v:+e.target.value);
 el('version').onkeydown=e=>{if(e.key==='Enter')e.target.blur()};
 el('segment').onclick=()=>go(v>507?506:508);
 el('plus').onclick=()=>zoom(1.55);el('minus').onclick=()=>zoom(1/1.55);map.ondblclick=()=>focusView('fit');
 const point=e=>{const r=map.getBoundingClientRect();return [e.clientX-r.left,e.clientY-r.top]};
 map.addEventListener('wheel',e=>{e.preventDefault();zoom(Math.exp(-clamp(e.deltaY,-180,180)*.0028),...point(e))},{passive:false});
 map.onpointerdown=e=>{if(e.button!==0)return;map.setPointerCapture(e.pointerId);drag={p:point(e),a:trans}};
 map.onpointermove=e=>{
   const [u,t]=point(e);
   if(drag){const a=drag.a;mode='manual';buttons('mode',mode);view={s:a.s,x:clamp(a.x-(u-drag.p[0])/a.s,L*S,R*S),y:clamp(a.y+(t-drag.p[1])/a.s,B*S,T*S)};draw()}
   const a=trans,x=Math.round((u-a.ox)/(a.s*S)),y=Math.round((a.oy-t)/(a.s*S)),f=at(v),r=raster(f,x,y);
   const inside=Math.max(Math.abs(f.centre[0]-x),Math.abs(f.centre[1]-y))<=120;
   label('picker',r===null?'此处在复盘裁剪范围外，未显示地图值。':'世界格 '+qxy([x,y])+'　·　'+xy([x*S,y*S])+' m　·　'+colors[r]+'　·　'+(inside?'当前图窗内':'当前图窗外'))
 };
 map.onpointerup=map.onpointercancel=map.onlostpointercapture=()=>{drag=null};map.onpointerleave=pickerIntro;
 document.addEventListener('keydown',e=>{
   if(e.altKey||e.ctrlKey||e.metaKey||e.target.tagName==='INPUT')return;
   const n={ArrowLeft:v-1,ArrowRight:v+1,Home:474,End:1201}[e.key];if(n!=null){e.preventDefault();go(n)}
 });
 new ResizeObserver(()=>{if(ready){draw();readGates()}}).observe(map);
 new ResizeObserver(()=>{if(ready)readGates()}).observe(el('prevLens'))
}
async function init(){
 try{
  if(typeof DecompressionStream==='undefined')throw Error('请用支持本地解压的新版浏览器打开');
  await Promise.all(D.maps.map(unpack));
  if(F.length!==728||F.some((f,i)=>f.v!==474+i||!rasters[f.map]||f.gates.some((g,j)=>raster(f,...D.keys[j])!==(g.score===null?2:1))))throw Error('帧与读格核对失败');
  ready=true;bind();render();el('fail').hidden=true;
 }catch(e){ready=false;label('fail','未能载入离线证据。'+e.message);el('fail').hidden=false;console.error(e)}
}
init();
