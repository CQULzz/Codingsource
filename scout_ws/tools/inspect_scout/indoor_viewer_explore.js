// Included verbatim during the offline build. Menu numbers come from the original selection.
let displayed=-1,plotBox=null;
function fillMenu(f,m){
  if(displayed!==f.menu){
    displayed=f.menu;
    const rows=m.options.map(o=>{
      const tr=document.createElement('tr');
      tr.className=o.chosen?'chosen':o.status==='hybrid_budget'?'refused':'';
      const values=[o.label,fmt(o.angle*180/Math.PI,1)+'°',o.ticks??'—',o.gain??'—',o.chosen?'已选':o.ticks?'入围':'预算触顶'];
      for(const t of values){let td=document.createElement('td');td.textContent=t;tr.append(td)}
      const badge=document.createElement('button');badge.type='button';badge.textContent=o.label;badge.ariaLabel='回到 v'+m.v+' 选点，位置 '+o.label;tr.cells[0].replaceChildren(badge);
      tr.title='位置 '+o.label+'　('+fmt(o.xy[0]*S)+', '+fmt(o.xy[1]*S)+') m，原提名 #'+o.index;
      tr.onclick=()=>{seek(m.v);map.scrollIntoView({block:'nearest'})};return tr
    });
    el('candidates').replaceChildren(...rows);
    set('menuCount',m.first+' / '+m.options.length+' 个姿态入围');
    set('ranking','4 个位置，同址朝向分列。表内均为当时预测。');
    set('followNote',m.followTried?'后继另试 '+m.followTried+' 项，核准 '+m.followVerified+' 项，150 拍内 '+m.followRanked+' 项。未选后继。':'启动站使用先验，未评估后继。');
  }
  const o=m.options[m.selected],n=v-m.v;
  set('menuTitle','v'+m.v+(v===m.v?' 选点':' 原选点菜单'));
  set('target','目标 '+o.label+'　('+fmt(m.goal[0])+', '+fmt(m.goal[1])+') m　'+fmt(m.goal[2]*180/Math.PI,1)+'°\n已执行 '+n+' 拍，原预计 '+m.ticks+' 拍。'+(f.terminal?'未到站。':''));
  el('target').classList.toggle('alarm',f.terminal)
}
function drawOptions(m,xy,ij,center,small,x0,y0,x1,y1){
  const locations=[...new Map(m.options.map(q=>[q.label,q])).values()],active=m.options[m.selected].label;
  const anchors=locations.map(q=>ij(q.xy)),placed=[];
  const route=on('showPath')?F[v-1].plan.path.map(xy):[];
  const radius=small?8:10,away=small?19:25;
  for(let i=0;i<locations.length;i++){
    const q=locations[i],[x,y]=anchors[i],chosen=q.label===active,c=chosen?C.goal:'#365b6d';
    if(x<x0||x>x1||y<y0||y>y1)continue;
    const pts=[];
    for(let span of [away,away+15,away+31,away+48])for(let k of [-1,1,0,2,-.5,.5,-1.5,1.5]){
      let a=k*Math.PI/2,u=x+Math.cos(a)*span,w=y+Math.sin(a)*span;
      if(u<x0+radius+2||u>x1-radius-2||w<y0+radius+2||w>y1-radius-2)continue;
      const nearest=Math.min(...anchors.map(([h,b])=>Math.hypot(u-h,w-b)));
      const avoid=Math.hypot(u-center[0],w-center[1]);
      if(nearest<radius+6||avoid<radius+12||placed.some(([a,b])=>Math.hypot(u-a,w-b)<2*radius+4))continue;
      pts.push([u,w,route.some(([a,b])=>Math.hypot(u-a,w-b)<radius+4)])
    }
    if(!chosen)dot([x,y],3.7,'white',c,1.8);
    if(!pts.length)continue;
    let [u,w]=pts.find(k=>!k[2])||pts[0];placed.push([u,w]);
    let d=Math.hypot(u-x,w-y),edge=chosen?8:4;
    poly([[x+(u-x)*edge/d,y+(w-y)*edge/d],[u,w]],'#ffffffc0',3.5);
    poly([[x+(u-x)*edge/d,y+(w-y)*edge/d],[u,w]],c,1.3);
    dot([u,w],radius,chosen?c:'white',c,1.5);text(q.label,u,w,chosen?'white':c,small?10:12,true)
  }
}
const series=[
 ['pair_path_ticks','Scout','#154da8',[]],
 ['same_lattice','同格保留','#007662',[]],
 ['first_translation','保留至平移','#803e9d',[6,4]],
 ['refresh','五扫刷新','#b35116',[2,4]]];
function curve(){
  const can=el('curve'),c=can.getContext('2d'),r=can.getBoundingClientRect(),w=r.width,h=r.height,px=Math.max(1,Math.min(3,devicePixelRatio||1));
  can.width=Math.round(w*px);can.height=Math.round(h*px);c.setTransform(can.width/w,0,0,can.height/h,0,0);
  const l=34,t=12,b=h-25,right=w-17,x=i=>l+(i-1)/390*(right-l),y=n=>b-n/625/120*(b-t);
  plotBox=[l,right];const compare=on('compare');
  function line(pts,color,width=1,dash=[]){c.beginPath();c.moveTo(...pts[0]);for(let j=1;j<pts.length;j++)c.lineTo(...pts[j]);c.strokeStyle=color;c.lineWidth=width;c.setLineDash(dash);c.stroke();c.setLineDash([])}
  function label(t0,u,a,align='center'){c.font='12px "Noto Sans CJK SC", sans-serif';c.textAlign=align;c.textBaseline='middle';c.fillStyle=C.muted;c.fillText(t0,u,a)}
  for(let n of [0,30,60,90,120]){line([[l,y(n*625)],[right,y(n*625)]],'#dce5e8');label(String(n),l-7,y(n*625),'right')}
  for(let i of [0,10,20,30,39])label(i===39?'39 s':String(i),x(i*10+1),b+15);
  for(let m of D.menus)if(m.v<=v)line([[x(m.v),t],[x(m.v),b]],'#acbec9',1,[3,3]);
  line([[x(v),t],[x(v),b]],'#708998',1.2);
  const items=[];
  for(let [id,title,color,dashes] of series.slice(0,compare?4:1)){
    const values=D.area[id].slice(0,v),pts=values.map((n,j)=>[x(j+1),y(n)]);
    line(pts,color,id===series[0][0]?3:2,dashes);
    const [u,a]=pts.at(-1);c.fillStyle=color;c.beginPath();c.arc(u,a,id===series[0][0]?4:2,0,Math.PI*2);c.fill();
    const item=document.createElement('span');item.style.color=color;
    item.textContent=title+' '+fmt(values.at(-1)/625,4)+' m²';items.push(item)
  }
  el('series').replaceChildren(...items);
  set('curveNote',v===391&&compare?'39 s 终值以 Scout 最高，时间积分以同格保留最高（2,667.995 对 2,664.111 m²·s）。':'竖虚线为已发生的选点。点击曲线区可定位时间，只显示截至当前的样本。');
  el('extraNote').hidden=!compare;
  can.setAttribute('aria-label','截至 v'+v+'，Scout 累计实测 '+fmt(F[v-1].counts.measured/625,4)+' 平方米')
}
el('compare').onchange=curve;
el('curve').onclick=e=>{const r=el('curve').getBoundingClientRect();seek(1+390*(e.clientX-r.left-plotBox[0])/(plotBox[1]-plotBox[0]))};
