'use strict';
const ui=id=>document.getElementById(id);
const ink='#153449',teal='#00695F',orange='#be471d',grey='#506779';
const labels={hybrid:'Hybrid',mpc:'NMPC'};
const runId=r=>r.id.replace(/\D/g,'');
const info=r=>turnEvents[r.id];
const toSec=t=>(t<0?'−':t>0?'+':'')+(Math.abs(t)/1000).toFixed(3)+' s';
const degrees=a=>Math.abs(a).toFixed(2)+'°';
const dir=n=>Number(n)<0?'right':'left';
const frame=ui('frame'),play=ui('play'),rate=ui('speed');
let pair=[],events=[],cursor=0,timer=null,playing=false;

function initView(r){
  const node=ui(r.method);
  node.innerHTML='<div class="screen-top"><h3>'+labels[r.method]+' <small>Run '+runId(r)+'</small></h3>'+
    '<span>Requested '+dir(r.requested)+' turn</span></div>'+
    '<div class="picture"><img alt="Onboard camera with the stationary bottle initially on the '+r.object_side+'" width="640" height="480">'+
    '<span class="clock"></span></div><div class="screen-bottom"><b></b><span></span></div>';
}
function showFrame(r,t){
  const node=ui(r.method),e=info(r),idx=e.ms.filter(q=>q<=t).length-1;
  const pic=node.querySelector('img');
  const current=node.querySelector('.clock');
  const state=node.querySelector('.screen-bottom b');
  const detail=node.querySelector('.screen-bottom span');
  if(idx<0){
    pic.hidden=true;current.textContent='Awaiting first frame';state.textContent='Recording starts shortly';detail.textContent='';return;
  }
  pic.hidden=false;
  if(pic.dataset.index!==String(idx)){
    pic.src='data:image/jpeg;base64,'+r.f[idx][1];pic.dataset.index=idx;
  }
  current.textContent=toSec(e.ms[idx]);
  const vote=e.votes.filter(v=>v<=idx).length;
  state.textContent=t>=e.stop?'STOP acknowledged':t>=0?'Motor command sent':
    idx>=e.check?'Final check passed':vote?'Side votes '+vote+' / 3':idx>=e.first?'Acquiring target':'Before decision';
  detail.textContent='Frame '+(idx+1)+' / '+r.f.length;
}
function metrics(){
  const rows=[
    ['Initial range',r=>(100*Number(r.range_m)).toFixed(1)+' cm'],
    ['Decision time',r=>Number(r.decision_ms).toFixed(2)+' ms'],
    ['First input to dispatch',r=>Math.round(-info(r).ms[info(r).first])+' ms'],
    ['Dispatch to STOP reply',r=>Number(r.ms_to_stop).toFixed(1)+' ms'],
    ['Measured rotation',r=>degrees(r.yaw_deg)+' '+dir(r.yaw_deg)],
    ['Bottle cue after STOP',r=>r.dual_ok==='1'?'Confirmed':'Missing']
  ];
  ui('metrics').innerHTML=rows.map(([title,fmt])=>'<tr><th scope="row">'+title+'</th>'+
    pair.map(r=>'<td class="'+(fmt(r)==='Missing'?'warn':'')+'">'+fmt(r)+'</td>').join('')+'</tr>').join('');
}
function drawChart(){
  const w=ui('chart').clientWidth;
  const fs=w<420?22:17;
  const x=t=>62+t*510/1400;
  const y=a=>194-20*Math.abs(a);
  const a=[];
  function line(x1,y1,x2,y2,c,stroke=1){
    a.push('<line x1="'+x1+'" y1="'+y1+'" x2="'+x2+'" y2="'+y2+'" stroke="'+c+'" stroke-width="'+stroke+'"/>');
  }
  function text(px,py,txt,anchor='middle'){
    a.push('<text x="'+px+'" y="'+py+'" text-anchor="'+anchor+'" font-size="'+fs+'" fill="'+grey+'">'+txt+'</text>');
  }
  const stop=Math.max(...pair.map(r=>info(r).stop));
  a.push('<rect x="62" y="23" width="'+(x(stop)-62)+'" height="171" fill="#fae2d9"/>');
  for(let i=0;i<=8;i+=2){
    line(62,y(i),572,y(i),'#cfdae1');text(50,y(i)+6,i+'°','end');
  }
  for(const ms of [0,350,700,1050,1400])text(x(ms),226,(ms/1000).toFixed(2)+' s');
  pair.forEach((r,j)=>{
    const ev=info(r),c=j?orange:teal;
    const points=Object.entries(ev.post).map(([k,p])=>[x(ev.ms[k]), y(p[0])]);
    a.push('<polyline points="'+points.map(p=>p.join(',')).join(' ')+'" fill="none" stroke="'+c+'" stroke-width="3" '+(j?'stroke-dasharray="8 5"':'')+'/>');
    for(const [xx,yy]of points){
      a.push(j?'<rect x="'+(xx-4)+'" y="'+(yy-4)+'" width="8" height="8" fill="white" stroke="'+c+'" stroke-width="2.5"/>':
        '<circle cx="'+xx+'" cy="'+yy+'" r="4.3" fill="'+c+'"/>');
    }
  });
  a.push('<line id="playhead" x1="62" x2="62" y1="18" y2="196" stroke="'+ink+'" stroke-width="2.5"/>');
  ui('chart').innerHTML=a.join('');
}
function paint(index){
  cursor=Math.min(Math.max(0,index),events.length-1);
  frame.value=String(cursor);
  const t=events[cursor];
  for(const r of pair)showFrame(r,t);
  ui('time').textContent=toSec(t);
  frame.setAttribute('aria-valuetext',toSec(t)+' from first motor command');
  ui('prev').disabled=cursor===0;
  ui('next').disabled=cursor===events.length-1;
  const x=62+Math.max(0,t)*510/1400;
  const mark=ui('playhead');
  mark.setAttribute('x1',x);mark.setAttribute('x2',x);
  mark.setAttribute('visibility',t<0?'hidden':'visible');
}
function pause(){
  clearTimeout(timer);
  playing=false;play.textContent='Play pair';
}
function jump(index){pause();paint(index);}
function switchPair(n,atEnd=false){
  pause();
  pair=['hybrid','mpc'].map(m=>runs.find(r=>Number(r.block)===n&&r.method===m));
  events=Array.from(new Set([0,...pair.flatMap(r=>[...info(r).ms,info(r).stop])])).sort((a,b)=>a-b);
  frame.max=String(events.length-1);
  for(const el of document.querySelectorAll('[data-pair]'))el.setAttribute('aria-pressed',String(Number(el.dataset.pair)===n));
  ui('exception-note').hidden=n!==5;
  ui('pair-title').textContent='Bottle on the '+pair[0].object_side+' · Turn '+dir(pair[0].requested);
  pair.forEach(initView);
  metrics();drawChart();
  paint(atEnd?events.length-1:events.indexOf(0));
}
function start(){
  if(playing){pause();return;}
  if(cursor===events.length-1)paint(0);
  playing=true;play.textContent='Pause';
  const base=events[cursor],startTime=performance.now(),factor=Number(rate.value);
  const tick=()=>{
    if(!playing)return;
    const elapsed=(performance.now()-startTime)*factor+base;
    let next=cursor;
    while(next+1<events.length&&events[next+1]<=elapsed)next++;
    if(next!==cursor)paint(next);
    if(cursor===events.length-1){pause();return;}
    timer=setTimeout(tick,Math.max(1,(events[cursor+1]-elapsed)/factor));
  };
  tick();
}
function launch(){
  if(typeof runs==='undefined'||typeof turnEvents==='undefined'||runs.length!==12){
    ui('loading').textContent='The recording bundle did not load. The trial CSV is linked below.';return;
  }
  ui('loading').hidden=true;ui('viewer').hidden=false;
  for(const el of document.querySelectorAll('[data-pair]'))el.onclick=()=>switchPair(Number(el.dataset.pair));
  ui('exception').onclick=()=>switchPair(5,true);
  frame.oninput=()=>jump(Number(frame.value));
  ui('prev').onclick=()=>jump(cursor-1);
  ui('next').onclick=()=>jump(cursor+1);
  ui('send').onclick=()=>jump(events.indexOf(0));
  ui('setup').onclick=()=>jump(events.indexOf(Math.max(...pair.map(r=>info(r).ms[0]))));
  ui('ack').onclick=()=>jump(events.indexOf(Math.max(...pair.map(r=>info(r).stop))));
  ui('end').onclick=()=>jump(events.length-1);
  play.onclick=start;
  rate.onchange=()=>{if(playing){pause();start();}};
  document.addEventListener('visibilitychange',()=>{if(document.hidden)pause();});
  window.addEventListener('resize',()=>{drawChart();paint(cursor);});
  switchPair(1);
}
launch();
