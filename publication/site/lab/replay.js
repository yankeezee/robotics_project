"use strict";
window.paths = {};
window.camera = [];
(() => {
const $ = id => document.getElementById(id);
const sets = window.catalog;
const loaded = new Map(), tick = .032;
const scenes = {oncoming:'Head-on',cross:'Crossing',diagonal:'Diagonal',side_left:'Stationary, left',side_right:'Stationary, right',empty:'Empty passage',prop:'Obstacle only',leave_prop:'Person leaves, obstacle stays',stop_turn:'Stop or turn'};
const groupName = {additional:'Additional paths',familiar:'Familiar paths',fixed:'Fixed rollout',control:'Scene controls',stationary:'Stationary',live:'Live timing',sync:'Zero simulated lag',ideal:'Ideal positions'};
const names = {original:'Original',strict:'Strict',adaptive:'Adaptive',age:'Age only',guard:'Crossing guard',p0:'Fixed rollout',p1:'Forecast rollout',live:'Live timing',sync:'Zero simulated lag',p0m0:'Fixed · freeze',p0m1:'Fixed · advance',p1m0:'Forecast · freeze',p1m1:'Forecast · advance'};
const status = {person:'Overlap',goal:'Finish',timeout:'Timeout'};
const actions={drive:'Drive',avoid:'Avoid',committed_pass:'Hold side',unknown:'Uncertain',edge_exit:'Leave edge',edge_creep:'Creep',yield_strip:'Wait at strip',yield:'Yield',wait_during_pass:'Pause pass',return:'Return',least_violation:'Least violation'};
const labels={open_strip:'Open strip',unknown:'Uncertain',projected:'Position estimated'};
const defaults={matched:'oncoming513-p1-live03',live:'oncoming512',rgb:'oncoming512-p0-live',position:'26121703'};
const order=['original','strict','age','adaptive','guard','p0','p1','sync','live','p0m0','p0m1','p1m0','p1m1'];
const inks=['#007b73','#315eaf'],orange='#c66024';
const shortGap=g=>g==null?'—':Math.abs(g)<.0005&&g!==0?(g>0?'<0.1 cm':'−<0.1 cm'):(g*100).toFixed(1)+' cm';
const seconds=n=>n.toFixed(2)+' s';
const isPerson=s=>!['empty','prop'].includes(s);
const hasProp=s=>['prop','leave_prop'].includes(s);
const initSelect=(el,items,value)=>{
  el.replaceChildren(...items.map(([v,k])=>new Option(k,v)));
  el.value=value;
  el.disabled=items.length<2;
};
const distinct=list=>Array.from(new Set(list));
const methodOrder=rec=>order.filter(k=>rec.modes[k]);
const optionsFor=rec=>methodOrder(rec).map(m=>[m,names[m]]);
let kind,rec,panels=[],list=[],at=0,last=0,token=0,playing=false,anim=0,origin,offset;
let ready=false;
function load(name) {
  if(!loaded.has(name)) loaded.set(name,new Promise((resolve,reject)=>{
    const el=document.createElement('script');
    el.src='data/'+name+'.js';
    el.onload=()=>resolve();
    el.onerror=()=>{loaded.delete(name);reject(new Error('Could not load '+el.src.split('/').pop()));};
    document.head.appendChild(el);
  }));
  return loaded.get(name);
}
function pickName(b){
  let s=scenes[b.scene];
  if(b.seed>1) s+=' '+b.seed;
  if(b.schedule) s+=' · '+b.schedule.replace('live','A').replace('edge','B');
  if(kind==='rgb' && !['control','stationary'].includes(b.group)) s+=' · '+(Object.values(b.modes)[0].predict?'Forecast':'Fixed');
  return s;
}
function group(b){return kind==='position'?b.scene:b.group}
function route(group,id,a,b,step){
  return '#'+[group,id,a,b,step].filter(v=>v!=null).join('/');
}
function change(hash){
  if(window.location.hash===hash) return navigate();
  window.location.hash=hash;
}
function changePair(which,value){
  let [a,b]=panels.map(p=>p.mode);
  if(which===0){ if(b===value)b=a; a=value; }
  else{ if(a===value)a=b; b=value; }
  change(route(kind,rec.id,a,b,at));
}
function selectPair(b,a,c) {
  const ms=methodOrder(b);
  const preferred=kind==='position'?['p0m0','p1m0']:['original','adaptive'];
  a=ms.includes(a)?a:ms.includes(preferred[0])?preferred[0]:ms[0];
  c=ms.includes(c)&&c!==a?c:ms.includes(preferred[1])&&preferred[1]!==a?preferred[1]:ms.find(m=>m!==a);
  if(!c)throw new Error('Missing second trial');
  return [a,c];
}
function move(id){
  const next=sets[kind].find(b=>b.id===id);
  if(!next)return;
  const [a,b]=selectPair(next,...panels.map(p=>p.mode));
  change(route(kind,id,a,b));
}
function describe() {
  const s=rec.scene;
  const trials=panels.map(p=>p.summary);
  let title=pickName(rec), info, headline, note, links;
  if(kind==='matched'){
    info='Both rovers share the pedestrian path, starting pose and response schedule. Their views change as they steer. '+(trials[0].predict?'Both use a velocity forecast in the rollout.':'Both hold the pedestrian fixed in the rollout.');
    if(rec.group==='control') info='This control checks what the camera interprets as a clear route. '+(s==='leave_prop'?'The person walks away while a fixed obstruction remains in the lane.':s==='prop'?'A fixed object blocks the lane even without a pedestrian.':s==='empty'?'The route is empty throughout.':'A stationary person stays well outside the central lane.');
    if(rec.id==='oncoming513-p1-live03')info='Watch the orange pedestrian leave the camera view. The original controller turns back too soon. Adaptive keeps its passing side longer, finishing with less than 16 cm to spare.';
    if(rec.id==='diagonal713-p1-edge02')info='A counterexample on a diagonal path. Adaptive overlaps the pedestrian while both original and strict reach the goal. Compare the traces just before four seconds.';
    headline='More finishes, little margin';
    note='On ten additional HuNavSim paths, each tested with two delay schedules, adaptive finished 15 of 20 trials and original finished 10. Only 5 and 4 finishes respectively kept at least 20 cm. The 125 runs include controls, other settings and repeated paths.';
    links=[['A passing gain','matched/oncoming513-p1-live03'],['A diagonal loss','matched/diagonal713-p1-edge02'],['A crossing timeout','matched/cross514-p1-edge01'],['Age rule alone','matched/oncoming513-p1-live03/strict/age'],['The obstacle remains','matched/leave_prop-p1-edge05']];
  }else if(kind==='live'){
    info='The same adaptive controller runs with fixed and forecast rollouts. Each run uses its own measured response timing. The passing rule can still react to approach speed with fixed rollout.';
    headline='Five finishes in eight trials';
    note='These four familiar paths were replayed with fresh Raspberry Pi inference on every request. Webots advanced while the board worked. Delays differ between trials, so this check cannot isolate the effect of forecasting.';
    links=[['Head-on overlap','live/oncoming512'],['Forecast timeout','live/cross512'],['Matched timing','matched/oncoming512-p1-live03']];
  }else if(kind==='rgb'){
    info=rec.group==='control'?'Compare runs where Webots waits for each response against runs with actual delay. Both use the original controller.':rec.group==='stationary'?'The crossing guard lets the rover proceed past an off-centre person. Strict rejects an open lane whenever a strong detection is present.':'The original rule can accept a clear central strip despite a peripheral box. The crossing guard adds a yielding rule. Strict also blocks motion on a strong peripheral detection.';
    headline='Why control response time?';
    note='On eight early moving cases with live timing, original finished six and strict finished three. Their delays also differed. That confound motivated the matched experiment. “Zero simulated lag” means the clock waited for a reply.';
    links=[['Early moving case','rgb/oncoming512-p0-live'],['Same path, zero lag','rgb/oncoming512-p0-sync'],['A stationary person','rgb/side_left'],['Obstacle control','rgb/leave_prop']];
  }else{
    info='This trial supplies the true pedestrian position directly. One update was scheduled to be hidden at '+seconds(rec.mask*tick)+'. A trial can end before then. Compare freeze versus advance to see the effect of filling that gap.';
    headline='One missed measurement';
    note='Across 60 paths, forecast with a frozen missing point finished 44 times, compared with 16 for a fixed rollout. Advancing the missing point changed those counts to 40 and 16. These tests bypass camera detection and communication delay.';
    links=[['Crossing','position/26121703'],['Forecast with and without memory','position/26121703/p1m0/p1m1/'+rec.mask],['Back to RGB','matched']];
    links[1][1]='position/'+rec.id+'/p1m0/p1m1/'+rec.mask;
  }
  $('case').textContent=title;
  $('note').textContent=info;
  $('headline').textContent=headline;
  $('lesson').textContent=note;
  $('related').replaceChildren(...links.map(([label,hash])=>{const a=document.createElement('a');a.textContent=label+' →';a.href='#'+hash;return a;}));
}
function newPanel(m,i,payload){
  const panel=document.createElement('article');
  panel.className='panel'; panel.style.setProperty('--accent',inks[i]);
  const summary=rec.modes[m],letter=i?'B':'A';
  const [frames,requests]=payload[m];
  const nearest=summary.min==null?summary.prop:summary.min;
  panel.innerHTML='<div class="head"><label><span class="mark">'+letter+'</span><select aria-label="Controller '+letter+'"></select></label><span class="outcome '+summary.reason+'">'+status[summary.reason]+' · '+seconds(summary.end)+'</span></div>'+
    '<div class="stage"><canvas class="map" aria-label="Overhead route '+letter+'"></canvas><figure class="preview"><div class="camera"><canvas width="320" height="240" aria-label="Virtual camera '+letter+'"></canvas><span class="image-time"></span></div><figcaption></figcaption></figure></div>'+
    '<div class="info"><span class="state"></span><span class="speed"></span></div>'+
    '<div class="stats"><div><span>Gap now</span><b class="gap"></b></div><button class="near" title="Jump to closest approach"><span>'+(summary.min==null&&summary.prop!=null?'Object gap':'Min. gap')+' ↗</span><b class="'+(nearest<0?'risk':'')+'">'+shortGap(nearest)+'</b></button><div><span>Stopped</span><b>'+seconds(summary.wait)+'</b></div><div><span>'+(kind==='position'?'Missed update':'Late replies')+'</span><b>'+(kind==='position'?(requests.some(r=>r[10])?'Yes':'No'):summary.late)+'</b></div></div>';
  const get=cls=>panel.querySelector(cls);
  initSelect(get('select'),optionsFor(rec),m);
  get('select').onchange=e=>changePair(i,e.target.value);
  get('.near').disabled=nearest==null;
  get('.near').onclick=()=>seek(summary.near);
  $('plays').appendChild(panel);
  const requestsByTick=[];
  let j=0;
  for(let n=0;n<frames.length;n++){while(j+1<requests.length&&requests[j+1][0]<=n)j++;requestsByTick.push(requests[j]);}
  return {mode:m,summary,frames,requests,requestsByTick,i,get,ink:inks[i],pic:null,map:get('.map'),camera:get('.camera canvas')};
}
function syncChooser(){
  document.querySelectorAll('#batches a').forEach(el=>{
    if(el.hash==='#'+kind)el.setAttribute('aria-current','page');else el.removeAttribute('aria-current');
  });
  const groups=distinct(sets[kind].map(group));
  initSelect($('group'),groups.map(g=>[g,kind==='position'?scenes[g]:groupName[g]]),group(rec));
  list=sets[kind].filter(b=>group(b)===group(rec));
  initSelect($('scene'),list.map(b=>[b.id,pickName(b)]),rec.id);
  $('counter').textContent=(list.indexOf(rec)+1)+' / '+list.length;
  $('plays').classList.toggle('ideal',kind==='position');
  $('boxoption').hidden=kind==='position';
}
async function navigate(){
  if(location.hash==='#guide'&&ready)return;
  const own=++token;
  pause();ready=false;
  let [k,id,a,b,step]=location.hash.slice(1).split('/');
  kind=Object.hasOwn(sets,k)?k:'matched';
  rec=sets[kind].find(r=>r.id===id)||sets[kind].find(r=>r.id===defaults[kind])||sets[kind][0];
  syncChooser();
  $('status').textContent='Loading recorded paths…';
  $('copy').textContent='Copy link';
  try{
    await load(rec.file);
    if(own!==token)return;
    $('plays').replaceChildren();
    const pair=selectPair(rec,a,b);
    panels=pair.map((m,i)=>newPanel(m,i,paths[rec.file][rec.id]));
    last=Math.max(...panels.map(p=>p.frames.length-1));
    $('time').max=last;
    at=Math.min(last,/^\d+$/.test(step)?Number(step):kind==='matched'&&rec.id===defaults.matched?36:0);
    describe();
    $('status').textContent='';
    ready=true;
    profile();render();
  } catch(e) { if(own===token)$('status').textContent=e.message+' — check that the data folder is beside this page.'; }
}

function surface(el){
  const w=el.clientWidth,h=el.clientHeight;
  const ratio=Math.min(3,window.devicePixelRatio||1);
  if(el.width!==Math.round(w*ratio)||el.height!==Math.round(h*ratio)){
    el.width=Math.round(w*ratio);el.height=Math.round(h*ratio);
  }
  const g=el.getContext('2d');g.setTransform(ratio,0,0,ratio,0,0);g.clearRect(0,0,w,h);
  return [g,w,h];
}
function mapView(p,n,f,c){
  const [g,w,h]=surface(p.map);
  const u=Math.min(w/5.15,h/4.55);
  const x=v=>w/2+(v/1000-1.6)*u, y=v=>h/2-v*u/1000;
  const small=w<235;
  const dot=(xx,yy,r,fill,line)=>{
    g.beginPath();g.arc(x(xx),y(yy),u*r,0,2*Math.PI);
    if(fill){g.fillStyle=fill;g.fill();}
    if(line){g.strokeStyle=line;g.stroke();}
  };
  const segment=(a,b,c,d,ink,width=1)=>{
    g.strokeStyle=ink;g.lineWidth=width;g.beginPath();g.moveTo(x(a),y(b));g.lineTo(x(c),y(d));g.stroke();
  };
  g.fillStyle='#f0f4ee';g.fillRect(0,0,w,h);
  g.lineJoin='round';g.lineCap='round';
  for(let i=-1;i<=5;i++)segment(i*1000,-2100,i*1000,2100,'#d7e2db');
  for(let i=-2;i<=2;i++)segment(-12000,i*1000,12000,i*1000,'#d7e2db');
  for(const z of [-2100,2100])segment(-12000,z,12000,z,'#93a9a2',2);
  g.setLineDash([4,4]);segment(0,0,3200,0,'#698582',1.25);
  dot(3200,0,.18,'#fff','#294e4e');g.setLineDash([]);
  dot(0,0,.055,'#698582');
  g.fillStyle='#375558';g.font='600 '+(small?9:11)+'px Segoe UI, sans-serif';g.textAlign='center';
  g.fillText('Goal',x(3200),y(350));
  g.font=(small?9:11)+'px Consolas, monospace';g.fillText('1 m',x(500),y(-1730));
  segment(0,-1820,1000,-1820,'#56726d',1.5);
  for(const t of [0,1000])segment(t,-1760,t,-1880,'#56726d');
  if(hasProp(rec.scene))dot(1340,0,.18,'#9b9e99','#5d6961');
  function trail(i,end,ink,width){
    g.beginPath();g.moveTo(x(p.frames[0][i]),y(p.frames[0][i+1]));
    for(let j=1;j<=end;j++){const row=p.frames[j];g.lineTo(x(row[i]),y(row[i+1]));}
    g.lineWidth=width;g.strokeStyle=ink;g.stroke();
  }
  if($('traces').checked){
    trail(0,p.frames.length-1,p.ink+'57',2.5);
    if(isPerson(rec.scene))trail(3,p.frames.length-1,orange+'65',2.25);
  }
  trail(0,n,p.ink,small?2:3);
  if(isPerson(rec.scene)){
    trail(3,n,orange,2.4);
    g.lineWidth=1.6;dot(f[3],f[4],.30,'#f3b07f',orange);
    dot(f[3],f[4],.115,orange);
  }
  g.save();g.translate(x(f[0]),y(f[1]));g.rotate(-f[2]/10000);
  g.fillStyle=p.ink;g.fillRect(-.24*u,-.21*u,.48*u,.42*u);
  g.strokeStyle='#fff';g.lineWidth=small?1.6:2.1;g.beginPath();g.moveTo(-.06*u,-.11*u);g.lineTo(.1*u,0);g.lineTo(-.06*u,.11*u);g.stroke();g.restore();
  if($('pred').checked&&c[3]){
    const [a,b]=c[3],[dx,dy]=c[4]||[0,0];
    const black='#0d2c36';
    if(dx||dy){
      g.setLineDash([3,3]);segment(a,b,a+dx,b+dy,black,1.8);g.setLineDash([]);
      const angle=Math.atan2(dy,dx);
      for(const da of [-.48,.48])segment(a+dx,b+dy,a+dx-145*Math.cos(angle+da),b+dy-145*Math.sin(angle+da),black,1.7);
    }
    const half=small?120:95;
    segment(a-half,b,a+half,b,black,2);segment(a,b-half,a,b+half,black,2);
  }
  if(n===p.frames.length-1 && p.summary.reason==='person'){
    g.lineWidth=2;dot(f[3],f[4],.32,null,'#b52e18');
  }
}
function drawFrame(p,c){
  const g=p.camera.getContext('2d');
  g.drawImage(p.pic,0,0,320,240);
  if($('boxes').checked){
    g.font='bold 14px Consolas,monospace';g.lineWidth=2.3;
    for(const [x,y,r,b,score] of c[2]){
      g.strokeStyle='#ffbf5b';g.strokeRect(x,y,r-x,b-y);
      const tx=Math.max(0,Math.min(274,r-45)),ty=Math.max(0,Math.min(220,b-18));
      g.fillStyle='#ffbf5b';g.fillRect(tx,ty,45,18);g.fillStyle='#1b2724';g.fillText(score+'%',tx+5,ty+14);
    }
  }
}
function photo(p,c){
  p.get('.image-time').textContent=seconds(c[0]*tick);
  p.get('figcaption').textContent=(labels[c[8]]||'No estimate')+' · '+(c[6]*32)+' ms'+(c[7]?' late':'');
  if(p.last===c){if(p.pic&&p.boxes!==$('boxes').checked){p.boxes=$('boxes').checked;drawFrame(p,c);}return;}
  p.last=c;p.pic=null;
  const g=p.camera.getContext('2d');g.clearRect(0,0,320,240);
  const bank=Math.floor(c[1]/400);
  const imageFromBank=()=>{
    if(p.last!==c)return;
    const im=new Image();
    im.onload=()=>{if(p.last===c){p.pic=im;p.boxes=$('boxes').checked;drawFrame(p,c);}};
    im.onerror=()=>{if(p.last===c)p.get('figcaption').textContent='Camera image unavailable';};
    im.src='data:image/jpeg;base64,'+window.camera[bank][c[1]%400];
  };
  if(camera[bank])imageFromBank();
  else load('camera'+bank).then(imageFromBank).catch(()=>{p.get('figcaption').textContent='Camera archive unavailable';});
}
function render(){
  if(!ready)return;
  $('time').value=at;
  $('clock').textContent=(at*tick).toFixed(2)+' / '+seconds(last*tick);
  for(const p of panels){
    const n=Math.min(at,p.frames.length-1),f=p.frames[n],c=p.requestsByTick[n],done=n===p.frames.length-1;
    mapView(p,n,f,c);
    if(kind!=='position')photo(p,c);
    const command=(actions[c[5]]||c[5].replaceAll('_',' '));
    p.get('.state').textContent=done?'Ended · '+seconds(n*tick):(c[10]?'Missed · ':'')+command+(c[9]?' · discarded':'');
    p.get('.speed').textContent=(f[6]/1000).toFixed(2)+' m/s';
    const gap=p.get('.gap');
    gap.textContent=isPerson(rec.scene)?shortGap(f[5]/10000):'—';
    gap.classList.toggle('risk',isPerson(rec.scene)&&f[5]<0);
  }
}
function profile(){
  if(!ready)return;
  const [g,w,h]=surface($('profile'));
  g.lineWidth=1;g.strokeStyle='#bccfc8';g.beginPath();g.moveTo(0,h-2);g.lineTo(w,h-2);g.stroke();
  if(isPerson(rec.scene)) for(const p of panels){
    g.beginPath();g.strokeStyle=p.ink;g.lineWidth=1.6;
    if(p.i)g.setLineDash([4,2]);
    p.frames.forEach((f,i)=>{
      const x=w*i/last,y=h-2-(h-4)*Math.max(0,Math.min(1,f[5]/10000));
      if(!i)g.moveTo(x,y);else g.lineTo(x,y);
    });
    g.stroke();g.setLineDash([]);
    const {near,min}=p.summary;
    g.beginPath();g.fillStyle=p.ink;g.arc(w*near/last,h-2-(h-4)*Math.max(0,Math.min(1,min)),2.5,0,2*Math.PI);g.fill();
  }
  if(kind==='position'&&rec.mask<=last){
    const x=w*rec.mask/last;g.beginPath();g.moveTo(x,0);g.lineTo(x,h);g.strokeStyle=orange;g.stroke();
  }
}
function pause(){
  playing=false;cancelAnimationFrame(anim);
  $('play').innerHTML='<span aria-hidden="true">▶</span> Play';
}
function seek(n){
  if(!ready)return;
  pause();at=Math.max(0,Math.min(last,n));render();
}
function step(now){
  if(!playing)return;
  const n=Math.min(last,offset+Math.floor((now-origin)*Number($('speed').value)/32));
  if(n!==at){at=n;render();}
  if(n>=last)pause();else anim=requestAnimationFrame(step);
}
function play(){
  if(!ready)return;
  if(playing)return pause();
  if(at>=last)seek(0);
  origin=performance.now();offset=at;playing=true;
  $('play').innerHTML='<span aria-hidden="true">Ⅱ</span> Pause';
  anim=requestAnimationFrame(step);
}
$('group').onchange=e=>move(sets[kind].find(b=>group(b)===e.target.value).id);
$('scene').onchange=e=>move(e.target.value);
$('next').onclick=()=>move(list[(list.indexOf(rec)+1)%list.length].id);
$('prev').onclick=()=>move(list[(list.indexOf(rec)-1+list.length)%list.length].id);
$('play').onclick=play;
$('restart').onclick=()=>seek(0);
$('back').onclick=()=>seek(at-1);
$('forward').onclick=()=>seek(at+1);
$('time').oninput=e=>seek(Number(e.target.value));
$('speed').onchange=()=>{origin=performance.now();offset=at;};
['traces','pred','boxes'].forEach(id=>$(id).onchange=render);
$('copy').onclick=async()=>{
  if(!ready)return;
  const hash=route(kind,rec.id,panels[0].mode,panels[1].mode,at);
  const link=location.href.split('#')[0]+hash;
  try{await navigator.clipboard.writeText(link);$('copy').textContent='Copied';setTimeout(()=>$('copy').textContent='Copy link',1600);}
  catch{window.prompt('Copy replay link',link);}
};
document.addEventListener('keydown',e=>{
  if(e.target.closest('button,input,select,a')||e.metaKey||e.ctrlKey||e.altKey)return;
  if(e.code==='Space'){e.preventDefault();play();}
  if(e.code==='ArrowRight')seek(at+1);
  if(e.code==='ArrowLeft')seek(at-1);
});
document.addEventListener('visibilitychange',()=>{if(document.hidden)pause();});
window.addEventListener('resize',()=>{profile();render();});
window.addEventListener('hashchange',()=>{if(location.hash==='#guide'){pause();return;}navigate();});
navigate();
})();
