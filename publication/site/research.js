'use strict';
if(['#recordings','#evidence','#replay','#runs','#study-title','#summary-title','#clearance-chart'].includes(location.hash))location.replace('occlusion.html'+location.hash);
const el=id=>document.getElementById(id);
function bars(id,n,values){
 el(id).replaceChildren();
 for(const [name,count] of values){
  const row=document.createElement('div');row.className='bar';
  const b=document.createElement('b');b.textContent=count+' / '+n;
  const bg=document.createElement('div');bg.className='track';
  const f=document.createElement('div');f.className='fill';f.style.width=100*count/n+'%';bg.append(f);
  row.append(b,name,bg);el(id).append(row);
 }
}
function timing(){
 const rows=facts.t.filter(x=>x.scene===el('family').value);
 const a=rows[+el('lead').value],delta=a.predict-a.hold;
 bars('bars',a.n,[['Hold',a.hold],['Forecast',a.predict],['Forecast + slowing',a.clean]]);
 el('leadtext').textContent='Forecast advantage over hold: '+(delta>0?'+':'')+delta+' finishes. '+(+a.prior_end?a.prior_end+' of '+a.n+' starts ended before observation.':'Every start reached the first observation.');
}
function margins(){
 const unit=el('unit').value, twice=unit==='both_delays', gap=el('gap').value;
 const n=twice?10:20,rows=facts.m.filter(x=>x.margin_cm===gap);
 bars('marginbars',n,rows.map(r=>[r.mode[0].toUpperCase()+r.mode.slice(1),r[unit]]));
 const delta=rows[2][unit]-rows[0][unit];
 el('mtext').textContent=(delta===0?'Original and adaptive tie.':'Adaptive gains '+delta+(delta===1?(twice?' path.':' finish.'):(twice?' paths.':' finishes.')))+(twice?' Both schedules must meet the chosen margin.':' Each schedule counts once per path.');
}
for(const r of facts.m.filter(x=>x.mode==='original'))el('gap').add(new Option(+r.margin_cm?r.margin_cm+' cm':'No overlap',r.margin_cm));
for(const id of ['family','lead'])el(id).onchange=timing;
for(const id of ['gap','unit'])el(id).onchange=margins;
timing();margins();
const ctx=el('view').getContext('2d'),seek=el('seek'),toggle=el('toggle');
const colors=['#ae421a','#00695f'],ink='#152f43';
const traces=facts.traces;
let playing=false,origin=0,raf;
seek.max=traces[1].points.length-1;
function label(t,x,y,size,c=ink){ctx.fillStyle=c;ctx.font='600 '+size+'px Arial';ctx.fillText(t,x,y)}
function path(a,ix,iy,stop,c,dash,alpha){
 ctx.strokeStyle=c;ctx.globalAlpha=alpha;ctx.lineWidth=5;ctx.setLineDash(dash);ctx.beginPath();
 for(let n=0;n<=stop;n++){const q=a[n];ctx.lineTo(q[ix],q[iy])}
 ctx.stroke();ctx.setLineDash([]);ctx.globalAlpha=1;
}
function draw(){
 const k=+seek.value;
 ctx.clearRect(0,0,1040,648);
 el('clock').textContent=((k+1)*.032).toFixed(2)+' s';
 traces.forEach(({points,frames},j)=>{
  const at=Math.min(k,points.length-1),q=points[at],x=524*j,c=colors[j],a=frames.findLast(a=>a[0]<=at);
  const image=a.img;
  if(!image){a.img=new Image();a.img.onload=draw;a.img.src='data:image/jpeg;base64,'+a[1]}
  else if(image.complete){
   ctx.drawImage(image,x,44,512,384);
   ctx.strokeStyle='#7affe0';ctx.lineWidth=3;
   for(const b of a[2])ctx.strokeRect(x+1.6*b[0],44+1.6*b[1],1.6*(b[2]-b[0]),1.6*(b[3]-b[1]));
  }
  label(j?'Adaptive':'Original',x+3,32,32,c);
  label(at===points.length-1?(j?'Goal':'Overlap'):'Gap '+(q[5]*100).toFixed(0)+' cm',x+300,32,30,c);
  ctx.save();ctx.translate(x+42,518);ctx.scale(132,-132);
  ctx.fillStyle='#fff';ctx.fillRect(-42/132,-.87,512/132,1.52);
  ctx.strokeStyle='#bfcdce';ctx.lineWidth=.014;ctx.beginPath();ctx.moveTo(-.25,0);ctx.lineTo(3.43,0);ctx.stroke();
  ctx.restore();ctx.save();ctx.translate(x+42,518);ctx.scale(1,-1);
  const pts=points.map(v=>v.map(t=>t*132));
  path(pts,0,1,points.length-1,c,[],.26);path(pts,0,1,at,c,[],1);
  path(pts,3,4,points.length-1,ink,[7,6],.22);path(pts,3,4,at,ink,[7,6],1);
  ctx.fillStyle=ink;ctx.beginPath();ctx.arc(q[3]*132,q[4]*132,.30*132,0,2*Math.PI);ctx.fill();
  ctx.translate(q[0]*132,q[1]*132);ctx.rotate(q[2]);ctx.fillStyle=c;ctx.fillRect(-31.68,-27.72,63.36,55.44);ctx.fillStyle='white';ctx.beginPath();ctx.moveTo(20,0);ctx.lineTo(-8,-14);ctx.lineTo(-8,14);ctx.fill();ctx.restore();
 });
}
function pause(){playing=false;cancelAnimationFrame(raf);toggle.textContent=+seek.value===+seek.max?'Replay':'Play'}
function frame(now){
 if(!playing)return;
 seek.value=Math.max(0,Math.floor((now-origin)/32));
 draw();if(+seek.value>=+seek.max)pause();else raf=requestAnimationFrame(frame);
}
toggle.onclick=()=>{
 if(playing)return pause();
 if(+seek.value>=+seek.max)seek.value=0;
 origin=performance.now()-32*seek.value;playing=true;toggle.textContent='Pause';raf=requestAnimationFrame(frame);
};
seek.oninput=()=>{pause();draw()};
document.addEventListener('visibilitychange',()=>{if(document.hidden)pause()});
draw();
