'use strict';
const byId=id=>document.getElementById(id);
const walk=byId('walk'), step=byId('step'), reveal=byId('reveal'), play=byId('play');
let horizon=5, timer=null;
const avg=a=>a.reduce((s,n)=>s+n,0)/a.length;
const fmt=n=>n.toFixed(1), point=p=>'('+p.map(fmt).join(', ')+')';
const distance=(p,q)=>Math.hypot(p[0]-q[0],p[1]-q[1]);
const seq=path=>path.origins.filter(r=>r[1]===horizon).map(([j,k,x,y,vx,vy,dt])=>{
  const now=[x,y], pred=[x+dt*vx,y+dt*vy], goal=path.ref[j+k];
  return {j,k,now,pred,goal,dt,vx,vy,hold:distance(now,goal),cv:distance(pred,goal)};
});
const rows=()=>seq(fieldSamples[Number(walk.value)]);
const score=arr=>({hold:avg(arr.map(r=>r.hold)),cv:avg(arr.map(r=>r.cv))});
const colors={hold:'#315eaf',cv:'#00756c',err:'#b44818',ink:'#123639',grey:'#71898b'};
function graph(r,path){
  const show=reveal.checked, mobile=byId('map').clientWidth<510;
  const {now,pred,goal,j,k}=r;
  const sx=mobile?32:19;
  // Preserve the pixel aspect ratio and allow out-of-frame forecasts.
  const loX=Math.min(0,pred[0]), hiX=Math.max(320,pred[0]);
  const loY=Math.min(0,pred[1]), hiY=Math.max(180,pred[1]);
  const scale=Math.min(713/(hiX-loX),385/(hiY-loY));
  const x=v=>418+(v-(loX+hiX)/2)*scale;
  const y=v=>213+(v-(loY+hiY)/2)*scale;
  const pt=p=>[x(p[0]),y(p[1])];
  const out=[];
  const text=(x0,y0,t,c,anchor='middle',bold=false)=>out.push('<text x="'+x0+'" y="'+y0+'" text-anchor="'+anchor+'" font-size="'+sx+'" font-weight="'+(bold?650:400)+'" fill="'+c+'">'+t+'</text>');
  const line=(a,b,c,w,dash='')=>out.push('<line x1="'+a[0]+'" y1="'+a[1]+'" x2="'+b[0]+'" y2="'+b[1]+'" stroke="'+c+'" stroke-width="'+w+'" stroke-dasharray="'+dash+'"/>');
  const circle=(a,n,c,f,w)=>out.push('<circle cx="'+a[0]+'" cy="'+a[1]+'" r="'+n+'" stroke="'+c+'" stroke-width="'+w+'" fill="'+f+'"/>');
  out.push('<rect x="'+x(0)+'" y="'+y(0)+'" width="'+320*scale+'" height="'+180*scale+'" fill="#edf3ee" stroke="#92aaa3" stroke-width="1.5"/>');
  for(let i=0;i<=320;i+=mobile?80:40){
    line([x(i),y(0)],[x(i),y(180)],'#cddbd6',1);
    text(x(i),y(180)+sx+9,i,'#526a6d');
  }
  for(let i=0;i<=180;i+=mobile?60:30){
    line([x(0),y(i)],[x(320),y(i)],'#cddbd6',1);
    text(x(0)-11,y(i)+sx*.35,i,'#526a6d','end');
  }
  const last=show?j+k:j;
  for(let i=0;i<=last;i++){
    const p=path.ref[i];
    if(!p) continue;
    if(path.ref[i-1]) line(pt(path.ref[i-1]),pt(p),colors.grey,2,i>j?'4 5':'');
    circle(pt(p),mobile?6:4,colors.grey,'white',2.2);
  }
  const a=pt(now),b=pt(pred),c=pt(goal);
  line(a,b,colors.cv,mobile?6:4);
  if(show){
    line(b,c,'#fffffc',mobile?10:7,'10 8');
    line(b,c,colors.err,mobile?7:5,'10 8');
  }
  const ang=Math.atan2(b[1]-a[1],b[0]-a[0]);
  const head=mobile?16:12;
  if(distance(a,b)>30)for(const d of [-.54,.54]){
    line(b,[b[0]-head*Math.cos(ang+d),b[1]-head*Math.sin(ang+d)],colors.cv,4);
  }
  circle(a,mobile?10:7,'white',colors.hold,2);
  const size=mobile?17:12;
  out.push('<rect x="'+(b[0]-size/2)+'" y="'+(b[1]-size/2)+'" width="'+size+'" height="'+size+'" transform="rotate(45 '+b.join(' ')+')" fill="'+colors.cv+'" stroke="white" stroke-width="1.5"/>');
  if(show) out.push('<rect x="'+(c[0]-10)+'" y="'+(c[1]-10)+'" width="20" height="20" fill="none" stroke="'+colors.err+'" stroke-width="4"/>');
  const annotations=[];
  function pin(pos,word,color,direction){
    const w=word.length*sx*.52+30,h=sx+10;
    const px=Math.min(790-w/2,Math.max(58+w/2,pos[0]));
    let py;
    for(const dy of [direction*62,-direction*62,direction*124,-direction*124,direction*176]){
      const cy=pos[1]+dy;
      if(cy<h/2+5||cy>405-h/2) continue;
      if(annotations.some(([ox,oy,ow])=>Math.abs(ox-px)<(ow+w)/2+5&&Math.abs(oy-cy)<h+4))continue;
      if([a,b,...(show?[c]:[])].some(([ox,oy])=>Math.abs(ox-px)<w/2+5&&Math.abs(oy-cy)<h/2+8))continue;
      py=cy;break;
    }
    if(py===undefined)return;
    annotations.push([px,py,w]);
    line([pos[0],pos[1]+(py>pos[1]?13:-13)],[px,py],color,1.8);
    out.push('<rect x="'+(px-w/2)+'" y="'+(py-h/2)+'" width="'+w+'" height="'+h+'" rx="3" fill="#fffffc" fill-opacity=".98"/>');
    text(px,py+sx*.32,word,color,'middle',true);
  }
  pin(a,'Now',colors.hold,-1);
  pin(b,'Forecast',colors.cv,1);
  if(show)pin(c,'Observed',colors.err,-1);
  byId('drawing').innerHTML=out.join('');
  byId('graphDesc').textContent='Filtered position '+point(now)+' and forecast '+point(pred)+
    (show?' with later visual reference '+point(goal):' with outcome hidden');
}
function render(){
  const path=fieldSamples[Number(walk.value)], series=seq(path), i=Number(step.value);
  const r=series[i], gain=r.hold-r.cv;
  graph(r,path);showFrames(r);
  byId('count').textContent=(i+1)+' / '+series.length;
  step.setAttribute('aria-valuetext','Comparison '+(i+1)+' of '+series.length);
  const outside=r.pred[0]<0 || r.pred[0]>320 || r.pred[1]<0 || r.pred[1]>180;
  byId('sampleTime').textContent='Walk time '+fmt(r.j/5)+' s → '+fmt((r.j+r.k)/5)+' s · '+
    (outside?'Forecast outside the camera frame.':'Image pixels · y increases downward.');
  byId('heading').textContent='Looking '+horizon/5+' s ahead';
  byId('location').innerHTML='Now '+point(r.now)+' px<br>Velocity '+point([r.vx,r.vy])+' px/s<br>Forecast '+point(r.pred)+' px'+
    (reveal.checked?'<br>Observed '+point(r.goal)+' px':'');
  byId('hold').textContent=reveal.checked?fmt(r.hold)+' px':'—';
  byId('cv').textContent=reveal.checked?fmt(r.cv)+' px':'—';
  byId('result').textContent=!reveal.checked?'Reveal the outcome to score this prediction.':
    (Math.abs(gain)<.05?'Both errors agree to the displayed precision.':
    (gain>0?'The forecast':'Holding still')+' was '+fmt(Math.abs(gain))+' px closer to the later reference.');
  const pathStats=score(series);
  const all=fieldSamples.map(p=>score(seq(p)));
  const desc=a=>'Mean error '+fmt(a.hold)+' px holding still and '+fmt(a.cv)+' px with velocity.';
  byId('pathScore').textContent=desc(pathStats)+' '+series.length+' comparison'+(series.length===1?'':'s')+'.';
  byId('allScore').textContent=desc(score(all))+' Forecasting helped in '+all.filter(a=>a.cv<a.hold).length+' of 10 walks.';
}
function stop(){
  clearInterval(timer);timer=null;play.textContent='Play';
}
function reset(index=0){
  stop();
  step.max=rows().length-1;
  step.value=Math.min(index,Number(step.max));
  step.disabled=play.disabled=Number(step.max)===0;
  document.querySelectorAll('[data-h]').forEach(el=>el.setAttribute('aria-pressed',String(Number(el.dataset.h)===horizon)));
  render();
}
function example(path,pos){
  walk.value=String(path);horizon=5;reveal.checked=true;reset(pos);
}
fieldSamples.forEach((s,i)=>walk.add(new Option('Walk '+String(i+1).padStart(2,'0'),String(i))));
byId('miss').onclick=()=>example(0,0);
byId('win').onclick=()=>example(1,2);
walk.onchange=()=>reset();
reveal.onchange=render;
step.oninput=()=>{stop();render();};
document.querySelectorAll('[data-h]').forEach(el=>el.onclick=()=>{
  const origin=rows()[Number(step.value)].j;
  horizon=Number(el.dataset.h);
  const updated=rows();
  const nearest=updated.reduce((best,item,i)=>Math.abs(item.j-origin)<Math.abs(updated[best].j-origin)?i:best,0);
  reset(nearest);
});
play.onclick=()=>{
  if(timer){stop();return;}
  if(step.value===step.max){step.value=0;render();}
  play.textContent='Pause';
  timer=setInterval(()=>{
    step.value=Number(step.value)+1;
    render();
    if(step.value===step.max)stop();
  },850);
};
window.addEventListener('resize',render);
document.addEventListener('visibilitychange',()=>{if(document.hidden)stop();});
if(location.hash==='#miss')example(0,0);else example(1,2);

function showFrames(r){
 const ids=strips.paths[Number(walk.value)];
 const stamp=(id,j,later)=>{
  const at=v=>[4*v[0],4*v[1]-240];
  const [x,y]=at(r.now),[a,b]=at(r.pred),[c,d]=at(r.goal);
  let tags='<image width="1280" height="232" href="data:image/webp;base64,'+strips.images[ids[j]]+'"/>';
  tags+='<path d="M'+x+' '+y+' L'+a+' '+b+'" stroke="white" stroke-width="4" stroke-dasharray="9 5"/>';
  tags+='<circle cx="'+x+'" cy="'+y+'" r="13" fill="#315eaf" stroke="white" stroke-width="4"/>';
  tags+='<rect x="'+(a-11)+'" y="'+(b-11)+'" width="22" height="22" transform="rotate(45 '+a+' '+b+')" fill="#00756c" stroke="white" stroke-width="4"/>';
  if(later)tags+='<rect x="'+(c-16)+'" y="'+(d-16)+'" width="32" height="32" stroke="white" fill="none" stroke-width="9"/><rect x="'+(c-16)+'" y="'+(d-16)+'" width="32" height="32" stroke="#cf4a15" fill="none" stroke-width="5"/>';
  byId(id).innerHTML=tags;
 };
 stamp('nowImage',r.j,false);
 byId('futurePanel').hidden=!reveal.checked;
 byId('laterText').textContent='After '+fmt(r.dt)+' s';
 if(reveal.checked)stamp('endImage',r.j+r.k,true);
 else byId('endImage').replaceChildren();
}
