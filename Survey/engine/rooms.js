// The concept layer and the evidence layer use the same grid but never exchange measurements.
const U=M?.structure||null,units=U?U.walls.flatMap(w=>w.parts.map(o=>({...o,w}))):[];
let targetMode=0,focusOpening=0,labels=true,roof=0,modelYaw=-.79,modelPitch=.83,modelZoom=1,cleanPlan=true,designView=0;
const tierName=o=>({frame:'框线候选',blocked:'遮挡待核',inferred:'边缘推定',track:'轨迹推定',survey:'巡检与框线推定',header:'过门轨迹与横框'}[o.tier]||'待核');
const roomColor=o=>o.tier==='blocked'?'#ba6922':o.kind==='window'?'#236999':o.kind==='door'?'#007464':'#97734a';
const roomName=o=>({window:'窗',door:'门',passage:'通'}[o.kind]+n2(units.filter(v=>v.kind===o.kind&&v.no<o.no).length));
function partButtons(short=false){
 if(!U||!units.length)return '';
 return `<div class="parts ${short?'smallparts':''}">${units.map((o,i)=>`<button class="part ${o.no===focusOpening?'chosen':''}" onclick="selectPart(${o.no})" title="${tierName(o)}"><i style="background:${roomColor(o)}"></i>${roomName(o)}${o.desc.length>1?' · '+esc(o.desc):''}${o.tier==='blocked'?' *':''}</button>`).join('')}</div>`;
}
function selectPart(n){
 let o=units.find(s=>s.no===n);
 if(!o)return;
 focusOpening=n;targetMode=1;
 if(pg===3){
  designView=0;
  let horiz=o.w.axis===1;let normal=o.w.inside?-1:o.w.at<=M.bounds[o.w.axis]+.1?-1:1;
  modelYaw=horiz?(normal<0?.185:Math.PI+.185):normal*Math.PI/2-.16;modelPitch=o.w.inside?.66:.53;modelZoom=1.64;
  if(o.w.inside&&horiz)modelYaw=(o.a+o.b>M.bounds[0]+M.bounds[2]?-.32:.32);
 }else if(pg===0){view=0;cleanPlan=true}
 mount()
}
function showPart(){
 let o=units.find(s=>s.no===focusOpening);if(!o)return '';
 let r=D.audit.find(a=>a.id===o.task);
 return `<div class="partFocus"><div class="space"><h3>${roomName(o)} · ${esc(o.desc)}</h3>${pill(tierName(o),o.tier!=='frame')}</div>
 <p>${o.views?o.views+(o.tier==='header'?' 个视角支持门顶横框。':' 个视角支持边界。'):'相机经过此处，洞宽未测定。'}${o.tier==='blocked'?'前景遮挡，需补拍两侧外框。':o.tier==='header'?'结合相机穿行位置判断，实际开向待核。':'位置与净宽均需复核。'}</p>
 ${r?`<button class="imgOpen" onclick="jump('${o.task}')"><img alt="双视角取证" src="${r.img}"><span>原始双视角　↗</span></button>`:''}</div>`
}
function resetModel(){modelYaw=-.79;modelPitch=.83;modelZoom=1;focusOpening=0;mount()}
function houseView(i){roof=i;mount()}
function togglePins(){labels=!labels;mount()}
function swapPlan(){cleanPlan=!cleanPlan;focusOpening=0;mount()}
function switchStudy(i){designView=i;mount()}
function siteIcon(P,o,space=false){
 const w=o.w;let x=w.axis?(o.a+o.b)/2:w.at,y=w.axis?w.at:(o.a+o.b)/2;
 return P(x,y,space?o.top+.28:0)
}
function overlayPins(P,w,h,space=false){
 const pane=$('pinlayer');
 if(!pane)return;
 if(!labels&&space){pane.innerHTML='';return}
 const occupied=[];
 pane.innerHTML=units.map(o=>{
   let [x,y]=siteIcon(P,o,space);
   if(x<1||y<1||x>w-1||y>h-1)return '';
   let dx=space?(x<w*.5?-7:7):o.w.axis?0:o.w.at<=M.bounds[0]+.1?-32:32;
   let dy=space?-17:!o.w.axis?0:o.w.inside?24:o.w.at<M.bounds[1]+.1?26:-26;
   let q=Math.max(23,Math.min(w-23,x+dx)),u=Math.max(16,Math.min(h-15,y+dy));
   for(let i=0;i<6&&occupied.some(([j,k])=>Math.abs(j-q)<47&&Math.abs(k-u)<26);i++)u+=u<h/2?25:-25;
   occupied.push([q,u]);
   return `<button aria-label="查看${roomName(o)}" class="mapPin ${focusOpening===o.no?'selected':''}" style="left:${q}px;top:${u}px;background:${roomColor(o)}" onclick="selectPart(${o.no})">${roomName(o)}</button>`
 }).join('');
}
function cleanDrawing(c,P,line,text,fit,fs,w,h,arr=false){
 const pt=(s,u,a=0)=>s.axis?P(u,s.at+a):P(s.at+a,u);
 for(const s of U.walls){
  let prev=s.lo;
  const thick=Math.min(12,Math.max(4,fit*.18));
  const segment=(lo,hi)=>{if(hi>lo)line(pt(s,lo),pt(s,hi),'#1c4145',thick)};
  c.save();c.lineCap='butt';
  for(const o of s.parts){
   segment(prev,o.a);prev=o.b;
   let color=roomColor(o);
   let a=o.a,b=o.b,u=thick/fit*.49;
   if(o.kind==='window'){
    line(pt(s,a),pt(s,b),'#d4e7ee',thick);
    for(let f of [-u,0,u])line(pt(s,a,f),pt(s,b,f),color,1.2);
    for(let x of [a,(a+b)/2,b])line(pt(s,x,-u),pt(s,x,u),color,1.8)
   }else if(o.kind==='door'){
    let sign=s.inside?-1:s.at<=M.bounds[s.axis]+.08?1:-1;
    const dbl=o.desc==='双开门', r=(b-a)*(dbl?.5:1);
    for(let j=0;j<(dbl?2:1);j++){
     let start=j?b:a,t=j?-1:1;
     line(pt(s,start),pt(s,start,sign*r),color,2.3);
     for(let i=0;i<28;i++){
      const circ=q=>pt(s,start+r*Math.cos(q*Math.PI/56)*t,sign*r*Math.sin(q*Math.PI/56));
      line(circ(i),circ(i+1),color,1)
     }
    }
   }else line(pt(s,a),pt(s,b),color,1.7,[3,3]);
   for(let x of [a,b])line(pt(s,x,-u),pt(s,x,u),'#153635',2)
  }
  segment(prev,s.hi);c.restore()
 }
 for(const s of U.walls)for(let u of [s.lo,s.hi]){
  const p=pt(s,u),k=Math.min(12,Math.max(4,fit*.18));
  c.fillStyle='#1c4145';c.fillRect(p[0]-k*.5,p[1]-k*.5,k,k)
 }
 for(const [x,y,b,d,st]of M.lines){
  if(arr||!['gap','review'].includes(st))continue;
  line(P(x,y),P(b,d),'#f1b365',Math.max(1.3,fit*.04),[3,3])
 }
 if(!arr)for(const [x,y,zone]of M.zones){let p=P(x,y);text(zone,p[0],p[1],fs*1.16,'#264d49',600)}
 text(arr?(showRoutes?'绿虚线 · 概念通行路径':'家具位置 · 概念示意'):'跨度 · 毫米　/　开向示意',w-16,h-17,11,'#647270',500,'right');overlayPins(P,w,h,arr)
}
// Small offline orthographic rasterizer with a true z buffer, including return walls and jambs.
// No remote library, external texture, browser 3D acceleration, or GPU requirement.
let frameBuffer={};
function displayHouse(c,w,h,dpr,colors) {
 const [x0,y0,x1,y1]=M.bounds,dx=x1-x0,dy=y1-y0,mx=(x0+x1)*.5,my=(y0+y1)*.5;
 const mark=units.find(x=>x.no===focusOpening);
 const wt=mark&&targetMode?Math.min(.95,Math.max(0,(modelZoom-1)*1.24)):0;
 const cx=wt?mx*(1-wt)+wt*(mark.w.axis?(mark.a+mark.b)*.5:mark.w.at):mx, cy=wt?my*(1-wt)+wt*(mark.w.axis?mark.w.at:(mark.a+mark.b)*.5):my;
 const ax=modelYaw,ay=modelPitch,ca=Math.cos(ax),sa=Math.sin(ax),sp=Math.sin(ay),cp=Math.cos(ay),ht=U.height;
 const scale=Math.min((w-55)/(dx*Math.abs(ca)+dy*Math.abs(sa)+.52),(h-66)/((dy*Math.abs(ca)+dx*Math.abs(sa)+.34)*sp+(ht+.17)*cp))*modelZoom;
 const pScale=Math.min(Math.max(dpr,1.65),Math.sqrt(2250000/(w*h)));
 const W=Math.ceil(w*pScale),H=Math.ceil(h*pScale),f=scale*pScale;
 if(!frameBuffer.C||frameBuffer.C.width!==W||frameBuffer.C.height!==H){
  let C=document.createElement('canvas');C.width=W;C.height=H;
  let O=C.getContext('2d'),img=O.createImageData(W,H);
  frameBuffer={C,O,img,z:new Float32Array(W*H),buf:new Uint32Array(img.data.buffer)}
 }
 let {C,O,img,z,buf}=frameBuffer;buf.fill(0);z.fill(-1e6);
 const P=(x,y,v=0)=>[w/2+((x-cx)*ca+(y-cy)*sa)*scale,h/2+((x-cx)*sa-(y-cy)*ca)*sp*scale-(v-ht*.5+.05)*cp*scale];
 const proj=([x,y,v])=>[W/2+((x-cx)*ca+(y-cy)*sa)*f,H/2+(((x-cx)*sa-(y-cy)*ca)*sp-(v-ht*.5+.05)*cp)*f,((x-cx)*sa-(y-cy)*ca)*cp+v*sp];
 const shade=(hex,k)=>{
  let h=parseInt(hex.slice(1),16);
  return (255<<24)|(Math.min(255,Math.round((h&255)*k))<<16)|(Math.min(255,Math.round((h>>8&255)*k))<<8)|Math.min(255,Math.round((h>>16)*k))
 };
 function tri(a,b,d,co) {
  const x=a[0],y=a[1],r=a[2],u=b[0]-x,v=b[1]-y,s=d[0]-x,t=d[1]-y,m=u*t-v*s;
  if(Math.abs(m)<1e-5)return;
  let xmax=Math.min(W-1,Math.ceil(Math.max(x,b[0],d[0]))),xmin=Math.max(0,Math.floor(Math.min(x,b[0],d[0]))),ymax=Math.min(H-1,Math.ceil(Math.max(y,b[1],d[1]))),ymin=Math.max(0,Math.floor(Math.min(y,b[1],d[1])));
  let k=t/m,l=-v/m,g=-s/m,j=u/m,vb=b[2]-r,vd=d[2]-r;
  for(let iy=ymin;iy<=ymax;iy++){
   let i=iy*W+xmin,ab=k*(xmin+.5-x)+g*(iy+.5-y),ad=l*(xmin+.5-x)+j*(iy+.5-y);
   for(let ix=xmin;ix<=xmax;ix++,i++,ab+=k,ad+=l){
    if(ab<-.00001||ad<-.00001||ab+ad>1.00001)continue;
    let depth=r+vb*ab+vd*ad;if(depth>=z[i]-.000025){buf[i]=co;z[i]=depth}
   }
  }
 }
 function quad(a,b,d,e,color,k=1){
  let co=shade(color,k);tri(a,b,d,co);tri(d,e,a,co)
 }
 function block(x,y,a,b,base,top,col,rot=0){
  if(a<.001||b<.001||top<=base)return;
  const u=Math.cos(rot),v=Math.sin(rot);
  const pl=(r,t,Z)=>proj([x+r*u-t*v,y+r*v+t*u,Z]);
  const q=[pl(0,0,top),pl(a,0,top),pl(a,b,top),pl(0,b,top)];
  const r=[pl(0,0,base),pl(a,0,base),pl(a,b,base),pl(0,b,base)];
  let gs=ca*u+sa*v,ge=sa*u-ca*v;
  const side=(i,k)=>quad(r[i],r[(i+1)%4],q[(i+1)%4],q[i],col,k);
  side(gs>0?0:2,gs>0?.91:.85);side(ge>0?1:3,ge>0?.76:.82);
  quad(...q,col,1.05)
 }
 const [wall,wood,accent]=colors,white='#fcfaf4',metal='#395158',glass='#92c9d7',dark='#263c3f';
 const base='#e9e4d9',g=c.createLinearGradient(0,0,w*.25,h);g.addColorStop(0,'#f7f8f6');g.addColorStop(1,'#e7eeeb');c.fillStyle=g;c.fillRect(0,0,w,h);
 c.save();c.shadowColor='#19373452';c.shadowBlur=25;c.shadowOffsetY=13;c.fillStyle='#cdd1ca';c.beginPath();
 [[x0,y0],[x1,y0],[x1,y1],[x0,y1]].forEach(([x,y])=>c.lineTo(...P(x,y,-.14)));c.closePath();c.fill();c.restore();
 block(x0-.12,y0-.12,dx+.24,dy+.24,-.18,-.065,metal);
 block(x0-.12,y0-.12,dx+.24,dy+.24,-.065,-.01,base);
 block(x0,y0,dx,dy,-.015,-.002,wood);
 for(let j=0;j<Math.min(300,dy/.19);j++){
  let y=y0+j*.19;
  for(let x=x0-(j%4)*.52;x<x1;x+=2.2){
   let a=Math.max(x0,x),b=Math.min(x+2.198,x1);
   let t=(.953+(1+Math.sin(94*j+x*13))*.025);
   let p=proj([a,y,0]),q=proj([b,y,0]),r=proj([b,Math.min(y+.187,y1),0]),s=proj([a,Math.min(y+.187,y1),0]);quad(p,q,r,s,wood,t)
  }
 }
 const plan=D.styles[style].scheme;
 let pieces=plan?.items||[];
 for(const item of pieces){
  const {kind,x,y,rot}=item,A=item.w,B=item.d;
  const rotz=rot*Math.PI/2,cs=Math.cos(rotz),sn=Math.sin(rotz);
  function elem(u,t,a,b,l,h,col){
   block(x+(u-a/2)*cs-(t-b/2)*sn,y+(u-a/2)*sn+(t-b/2)*cs,a,b,l,h,col,rotz)
  }
  function cylinder(u,t,r,l,h,col,n=22){
   const X=x+u*cs-t*sn,Y=y+u*sn+t*cs;
   let p=proj([X,Y,h]),shade1=shade(col,1.035),prev,low;
   for(let i=0;i<=n;i++){
    let v=i*Math.PI*2/n;
    let X1=X+r*Math.cos(v),Y1=Y+r*Math.sin(v),p1=proj([X1,Y1,h]),p0=proj([X1,Y1,l]);
    if(i){tri(p,prev,p1,shade1);quad(low,prev,p1,p0,col,.81+.115*Math.cos(v+1.12))}
    prev=p1;low=p0
   }
  }
  const end=A/2,side=B/2;
  switch(kind){
   case 'rug':elem(0,0,A,B,.002,.015,'#eadcc3');elem(0,0,A-.14,B-.14,.015,.019,'#e1d6c1');break;
   case 'roundrug':cylinder(0,0,A*.5,.002,.018,'#e8dbca',48);cylinder(0,0,A*.48,.018,.019,'#eee7dc',48);break;
   case 'bench':case 'island':case 'desk':{
    const desk=kind==='desk',lab=kind==='bench';
    const h=lab?.91:.76;
    for(let side1 of [-1,1]){
     elem(side1*(end-.14),0,.075,B-.13,.033,h-.06,metal);
     elem(side1*(end-.14),0,.08,B-.21,.11,h-.15,lab?accent:wood)
    }
    elem(0,0,A-.14,B-.13,h-.13,h-.05,dark);
    elem(0,0,A,B,h-.064,h,desk?'#faf9ef':lab?'#ecdec5':'#f9f5eb');
    if(desk){
     elem(0,side-.18,.21,.14,h,h+.18,metal);
     elem(0,side-.19,.74,.065,h+.14,h+.58,metal);
     elem(0,side-.23,.68,.021,h+.18,h+.54,'#4393a2');
     elem(0,-.16,.51,.17,h,h+.024,dark);
     elem(-end+.215,-.115,.18,.24,h,h+.024,'#dba564');
     elem(end-.235,0,.34,B-.17,.01,h-.10,accent);
     for(let z of [.23,.43])elem(end-.235,-side+.077,.32,.022,z,z+.026,white)
    }else{
     for(let k of [-1,1]){
      elem(A*.25*k,0,.62,.43,h,h+.017,wood);elem(A*.25*k+.04,.02,.32,.23,h+.018,h+.025,white);
      if(lab){elem(A*.25*k,0,.30,.23,h+.026,h+.21,accent);elem(A*.25*k,0,.17,.14,h+.21,h+.32,metal)}
     }
     elem(0,0,.25,.24,h,h+.15,accent);cylinder(0,0,.09,h+.15,h+.23,'#9db48c')
    }break
   }
   case 'stool':cylinder(0,0,.13,.015,.12,metal);cylinder(0,0,.049,.12,.57,metal);cylinder(0,0,.233,.56,.643,accent);break;
   case 'chair':
    elem(0,0,.11,.11,.036,.43,metal);elem(0,0,.31,.33,.017,.06,metal);
    elem(0,0,A-.055,B-.042,.417,.514,accent);elem(0,-side+.021,A-.066,.064,.468,.941,accent);
    for(let k of [-1,1])elem(k*(end-.043),0,.036,.29,.5,.65,metal);break;
   case 'case':{
    elem(0,0,A-.15,B-.15,.008,.148,metal);
    elem(0,0,A,B,.148,.826,white);elem(0,0,A+.008,B+.008,.826,.868,accent);
    elem(0,0,.52,.41,.868,.921,'#edd4aa');
    elem(0,0,.112,.113,.912,1.212,dark);elem(0,-.025,.245,.228,1.161,1.392,white);
    elem(0,-.162,.158,.052,1.216,1.35,dark);elem(0,-.193,.089,.019,1.235,1.28,accent);break
   }
   case 'plant':
    cylinder(0,0,.188,.01,.40,'#f2e6d2');cylinder(0,0,.155,.398,.408,wood);
    for(let j=0;j<7;j++){
     let u=.117*Math.cos(j*6.28/7),v=.117*Math.sin(j*6.28/7),m=.70+.356*Math.cos(j)**2;
     cylinder(u*.61,v*.61,.025,.408,m,'#50694a',5);
     cylinder(u,v,.135,m-.24,m+.04,['#27665a','#74985e','#61865f'][j%3],9)
    }break;
   case 'cab':case 'rack':
    elem(0,0,A-.11,B-.11,.007,.109,dark);elem(0,0,A,B,.109,.834,accent);elem(0,0,A+.021,B+.012,.834,.886,white);
    for(let j=0,N=Math.max(2,Math.round(A/.55));j<N;j++)elem((j+.5)*A/N-end,-side,A/N-.016,.027,.14,.81,kind==='rack'?wood:accent);
    if(kind==='rack'){
     elem(0,-side+.082,A,.074,.89,1.82,accent);
     for(let m of [.944,1.36,1.789])elem(0,0,A,.43,m,m+.047,wood);
     for(let j=0;j<8;j++)elem((j+.5)*A/8-end,0,.23,.28,1.0,1.23,[metal,white,white,'#cf8853'][j%4])
    }break;
   case 'board':
    elem(0,0,A,.17,.76,1.96,metal);elem(0,0,A-.09,.2,.82,1.89,'#5e838e');
    for(let t of [1,-1])elem(t*(end-.08),0,.055,.33,.01,1.05,metal);break;
   case 'screen':
    elem(0,0,A,B,.02,.091,accent);elem(0,0,A,B,2.12,2.17,accent);
    for(let j=0,N=Math.floor(A/.134);j<N;j++)elem((j+.5)*A/N-end,0,.062,B-.028,.091,2.12,accent);break;
   case 'lounge':case 'sofa':{
    let cloud=kind==='lounge'?'#c07b4a':'#ede0cb',back=kind==='lounge'?'#bd7038':'#bda685';
    elem(0,0,A-.105,B-.1,.018,.19,accent);
    elem(0,0,A,B,.18,.35,back);
    for(let k of [-1,1])elem(k*(end-.065),0,.128,B,.31,.68,back);
    elem(0,-side+.097,A,.19,.34,.87,back);
    let n=Math.max(1,Math.floor(A/.72));
    for(let j=0;j<n;j++){
     let u=((j+.5)/n-.5)*(A-.288);
     elem(u,.078,(A-.28)/n-.022,B-.2,.328,.491,cloud);
     elem(u,-side+.244,(A-.28)/n-.028,.165,.482,.815,cloud)
    }
    if(n>1)elem(-end+.4,-side+.38,.35,.167,.485,.761,accent);break
   }
   case 'round':cylinder(0,0,A*.25,.019,.399,accent);cylinder(0,0,A*.49,.4,.465,A>.5?'#744832':'#deae7a',32);break
  }
 }

 const thick=.19;
 for(let s of U.walls){
  let prev=s.lo-thick/2;
  const front=!s.inside&&(!s.axis?(s.at-cx)*sa>0:(s.at-cy)*ca<0);
  let top=(roof===1&&front)?.41:ht;
  function run(a,b,lo,hi,col,off=0,t=thick){
   if(b<=a||lo>=hi)return;
   let q=s.at-t/2+off;
   if(s.axis)block(a,q,b-a,t,lo,hi,col);else block(q,a,t,b-a,lo,hi,col)
  }
  function solid(a,b){
   if(b<=a)return;
   run(a,b,-.018,top,wall);run(a,b,top,top+.037,white,0,thick+.01);
   run(a+.006,b-.006,.005,.097,base,0,thick+.015);
   run(a+.008,b-.008,.002,.023,base,0,thick+.08);
  }
  for(let o of s.parts){
   let a=o.a,b=o.b,L=b-a,foot=o.base,topline=o.top,D=o.kind==='door';
   let frame=o.no===focusOpening?'#d67f2b':(D&&!o.glass?'#70503a':metal);
   solid(prev,a);prev=b;
   if(o.kind==='passage'){
    run(a,b,topline,ht,wall);run(a,b,ht,ht+.037,white);
    run(a,b,topline-.05,topline,frame);
    run(a,a+.048,.005,topline,frame);run(b-.048,b,.005,topline,frame);continue
   }
   if(foot>0){
    run(a,b,.004,foot,wall);run(a,b,.005,.097,base,0,thick+.015);
    run(a-.04,b+.04,foot-.07,foot,white,0,.31);
   }
   if(D&&o.glass&&s.inside){
    run(a,b,topline,ht,'#bcd9db',0,.045);run(a,b,ht-.05,ht,metal,0,.08);
    run(a,a+.049,topline,ht,metal,0,.088);run(b-.049,b,topline,ht,metal,0,.088)
   }else run(a,b,topline,ht,wall);
   run(a,b,ht,ht+.037,white,0,thick+.01);
   run(a,a+.06,foot,topline,frame,0,.222);run(b-.06,b,foot,topline,frame,0,.222);
   run(a,b,topline-.075,topline+.02,frame,0,.226);
   if(!D){
    run(a,b,foot,foot+.052,frame,0,.198);
    let n=Math.max(2,Math.round(L/.68)),dz=(topline-foot)*.68+foot;
    for(let j=0;j<n;j++){
     let l=a+j*L/n,r=l+L/n,m=l+(r-l)*.66;
     run(l,r,foot+.05,dz,glass,0,.045);run(m,r,foot+.05,dz,'#abdae5',0,.049);
     run(l,r,dz,topline-.075,'#cce3ed',0,.045);
     if(j>0)run(l-.021,l+.021,foot+.05,topline-.05,frame,0,.105)
    }
    run(a,b,dz-.018,dz+.018,frame,0,.12);
   }else{
    let inward=s.inside?-1:s.at<=M.bounds[s.axis]+.1?1:-1;
    let dbl=o.desc==='双开门',n=dbl?2:1;
    for(let j=0;j<n;j++){
     let t=j?-1:1,r=(L-.12)/n,hinge=j?b-.06:a+.06;
     let alpha=(s.axis?0:Math.PI/2)+(j?Math.PI:0)+(s.axis?1:-1)*t*inward*(dbl?1.02:.91);
     let start=s.axis?[hinge,s.at]:[s.at,hinge];
     const leaf=(u,v,len,wd,l,h,col)=>block(start[0]+u*Math.cos(alpha)-v*Math.sin(alpha),start[1]+u*Math.sin(alpha)+v*Math.cos(alpha),len,wd,l,h,col,alpha);
     let tint=o.glass?'#abd2d9':wood;
     leaf(0,-.031,r,.062,.025,topline-.07,tint);
     for(let m of [0,r-.049])leaf(m,-.042,.049,.084,.021,topline-.064,frame);
     for(let k of [.025,topline-.124])leaf(0,-.044,r,.088,k,k+.06,frame);
     if(o.glass)leaf(0,-.041,r,.085,.67,.713,frame);
     for(let sign of [-1,1])leaf(r-.125,sign*.083-.026,.058,.052,.942,1.145,dark)
    }
    run(a,b,.004,.023,frame,0,.18)
   }
  }
  solid(prev,s.hi+thick/2)
 }
 // Contact shading at true depth discontinuities. Accumulate only foreground occlusion.
 for(let i=W*3+3;i<buf.length-W*3-3;i++){
  const Z=z[i];if(Z< -1e4)continue;
  let kk=1;
  if(z[i-3*W]-Z>.09)kk-=.094;
  if(z[i-3]-Z>.09)kk-=.077;
  if(z[i+3]-Z>.09)kk-=.04;
  if(kk===1)continue;
  const q=buf[i];buf[i]=0xff000000|((q&255)*kk)|(((q>>8&255)*kk)<<8)|(((q>>16&255)*kk)<<16)
 }
 O.putImageData(img,0,0);c.imageSmoothingEnabled=true;c.imageSmoothingQuality='high';c.drawImage(C,0,0,w,h);
 overlayPins(P,w,h,true)
}

function paintLayout(c,w,h,line,text,colors){
 const [x0,y0,x1,y1]=M.bounds,cx=(x0+x1)/2,cy=(y0+y1)/2,rot=(y1-y0>x1-x0&&w>h*1.16);
 const s=Math.min((w-115)/Math.max(.1,rot?y1-y0:x1-x0),(h-74)/Math.max(.1,rot?x1-x0:y1-y0));
 const P=(x,y)=>rot?[w/2+(y-cy)*s,h/2+(x-cx)*s]:[w/2+(x-cx)*s,h/2-(y-cy)*s];
 c.fillStyle='#f6f7f2';c.fillRect(0,0,w,h);
 const [X,Y]=M.base;
 for(let i=0;i<X.length-1;i++)for(let j=0;j<Y.length-1;j++){
  let a=P(X[i],Y[j]),b=P(X[i+1],Y[j+1]);
  c.fillStyle=(i+j)%2?'#f9f6f1':'#fffcf3';
  c.fillRect(...a,b[0]-a[0],b[1]-a[1]);
 }
 const d=D.styles[style].scheme,accent=colors[2];
 function draw(o){
  const a=o.w,b=o.d;
  c.save();c.translate(...P(o.x,o.y));c.scale(s,s);c.rotate(((rot?1:0)-o.rot)*Math.PI/2);
  function shape(u,v,x,y,r,col,border='#4f6664',bw=.016){
   c.fillStyle=col;c.strokeStyle=border;c.lineWidth=bw;c.beginPath();c.roundRect(u-x/2,v-y/2,x,y,r);c.fill();if(bw)c.stroke()
  }
  switch(o.kind){
   case'rug':case'roundrug':shape(0,0,a,b,o.kind==='rug'?.1:a/2,'#e4dbcc','#cbbfa8');break;
   case'round':case'stool':shape(0,0,a,b,a/2,o.kind==='round'?'#9c704b':accent);break;
   case'desk':case'island':case'bench':
    shape(0,0,a,b,.09,'#f7e0bc');if(o.kind==='desk'){shape(0,-.18,.74,.081,.02,'#495e63');shape(0,.16,.48,.126,.01,accent)}else for(let i of [-1,1])shape(i*a*.23,0,.46,.3,.015,'#fffdf5');break;
   case'chair':case'lounge':case'sofa':
    shape(0,0,a,b,.094,o.kind==='lounge'?'#cd915c':accent);
    shape(0,b*.354,a-.12,b*.205,.048,'#d7e3d8');
    if(o.kind==='sofa')for(let i=0;i<3;i++)shape((i-1)*(a-.23)/3,-.063,(a-.31)/3,b-.34,.053,'#eadcc4');
    break;
   case'plant':shape(0,0,a*.83,a*.83,a/2,'#61916c');for(let i=0;i<6;i++)shape(.14*Math.sin(i*1.05),.14*Math.cos(i*1.05),.19,.19,.095,'#85a975','#65875b');break;
   case'screen':shape(0,0,a,b,.018,'#805d41');for(let i=0;i<a-.04;i+=.157)shape(-a/2+i,0,.065,b,.01,'#e4bf90');break;
   case'case':shape(0,0,a,b,.03,'#dfd2bf');shape(0,0,.37,.27,.035,accent);break;
   default:shape(0,0,a,b,.032,'#d6e2dd');for(let i=-a/2+.5;i<a/2;i+=.5)shape(i,0,.018,b,.004,'#638d88');
  }
  c.restore()
 }
 for(let o of d.items)if(o.kind.includes('rug'))draw(o);
 for(let o of d.items)if(!o.kind.includes('rug'))draw(o);
 if(showRoutes)for(let path of d.paths){
  c.save();c.strokeStyle='#009c76';c.lineWidth=2.5;c.setLineDash([7,5]);c.beginPath();
  path.forEach(([x,y])=>c.lineTo(...P(x,y)));c.stroke();c.restore()
 }
 cleanDrawing(c,P,line,text,s,0,w,h,true)
}
let showRoutes=true;
function togglePaths(){showRoutes=!showRoutes;paint()}

