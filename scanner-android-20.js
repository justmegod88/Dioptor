// WebXR poses use column-major transforms in metres. All geometry stays in
// local space. Only the final ray length is converted to centimetres.
const dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
const sub=(a,b)=>a.map((v,i)=>v-b[i]);
const along=(p,d,k)=>p.map((v,i)=>v+d[i]*k);
const length=v=>Math.hypot(...v);
const gap=(p,q)=>length(sub(p,q));
function unit(v){
 const n=length(v);
 return n>1e-6&&Number.isFinite(n)?v.map(x=>x/n):null;
}
const axis=(m,i)=>[m[i],m[i+1],m[i+2]];
const validMatrix=m=>m?.length===16&&m.every(Number.isFinite);
const median=a=>a.slice().sort((x,y)=>x-y)[Math.floor(a.length/2)];
const spread=a=>Math.max(...a)-Math.min(...a);
const inBand=cm=>Number.isFinite(cm)&&Math.abs(cm-20)<=0.500001;
const cosDeg=degrees=>Math.cos(degrees*Math.PI/180);
function cameraRay(view){
 const m=view?.transform?.matrix,p=view?.projectionMatrix;
 if(!validMatrix(m)||!validMatrix(p)||!p[0]||!p[5])return null;
 // Unproject the middle of the analysis crop, including principal-point offset.
 const ray=unit([0,1,2].map(i=>m[i]*p[8]/p[0]+m[4+i]*p[9]/p[5]-m[8+i]));
 return ray?{o:axis(m,12),d:ray}:null;
}
function intersect({o,d},{point,n}){
 const cosine=dot(d,n);
 if(cosine<cosDeg(25))return null;
 const z=dot(sub(point,o),n)/cosine;
 return z>.06&&z<.85?z:null;
}
function readPlane(transform,ray){
 const m=transform?.matrix;
 if(!validMatrix(m))return null;
 const point=axis(m,12);
 // XRHitTestResult uses +Y for the surface normal. Face it along the ray.
 let n=unit(axis(m,4));
 if(!n)return null;
 if(dot(n,ray.d)<0)n=n.map(x=>-x);
 const z=intersect(ray,{point,n});
 if(z===null||z<.12||z>.75||gap(point,along(ray.o,ray.d,z))>Math.max(.015,z*.09))return null;
 return {point,n,z};
}
function fitPlane(samples,ray){
 if(samples.length<4)return null;
 const n=unit([0,1,2].map(i=>samples.reduce((v,s)=>v+s.n[i],0)));
 if(!n||samples.some(s=>dot(s.n,n)<cosDeg(6)))return null;
 // Permit sideways movement. Compare depth at the SAME ray for all samples.
 const zs=samples.map(s=>intersect(ray,s));
 if(zs.includes(null)||spread(zs)>.006)return null;
 return {point:along(ray.o,ray.d,median(zs)),n};
}
// The hit's Y axis may be world-up when the platform has no surface
// orientation. An upright book is then rejected even if its position is good.
// Use measured positions around the centre to check the surface independently.
const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
function hitPosition(h,ray){
 const m=h?.matrix;
 if(!validMatrix(m))return null;
 const point=axis(m,12),z=dot(sub(point,ray.o),ray.d);
 if(!Number.isFinite(z)||z<.025||z>5)return null;
 return {point,z,side:gap(point,along(ray.o,ray.d,z)),h};
}
function surfaceFromCross(center,arms,ray){
 if(!center||arms.length!==4||arms.some(a=>!a))return null;
 const [l,r,down,u]=arms.map(a=>a.point);
 const dx=sub(r,l),dy=sub(u,down);
 const w=length(dx),h=length(dy);
 if(Math.min(w,h)<center.z*.09||Math.max(w,h)>center.z*.23)return null;
 if(Math.abs(dot(dx,dy))>.22*w*h)return null;
 // Symmetry and coplanarity stop the rays from bridging book and desk.
 for(const [a,b] of [[l,r],[u,down]]){
  if(gap(along(a,sub(b,a),.5),center.point)>Math.max(.003,.018*center.z))return null;
 }
 let n=unit(cross(dx,dy));
 if(!n)return null;
 if(dot(ray.d,n)<0)n=n.map(x=>-x);
 if(arms.some(a=>Math.abs(dot(sub(a.point,center.point),n))>.0025))return null;
 const z=intersect(ray,{point:center.point,n});
 if(z===null||z<.12||z>.75||center.side>Math.max(.015,z*.09))return null;
 return {point:center.point,n,z};
}
let probes=[],probesPending=false,probeViewer=null;
function addProbes(){
 if(!session||!probeViewer||probesPending)return;
 probesPending=true;
 const owner=session,space=probeViewer;
 const specs=[['point',0,0],['left',-.075,0],['right',.075,0],['down',0,-.075],['up',0,.075]];
 for(const [name,x,y] of specs){
  const opts={space,entityTypes:[name==='point'?'point':'plane']};
  try{
   if(name!=='point'){
    if(typeof XRRay!=='function')continue;
    opts.offsetRay=new XRRay({x:0,y:0,z:0,w:1},{x,y,z:-1,w:0});
   }
   owner.requestHitTestSource(opts).then(src=>{
    if(session===owner)probes.push({name,src});else src.cancel();
   }).catch(()=>{});
  }catch{}
 }
}
function positionsFor(frame,src){
 const hits=[];
 for(const hit of frame.getHitTestResults(src)){
  const p=hit.getPose(localSpace);
  if(p&&!p.emulatedPosition)hits.push(p.transform);
 }
 return hits;
}
function inspectSurface(frame,ray,hits,lens){
 const order=arr=>arr.map(h=>hitPosition(h,ray)).filter(Boolean).sort((a,b)=>a.z-b.z);
 const centers=order(hits),center=centers[0];
 const near=center&&center.z>=.12&&center.z<=.75;
 const normalOK=center&&readPlane(center.h,ray);
 if(!lens)addProbes();
 const extra={};
 for(const {name,src} of probes){
  try{extra[name]=order(positionsFor(frame,src));}catch{}
 }
 const point=extra.point?.find(p=>p.side<=Math.max(.012,p.z*.075));
 const arms=['left','right','down','up'].map(k=>extra[k]?.[0]);
 const fromCross=near&&!normalOK?surfaceFromCross(center,arms,ray):null;
 // Even with a usable surface orientation, reject contradictory side rays.
 // A foreground lens is expected during lens capture, so check before it.
 const sideHits=arms.filter(Boolean);
 const conflict=!!(!lens&&near&&sideHits.length>=2&&(
   normalOK?sideHits.some(p=>Math.abs(dot(sub(p.point,center.point),normalOK.n))>.008):
     sideHits.some(p=>Math.abs(p.z-center.z)>Math.max(.012,.05*center.z))));
 const foreground=!lens&&point&&(!center||point.z<center.z-.015);
 const raw=foreground?point:center;
 const reason=!raw?hits.length?'invalid':'search':raw.side>Math.max(.015,raw.z*.09)?'offset':
    raw.z>.65?'far':raw.z<.15?'back':foreground?'feature':!normalOK&&!fromCross?'unconfirmed':'finding';
 return {raw,reason,foreground,fromCross,conflict,count:arms.filter(Boolean).length,
   method:foreground?'point':fromCross?'cross':normalOK?'plane':center?'raw':'none'};
}

// Temporary distances are for guidance only. Compare the observed world
// points in the current camera pose, so moving towards the book is not lagged.
class PreviewWindow {
 constructor(){this.clear();}
 clear(){this.rows=[];}
 update(t,ray,obs){
  if(!ray||!obs?.raw||obs.conflict||obs.reason==='offset'){
   this.clear();return null;
  }
  const family=obs.method==='point'?'point':'surface';
  const last=this.rows.at(-1);
  if(last&&(t-last.t>300||family!==last.family||gap(last.o,ray.o)>.06||
     dot(last.d,ray.d)<cosDeg(6)))this.clear();
  this.rows.push({t,family,point:obs.raw.point,...ray});
  this.rows=this.rows.filter(p=>t-p.t<=550&&dot(p.d,ray.d)>cosDeg(7)).slice(-5);
  if(this.rows.length<3)return null;
  const depths=this.rows.map(p=>dot(sub(p.point,ray.o),ray.d)*100);
  const mid=median(depths);
  const agree=depths.filter(z=>Math.abs(z-mid)<=.45);
  if(agree.length<Math.max(3,depths.length-1)||Math.abs(depths.at(-1)-mid)>.45)return null;
  return median(agree);
 }
}
const previewWindow=new PreviewWindow();

class BookTracker{
 constructor(){this.clear();}
 clear(){
  this.anchor=null;this.hits=[];this.recent=[];this.prev=null;
  this.lastHit=-Infinity;this.misses=0;this.lastTime=-Infinity;
 }
 sample(t,ray,hits,lens,observed=null){
  const stop=(reason,reset=false)=>{
   this.recent=[];
   if(reset)this.clear();
   return {reason,reset,ready:false};
  };
  if(!ray){this.hits=[];return stop('locate',t-this.lastTime>1200);}
  if(this.prev&&(gap(ray.o,this.prev)>.09||t-this.lastTime>1200))return stop('recheck',true);
  if(t-this.lastTime>350){this.hits=[];this.recent=[];}
  this.prev=ray.o;this.lastTime=t;
  // Ignore a foreground lens during the lens phase. Never move the book
  // anchor onto it. A flat sheet avoids ambiguity with the table below.
  const planes=hits.map(h=>readPlane(h,ray)).filter(Boolean).sort((a,b)=>a.z-b.z);
  if(observed?.conflict){
   this.hits=[];
   return stop('mixed',!!this.anchor&&++this.misses>=3);
  }
  if(!lens&&observed?.raw&&observed.method==='raw'){
   // Never use a farther plane through an unverified foreground hit.
   this.hits=[];
   return stop(observed.reason,!!this.anchor&&++this.misses>=3);
  }
  if(observed?.foreground){
   this.hits=[];
   return stop('feature',!!this.anchor&&++this.misses>=3);
  }
  if(observed?.fromCross)planes.unshift(observed.fromCross);
  if(!this.anchor){
   const first=planes[0];
   if(!first||first.z<.15||first.z>.65){
    this.hits=[];
    return stop(first&&first.z<.15?'back':first&&first.z>.65?'far':observed?.reason||'search');
   }
   this.hits.push(first);this.hits=this.hits.slice(-4);
   const fit=fitPlane(this.hits,ray);
   if(!fit)return {reason:'finding',ready:false};
   this.anchor=fit;this.lastHit=t;
  }
  let z=intersect(ray,this.anchor);
  if(z===null||gap(along(ray.o,ray.d,z),this.anchor.point)>.09)return stop('recheck',true);
  const real=lens?planes.find(p=>p.z>.145):planes[0];
  if(real){
   if(Math.abs(real.z-z)>.008||dot(real.n,this.anchor.n)<cosDeg(9)){
    this.hits=[];
    return stop('recheck',++this.misses>=3);
   }
   this.misses=0;this.lastHit=t;
   if(!lens){
    // Refit only from consistent observations before glasses enter the view.
    if(real!==this.hits[this.hits.length-1])this.hits.push(real);
    this.hits=this.hits.slice(-4);
    const fit=fitPlane(this.hits,ray);
    if(!fit&&this.hits.length>=4)return stop('recheck');
    if(fit){this.anchor=fit;z=intersect(ray,fit);}
    if(z===null)return stop('recheck',true);
   }
  }else{
   this.hits=[];
   const age=t-this.lastHit;
   if(this.misses||age>(lens?6000:900))return stop('lost',age>(lens?12000:3500));
  }
  const raw=z*100,tilt=Math.acos(Math.min(1,dot(ray.d,this.anchor.n)))*180/Math.PI;
  this.recent.push(raw);this.recent=this.recent.slice(-3);
  // While moving, a lagged median can show 20 cm after moving past it.
  const cm=spread(this.recent)>.5?raw:median(this.recent);
  const aligned=tilt<=10;
  const stable=this.recent.length===3&&spread(this.recent)<=.5&&this.recent.every(inBand);
  // Neither rounding nor the median may hide a current out-of-band reading.
  // Require a current book hit and four consistent hits before taking
  // reference frames. Keep the existing brief occlusion rule for glasses.
  const liveOK=real?inBand(real.z*100)&&(lens||this.hits.length===4):lens;
  const ready=aligned&&stable&&liveOK;
  const reason=!real&&!lens?'lost':!aligned?'parallel':!inBand(raw)?(raw>20?'closer':'back'):!ready?'steady':real?'live':'held';
  return {cm:inBand(cm)&&!inBand(raw)?raw:cm,ready,reason,tilt,live:real?.z*100,age:t-this.lastHit};
 }
}

const $=id=>document.getElementById(id),api=()=>window.AROptics255;
const korean=document.documentElement.lang==='ko',msg=(en,ko)=>korean?ko:en;
const debug=new URLSearchParams(location.search).get('debug')==='1';
const hint={
 mixed:msg('Different depths · Aim inside the page','주변 거리가 달라요 · 표지 안쪽으로 맞춰 주세요'),
 jitter:msg('Distance changing · Hold on the same letter','거리 변동 중 · 같은 글자에 +를 맞춰 주세요'),
 far:msg('Distant surface · Aim at the printed letters','먼 곳이 잡혔어요 · +를 표지 글자에 맞춰 주세요'),
 offset:msg('Aim the + at the centre of the print','+를 글자 중앙에 맞춰 주세요'),
 invalid:msg('No usable position · Move sideways slowly','위치 확인 중 · 천천히 좌우로 이동해 주세요'),
 feature:msg('Print detected · Move sideways slowly','특징점 감지 · 좌우로 천천히 움직여 주세요'),
 unconfirmed:msg('Surface direction unclear · Move sideways','표면 방향 확인 중 · 좌우로 살짝 이동해 주세요'),
 search:msg('Move gently side to side at 30–40 cm','30~40cm에서 천천히 좌우로 움직여 주세요'),
 locate:msg('Keep the printed page in view','글자가 있는 면을 비춰 주세요'),
 finding:msg('Checking the surface','표면 확인 중'),
 parallel:msg('Keep the phone parallel to the page','휴대폰을 종이와 평행하게 맞춰 주세요'),
 recheck:msg('Rechecking the surface','표면을 다시 확인하고 있어요'),
 lost:msg('Show the same page again','같은 종이를 다시 비춰 주세요'),
 closer:msg('Move closer slowly','조금씩 가까이 이동해 주세요'),
 back:msg('Move back slowly','조금씩 뒤로 이동해 주세요'),
 steady:msg('Hold still','휴대폰을 잠시 고정해 주세요'),
 live:msg('Surface detected','표면 확인됨'),
 held:msg('Tracking last surface','이전 표면 추적 중'),
 video:msg('Connecting camera','카메라 연결 중'),
 light:msg('Use brighter light and small print','밝은 곳에서 작은 글자를 비춰 주세요'),
 reset:msg('Remove glasses and show the page again','안경을 빼고 종이를 다시 비춰 주세요')
};
const manualHint=msg('Auto AR unavailable · Set 20 cm with a ruler','자동 AR을 사용할 수 없어요 · 자로 20cm를 맞춰 주세요');
const tracker=new BookTracker();
let session=null,source=null,localSpace=null,starting=false,epoch=0;
let androidGL=null,androidFB=null,androidBinding=null,androidRAF=null;
let lastFrameAt=0,lastUpdate=0,previewOk=false,shape='',nativeSource255=null;
let reading={},rayNow=null,rangeAt=-Infinity,lastProcessed=-Infinity,firstPose=null,gapSince=null;
let paused=true,restoreHint=false,frameErrorCount=0;
const nativeLiveWanted255=new URLSearchParams(location.search).get('preview')!=='snapshot';
let maskRAF=0;
function ready(){
 return !rangeOnly&&!!session&&(!session.visibilityState||session.visibilityState==='visible')&&previewOk&&reading.ready===true&&performance.now()-rangeAt<350&&!api().state().complete;
}
window.ARReady255=ready;
window.ARCanSave255=()=>ready()&&performance.now()-lastProcessed<900;
function display(){
 const st=api().state();
 if(!session||st.complete)return;
 if(rangeOnly){updateTest();return;}
 const key=!previewOk?(videoHint||'video'):restoreHint?'reset':reading.reason||'search';
 $('confirmPage255').hidden=!restoreHint;
 const green=ready()&&!restoreHint;
 const badge=$('arDistance255'),state=$('arDistanceState255');
 badge.classList.remove('hidden');badge.classList.toggle('good',green);
 $('arValue255').textContent=Number.isFinite(reading.cm)?reading.cm.toFixed(1)+' cm':
   Number.isFinite(reading.estimate)?'≈ '+reading.estimate.toFixed(1)+' cm':'— cm';
 const sway=key==='search'&&!st.ref&&!st.refMode;
 $('arSwayHint255').classList.toggle('is-visible255',sway);
 let detail=(Number.isFinite(reading.estimate)?msg('Unverified · ','미확인 · '):'')+hint[key]+(key==='finding'?' '+tracker.hits.length+'/4':'');
 if(debug&&Number.isFinite(reading.tilt))detail+=' · '+reading.tilt.toFixed(1)+'° · '+(Number.isFinite(reading.live)?'AR '+reading.live.toFixed(2):Math.round(reading.age)+' ms');
 if(state.textContent!==detail)state.textContent=detail;
 state.classList.remove('hidden');
 if(!green&&st.banner!==hint[key])api().notice(hint[key],'warn');
 if(green&&Object.values(hint).includes(st.banner))api().notice(st.ref?msg('Align the lens with +','렌즈 중심을 +에 맞춰 주세요'):hint.steady,'ok');
}
function resetCapture(){
 firstPose=null;gapSince=null;lastProcessed=-Infinity;
 if(!api().state().complete)api().invalidate();
}
function loseTracking(){
 previewWindow.clear();if(trial)trial.moved=true;
 if(rangeOnly)autoMode();
 tracker.clear();rayNow=null;reading={reason:'recheck'};rangeAt=-Infinity;
 const st=api().state();
 if(st.ref||st.refMode){restoreHint=st.ref;resetCapture();}
 if(!paused)api().pause();
 paused=true;
}
function refreshGate(){
 const ok=ready();
 if(!ok&&!paused){paused=true;lastProcessed=-Infinity;api().pause();}
 if(ok&&paused){paused=false;api().refresh();}
}
function processARFrame(d,w,h){
 const st=api().state(),now=performance.now();
 if(!st.refMode||!st.refN)firstPose=null;
 const still=!firstPose||(rayNow&&gap(firstPose.o,rayNow.o)<=.005&&
   dot(firstPose.d,rayNow.d)>=.9994&&Math.abs(reading.cm-firstPose.cm)<=.4);
 refreshGate();
 if(!ready()||!still||restoreHint){
  if(!still&&reading.ready)reading={...reading,ready:false,reason:'steady'};
  if(st.refMode&&st.refN){
   if(gapSince===null)gapSince=now;
   if(now-gapSince>2200){api().clearReferenceFrames();firstPose=null;gapSince=null;}
  }
  return;
 }
 gapSince=null;
 if(!st.ref&&!st.refMode)api().startReference();
 const before=api().state();
 lastProcessed=performance.now();api().frame(d,w,h);
 const after=api().state();
 // Rejected images do not lock the reference pose.
 if(before.refMode&&!before.refN&&after.refN&&after.refMode)firstPose={...rayNow,cm:reading.cm};
 if(!after.refMode)firstPose=null;
}
function updateRange(t,frame){
 const pose=frame.getViewerPose(localSpace);
 const view=pose?.views?.[0];
 const ray=pose&&!pose.emulatedPosition&&(!session.visibilityState||session.visibilityState==='visible')?cameraRay(view):null;
 const hits=ray?positionsFor(frame,source):[];
 const st=api().state();
 const observed=ray?inspectSurface(frame,ray,hits,st.ref):null;
 const sample=tracker.sample(t,ray,hits,st.ref,observed);
 addTrialSample(t,ray,observed,sample);
 if(sample.reset||st.ref)previewWindow.clear();
 const estimate=sample.reset||st.ref?null:previewWindow.update(t,ray,observed);
 if(sample.reset&&(st.ref||st.refMode)){restoreHint=st.ref;resetCapture();}
 if(rangeOnly&&(!ray||sample.reset)&&marks?.first)autoMode();
 rayNow=ray;reading=sample;rangeAt=performance.now();
 if(observed){
  reading.method=observed.method;reading.count=observed.count;
  // A single hit may belong to the background. Never send this display-only
  // value to BookTracker, calibration, lens capture or the save gate.
  if(!Number.isFinite(sample.cm)&&observed.raw&&!st.ref){
   if(Number.isFinite(estimate))reading.estimate=estimate;
   else if(!observed.conflict&&previewWindow.rows.length>=3&&sample.reason!=='offset')reading.reason='jitter';
  }
 }
 if(restoreHint&&sample.ready){
  // A lost book must not be recaptured through the glasses.
  reading={...reading,ready:false};
 }
 refreshGate();display();
}
function liveCropRect255(W,H,sw,sh,crop){
 if(![W,H,sw,sh,crop].every(x=>Number.isFinite(x)&&x>0))return null;
 if(H<W*1.25+212||Math.abs((sw/sh)/(W/H)-1)>.01)return null;
 const width=W*crop/sw,height=H*(crop*480/384)/sh;
 if(width>W+.01||height>H+.01||width<180||height<225)return null;
 return {width,height,left:(W-width)/2,top:(H-height)/2};
}
function nativeLiveRect255(){
 if(!nativeLiveWanted255||!nativeSource255||!session||api().state().complete)return null;
 const vv=window.visualViewport;
 if(vv&&(Math.abs(vv.scale-1)>.01||Math.abs(vv.offsetLeft)>1||Math.abs(vv.offsetTop)>1||Math.abs(vv.width-innerWidth)>2||Math.abs(vv.height-innerHeight)>2))return null;
 const {sw,sh,crop}=nativeSource255;
 return liveCropRect255(innerWidth,innerHeight,sw,sh,crop);
}
function applyNativeLive255(rect){
 const stage=$("stage");
 if(rect){
  const style=document.body.style;
  for(const [key,value] of [["--live-w255",rect.width+"px"],["--live-h255",rect.height+"px"],["--live-top255",rect.top+"px"]]){
   if(style.getPropertyValue(key)!==value)style.setProperty(key,value);
  }
 }
 document.documentElement.classList.toggle("ar-native-live255",!!rect);
 document.body.classList.toggle("ar-native-live255",!!rect);
 if(rect){
  const b=stage.getBoundingClientRect();
  if(Math.abs(b.left-rect.left)>1.5||Math.abs(b.top-rect.top)>1.5||Math.abs(b.width-rect.width)>1.5||Math.abs(b.height-rect.height)>1.5){
   document.documentElement.classList.remove("ar-native-live255");
   document.body.classList.remove("ar-native-live255");
   return false;
  }
 }
 return !!rect;
}
function paintARMask(){
 maskRAF=0;
 if(!document.body.classList.contains("ar-camera255"))return;
 const svg=$("arBackplate255"),b=svg.getBoundingClientRect(),W=b.width,H=b.height;
 if(W<=0||H<=0)return;
 const viewBox="0 0 "+W+" "+H;if(svg.getAttribute("viewBox")!==viewBox)svg.setAttribute("viewBox",viewBox);
 let d="M0 0 H"+W+" V"+H+" H0 Z";
 if(document.body.classList.contains("ar-native-window255")){
  const r=$("stage").getBoundingClientRect();
  const x=Math.max(0,r.left-b.left+1),y=Math.max(0,r.top-b.top+1),x2=Math.min(W,r.right-b.left-1),y2=Math.min(H,r.bottom-b.top-1);
  if(x2>x&&y2>y){
   const rad=Math.min(16,(x2-x)/2,(y2-y)/2);
   d+=" M"+(x+rad)+" "+y+" H"+(x2-rad)+" Q"+x2+" "+y+" "+x2+" "+(y+rad)+" V"+(y2-rad)+" Q"+x2+" "+y2+" "+(x2-rad)+" "+y2+" H"+(x+rad)+" Q"+x+" "+y2+" "+x+" "+(y2-rad)+" V"+(y+rad)+" Q"+x+" "+y+" "+(x+rad)+" "+y+" Z";
  }
 }
 const path=$("arBackPath255");if(path.getAttribute("d")!==d)path.setAttribute("d",d);
}
function scheduleMask(){if(!maskRAF)maskRAF=requestAnimationFrame(paintARMask);}
function setPreviewVisible(ok){
 if(api().state().complete){applyNativeLive255(null);document.body.classList.remove("ar-native-window255");$("arPreview255").classList.add("hidden");return;}
 if(!ok)sizeLensGuide();
 const nativeLive=applyNativeLive255(ok?nativeLiveRect255():null);
 document.body.classList.toggle("ar-native-window255",!ok||nativeLive);
 $("arPreview255").classList.toggle("hidden",!ok||nativeLive);
 paintARMask();
}
window.ARLiveFinish255=()=>{setPreviewVisible(previewOk);};
function refreshLiveGeometry255(){
 if(document.body.classList.contains("ar-native-live255"))setPreviewVisible(previewOk);
}
window.addEventListener("resize",refreshLiveGeometry255);
window.visualViewport?.addEventListener("resize",refreshLiveGeometry255);
window.addEventListener("scroll",scheduleMask,{passive:true});
window.addEventListener("resize",scheduleMask);
window.visualViewport?.addEventListener("resize",scheduleMask);
window.visualViewport?.addEventListener("scroll",scheduleMask);
if(typeof ResizeObserver==="function"){const observer=new ResizeObserver(scheduleMask);observer.observe($("stage"));observer.observe(document.querySelector(".wrap"));}

// Projection[0] is 2 * horizontal focal length in full-view widths.
function sizeLensGuide(projectionX, sourceWidth, cropWidth){
 const rim=$("lensGuideSize"), caption=$("lensGuideCaption");
 const width=300 * projectionX / 2 * (52 / 100) * (sourceWidth / cropWidth);
 // A rim wider than the preview cannot be matched. Use alignment-only mode.
 const usable=Number.isFinite(width) && width>0 && width<300 && cropWidth<=sourceWidth;
 $("midpointHint").setAttribute("display",usable ? "none" : "inline");
 rim.setAttribute("display",usable ? "inline" : "none");
 const scale=usable ? width / 192 : 1;
 rim.setAttribute("transform","translate(150 185) scale("+scale+") translate(-150 -185)");
 caption.setAttribute("transform","translate(0 "+(67*(1-scale))+")");
 $("lensGuideMode").textContent=usable?msg("52 mm guide · At approx. 10 cm","52mm 기준 · 약 10cm"):msg("Align lens center with +","한쪽 알 중심을 +에 맞춰 주세요");
}
function acceptPreview(data,w,h,sourceWidth,sourceHeight,cropWidth,projectionX){
 const key=sourceWidth+"x"+sourceHeight;
 if(shape && shape!==key)loseTracking();
 shape=key;videoHint='';previewOk=true;
 nativeSource255={sw:sourceWidth,sh:sourceHeight,crop:cropWidth};
 sizeLensGuide(projectionX,sourceWidth,cropWidth);
 setPreviewVisible(true);
 processARFrame(data,w,h);
 display();
}
// Android: read the pose-synchronized camera texture within the XR frame.
// A separate base layer avoids mixing raw-camera readback with Three.js rendering.

let androidReadback255=null,androidFailures255=0;
function initAndroidReadback255(gl){
 const w=384,h=480;
 function shader(type,src){const sh=gl.createShader(type);gl.shaderSource(sh,src);gl.compileShader(sh);if(!gl.getShaderParameter(sh,gl.COMPILE_STATUS))throw Error("Camera shader: "+gl.getShaderInfoLog(sh));return sh;}
 const vs=shader(gl.VERTEX_SHADER,"attribute vec2 p; varying vec2 uv; void main(){uv=(p+1.0)*0.5;gl_Position=vec4(p,0.0,1.0);}");
 const fs=shader(gl.FRAGMENT_SHADER,"precision mediump float; varying vec2 uv; uniform sampler2D cameraImage; uniform vec2 cropScale; void main(){gl_FragColor=vec4(texture2D(cameraImage,(uv-0.5)*cropScale+0.5).rgb,1.0);}");
 const program=gl.createProgram();gl.attachShader(program,vs);gl.attachShader(program,fs);gl.linkProgram(program);gl.deleteShader(vs);gl.deleteShader(fs);
 if(!gl.getProgramParameter(program,gl.LINK_STATUS))throw Error("Camera program linking failed");
 const buffer=gl.createBuffer();gl.bindBuffer(gl.ARRAY_BUFFER,buffer);gl.bufferData(gl.ARRAY_BUFFER,new Float32Array([-1,-1,1,-1,-1,1,1,1]),gl.STATIC_DRAW);
 const texture=gl.createTexture();gl.bindTexture(gl.TEXTURE_2D,texture);gl.texParameteri(gl.TEXTURE_2D,gl.TEXTURE_MIN_FILTER,gl.LINEAR);gl.texParameteri(gl.TEXTURE_2D,gl.TEXTURE_MAG_FILTER,gl.LINEAR);gl.texParameteri(gl.TEXTURE_2D,gl.TEXTURE_WRAP_S,gl.CLAMP_TO_EDGE);gl.texParameteri(gl.TEXTURE_2D,gl.TEXTURE_WRAP_T,gl.CLAMP_TO_EDGE);gl.texImage2D(gl.TEXTURE_2D,0,gl.RGBA,w,h,0,gl.RGBA,gl.UNSIGNED_BYTE,null);
 gl.bindFramebuffer(gl.FRAMEBUFFER,androidFB);gl.framebufferTexture2D(gl.FRAMEBUFFER,gl.COLOR_ATTACHMENT0,gl.TEXTURE_2D,texture,0);
 if(gl.checkFramebufferStatus(gl.FRAMEBUFFER)!==gl.FRAMEBUFFER_COMPLETE)throw Error("Analysis framebuffer creation failed");
 gl.bindFramebuffer(gl.FRAMEBUFFER,null);gl.bindTexture(gl.TEXTURE_2D,null);gl.bindBuffer(gl.ARRAY_BUFFER,null);
 return {program,buffer,texture,position:gl.getAttribLocation(program,"p"),crop:gl.getUniformLocation(program,"cropScale"),sampler:gl.getUniformLocation(program,"cameraImage"),pixels:new Uint8Array(w*h*4),image:new ImageData(w,h)};
}
function destroyAndroidReadback255(){
 const r=androidReadback255,g=androidGL;if(r&&g){g.deleteProgram(r.program);g.deleteBuffer(r.buffer);g.deleteTexture(r.texture);}androidReadback255=null;androidFailures255=0;
}
function captureAndroid(frame){
 if(!session||!androidBinding||!frame||api().state().complete||session.visibilityState==="hidden")return;
 try{
  const pose=frame.getViewerPose(localSpace),view=pose?.views?.find(v=>v.camera);
  if(!view){androidCaptureFailure255("Waiting for camera frame");return;}
  const c=view.camera,gl=androidGL,W=c.width,H=c.height;
  if(!Number.isInteger(W)||!Number.isInteger(H)||W<200||H<200||W*H>12000000)throw Error("Camera resolution unsupported");
  if((W>H)!==(innerWidth>innerHeight))throw Error("Camera orientation mismatch");
  const tex=androidBinding.getCameraImage(c);if(!tex)throw Error("No camera texture");
  const w=384,h=480,sw=Math.min(W,H*w/h),sh=sw*h/w;
  const r=androidReadback255||(androidReadback255=initAndroidReadback255(gl));
  // Sample the browser-owned camera texture without attaching or modifying it.
  gl.bindFramebuffer(gl.FRAMEBUFFER,androidFB);
  try{
   gl.viewport(0,0,w,h);gl.disable(gl.DEPTH_TEST);gl.disable(gl.CULL_FACE);gl.disable(gl.BLEND);gl.disable(gl.SCISSOR_TEST);gl.colorMask(true,true,true,true);
   gl.useProgram(r.program);gl.bindBuffer(gl.ARRAY_BUFFER,r.buffer);gl.enableVertexAttribArray(r.position);gl.vertexAttribPointer(r.position,2,gl.FLOAT,false,0,0);
   gl.activeTexture(gl.TEXTURE0);gl.bindTexture(gl.TEXTURE_2D,tex);gl.uniform1i(r.sampler,0);gl.uniform2f(r.crop,sw/W,sh/H);
   gl.drawArrays(gl.TRIANGLE_STRIP,0,4);gl.readPixels(0,0,w,h,gl.RGBA,gl.UNSIGNED_BYTE,r.pixels);
   if(gl.getError()!==gl.NO_ERROR)throw Error("Analysis image read failed");
  }finally{gl.bindTexture(gl.TEXTURE_2D,null);gl.disableVertexAttribArray(r.position);gl.bindFramebuffer(gl.FRAMEBUFFER,session.renderState.baseLayer?.framebuffer||null);}
  const d=r.image.data;for(let y=0;y<h;y++){const row=(h-1-y)*w*4;d.set(r.pixels.subarray(row,row+w*4),y*w*4);}
  let sum=0,sum2=0,n=0;
  for(let i=0;i<d.length;i+=32){const z=(d[i]+d[i+1]+d[i+2])/3;sum+=z;sum2+=z*z;n++;}
  if(Math.sqrt(Math.max(0,sum2/n-(sum/n)**2))<5)throw Error("low-light");
  const cv=$("arPreview255");if(cv.width!==w)cv.width=w;if(cv.height!==h)cv.height=h;
  cv.getContext("2d",{willReadFrequently:true}).putImageData(r.image,0,0);
  androidFailures255=0;acceptPreview(d,w,h,W,H,sw,view.projectionMatrix?.[0]);
 }catch(e){androidCaptureFailure255(String(e.message||e));}
}
// Check capabilities separately. Surface tracking does not need raw camera pixels.
let rangeOnly=false,phase='XR',support='…',failure='';
const rawCameraAPI=()=>typeof XRWebGLBinding==='function'&&typeof XRWebGLBinding.prototype.getCameraImage==='function';
const xrAvailable=()=>typeof navigator.xr?.requestSession==='function';
const requiresAR=msg('Check Google Play Services for AR and your phone’s ARCore support.','Google Play AR 서비스의 설치·업데이트와 기기의 ARCore 지원 여부를 확인해 주세요.');
const allowAR=msg('Check AR and camera permissions in Chrome’s site settings, then try again.','Chrome 사이트 설정에서 증강 현실과 카메라 권한을 확인한 뒤 다시 시도해 주세요.');
const distanceLabel=msg('Distance only · Lens scanning off','거리만 측정 중 · 도수 분석 꺼짐');
const diagPanel=$('arCheck');
function report(){
 if(!debug)return;
 const summary=msg('Basic AR support','기본 AR 지원')+' '+support+'  ·  '+msg('Camera API','분석 영상 API')+' '+(rawCameraAPI()?msg('present','있음'):msg('absent','없음'));
 $('arSupport').textContent=summary;
 $('arIssue').textContent=failure;
 $('arIssue').hidden=!failure;
 $('arService').hidden=!failure&&!['NO','OFF'].includes(support);
}
function issue(stage,e,help){
 if(!debug)return;
 failure='['+stage+(e?.name?' · '+e.name:'')+'] '+help;
 report();
 if(!session)diagPanel.scrollIntoView({block:'center'});
}
function startChecks(){
 if(!debug)return;
 diagPanel.hidden=false;
 const ios=/iPhone|iPad|iPod/i.test(navigator.userAgent)||(navigator.platform==='MacIntel'&&navigator.maxTouchPoints>1);
 if(ios){
  $('arCheckTitle').textContent=msg('Open the iPhone scanner','아이폰용 스캐너를 열어 주세요');
  $('arSupport').textContent=msg('This test is for Android Chrome.','이 진단은 안드로이드 Chrome용입니다.');
  $('arTestStart').hidden=true;$('arIphone').hidden=false;return;
 }
 $('arTestStart').onclick=()=>{
  if(session||starting)return;
  if(!$('vid').classList.contains('hidden')||api().state().complete){
   const link=new URL(location.href);
   link.searchParams.delete('manual');link.searchParams.set('debug','1');
   location.assign(link.href);return;
  }
  window.ARStart255(true);
 };
 if(!isSecureContext||!xrAvailable()){
  support='OFF';
  issue(!isSecureContext?'HTTPS':'WEBXR',null,!isSecureContext?msg('Open this page over HTTPS.','HTTPS 주소로 다시 열어 주세요.'):requiresAR);
  return;
 }
 report();
 if(typeof navigator.xr.isSessionSupported!=='function'){support='?';report();return;}
 navigator.xr.isSessionSupported('immersive-ar').then(ok=>{
  support=ok?'OK':'NO';
  if(!ok&&!failure&&!session&&!starting)issue('AR-SUPPORT',null,requiresAR);
  else report();
 }).catch(e=>{support='?';if(!failure&&!session&&!starting)issue('AR-CHECK',e,allowAR);});
}
// Optional distance-only check for a cover which ARCore never maps as a plane.
// Two user-confirmed rays through the same stationary printed detail.
// This estimate is never shared with the optical capture code.
function triangulate(a,b){
 const v=sub(b.o,a.o),c=dot(a.d,b.d),den=1-c*c;
 if(c<=0||den<.0225||length(cross(v,a.d))<.055)return null;
 const u=dot(a.d,v),w=dot(b.d,v);
 const z1=(u-c*w)/den,z2=(c*u-w)/den;
 if(![z1,z2].every(z=>Number.isFinite(z)&&z>.08&&z<.85))return null;
 const p=along(a.o,a.d,z1),q=along(b.o,b.d,z2);
 if(gap(p,q)>.004)return null;
 return along(p,sub(q,p),.5);
}
// A voluntary, local fixed-distance test. Do not feed these observations
// into the scanner or apply a calibration offset to later scans.
const measureBtn=$('rulerCheck'),measureNote=$('rulerNote');
let trial=null,trialTimer=null;
function resetTrial(){
 measureBtn.dataset.arm='';
 clearTimeout(trialTimer);trialTimer=null;trial=null;
 measureBtn.disabled=false;measureNote.hidden=true;measureNote.textContent='';
 measureBtn.textContent=msg('Check at 20 cm','20cm 오차 확인');
}
function endTrial(){
 const run=trial;
 if(!run)return;
 const values=run.values;
 trial=null;clearTimeout(trialTimer);trialTimer=null;
 measureBtn.disabled=false;measureBtn.textContent=msg('Repeat check','다시 확인');
 if(values.length<10||values.length<run.total*.7||run.last-run.start<1700){
  measureNote.textContent=msg('Too few readings. Keep the + on the page and retry.','측정값 부족 · +를 글자에 맞춰 다시 확인해 주세요.');
  return;
 }
 if(run.moved){
  measureNote.textContent=msg('Phone moved. Support it at 20 cm and retry.','폰 위치가 바뀌었어요. 20cm에 고정하고 다시 확인해 주세요.');
  return;
 }
 const value=median(values),delta=value-20;
 const span=Math.min(...values).toFixed(1)+'–'+Math.max(...values).toFixed(1)+' cm';
 const diff=(delta>0.049?'+':'')+(Math.abs(delta)<.05?0:delta).toFixed(1);
 measureNote.textContent=msg('Raw AR median ','보정 전 중앙값 ')+value.toFixed(1)+' cm ('+diff+' cm)\n'+
  msg('Range ','범위 ')+span+' · '+msg('green ','초록 ')+run.green+'/'+run.total;
}
measureBtn.onclick=()=>{
 if(!session||!rangeOnly||marks)return;
 if(measureBtn.dataset.arm!=='yes'){
  measureBtn.dataset.arm='yes';
  measureNote.hidden=false;
  measureNote.textContent=msg('Use a ruler to set 20 cm from the rear camera to the page. Support both, then start.','자로 후면 카메라와 종이 사이를 20cm로 맞추고 둘 다 고정한 뒤 시작해 주세요.');
  measureBtn.textContent=msg('Start 2 s check','2초 측정 시작');
  return;
 }
 measureBtn.dataset.arm='';measureBtn.disabled=true;
 trial={start:null,last:null,total:0,green:0,values:[],origin:null,moved:false};
 measureNote.textContent=msg('Checking. Hold still.','확인 중 · 그대로 고정해 주세요.');
 trialTimer=setTimeout(endTrial,3200);
};
function addTrialSample(t,ray,obs,sample){
 if(!trial||!rangeOnly||marks)return;
 const run=trial;
 if(run.start===null)run.start=t;
 if(run.last!==null&&t-run.last>450)run.moved=true;
 run.last=t;run.total++;
 if(ray){
  if(!run.origin)run.origin=ray;
  if(gap(run.origin.o,ray.o)>.005||dot(run.origin.d,ray.d)<cosDeg(3))run.moved=true;
 }
 if(obs?.raw)run.values.push(obs.raw.z*100);
 if(sample.ready)run.green++;
 if(t-run.start>=2000)endTrial();
}

let marks=null;
const markButton=$('markPoint'),backButton=$('backAuto');
function autoMode(){
 resetTrial();measureBtn.hidden=false;
 marks=null;
 markButton.textContent=msg('Use the same letter twice','같은 글자로 거리 재기');
 markButton.disabled=false;backButton.hidden=true;
}
function guideMarks(){
 const current=rayNow&&performance.now()-rangeAt<350?rayNow:null;
 const first=marks.first;
 let advice=msg('Aim + at one corner of a printed letter.','글자 모서리 한 곳에 +를 맞춰 주세요.');
 let cm=null;
 markButton.disabled=!current;
 if(!current)advice=hint.locate;
 else if(marks.point){
  const delta=sub(marks.point,current.o);
  const z=dot(delta,current.d);
  const off=length(cross(delta,current.d));
  if(z>.06&&z<.85&&off<.035){
   cm=length(delta)*100;
   advice=msg('Keep + on that corner. Move the phone only.','같은 모서리에 +를 맞추고 폰만 움직여 주세요.');
  }else advice=msg('Aim + back at the same corner.','처음 선택한 글자 모서리를 다시 비춰 주세요.');
 }else if(first){
  const moved=length(cross(sub(current.o,first.o),first.d));
  markButton.disabled=moved<.055;
  if(moved<.055)advice=msg('Move sideways about 8 cm. Keep the book still.','책은 고정하고 폰을 옆으로 약 8cm 옮겨 주세요.');
  else advice=marks.retry?msg('Try a little farther sideways and re-aim.','조금 더 옆으로 이동해 같은 모서리에 다시 맞춰 주세요.'):
   msg('Turn the phone to aim + at the same corner.','폰을 돌려 처음과 같은 모서리에 +를 맞춰 주세요.');
 }
 $('rangeValue').textContent=Number.isFinite(cm)?'≈ '+cm.toFixed(1)+' cm':'— cm';
 $('rangeValue').classList.remove('ok');$('rangeValue').classList.add('estimate');
 $('rangeDetail').textContent=marks.point?msg('Two-view estimate only','두 위치에서 추정한 거리'):(first?'2 / 2':'1 / 2');
 $('rangeAdvice').textContent=advice;
}
markButton.onclick=()=>{
 if(!session||!rangeOnly)return;
 if(!marks||marks.point){
  resetTrial();measureBtn.hidden=true;marks={};backButton.hidden=false;
  markButton.textContent=msg('Mark first position','첫 위치 지정');
 }else if(rayNow&&performance.now()-rangeAt<350){
  if(!marks.first){
   marks.first=rayNow;
   markButton.textContent=msg('Mark second position','두 번째 위치 지정');
  }else{
   marks.point=triangulate(marks.first,rayNow);
   marks.retry=!marks.point;
   if(marks.point)markButton.textContent=msg('Measure again','다시 재기');
  }
 }
 guideMarks();
};
backButton.onclick=()=>{autoMode();updateTest();};

function showRange(reason){
 autoMode();
 rangeOnly=true;previewOk=false;lastProcessed=-Infinity;restoreHint=false;
 document.body.classList.add('range-test');
 $('rangeReason').textContent=reason||distanceLabel;
 $('rangeValue').textContent='— cm';
 $('rangeAdvice').textContent=hint.search;
 $('rangeValue').classList.remove('ok','estimate');$('rangeDetail').textContent='';
}
function updateTest(){
 if(marks){guideMarks();return;}
 const cm=reading.cm??reading.estimate;
 const tentative=Number.isFinite(reading.estimate);
 $('rangeValue').textContent=Number.isFinite(cm)?(tentative?'≈ ':'')+cm.toFixed(1)+' cm':'— cm';
 const label={point:msg('Feature','특징점'),cross:msg('5 hits','5지점'),plane:msg('Plane','평면'),raw:msg('Centre','중앙점'),none:msg('Searching','탐색 중')};
 $('rangeDetail').textContent=(tentative?msg('Unverified distance · ','미확인 거리 · '):'')+
    (label[reading.method]||'')+(reading.method==='raw'?' · '+msg('Nearby ','주변 ')+reading.count+'/4':'');
 $('rangeValue').classList.toggle('estimate',tentative);
 $('rangeValue').classList.toggle('ok',!!reading.ready);
 $('rangeAdvice').textContent=(hint[reading.reason]||hint.search)+(Number.isFinite(reading.tilt)?' · '+reading.tilt.toFixed(1)+'°':'');
}
$('rangeStop').onclick=()=>{if(rangeOnly&&session)session.end().catch(()=>window.ARStop255());};

let videoHint='';
function cleanup(){
 previewWindow.clear();
 autoMode();
 const wasTest=rangeOnly&&!document.body.classList.contains('ar-camera255');
 rangeOnly=false;document.body.classList.remove('range-test');
 $('arTestStart').disabled=false;
 epoch++;starting=false;
 if(androidRAF!==null&&session)try{session.cancelAnimationFrame(androidRAF);}catch{}
 androidRAF=null;
 if(source)try{source.cancel();}catch{}
 for(const probe of probes)try{probe.src.cancel();}catch{}
 probes=[];probesPending=false;probeViewer=null;
 source=null;session=null;localSpace=null;
 destroyAndroidReadback255();
 if(androidGL&&androidFB)androidGL.deleteFramebuffer(androidFB);
 androidGL=null;androidFB=null;androidBinding=null;
 tracker.clear();reading={};rayNow=null;rangeAt=lastProcessed=-Infinity;
 firstPose=null;gapSince=null;lastUpdate=lastFrameAt=frameErrorCount=0;
 paused=true;restoreHint=false;videoHint='';previewOk=false;shape='';nativeSource255=null;
 applyNativeLive255(null);
 $('arSwayHint255').classList.remove('is-visible255');
 $('confirmPage255').hidden=true;
 document.body.classList.remove('ar-camera255','ar-native-window255');
 if(!wasTest)api().end();
 if(debug&&$('arTestStart').hidden===false)report();
}
$('confirmPage255').addEventListener('click',()=>{
 if(!session||!restoreHint)return;
 restoreHint=false;$('confirmPage255').hidden=true;loseTracking();display();
});
window.ARStop255=()=>{
 const ss=session;
 if(ss){cleanup();ss.end().catch(()=>{});}
 else if(starting){epoch++;starting=false;$('arTestStart').disabled=false;}
};
function animate(ss,t,frame){
 if(session!==ss)return;
 androidRAF=ss.requestAnimationFrame((time,next)=>animate(ss,time,next));
 try{
  if(!api().state().complete){
   const capture=t-lastFrameAt>=480;
   // Update range on the exact frame used for optical analysis.
   if(t-lastUpdate>=95||capture){lastUpdate=t;updateRange(t,frame);}
   if(capture){lastFrameAt=t;if(!rangeOnly)captureAndroid(frame);}
  }
  frameErrorCount=0;
 }catch(e){
  previewWindow.clear();reading={reason:'locate'};refreshGate();display();
  if(++frameErrorCount>=15){
   issue('FRAME',e,msg('Unable to track the surface. Restart the test.','표면을 추적할 수 없어요. 테스트를 다시 시작해 주세요.'));
   if(debug)ss.end().catch(()=>window.ARStop255());else fallbackVideo(ss);
  }
 }finally{
  const gl=androidGL,layer=ss.renderState.baseLayer;
  if(gl&&layer){
   gl.bindFramebuffer(gl.FRAMEBUFFER,layer.framebuffer);
   gl.clearColor(0,0,0,0);gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);
  }
 }
}
window.ARStart255=async function(test=false){
 if(session)return true;
 if(starting)return false;
 const xr=navigator.xr;
 if(!xrAvailable()||!isSecureContext){
  if(debug){issue(isSecureContext?'WEBXR':'HTTPS',null,requiresAR);return false;}
  return window.ARUseManual255(manualHint);
 }
 const distanceRequest=debug&&(test===true||!rawCameraAPI());
 if(!debug&&!rawCameraAPI())return window.ARUseManual255(manualHint);
 if(debug){failure='';report();$('arTestStart').disabled=true;}
 phase='SESSION';
 const id=++epoch;
 starting=true;
 let ss;
 try{
  // Keep requestSession in the button gesture. Session support alone does
  // not guarantee that camera pixels, overlay and hit tests are available.
  ss=await xr.requestSession('immersive-ar',{
   requiredFeatures:debug?['hit-test','dom-overlay']:['hit-test','camera-access','dom-overlay'],
   optionalFeatures:debug&&!distanceRequest?['camera-access']:[],domOverlay:{root:document.body}
  });
  if(id!==epoch){await ss.end();return false;}
  session=ss;
  ss.addEventListener('end',()=>{if(session===ss)cleanup();},{once:true});
  phase='OVERLAY';
  if(!ss.domOverlayState)throw Error('Overlay unavailable');
  phase='SPACE';
  const [viewer,local]=await Promise.all([ss.requestReferenceSpace('viewer'),ss.requestReferenceSpace('local')]);
  if(id!==epoch)return false;
  phase='HIT-TEST';
  let plane;
  try{plane=await ss.requestHitTestSource({space:viewer,entityTypes:['plane']});}
  catch(e){
   if(!['NotSupportedError','TypeError'].includes(e.name)||id!==epoch)throw e;
   plane=await ss.requestHitTestSource({space:viewer});
  }
  if(id!==epoch){plane.cancel();return false;}
  source=plane;localSpace=local;probeViewer=viewer;
  local.addEventListener('reset',()=>{if(session===ss&&!api().state().complete)loseTracking();});
  ss.addEventListener('visibilitychange',()=>{
   if(session===ss&&ss.visibilityState!=='visible'&&!api().state().complete){loseTracking();display();}
  });
  phase='WEBGL';
  const canvas=document.createElement('canvas');
  const gl=canvas.getContext('webgl',{xrCompatible:true,alpha:true});
  if(!gl)throw Error('WebGL unavailable');
  if(gl.makeXRCompatible)await gl.makeXRCompatible();
  if(id!==epoch)return false;
  androidGL=gl;
  phase='LAYER';
  ss.updateRenderState({baseLayer:new XRWebGLLayer(ss,gl,{alpha:true})});
  const skipVideo=distanceRequest||(debug&&ss.enabledFeatures&&!Array.from(ss.enabledFeatures).includes('camera-access'));
  if(!skipVideo){
   phase='CAMERA';
   try{
    androidBinding=new XRWebGLBinding(ss,gl);androidFB=gl.createFramebuffer();
    if(!androidFB)throw Error('Framebuffer unavailable');
   }catch(e){
    if(!debug)throw e;
    androidBinding=null;
   }
  }
  support='OK';
  if(!androidBinding){
   if(test!==true)issue('CAMERA',null,msg('Distance works without lens video.','도수 분석 영상이 연결되지 않아 거리만 테스트합니다.'));
   showRange(test===true?distanceLabel:'[CAMERA] '+distanceLabel);
  }else{
   api().begin();document.body.classList.add('ar-camera255');setPreviewVisible(false);
  }
  starting=false;display();
  androidRAF=ss.requestAnimationFrame((t,frame)=>animate(ss,t,frame));
  return true;
 }catch(e){
  if(id!==epoch)return false;
  if(ss){
   cleanup();
   const closed=epoch;
   try{await ss.end();}catch{}
   if(epoch!==closed||window.ARManual255)return false;
  }else starting=false;
  $('arTestStart').disabled=false;
  if(debug){
   const permission=['NotAllowedError','SecurityError'].includes(e?.name);
   const help=permission?allowAR:phase==='SESSION'&&support!=='OK'?requiresAR:
    phase==='SESSION'&&e?.name==='NotSupportedError'?msg('Chrome could not start AR with surface tracking and on-screen controls. Check Chrome and AR services.','Chrome에서 표면 추적과 화면 표시를 함께 시작하지 못했어요. Chrome과 AR 서비스 업데이트를 확인해 주세요.'):
    phase==='HIT-TEST'?msg('Surface tracking could not start. Check Chrome and AR services.','표면 추적을 시작하지 못했어요. Chrome과 AR 서비스를 확인해 주세요.'):
    msg('Close other camera apps, update Chrome and AR services, then try again.','다른 카메라 앱을 닫고 Chrome과 AR 서비스를 업데이트한 뒤 다시 시도해 주세요.');
   issue(phase,e,help);
   api().notice(msg('See the AR check above','위의 AR 진단 내용을 확인해 주세요'),'warn');
   return false;
  }
  if(['NotAllowedError','SecurityError'].includes(e?.name)){
   api().notice(msg('Allow AR and camera access in Chrome, then tap again','Chrome에서 AR과 카메라 권한을 허용하고 다시 눌러 주세요'),'warn');
   return false;
  }
  return window.ARUseManual255(manualHint);
 }
};
async function fallbackVideo(ss){
 if(session!==ss||api().state().complete)return;
 // Preserve existing measurements until the user chooses to restart.
 if(api().state().ref||api().state().refN){
  api().notice(msg('Check camera or switch to manual mode','카메라를 확인하거나 수동 방식을 선택해 주세요'),'warn');
  return;
 }
 cleanup();const closed=epoch;
 try{await ss.end();}catch{}
 if(epoch===closed&&!window.ARManual255)await window.ARUseManual255(manualHint);
}
function androidCaptureFailure255(message){
 androidFailures255++;previewOk=false;setPreviewVisible(false);refreshGate();
 videoHint=message==='low-light'?'light':'video';display();
 if(androidFailures255>=10&&videoHint!=='light'){
  if(debug&&!api().state().ref&&!api().state().refN){
   issue('VIDEO',null,msg('No analysis video. Distance only.','분석용 영상을 읽지 못해 거리만 테스트합니다.'));
   showRange('[VIDEO] '+distanceLabel);updateTest();
  }else fallbackVideo(session);
 }
}

startChecks();
