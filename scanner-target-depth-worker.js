/* Experimental local metric-depth inference. No camera frames sent to remote services.
   Depth Anything V2 Metric Indoor Small ONNX: pstic/spatialthings-onnx.
   ONNX Runtime Web, MIT; upstream small Hypersim checkpoint Apache-2.0.
   Near-field accuracy and mobile compatibility are NOT validated. */
const BASE="https://cdn.jsdelivr.net/npm/onnxruntime-web@1.22.0/dist/";
const MODEL="https://huggingface.co/pstic/spatialthings-onnx/resolve/main/depth_anything_v2_metric_indoor_small.onnx";
let session=null,loading=null;
async function load(){
 if(session)return session;
 if(!loading)loading=(async()=>{
  importScripts(BASE+"ort.min.js");ort.env.wasm.wasmPaths=BASE;ort.env.wasm.numThreads=1;
  session=await ort.InferenceSession.create(MODEL,{executionProviders:["wasm"],graphOptimizationLevel:"all"});
  return session;
 })();
 return loading;
}
function median(a){a.sort((x,y)=>x-y);return a.length?a[Math.floor(a.length/2)]:null;}
function makeInput(rgba,w,h,shape){
 const H=Number.isInteger(shape?.[2])&&shape[2]>0?shape[2]:518,W=Number.isInteger(shape?.[3])&&shape[3]>0?shape[3]:518;
 if(H>1024||W>1024||H<14||W<14)throw Error("Unsupported model input");
 const plane=W*H,data=new Float32Array(3*plane),mean=[.485,.456,.406],std=[.229,.224,.225];
 for(let y=0;y<H;y++)for(let x=0;x<W;x++){
  const sx=Math.max(0,Math.min(w-1,(x+.5)*w/W-.5)),sy=Math.max(0,Math.min(h-1,(y+.5)*h/H-.5));
  const x0=Math.floor(sx),y0=Math.floor(sy),x1=Math.min(w-1,x0+1),y1=Math.min(h-1,y0+1),a=sx-x0,b=sy-y0;
  for(let c=0;c<3;c++){let p=rgba[(y0*w+x0)*4+c]*(1-a)*(1-b)+rgba[(y0*w+x1)*4+c]*a*(1-b)+rgba[(y1*w+x0)*4+c]*(1-a)*b+rgba[(y1*w+x1)*4+c]*a*b;data[c*plane+y*W+x]=(p/255-mean[c])/std[c];}
 }
 return new ort.Tensor("float32",data,[1,3,H,W]);
}
function summarize(t){
 const H=t.dims[t.dims.length-2],W=t.dims[t.dims.length-1],data=t.data;
 if(!Number.isInteger(H)||!Number.isInteger(W)||H*W!==data.length||W<8||H<8)throw Error("Unexpected depth output");
 const values=[],regions=[[],[],[],[],[]];
 for(let y=Math.floor(H*.27);y<Math.floor(H*.73);y+=2)for(let x=Math.floor(W*.27);x<Math.floor(W*.73);x+=2){
  const v=data[y*W+x];if(!Number.isFinite(v)||v<=0||v>20)continue;
  values.push(v*100);let ix=x<W*.5?0:1,iy=y<H*.5?0:1;regions[iy*2+ix].push(v*100);
 }
 if(values.length<20||regions.slice(0,4).some(v=>v.length<5))return {cm:null,spread:null};
 let cm=median(values),r=regions.slice(0,4).map(median);return {cm,spread:Math.max(...r)-Math.min(...r)};
}

let detector=null;
async function loadDetector(){
 if(detector)return detector;
 const cdn="https://cdn.jsdelivr.net/npm/";
 importScripts(cdn+"@tensorflow/tfjs@4.22.0/dist/tf.min.js");
 importScripts(cdn+"@tensorflow-models/coco-ssd@2.2.3/dist/coco-ssd.min.js");
 try{importScripts(cdn+"@tensorflow/tfjs-backend-wasm@4.22.0/dist/tf-backend-wasm.min.js");tf.wasm.setWasmPaths(cdn+"@tensorflow/tfjs-backend-wasm@4.22.0/dist/");if(!(await tf.setBackend("wasm")))throw Error("WASM");}catch(e){await tf.setBackend("cpu");}
 await tf.ready();detector=await cocoSsd.load({base:"lite_mobilenet_v2"});return detector;
}
function chooseTarget(pred,w,h){
 return pred.filter(p=>["book","cell phone","laptop","tv"].includes(p.class)&&p.score>=.35).map(p=>{
  let [x,y,bw,bh]=p.bbox,x1=Math.max(0,x),y1=Math.max(0,y),x2=Math.min(w,x+bw),y2=Math.min(h,y+bh),box=[x1/w,y1/h,(x2-x1)/w,(y2-y1)/h],area=box[2]*box[3];
  if(area<.04||box[2]<=0||box[3]<=0)return null;
  let center=Math.hypot(box[0]+box[2]/2-.5,box[1]+box[3]/2-.5);
  return {box,score:p.score,kind:p.class==="book"?"book":p.class==="cell phone"?"phone":"screen",rank:p.score+area*.5-center,coverage:area};
 }).filter(Boolean).sort((a,b)=>b.rank-a.rank)[0]||null;
}
async function detectTarget(rgba,w,h,manual){
 if(manual&&manual.length===4)return {box:manual,kind:"manual",score:null,coverage:manual[2]*manual[3]};
 const rgb=new Int32Array(w*h*3);
 for(let i=0;i<w*h;i++){rgb[i*3]=rgba[i*4];rgb[i*3+1]=rgba[i*4+1];rgb[i*3+2]=rgba[i*4+2];}
 const t=tf.tensor3d(rgb,[h,w,3],"int32");
 try{return chooseTarget(await detector.detect(t,20,.35),w,h);}finally{t.dispose();}
}
function summarizeTarget(t,box){
 const H=t.dims[t.dims.length-2],W=t.dims[t.dims.length-1],data=t.data;
 if(!Number.isInteger(H)||!Number.isInteger(W)||W*H!==data.length||W<8||H<8)throw Error("Unexpected depth output");
 const [x,y,bw,bh]=box,x0=Math.max(0,Math.floor((x+bw*.22)*W)),x1=Math.min(W,Math.ceil((x+bw*.78)*W)),y0=Math.max(0,Math.floor((y+bh*.22)*H)),y1=Math.min(H,Math.ceil((y+bh*.78)*H));
 const values=[],regions=[[],[],[],[]];
 for(let j=y0;j<y1;j+=2)for(let i=x0;i<x1;i+=2){const v=data[j*W+i];if(!Number.isFinite(v)||v<=0||v>20)continue;values.push(v*100);regions[(j<(y0+y1)/2?0:2)+(i<(x0+x1)/2?0:1)].push(v*100);}
 if(values.length<20||regions.some(v=>v.length<5))return {cm:null,spread:null};
 const r=regions.map(median);return {cm:median(values),spread:Math.max(...r)-Math.min(...r)};
}
self.onmessage=async({data:m})=>{
 try{
  if(m.type==="load"){postMessage({type:"progress",message:"물체 인식 모델 준비 중"});await loadDetector();postMessage({type:"progress",message:"거리 모델 준비 중"});await load();postMessage({type:"ready"});return;}
  if(m.type!=="frame")return;
  const s=await load(),meta=s.inputMetadata?.[0],shape=meta?.shape||meta?.dimensions;
  if(s.inputNames.length!==1)throw Error("Unsupported input signature");
  const rgba=new Uint8ClampedArray(m.rgba);const target=await detectTarget(rgba,m.w,m.h,m.manual);if(!target){postMessage({type:"depth",id:m.id,cm:null,spread:null,target:null});return;}postMessage({type:"target",id:m.id,target});const t=makeInput(rgba,m.w,m.h,shape);
  const o=await s.run({[s.inputNames[0]]:t}),result=o.predicted_depth||o[s.outputNames[0]];
  const p=summarizeTarget(result,target.box);postMessage({type:"depth",id:m.id,target,...p});
 }catch(e){postMessage({type:"error",message:String(e?.message||e).slice(0,220)});}
};