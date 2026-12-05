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
self.onmessage=async({data:m})=>{
 try{
  if(m.type==="load"){await load();postMessage({type:"ready"});return;}
  if(m.type!=="frame")return;
  const s=await load(),meta=s.inputMetadata?.[0],shape=meta?.shape||meta?.dimensions;
  if(s.inputNames.length!==1)throw Error("Unsupported input signature");
  const t=makeInput(new Uint8ClampedArray(m.rgba),m.w,m.h,shape);
  const o=await s.run({[s.inputNames[0]]:t}),result=o.predicted_depth||o[s.outputNames[0]];
  const p=summarize(result);postMessage({type:"depth",id:m.id,...p});
 }catch(e){postMessage({type:"error",message:String(e?.message||e).slice(0,220)});}
};