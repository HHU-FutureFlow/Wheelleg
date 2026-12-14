import { useEffect, useRef, useState } from 'react';
import { sampleWheelLeg } from './sampleWheelLeg.ts';
import cloudUrl from './wheelleg-250mm.xyzi.bin?url';

type Model = { points:Float32Array; source:'assembly'|'sample' };
let pending:Promise<Model> | undefined;

// 开场、背景和预览共用同一份只读点云。只在新版需要显示时请求，资源异常不阻塞编辑器。
async function readAssembly():Promise<Model> {
  try {
    const response=await fetch(cloudUrl);
    if(!response.ok)throw new Error('HTTP '+response.status);
    const bytes=await response.arrayBuffer();
    if(bytes.byteLength!==100_000*4*Float32Array.BYTES_PER_ELEMENT)throw new Error('点云长度不符');
    const points=new Float32Array(bytes);
    if(!points.every(Number.isFinite))throw new Error('点云坐标无效');
    return {points,source:'assembly'};
  } catch(error) {
    console.warn('平衡总装点云不可用，暂用轮腿示意模型。',error);
    return {points:sampleWheelLeg(),source:'sample'};
  }
}

function useModel(){
  const [model,setModel]=useState<Model>();
  useEffect(()=>{
    let active=true;
    pending??=readAssembly();
    void pending.then(value=>{if(active)setModel(value);});
    return ()=>{active=false;};
  },[]);
  return model;
}

type Pose = { yaw:number; pitch:number; light:boolean; size:number; reveal:number };

const vertex=`#version 300 es
layout(location=0) in vec4 samplePoint;
uniform vec2 rotation;
uniform vec2 scale;
uniform float size;
uniform float reveal;
out float intensity;
void main() {
  vec3 p=samplePoint.xyz;
  vec2 c=cos(rotation), s=sin(rotation);
  vec3 q=vec3(c.x*p.x+s.x*p.z,p.y,c.x*p.z-s.x*p.x);
  q.yz=mat2(c.y,s.y,-s.y,c.y)*q.yz;
  float perspective=14.0/(14.0-q.z);
  float age=clamp(reveal*1.5-(q.x+1.8)*.14,0.,1.);
  q.xy+=vec2(sin(p.x*85.+p.y),cos(p.z*65.+p.x))*.52*pow(1.-age,3.);
  gl_Position=vec4((q.xy*perspective+vec2(0.,.10))*scale,0.,1.);
  gl_PointSize=max(1.,size*perspective*(.68+.85*samplePoint.w));
  intensity=samplePoint.w*clamp(.55+q.z*.37,.22,1.)*smoothstep(0.,.46,age);
}`;
const fragment=`#version 300 es
precision mediump float;
uniform vec3 ink;
in float intensity;
out vec4 color;
void main(){
  float a=1.-smoothstep(.22,.5,distance(gl_PointCoord,vec2(.5)));
  color=vec4(ink,a*intensity);
}`;

function prepare(canvas:HTMLCanvasElement,points:Float32Array) {
  const gl=canvas.getContext('webgl2',{alpha:true,depth:false,antialias:false});
  if(!gl)return;
  const program=gl.createProgram(),buffer=gl.createBuffer();
  if(!program||!buffer)return;
  for(const [kind,code] of [[gl.VERTEX_SHADER,vertex],[gl.FRAGMENT_SHADER,fragment]] as const){
    const shader=gl.createShader(kind);
    if(!shader)return;
    gl.shaderSource(shader,code);
    gl.compileShader(shader);
    gl.attachShader(program,shader);
    gl.deleteShader(shader);
  }
  gl.linkProgram(program);
  if(!gl.getProgramParameter(program,gl.LINK_STATUS)){
    gl.deleteProgram(program);
    gl.deleteBuffer(buffer);
    return;
  }
  gl.useProgram(program);
  gl.bindBuffer(gl.ARRAY_BUFFER,buffer);
  gl.bufferData(gl.ARRAY_BUFFER,points,gl.STATIC_DRAW);
  gl.enableVertexAttribArray(0);
  gl.vertexAttribPointer(0,4,gl.FLOAT,false,0,0);
  gl.enable(gl.BLEND);
  gl.blendFuncSeparate(gl.SRC_ALPHA,gl.ONE_MINUS_SRC_ALPHA,gl.ONE,gl.ONE_MINUS_SRC_ALPHA);
  const uniform=(name:string)=>gl.getUniformLocation(program,name);
  const rotation=uniform('rotation'),scale=uniform('scale'),ink=uniform('ink');
  const dot=uniform('size'),progress=uniform('reveal');
  return {
    draw({yaw,pitch,light,size,reveal}:Pose){
      const w=canvas.width,h=canvas.height;
      gl.viewport(0,0,w,h);
      gl.clear(gl.COLOR_BUFFER_BIT);
      const k=Math.min(w/3.75,h/3.8)*2;
      gl.uniform2f(scale,k/w,k/h);
      gl.uniform2f(rotation,yaw,pitch);
      gl.uniform1f(dot,size);
      gl.uniform1f(progress,reveal);
      if(light)gl.uniform3f(ink,.045,.06,.065);
      else gl.uniform3f(ink,.94,.96,1);
      gl.drawArrays(gl.POINTS,0,points.length/4);
    },
    dispose(){
      gl.deleteBuffer(buffer);
      gl.deleteProgram(program);
      gl.getExtension('WEBGL_lose_context')?.loseContext();
    },
  };
}

// 无 WebGL 或显卡上下文丢失时，静态投影同一份三维点，保留轮廓和视深。
function drawFallback(canvas:HTMLCanvasElement,points:Float32Array,{yaw,pitch,light,size}:Pose){
  const ctx=canvas.getContext('2d');
  if(!ctx)return;
  const w=canvas.width,h=canvas.height,k=Math.min(w/3.75,h/3.8);
  const cy=Math.cos(yaw),sy=Math.sin(yaw),cp=Math.cos(pitch),sp=Math.sin(pitch);
  ctx.clearRect(0,0,w,h);
  ctx.fillStyle=light?'#101414':'#f4f7ff';
  for(let i=0;i<points.length;i+=4){
    const x=cy*points[i]+sy*points[i+2],z=cy*points[i+2]-sy*points[i];
    const y=cp*points[i+1]-sp*z,depth=sp*points[i+1]+cp*z;
    const projection=14/(14-depth);
    const dot=size*projection*.85;
    ctx.globalAlpha=points[i+3]*Math.min(1,Math.max(.22,.55+depth*.37));
    ctx.fillRect(w/2+x*k*projection,h/2-(y*projection+.10)*k,dot,dot);
  }
}

export function PointCloud({intro=false, dark=false, calm=false, preview=false}:{
  intro?:boolean; dark?:boolean; calm?:boolean; preview?:boolean;
}){
  const host=useRef<HTMLDivElement>(null);
  const model=useModel();
  const update=useRef<()=>void>(null);
  const settings=useRef({dark,calm,preview});
  useEffect(()=>{
    settings.current={dark,calm,preview};
    update.current?.();
  },[dark,calm,preview]);
  useEffect(()=>{
    if(!model)return;
    const parent=host.current!;
    const {points}=model;
    let canvas=document.createElement('canvas');
    const gpu=prepare(canvas,points);
    let fallback=!gpu;
    if(fallback)canvas=document.createElement('canvas');
    const reduced=matchMedia('(prefers-reduced-motion: reduce)');
    const start=performance.now();
    let frame=0,last=0,rotation=0;
    let pointer:{id:number;x:number}|null=null;
    const draw=(now:number)=>{
      const {dark,calm,preview}=settings.current;
      const animated=!fallback && !calm && !reduced.matches && !document.hidden && !pointer;
      const t=(now-start)*.001;
      const angle=animated && intro ? -.55*Math.pow(Math.max(0,1-t*.62),3) : 0;
      if(animated && !intro && last){
        // 使用上一帧时间的有界增量，切回后台标签页不跳转到很远的角度。
        rotation+=Math.min(80,now-last)*(preview?.00020:.000035);
      }
      const angleOffset=intro?0:rotation;
      const pose={yaw:.64+angle+angleOffset,pitch:.245,light:!intro&&!dark,
        size:Math.max(1.05,Math.min(canvas.width/386,canvas.height/390)),reveal:animated&&intro?Math.min(1,t/.97):1};
      if(fallback)drawFallback(canvas,points,pose);
      else gpu?.draw(pose);
      last=now;
      if(animated && (!intro||t<1.8))frame=requestAnimationFrame(tick);
    };
    const tick=(now:number)=>{
      if(!intro && now-last<(settings.current.preview?32:64))frame=requestAnimationFrame(tick);
      else draw(now);
    };
    const resize=()=>{
      cancelAnimationFrame(frame);
      if(document.hidden||!parent.clientWidth||!parent.clientHeight)return;
      // 宽屏背景尽量逐像素显示，限制总像素数，避免大尺寸画布在旋转时过度占用显存。
      const background=!intro && !settings.current.preview && !fallback;
      const limit=background ? Math.min(2400/parent.clientWidth,
        Math.sqrt(3_000_000/(parent.clientWidth*parent.clientHeight))) : 1500/parent.clientWidth;
      const ratio=Math.min(devicePixelRatio,1.8,limit);
      const w=Math.round(parent.clientWidth*ratio),h=Math.round(parent.clientHeight*ratio);
      if(canvas.width!==w || canvas.height!==h){canvas.width=w;canvas.height=h;}
      draw(performance.now());
    };
    const lost=()=>{
      fallback=true;
      const old=canvas;
      canvas=document.createElement('canvas');
      parent.replaceChild(canvas,old);
      parent.dataset.renderer='static';
      resize();
    };
    function grab(event:PointerEvent){
      if(!settings.current.preview || pointer || event.button!==0)return;
      pointer={id:event.pointerId,x:event.clientX};
      parent.setPointerCapture(event.pointerId);
    }
    function rotate(event:PointerEvent){
      if(!pointer || pointer.id!==event.pointerId)return;
      rotation+=(event.clientX-pointer.x)*Math.PI*2/parent.clientWidth;
      pointer.x=event.clientX;
      resize();
    }
    function release(event:PointerEvent){
      if(event.pointerId!==pointer?.id)return;
      pointer=null;
      resize();
    }
    update.current=resize;
    parent.addEventListener('pointerdown',grab);
    parent.addEventListener('pointermove',rotate);
    parent.addEventListener('lostpointercapture',release);
    parent.appendChild(canvas);
    parent.dataset.renderer=fallback?'static':'webgl';
    canvas.addEventListener('webglcontextlost',lost,{once:true});
    const observer=new ResizeObserver(resize);
    observer.observe(parent);
    reduced.addEventListener('change',resize);
    document.addEventListener('visibilitychange',resize);
    resize();
    return ()=>{
      cancelAnimationFrame(frame);
      update.current=null;
      parent.removeEventListener('pointerdown',grab);
      parent.removeEventListener('pointermove',rotate);
      parent.removeEventListener('lostpointercapture',release);
      observer.disconnect();
      document.removeEventListener('visibilitychange',resize);
      reduced.removeEventListener('change',resize);
      canvas.removeEventListener('webglcontextlost',lost);
      gpu?.dispose();
      canvas.remove();
    };
  },[intro,model]);
  return <div ref={host} className={intro?'cloud-hero':'cloud-background'} aria-hidden="true"
    data-model={model?.source} data-points={model && model.points.length/4}>
    {preview && <span className="cloud-caption">{!model ? '正在读取点云…' : model.source==='assembly'
      ? '平衡总装　/　250 mm　/　100,000 PTS' : '轮腿示意模型　/　备用显示'}</span>}
  </div>;
}
