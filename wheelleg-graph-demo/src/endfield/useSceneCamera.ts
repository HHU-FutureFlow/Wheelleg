import { useCallback, useEffect, useRef } from 'react';
import { getViewportForBounds, useNodesInitialized, useReactFlow, useStoreApi, type Viewport } from '@xyflow/react';
import { motion } from './motion.ts';

type Options = {
  modern: boolean;
  projectId: string;
  sceneId: string;
  viewport: Viewport;
};

function sameView(a:Viewport,b:Viewport) {
  return Math.abs(a.x-b.x)<1 && Math.abs(a.y-b.y)<1 && Math.abs(a.zoom-b.zoom)<0.001;
}

// 每个子视图单独挂载。首次阅读外部工程时，不把另一台显示器的像素偏移直接套在当前窗口上。
export function useSceneCamera({modern,projectId,sceneId,viewport}: Options) {
  const flow = useReactFlow();
  const store = useStoreApi();
  const ready = useNodesInitialized();
  const key = 'graph-camera-' + projectId + ':' + sceneId;
  const initial = useRef(false);
  const automatic = useRef<Viewport|null>(null);
  const reading = useRef(false);

  // 目录属于阅读工具。选择条目时只移入被遮住的节点，明确点击定位才放大。
  function reveal(id:string, onlyIfHidden:boolean){
    const {width,height}=store.getState();
    const box=flow.getNodesBounds([id]);
    if(!box.width || !box.height || !width || !height)return;
    const {x,y,zoom}=flow.getViewport();
    const left=x+box.x*zoom, top=y+box.y*zoom;
    if(onlyIfHidden && left>=0 && left+box.width*zoom<=width && top>=0 && top<height-60)return;
    const target=getViewportForBounds(box,width,height,.15,onlyIfHidden?zoom:1.12,.3);
    automatic.current=target;
    reading.current=true;
    void flow.setViewport(target,{duration:motion(240)});
  }

  const fitWidth = useCallback((local = false) => {
    const {width,height} = store.getState();
    const nodes = flow.getNodes();
    if (!width || !height || !nodes.length) return;
    const box = flow.getNodesBounds(nodes);
    if (!box.width || !box.height) return;
    const gutter = Math.min(52, width*.055);
    const zoom = Math.max(.15,Math.min(1.1,(width-2*gutter)/box.width));
    const target = {
      zoom,
      x:(width-box.width*zoom)/2 - box.x*zoom,
      y:Math.max(36,(height-box.height*zoom)/2) - box.y*zoom,
    };
    automatic.current=local?target:null;
    reading.current=false;
    void flow.setViewport(target,{duration:local?0:motion(260)});
  }, [flow,store]);

  useEffect(()=>{
    if (!ready || initial.current) return;
    initial.current = true;
    if (!modern || sessionStorage.getItem(key) || flow.getNodes().length<4) return;
    const {width,height}=store.getState();
    const bounds=flow.getNodesBounds(flow.getNodes());
    const left=viewport.x+bounds.x*viewport.zoom, top=viewport.y+bounds.y*viewport.zoom;
    if(left<0 || left>width*.22 || top<0 || top>height*.25 || left+bounds.width*viewport.zoom>width){
      fitWidth(true);
    }
  },[ready,modern,key,viewport,flow,store,fitWidth]);

  useEffect(()=>{
    if (!modern) return;
    // 窗口缩窄到手机宽度时重新取景。侧栏开关不会触发窗口 resize。
    let frame=0;
    const resize=()=>{
      cancelAnimationFrame(frame);
      frame=requestAnimationFrame(()=>{
        const {width,height}=store.getState();
        const view=flow.getViewport();
        const bounds=flow.getNodesBounds(flow.getNodes());
        const left=view.x+bounds.x*view.zoom, top=view.y+bounds.y*view.zoom;
        if ((automatic.current && !reading.current) || left>width*.75 || top>height*.75 ||
            left+bounds.width*view.zoom<width*.25 || top+bounds.height*view.zoom<height*.25) fitWidth(true);
      });
    };
    window.addEventListener('resize',resize);
    return ()=>{window.removeEventListener('resize',resize);cancelAnimationFrame(frame);};
  },[flow,store,modern,fitWidth]);

  function manualMove(next:Viewport){
    if (automatic.current && sameView(automatic.current,next)) return false;
    automatic.current=null;
    sessionStorage.setItem(key,'1');
    return true;
  }
  return {fitWidth, manualMove, reveal};
}
