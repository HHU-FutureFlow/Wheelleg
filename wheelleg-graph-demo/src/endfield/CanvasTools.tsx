import { Panel, useReactFlow, useStore } from '@xyflow/react';
import { Map, Maximize, Minus, Plus, Tags, MoveHorizontal } from 'lucide-react';
import { motion } from './motion.ts';

type Tools = {
  labels:boolean; toggle:()=>void; map:boolean; toggleMap:()=>void; fitWidth:()=>void;
};

export function CanvasTools({labels, toggle, map, toggleMap, fitWidth}: Tools) {
  const flow = useReactFlow();
  const zoom = useStore(s=>Math.round(s.transform[2]*100));
  return <Panel position="bottom-left" className="zoom-dock">
    <button title="缩小" aria-label="缩小" onClick={()=>void flow.zoomOut({duration:motion(160)})}><Minus size={16}/></button>
    <button className="zoom-value" title="恢复 100%" onClick={()=>void flow.zoomTo(1,{duration:motion(200)})}>{zoom}%</button>
    <button title="放大" aria-label="放大" onClick={()=>void flow.zoomIn({duration:motion(160)})}><Plus size={16}/></button>
    <button className="fit" aria-label="适应画布" title="适应画布" onClick={()=>void flow.fitView({padding:0.12,duration:motion(250)})}>
      <Maximize size={15}/><span>适应画布</span>
    </button>
    <button title="适应宽度" aria-label="适应宽度" onClick={fitWidth}><MoveHorizontal size={16}/></button>
    <button className="labels" aria-pressed={labels} title={labels?'隐藏连线标签':'显示连线标签'}
      aria-label="连线标签" onClick={toggle}><Tags size={16}/></button>
    <button aria-pressed={map} className="map-switch" title="小地图" aria-label="小地图" onClick={toggleMap}><Map size={16}/></button>
  </Panel>;
}
