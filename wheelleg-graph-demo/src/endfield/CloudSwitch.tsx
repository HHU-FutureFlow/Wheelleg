import { Aperture, Box, X } from 'lucide-react';
import type { Workspace } from './useWorkspace.ts';
import './cloud.css';

export function CloudSwitch({ui}:{ui:Workspace}) {
  const label=ui.preview?'返回工程地图':'预览点云';
  return <>
    {!ui.preview && <button type="button" className="button compact cloud-toggle" aria-label="点云背景"
      aria-pressed={ui.cloud} title={ui.cloud?'隐藏点云背景':'开启点云背景'} onClick={()=>ui.setCloud(!ui.cloud)}>
      <Aperture size={16}/><span>点云背景</span>
    </button>}
    <button type="button" className="button compact cloud-preview" aria-label={label} title={label}
      aria-pressed={ui.preview} onClick={()=>ui.setPreview(!ui.preview)}>
      {ui.preview?<X size={16}/>:<Box size={16}/>}<span>{label}</span>
    </button>
  </>;
}
