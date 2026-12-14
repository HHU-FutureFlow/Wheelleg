import { useLayoutEffect, useRef, useState, type ReactNode } from 'react';
import {
  Activity, ArrowUpRight, Boxes, Check, ChevronDown, Crosshair, FolderOpen,
  Layers, Moon, NotebookPen, PanelLeft, PanelRight, Search, Sun, SwatchBook, X, Zap, ZapOff,
} from 'lucide-react';
import type { GraphNode, Group, Project } from '../../shared/model.ts';
import type { Selection } from '../GraphCanvas.tsx';
import type { Workspace } from './useWorkspace.ts';
import { WheelLeg } from './WheelLeg.tsx';

export const numberTag = (value: number) => String(value).padStart(2, '0');

export function CommandBar({ui, online, picker, actions, create}: {
  ui:Workspace; online:boolean; picker:ReactNode; actions:ReactNode; create:ReactNode;
}) {
  const theme = ui.dark ? '切换浅色' : '切换深色';
  return <header className="command-bar">
    <button className="wordmark" onClick={ui.intro.replay} disabled={ui.calm || ui.intro.reduced}
      title="重播开场" aria-label="重播开场">
      <svg aria-hidden="true" viewBox="0 0 40 40" width="38" height="38">
        <path fill="var(--accent)" d="M0 0h40v32l-8 8H0z"/>
        <path fill="var(--black)" d="M5 10h19l-4 6H5zm0 8h15l-4 6H5zm0 8h9l-3 5H5zm21-16h8L20 31h-7zM31 20h4v11H24z"/>
      </svg>
      <div><b>工程地图</b><small>PROJECT GRAPH</small></div>
    </button>
    <div className="project-picker"><FolderOpen size={17}/>{picker}<ChevronDown size={15}/></div>
    <div className="file-actions">{create}{actions}</div>
    <div className="command-end">
      <span className="service" data-online={online}><i/>{online ? '服务已连接' : '连接中'}</span>
      <button className="switch-ui" onClick={ui.switchUI} title="切换到原版界面">原版</button>
      <button className="motion-level" onClick={()=>ui.setCalm(!ui.calm)} disabled={ui.intro.reduced}
        aria-pressed={!ui.calm && !ui.intro.reduced} aria-label="完整动效"
        title={ui.intro.reduced?'系统已开启减少动态效果':ui.calm?'启用完整动效':'切换精简动效'}>
        {ui.calm||ui.intro.reduced?<ZapOff size={16}/>:<Zap size={16}/>}<span>{ui.intro.reduced?'跟随系统':ui.calm?'精简动效':'完整动效'}</span>
      </button>
      <button className="icon-button" onClick={ui.toggleTheme} aria-label={theme} title={theme}>
        {ui.dark ? <Sun size={18}/> : <Moon size={17}/>}
      </button>
    </div>
  </header>;
}

export function PanelSwitch({ui, side}: {ui:Workspace; side:'left'|'right'}) {
  const left = side === 'left';
  const Icon = left ? PanelLeft : PanelRight;
  const open = left ? ui.indexOpen : ui.detailsOpen;
  const label = (open ? '收起' : '展开') + (left ? '节点目录' : '详情面板');
  return <button className="icon-button panel-switch" aria-label={label} title={label}
    aria-expanded={open} onClick={left ? ui.toggleIndex : ui.toggleDetails}><Icon size={18}/></button>;
}

export function PaletteSwitch({ui}: {ui:Workspace}) {
  return <button className="button compact palette-mode" aria-pressed={ui.colors} aria-label="工程配色"
    title={ui.colors ? '使用统一配色' : '显示工程中保存的颜色'} onClick={()=>ui.setColors(!ui.colors)}>
    <SwatchBook size={16}/><span>工程配色</span>
  </button>;
}

type DirectoryProps = {
  ui:Workspace; project:Project|null; scene:string; nodes:GraphNode[]; groups:Group[];
  selection:Selection; select:(s:Selection)=>void; example:()=>void; busy:boolean;
};

export function Directory({ui, project, scene, nodes, groups, selection, select, example, busy}:DirectoryProps) {
  const [query,setQuery] = useState('');
  const frame = useRef(0);
  useLayoutEffect(()=>()=>cancelAnimationFrame(frame.current),[]);
  const filter = query.trim().toLowerCase();
  const nodeIds = new Set(nodes.map(n=>n.id));
  const ports = Object.values(project?.model.ports ?? {}).filter(p=>nodeIds.has(p.nodeId));
  const outputs = new Set(ports.filter(p=>p.direction==='output').map(p=>p.id));
  const edges = Object.values(project?.model.edges ?? {}).filter(e=>outputs.has(e.sourcePortId));
  const entries = [
    ...groups.map(g=>({ ...g, kind:'group', detailSceneId:undefined, sourceRefs:[] })),
    ...nodes,
  ].map((n,index)=>({...n, ordinal:index+1}));
  const matching = entries.filter(n=>!filter || [n.label, n.id, ...n.sourceRefs.flatMap(s=>[s.path,s.symbol])]
    .some(text=>text?.toLowerCase().includes(filter)));

  function choose(item:typeof entries[number], locate=false) {
    cancelAnimationFrame(frame.current);
    if (locate) {
      ui.setDetails(false);
      if (matchMedia('(max-width: 900px)').matches) ui.setIndex(false);
    } else {
      select({kind:item.kind==='group' ? 'group' : 'node', id:item.id});
    }
    frame.current=requestAnimationFrame(()=>ui.locate.current?.(item.id,!locate));
  }

  return <aside className="directory" aria-label="节点目录" inert={!ui.indexOpen}>
    <div className="scene-summary">
      <div className="kicker">// WORKFLOW <i/></div>
      <h1 title={project?.model.scenes[scene]?.label}>{project?.model.scenes[scene]?.label || '工程地图'}</h1>
      <dl>
        {([['节点',nodes.length],['端口',ports.length],['连线',edges.length]] as const).map(([name,count])=>
          <div key={name}><dt>{name}</dt><dd key={count}>{numberTag(count)}</dd></div>)}
      </dl>
    </div>
    <div className="directory-search">
      <Search size={15}/>
      <input aria-label="搜索当前视图" placeholder="搜索节点、源码或 ID" value={query}
        onChange={e=>setQuery(e.target.value)} onKeyDown={e=>{
          if(e.nativeEvent.isComposing)return;
          if(e.key==='Escape' && query){e.preventDefault();setQuery('');}
          if(e.key==='Enter' && matching.length)choose(matching[0],true);
        }}/>
      {query && <button aria-label="清空搜索" onClick={()=>setQuery('')}><X size={14}/></button>}
    </div>
    <nav className="node-navigation" aria-label="当前视图节点">
      {matching.map((item,index)=>{
        const active = selection?.id===item.id || (selection?.kind==='port' && project?.model.ports[selection.id]?.nodeId===item.id);
        const Icon = item.kind==='annotation'?NotebookPen:item.kind==='group'?Layers:item.detailSceneId?Boxes:null;
        return <div key={item.id} className="directory-row" data-active={active}
          style={{animationDelay: filter?'0ms':Math.min(index,5)*38+'ms'}}>
          <button className="entry" aria-label={item.label} aria-current={active?'true':undefined}
            onClick={()=>choose(item)} title={item.label}>
            <b>{numberTag(item.ordinal)}</b><span>{item.label}</span>{Icon && <Icon size={14}/>}
          </button>
          <button className="locate" title="在画布中定位" aria-label={'定位 '+item.label}
            onClick={()=>choose(item,true)}><Crosshair size={14}/></button>
        </div>;
      })}
      {!matching.length && <p className="directory-empty">{filter?'当前视图没有匹配项。':'添加节点后，可在这里查看和定位。'}</p>}
    </nav>
    <button className="sample" disabled={busy} onClick={example}>
      <WheelLeg/><span><small>LQR / EXAMPLE</small>打开 LQR 示例</span><ArrowUpRight size={18}/>
    </button>
  </aside>;
}

export function QuickHelp() {
  return <div className="quick-help">
    <div className="kicker">// INSPECTOR <i/></div>
    <h2>查看与编辑</h2>
    <p>选择节点、端口或连线即可查看属性，或从左侧目录打开节点。</p>
    <dl>{[
      ['拖动画布','平移视图'],['滚轮','缩放'],['输出 → 输入','连接端口'],
      ['双击节点','进入子视图或放大'],['右键节点','设置外观'],['Ctrl + 单击','多选'],
      ['Shift + 拖动','框选'],['Esc','收起面板'],
    ].map(([key,action])=><div key={key}><dt>{action}</dt><dd>{key}</dd></div>)}</dl>
  </div>;
}

export function Status({project, notice, busy, actor}:{project:Project|null;notice:string;busy:boolean;actor:string}) {
  const version=useRef<HTMLSpanElement>(null);
  const previous=useRef(project);
  useLayoutEffect(()=>{
    const last=previous.current;
    previous.current=project;
    if(!last || !project || last.projectId!==project.projectId || project.revision<=last.revision)return;
    const el=version.current;
    if(!el || document.documentElement.dataset.motion==='calm' || matchMedia('(prefers-reduced-motion: reduce)').matches)return;
    const animation=el.animate([{background:'var(--accent)',color:'var(--black)'},{background:'transparent',color:'var(--ink)'}],
      {duration:480,easing:'cubic-bezier(.7,0,.2,1)'});
    return ()=>animation.cancel();
  },[project]);
  return <footer className="console-status">
    <strong title={actor} data-saving={busy}>{busy?<Activity size={14}/>:<Check size={14}/>}{busy?'保存中…':project?'已保存':'等待连接'}</strong>
    <span className="feedback" aria-live="polite" title={notice}>{notice}</span>
    <div className="legend">
      {['数据','判定','状态转移','力 / 力矩'].map((label,index)=>
        <span key={label}><i className={'legend-line '+['data','control','transition','force'][index]}/>{label}</span>)}
    </div>
    <b>REV <span ref={version}>{project?.revision??'—'}</span></b>
  </footer>;
}
