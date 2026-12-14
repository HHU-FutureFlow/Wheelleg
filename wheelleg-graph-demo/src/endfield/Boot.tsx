import { useEffect, useRef, useState } from 'react';
import { ChevronsRight } from 'lucide-react';
import { PointCloud } from './PointCloud.tsx';
import type { Project } from '../../shared/model.ts';
import './boot.css';

const seen = 'graph-intro-seen';

export function useIntro(eligible:boolean) {
  const [open,setOpen]=useState(()=>eligible && !sessionStorage.getItem(seen)
    && !matchMedia('(prefers-reduced-motion: reduce)').matches);
  const [reduced,setReduced]=useState(()=>matchMedia('(prefers-reduced-motion: reduce)').matches);
  useEffect(()=>{
    const media=matchMedia('(prefers-reduced-motion: reduce)');
    const sync=()=>setReduced(media.matches);
    media.addEventListener('change',sync);
    return ()=>media.removeEventListener('change',sync);
  },[]);
  return {opening:open && eligible && !reduced, reduced, replay:()=>{if(!reduced)setOpen(true);}, finish:()=>setOpen(false)};
}

export function Boot({project,finish}:{project:Project|null; finish:()=>void}) {
  const stage = useRef<HTMLDivElement>(null);
  const number = useRef<HTMLSpanElement>(null);
  const close = useRef(finish);
  close.current=finish;

  useEffect(()=>{
    const el=stage.current!;
    const reduced=matchMedia('(prefers-reduced-motion: reduce)');
    const start=performance.now();
    sessionStorage.setItem(seen,'1');
    document.body.classList.add('is-loading');
    let frame=0;
    const exit=()=>{
      window.dispatchEvent(new Event('loader:done'));
      close.current();
    };
    function key(event:KeyboardEvent){
      if(event.key==='Escape' || event.key==='Enter' || event.key===' '){
        event.preventDefault();
        event.stopImmediatePropagation();
        exit();
      }
    }
    function draw(now:number){
      const elapsed=now-start;
      const loaded=document.readyState==='complete';
      const progress=Math.min(loaded?1:.99,elapsed/1650);
      el.style.setProperty('--progress',String(progress));
      if(number.current)number.current.textContent=String(Math.floor(progress*100)).padStart(3,'0');
      if(progress<1){frame=requestAnimationFrame(draw);return;}
      // 横扫和停顿完全属于开场，不阻塞服务读取，也不把进度解释为工程下载量。
      el.dataset.done='true';
      function reveal(time:number){
        if(time-now>=260)el.dataset.leave='true';
        if(time-now>=950)exit();
        else frame=requestAnimationFrame(reveal);
      }
      frame=requestAnimationFrame(reveal);
    }
    reduced.addEventListener('change',exit);
    window.addEventListener('keydown',key,true);
    if(reduced.matches)exit();
    else frame=requestAnimationFrame(draw);
    return ()=>{
      cancelAnimationFrame(frame);
      reduced.removeEventListener('change',exit);
      window.removeEventListener('keydown',key,true);
      document.body.classList.remove('is-loading');
    };
  },[]);

  return <div className="intro" ref={stage} onClick={()=>{window.dispatchEvent(new Event('loader:done'));finish();}}>
    <div className="intro-progress" aria-hidden="true"/>
    <header><strong>PROJECT GRAPH</strong><i/><span>工程地图</span></header>
    <button type="button" className="intro-skip" autoFocus>跳过 <kbd>ESC</kbd><ChevronsRight size={16}/></button>
    <div className="intro-visual" aria-hidden="true">
      <div className="intro-orbit"/>
      <PointCloud intro/>
      <span className="intro-pass"/>
    </div>
    <div className="intro-title"><div>PROJECT</div><div>GRAPH</div><strong>工程地图</strong></div>
    <footer>
      <div className="intro-percent" aria-hidden="true"><span ref={number}>000</span><small>%</small></div>
      <div className="intro-project">
        <span>{project?.title||'正在连接工程服务'}</span>
        {project && <b>REV {project.revision} / {Object.keys(project.model.scenes).length} 个视图</b>}
      </div>
    </footer>
  </div>;
}
