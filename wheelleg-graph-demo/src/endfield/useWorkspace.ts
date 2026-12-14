import { useCallback, useEffect, useLayoutEffect, useRef, useState } from 'react';
import { useThemeTransition } from './motion.ts';
import { useIntro } from './Boot.tsx';
import type { Viewport } from '@xyflow/react';
import type { Selection } from '../GraphCanvas.tsx';

const smallScreen = matchMedia('(max-width: 900px)');
const root = document.documentElement;

// 切换外观只换浏览器状态，画布、检查器及未提交表单始终使用同一个组件实例。
export function useWorkspace(selection: Selection, scene: string) {
  const [modern, setModern] = useState(() => new URLSearchParams(location.search).get('ui') !== 'classic');
  const [dark, setDark] = useState(() => localStorage.getItem('graph-theme') === 'dark');
  const [calm, setCalm] = useState(() => localStorage.getItem('graph-motion') === 'calm');
  const [cloud, setCloud] = useState(() => localStorage.getItem('graph-cloud') !== 'off');
  const [preview, setPreview] = useState(false);
  useEffect(()=>{localStorage.setItem('graph-cloud',cloud?'on':'off');},[cloud]);
  const intro=useIntro(modern && !calm);
  const [colors, setColors] = useState(() => localStorage.getItem('graph-colors') === 'project');
  const [indexOpen, setIndex] = useState(!smallScreen.matches);
  const [detailsOpen, setDetails] = useState(false);
  const camera = useRef<(()=>Viewport)|null>(null);
  const locate = useRef<(id:string,onlyIfHidden?:boolean) => void>(null);

  useLayoutEffect(() => {
    root.dataset.ui = modern ? 'endfield' : 'classic';
    root.dataset.theme = dark ? 'dark' : 'light';
    root.dataset.motion = calm ? 'calm' : 'full';
    localStorage.setItem('graph-motion', root.dataset.motion);
    root.dataset.colors = colors ? 'project' : 'uniform';
    localStorage.setItem('graph-theme', dark ? 'dark' : 'light');
    localStorage.setItem('graph-colors', colors ? 'project' : 'uniform');
  }, [modern, dark, colors, calm]);

  useLayoutEffect(() => {
    setPreview(false);
    setDetails(!!selection);
    if (smallScreen.matches) setIndex(false);
  }, [selection, scene]);

  useEffect(() => {
    function resize() { setIndex(!smallScreen.matches); }
    function escape(e: KeyboardEvent) {
      if (!modern || e.key !== 'Escape' || e.defaultPrevented || e.isComposing ||
          document.querySelector('dialog[open], .dialog-backdrop')) return;
      if(preview)setPreview(false);
      else if (smallScreen.matches && indexOpen) setIndex(false);
      else setDetails(false);
    }
    smallScreen.addEventListener('change', resize);
    window.addEventListener('keydown', escape);
    return () => {
      smallScreen.removeEventListener('change', resize);
      window.removeEventListener('keydown', escape);
    };
  }, [modern, indexOpen, preview]);

  const switchUI = useCallback(() => {
    const url = new URL(location.href);
    if (modern) url.searchParams.set('ui', 'classic');
    else url.searchParams.delete('ui');
    history.replaceState(history.state, '', url);
    setPreview(false);
    setModern(!modern);
  }, [modern]);

  const toggleTheme = useThemeTransition(dark, setDark);

  return {
    cloud, setCloud, preview, setPreview,
    modern, switchUI, dark, toggleTheme, intro, calm, setCalm, colors, setColors, indexOpen, setIndex, detailsOpen, setDetails, locate, camera,
    toggleIndex() {
      if (smallScreen.matches) setDetails(false);
      setIndex(!indexOpen);
    },
    toggleDetails() {
      if (smallScreen.matches) setIndex(false);
      setDetails(!detailsOpen);
    },
  };
}

export type Workspace = ReturnType<typeof useWorkspace>;

// 取色器只接受十六进制颜色，预览值直接取当前主题的默认颜色，避免向工程写入主题值。
export function previewDefaults(kind:string, tone?:string) {
  const style = getComputedStyle(root);
  const color = (name:string)=>style.getPropertyValue(name).trim();
  const board = kind==='annotation';
  const paper = board && (tone==='slate'||tone==='teal') ? '--'+tone+'-paper' : '--panel';
  return {background:color(paper),header:color(board?'--chip':'--black'),border:color(board?'--muted':'--ink')};
}


