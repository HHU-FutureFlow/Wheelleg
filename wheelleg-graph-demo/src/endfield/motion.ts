import { useLayoutEffect, useRef } from 'react';
import { flushSync } from 'react-dom';
import type { Scene } from '../../shared/model.ts';

const reduced = matchMedia('(prefers-reduced-motion: reduce)');
export function motion(ms: number) {
  if (reduced.matches) return 0;
  return document.documentElement.dataset.motion === 'calm' ? Math.min(ms, 120) : ms;
}

// 只比较已提交的父子路径。同一视图收到保存回执时，不重播视图切换。
export function useSceneDirection(projectId: string | undefined, path: Scene[]) {
  const shell = useRef<HTMLDivElement>(null);
  const previous = useRef<{ projectId:string; ids:string[] } | undefined>(undefined);
  useLayoutEffect(() => {
    if (!shell.current || !projectId || !path.length) return;
    const ids = path.map(s => s.id);
    const last = previous.current;
    const current = ids[ids.length - 1];
    const from = last?.ids.at(-1);
    if (last?.projectId === projectId && current === from) return;
    const direction = !last ? 'start' : last.projectId !== projectId ? 'replace'
      : from && ids.includes(from) ? 'enter' : last.ids.includes(current) ? 'back' : 'replace';
    shell.current.dataset.flow = direction;
    previous.current = {projectId, ids};
  }, [projectId, path]);
  return shell;
}

// 主题快照仅由最近一次点击提交。取消、降级和卸载都不能让过期回调反向写回。
export function useThemeTransition(dark:boolean, setDark:(dark:boolean)=>void) {
  const next = useRef(dark);
  const active = useRef<ViewTransition | null>(null);
  useLayoutEffect(() => () => {
    const transition = active.current;
    active.current = null;
    transition?.skipTransition();
  }, []);
  return () => {
    const target = next.current = !next.current;
    const running = active.current;
    active.current = null;
    running?.skipTransition();
    if (running || !document.startViewTransition || motion(360) < 360) {
      setDark(target);
      return;
    }
    const transition = document.startViewTransition(() => {
      if (active.current === transition) flushSync(() => setDark(target));
    });
    active.current = transition;
    // 连按或浏览器主动略过快照时 ready 会拒绝，finished 仍会在状态提交后完成。
    void transition.ready.catch(()=>{});
    void transition.finished.then(() => {
      if (active.current === transition) active.current = null;
    });
  };
}

// 使用路径上的绝对坐标。相邻折段首尾重合，移除后续 M，否则 SVG 每个子路径都会重启虚线相位。
export function continuousSegment(segment:string) {
  return segment.replace(/^M[^CLQ]+/, '');
}
