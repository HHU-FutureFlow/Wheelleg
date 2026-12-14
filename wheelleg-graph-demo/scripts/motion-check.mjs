import assert from 'node:assert/strict';
import { existsSync } from 'node:fs';
import { mkdir, mkdtemp, readFile, rm, writeFile } from 'node:fs/promises';
import { basename, dirname, join, resolve } from 'node:path';
import { tmpdir } from 'node:os';
import { chromium } from '@playwright/test';
import { startServer } from '../server/index.ts';

const root=resolve(import.meta.dirname,'..');
const output=join(root,'test-results','motion');
const temp=await mkdtemp(join(tmpdir(),'graph-motion-'));
const executablePath=process.env.PLAYWRIGHT_EXECUTABLE_PATH ||
  ['C:/Program Files (x86)/Microsoft/Edge/Application/msedge.exe','C:/Program Files/Google/Chrome/Application/chrome.exe'].find(p=>existsSync(p));
let server, browser, page;
try {
  const text=await readFile(join(root,'../十维轮腿底盘工程地图.graph.json'),'utf8');
  const graph=JSON.parse(text);
  const file=join(temp,graph.projectId+'.graph.json');
  await writeFile(file,text);
  await writeFile(join(temp,'other.graph.json'),JSON.stringify({...graph,projectId:'other',title:'切换测试'}));
  await mkdir(output,{recursive:true});
  server=await startServer({directory:temp,host:'127.0.0.1',port:0,token:''});
  browser=await chromium.launch({headless:true,executablePath});
  page=await browser.newPage({viewport:{width:1440,height:900}});
  page.setDefaultTimeout(4000);
  const errors=[];
  const downloads=[];
  page.on('request',r=>{if(r.url().endsWith('.bin'))downloads.push(r.url());});
  page.on('pageerror',error=>errors.push(error.message));
  page.on('console',message=>{if(message.type()==='error')errors.push(message.text())});
  const button=name=>page.getByRole('button',{name,exact:true});
  const click=name=>button(name).click();
  const wait=ms=>page.waitForTimeout(ms);
  const scene=()=>page.locator('.canvas-area').getAttribute('data-scene-id');
  const direction=()=>page.locator('.app-shell').getAttribute('data-flow');
  const card=page.getByTestId('graph-node-control');
  const enter='进入子视图 '+graph.model.nodes.control.label;
  const back='进入视图 '+graph.model.scenes.root.label;
  const settle=async()=>{
    await wait(700);
    const active=await page.evaluate(()=>document.getAnimations().filter(a=>a.playState==='running').map(a=>a.animationName||'transition'));
    assert.deepEqual(active,[]);
  };
  await page.addInitScript(id=>localStorage.setItem('graph-last-project',id),graph.projectId);
  await page.goto(server.url);
  await card.waitFor();
  await page.locator('.intro').waitFor();
  await page.locator('.cloud-hero[data-model=assembly][data-points="100000"] canvas').waitFor();
  assert.equal(await page.locator('.app-shell').evaluate(el=>el.inert),true);
  await page.keyboard.press('Escape');
  await page.locator('.intro').waitFor({state:'detached'});
  await page.reload();
  await card.waitFor();
  assert.equal(await page.locator('.intro').count(),0);
  await page.locator('.cloud-background[data-model=assembly][data-points="100000"] canvas').waitFor();
  const requests=downloads.length;
  await page.evaluate(()=>document.fonts.ready);
  await settle();
  const frames=[];
  const capture=process.env.GRAPH_MOTION_CAPTURE==='1';
  const session=await page.context().newCDPSession(page);
  if(capture) {
    session.on('Page.screencastFrame',({sessionId,data,metadata})=>{
      void session.send('Page.screencastFrameAck',{sessionId}).catch(()=>{});
      frames.push({data,time:metadata.timestamp});
    });
    await session.send('Page.startScreencast',{format:'jpeg',quality:92,maxWidth:1080,maxHeight:675});
    await wait(300);
  }
  await click('重播开场');
  await page.locator('.cloud-hero[data-model=assembly][data-points="100000"] canvas').waitFor();
  await wait(980);
  await page.screenshot({path:join(output,'intro.png')});
  await page.locator('.intro').waitFor({state:'detached'});
  await wait(400);
  await click('预览点云');
  await page.locator('.cloud-caption').filter({hasText:'250 mm'}).waitFor();
  await wait(480);
  await page.screenshot({path:join(output,'cloud.png')});
  const renderer=await page.locator('.cloud-background').getAttribute('data-renderer');
  assert.ok(['static','webgl'].includes(renderer));
  console.log('点云渲染',renderer);
  await click('切换深色');
  await wait(630);
  await page.screenshot({path:join(output,'cloud-dark.png')});
  const box=await page.locator('.cloud-background').boundingBox();
  const midX=box.x+box.width/2,midY=box.y+box.height/2;
  await page.mouse.move(midX,midY);
  await page.mouse.down();
  assert.ok(await page.locator('.cloud-background').evaluate(el=>el.hasPointerCapture(1)));
  await page.mouse.move(midX+170,midY,{steps:10});
  await page.mouse.up();
  await click('切换浅色');
  await wait(550);
  await page.keyboard.press('Escape');
  await wait(400);
  await page.screenshot({path:join(output,'workflow.png')});
  await click('点云背景');
  assert.equal(await page.locator('.cloud-background canvas').count(),0);
  await click('点云背景');
  await page.locator('.cloud-background[data-model=assembly] canvas').waitFor();
  assert.equal(downloads.length,requests,'重播开场、预览和显隐应复用已有的点云');
  await click(enter);
  assert.equal(await direction(),'enter');
  const arrival=await page.evaluate(()=>Array.from(document.querySelectorAll('.react-flow__node')).map(el=>
    [el.getBoundingClientRect().x,parseFloat(getComputedStyle(el).getPropertyValue('--arrival'))]));
  assert.ok(new Set(arrival.map(x=>x[1])).size>1);
  await wait(580);
  await click(back);
  assert.equal(await direction(),'back');
  await wait(650);
  await card.locator('.node-header').click();
  assert.ok(await page.locator('.signal-pulse').count()>1);
  await wait(650);
  await click('接口');
  await wait(400);
  await click('关联资料');
  await wait(400);
  await click('属性');
  await wait(360);
  await click('取消选择');
  await wait(300);
  await click('切换深色');
  await wait(750);
  await click('切换浅色');
  await wait(650);
  if(capture){
    await session.send('Page.stopScreencast');
    assert.ok(frames.length>12);
    const times=[];
    let last=-Infinity;
    for(const frame of frames){
      if(frame.time-last<.044)continue;
      last=frame.time;
      await writeFile(join(output,'frame-'+times.length+'.jpg'),Buffer.from(frame.data,'base64'));
      times.push(frame.time);
    }
    await writeFile(join(output,'timing.json'),JSON.stringify(times));
    console.log('录屏帧数',times.length);
  }
  await card.locator('.port-name').filter({hasText:'惯导姿态'}).click();
  const pulse=page.locator('.signal-pulse path:first-child').first();
  await pulse.waitFor({state:'attached'});
  const trace=await pulse.evaluate(el=>({
    moves:(el.getAttribute('d').match(/M/g)||[]).length,
    length:el.getTotalLength(),
    original:el.closest('.react-flow__edge').querySelector('.react-flow__edge-path').getTotalLength(),
  }));
  assert.equal(trace.moves,1);
  assert.ok(Math.abs(trace.length-trace.original)<.2);
  await click('取消选择');
  await card.locator('.node-header').click();
  await page.getByRole('textbox',{name:'节点名称',exact:true}).fill('未提交的草稿');
  await page.evaluate(()=>{
    const tabs=document.querySelectorAll('.detail-tabs button');
    for(const index of [1,2,1,0])tabs[index].click();
  });
  await wait(300);
  assert.equal(await page.locator('.detail-tabs .active').innerText(),'属性');
  assert.equal(await page.getByRole('textbox',{name:'节点名称',exact:true}).inputValue(),'未提交的草稿');
  await page.evaluate(async()=>{
    for (let i=0;i<4;i++){
      document.querySelector('.toolbar .panel-switch:last-child').click();
      await new Promise(r=>setTimeout(r,55));
    }
  });
  await settle();
  assert.equal(await page.locator('.inspector').evaluate(el=>!el.inert&&getComputedStyle(el).opacity==='1'),true);
  await click('取消选择');
  await page.evaluate(()=>{
    const theme=document.querySelector('.command-end .icon-button');
    theme.click();theme.click();
  });
  await settle();
  assert.equal(await page.locator('html').getAttribute('data-theme'),'light');
  await click('完整动效');
  assert.equal(await page.locator('html').getAttribute('data-motion'),'calm');
  await click(enter);
  await click(back);
  assert.equal(await scene(),'root');
  await click('完整动效');
  await settle();
  // 旧请求故意最后返回，不能把当前工程或本机最近访问项改回去。
  const selector=page.getByRole('combobox',{name:'选择工程'});
  await page.route('**/api/projects/other',async route=>{await wait(360);await route.continue()});
  await selector.selectOption('other');
  await selector.selectOption(graph.projectId);
  await wait(600);
  assert.equal(await selector.inputValue(),graph.projectId);
  assert.equal(await page.evaluate(()=>localStorage.getItem('graph-last-project')),graph.projectId);
  await page.unroute('**/api/projects/other');
  await selector.selectOption('other');
  await page.locator('.app-shell[data-flow="replace"]').waitFor();
  await selector.selectOption(graph.projectId);
  await wait(650);
  await page.emulateMedia({reducedMotion:'reduce'});
  await page.waitForFunction(()=>document.querySelector('.wordmark').disabled);
  assert.equal(await page.locator('.intro').count(),0);
  await click(enter);
  await click(back);
  await click('切换深色');
  assert.equal(await page.evaluate(()=>document.getAnimations().length),0);
  assert.equal(await scene(),'root');
  await page.addInitScript(()=>{
    const get=HTMLCanvasElement.prototype.getContext;
    HTMLCanvasElement.prototype.getContext=function(kind,...args){
      return kind==='webgl2'?null:get.call(this,kind,...args);
    };
  });
  await page.reload();
  await page.locator('.cloud-background[data-renderer=static][data-model=assembly][data-points="100000"]').waitFor();
  await click('预览点云');
  await page.screenshot({path:join(output,'static.png')});
  await click('返回工程地图');
  const beforeClassic=downloads.length;
  await page.goto(server.url+'/?ui=classic');
  await card.waitFor();
  assert.equal(downloads.length,beforeClassic,'原版无需请求模型');
  await page.route('**/*.bin',r=>r.fulfill({status:200,contentType:'application/octet-stream',body:Buffer.alloc(16)}));
  await page.goto(server.url);
  await card.waitFor();
  await page.locator('.cloud-background[data-model=sample] canvas').waitFor();
  await click('预览点云');
  await page.locator('.cloud-caption').filter({hasText:'备用显示'}).waitFor();
  await click('返回工程地图');
  await click(enter);
  await click(back);
  assert.equal(await scene(),'root');
  assert.equal(await readFile(file,'utf8'),text);
  assert.deepEqual(errors,[]);
  console.log({browser:browser.version(),arrival,trace,errors});
} catch(error){
  await page?.screenshot({path:join(output,'failure.png')}).catch(()=>{});
  throw error;
} finally {
  await browser?.close();
  await server?.close();
  assert.equal(dirname(resolve(temp)),resolve(tmpdir()));
  assert.ok(basename(temp).startsWith('graph-motion-'));
  await rm(temp,{recursive:true,force:true});
}
