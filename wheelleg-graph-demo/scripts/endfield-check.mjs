import assert from 'node:assert/strict';
import { existsSync } from 'node:fs';
import { mkdir, mkdtemp, readFile, rm, writeFile } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { basename, dirname, join, resolve } from 'node:path';
import { chromium } from '@playwright/test';
import { startServer } from '../server/index.ts';
import { validateProject } from '../shared/model.ts';

// 只在临时目录中操作。保留导出时的 revision 和各视图视角，便于复核真实工程的首屏。
const root = resolve(import.meta.dirname, '..');
const output = join(root, 'test-results', process.argv[2]?'workspace-sample':'workspace');
const work = await mkdtemp(join(tmpdir(), 'graph-workspace-'));
const fixture = resolve(root, process.argv[2] || '../十维轮腿底盘工程地图.graph.json');
const executablePath = process.env.PLAYWRIGHT_EXECUTABLE_PATH ||
  ['C:/Program Files (x86)/Microsoft/Edge/Application/msedge.exe','C:/Program Files/Google/Chrome/Application/chrome.exe'].find(p=>existsSync(p));
let app, browser, page;
try {
  const text = await readFile(fixture,'utf8');
  const {project} = validateProject(JSON.parse(text));
  const {projectId,rootSceneId,model} = project;
  const nodes = Object.values(model.nodes).filter(n=>n.sceneId===rootSceneId);
  const node = nodes.find(n=>n.detailSceneId && n.kind==='control') || nodes.find(n=>n.detailSceneId);
  assert.ok(node,'测试图需要有子视图的功能块');
  const dataFile = join(work,projectId+'.graph.json');
  await writeFile(dataFile,text);
  await mkdir(output,{recursive:true});
  app = await startServer({directory:work,host:'127.0.0.1',port:0,token:''});
  browser = await chromium.launch({headless:true,executablePath});
  page = await browser.newPage({viewport:{width:1440,height:900}});
  const errors = [];
  page.on('pageerror',err=>errors.push(err.message));
  page.on('console',msg=>{if(msg.type()==='error') errors.push(msg.text())});
  page.setDefaultTimeout(4500);
  const btn = name=>page.getByRole('button',{name,exact:true});
  const card = page.getByTestId('graph-node-'+node.id);
  const shot = async name=>{
    await page.waitForTimeout(550);
    await page.screenshot({path:join(output,name+'.png')});
  };
  await page.goto(app.url);
  await card.waitFor();
  await page.locator('.intro').waitFor({state:'detached'});
  await page.evaluate(()=>document.fonts.ready);
  await shot('workflow');
  assert.equal(await page.locator('html').getAttribute('data-ui'),'endfield');
  assert.equal(await page.locator('.react-flow__node').count(),nodes.length+Object.values(model.groups).filter(g=>g.sceneId===rootSceneId).length);
  assert.ok(await page.evaluate(()=>document.fonts.check('700 18px Saira')));
  const query = page.getByRole('textbox',{name:'搜索当前视图'});
  await query.fill(node.id);
  await page.locator('.node-navigation').getByRole('button',{name:node.label,exact:true}).click();
  const field = page.getByRole('textbox',{name:'节点名称',exact:true});
  const value = node.label+' 草稿';
  await field.fill(value);
  await btn('收起详情面板').click();
  await btn('展开详情面板').click();
  assert.equal(await field.inputValue(),value);
  await btn('原版').click();
  assert.ok(page.url().endsWith('?ui=classic'));
  assert.equal(await field.inputValue(),value);
  await shot('classic');
  await btn('新版').click();
  assert.equal(await field.inputValue(),value);
  await btn('丢弃草稿并重读').click();
  await btn('取消选择').click();
  await btn('工程配色').click();
  assert.equal(await card.getAttribute('data-custom-header'),project.view.nodes[node.id].appearance?.header||null);
  await btn('工程配色').click();
  await btn('连线标签').click();
  assert.equal(await page.locator('.edge-label:visible').count(),0);
  await btn('连线标签').click();
  assert.equal(await readFile(dataFile,'utf8'),text,'切换外观或面板不能写入工程');
  await query.fill(node.id);
  await btn('定位 '+node.label).click();
  await page.waitForTimeout(500);
  await query.fill('');
  await card.locator('.node-header').click();
  await shot('inspector');
  assert.equal(await readFile(dataFile,'utf8'),text,'目录定位不能写入共享视角');
  assert.ok(await page.locator('.edge-label[data-highlighted=true]').count());
  await btn('切换深色').click();
  await shot('dark');
  await btn('取消选择').click();
  await btn('进入子视图 '+node.label).click();
  await page.locator('.canvas-area[data-scene-id="'+node.detailSceneId+'"]').waitFor();
  await shot('subview');
  await btn('进入视图 '+model.scenes[rootSceneId].label).click();
  await card.waitFor();
  await btn('切换浅色').click();
  await btn('小地图').click();
  await page.getByTestId('rf__minimap').waitFor();
  await btn('小地图').click();
  await btn('适应画布').click();
  await shot('fit');
  const handlePositions = ()=>card.locator('.react-flow__handle').evaluateAll(handles=>handles.map(handle=>{
    const card=handle.closest('.function-node').getBoundingClientRect();
    const zoom=new DOMMatrixReadOnly(getComputedStyle(handle.closest('.react-flow__viewport')).transform).a;
    return Math.round((handle.getBoundingClientRect().y-card.y)/zoom);
  }));
  const positions=await handlePositions();
  await btn('放大阅读 '+node.label).click();
  await page.waitForTimeout(450);
  assert.deepEqual(await handlePositions(),positions,'缩放不能改变端口相对位置');
  await btn('适应宽度').click();
  await page.waitForTimeout(450);
  await btn('适应画布').click();
  await page.waitForTimeout(450);
  await page.locator('.signal-name').first().click();
  await page.getByRole('textbox',{name:'信号名称'}).waitFor();
  await btn('取消选择').click();
  await page.emulateMedia({reducedMotion:'reduce'});
  for (const width of [1440,1024,901,768,430,390,375,360]) {
    await page.setViewportSize({width,height:844});
    for(const dark of [false,true]) {
      if(dark) await btn('切换深色').click();
      if(width<=900)await btn('展开节点目录').click();
      await page.locator('.node-navigation').getByRole('button',{name:node.label,exact:true}).click();
      await field.waitFor();
      assert.equal(await field.inputValue(),node.label);
      if([390,1024].includes(width))await shot('inspector-'+width+(dark?'-dark':''));
      const issues = await page.evaluate(()=>{
        const overflow = document.documentElement.scrollWidth>innerWidth;
        const outside = Array.from(document.querySelectorAll('.toolbar button, .command-bar button, .inspector .detail-tabs button'))
          .filter(el=>el.getBoundingClientRect().left<0 || el.getBoundingClientRect().right>innerWidth+1)
          .map(el=>el.getAttribute('aria-label')||el.textContent);
        return {overflow,outside,animations:document.getAnimations().length};
      });
      assert.deepEqual(issues,{overflow:false,outside:[],animations:0},JSON.stringify({width,dark,issues}));
      await btn('取消选择').click();
      if(width===390)await shot(dark?'mobile-dark':'mobile');
      if(dark)await btn('切换浅色').click();
    }
  }
  await page.goto(app.url+'/?ui=classic');
  await card.waitFor();
  assert.equal(await page.locator('html').getAttribute('data-ui'),'classic');
  await btn('新版').click();
  await page.setViewportSize({width:1440,height:900});
  for (const scene of Object.values(model.scenes)) {
    await page.evaluate(([key,id])=>localStorage.setItem(key,id),['graph-scene-'+projectId,scene.id]);
    await page.reload();
    await page.locator('.canvas-area[data-scene-id="'+scene.id+'"]').waitFor();
    const ids=Object.values(model.nodes).filter(n=>n.sceneId===scene.id).map(n=>n.id);
    const ports=Object.values(model.ports).filter(p=>ids.includes(p.nodeId)).map(p=>p.id);
    const edges=Object.values(model.edges).filter(e=>ports.includes(e.sourcePortId)).map(e=>e.id);
    const objects=[['.react-flow__node','data-id',ids],['.react-flow__handle','data-handleid',ports],['.react-flow__edge','data-id',edges]];
    for (const [selector,attr,expected] of objects) {
      await page.waitForFunction(([s,n])=>document.querySelectorAll(s).length===n,[selector,expected.length]);
      const actual=await page.locator(selector).evaluateAll((items,key)=>items.map(el=>el.getAttribute(key)),attr);
      assert.deepEqual(actual.sort(),expected.sort(),scene.id+' '+selector);
    }
  }
  await btn('新建工程').click();
  await btn('创建工程').click();
  await btn('创建第一个功能块').waitFor();
  await shot('empty');
  const saved = JSON.parse(await readFile(dataFile,'utf8'));
  assert.deepEqual(saved.model,project.model);
  assert.deepEqual(saved.view.nodes,project.view.nodes);
  assert.deepEqual(saved.view.edges,project.view.edges);
  assert.equal(await readFile(fixture,'utf8'),text);
  assert.deepEqual(errors,[]);
  console.log({browser:browser.version(),revision:project.revision,scenes:Object.keys(model.scenes).length,output,errors});
} catch(error) {
  await page?.screenshot({path:join(output,'failure.png')}).catch(()=>{});
  throw error;
} finally {
  await browser?.close();
  await app?.close();
  assert.equal(dirname(resolve(work)),resolve(tmpdir()));
  assert.ok(basename(work).startsWith('graph-workspace-'));
  await rm(work,{recursive:true,force:true});
}
