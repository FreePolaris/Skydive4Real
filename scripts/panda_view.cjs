// Private simulation viewer. The only pointer input is the isolated X11 window.
// Physics observations are written locally after actions and never drawn on screen.
const {chromium}=require('../.cache/browser/node_modules/playwright-core');
const build=require('../.cache/browser/node_modules/@sparticuz/chromium');
const fs=require('node:fs'), readline=require('node:readline'), assert=require('node:assert/strict');
const [port,folder,session]=process.argv.slice(2);
assert(Number(port)>20000 && /^panda-(offline|online)-/.test(session));
const base='http://127.0.0.1:'+port;
const log=(file,event)=>fs.appendFileSync(folder+'/'+file+'.jsonl',JSON.stringify({wall:Date.now()/1000,...event})+'\n');
const emit=x=>process.stdout.write(JSON.stringify(x)+'\n');
(async()=>{
 const browser=await chromium.launch({executablePath:await build.executablePath(),headless:true,
   args:['--disable-background-networking','--use-gl=angle','--use-angle=swiftshader','--enable-unsafe-swiftshader','--ignore-gpu-blocklist']});
 try{
  const ctx=await browser.newContext({viewport:{width:1280,height:720},locale:'zh-CN',
    serviceWorkers:'block',acceptDownloads:false,permissions:[]});
  const page=await ctx.newPage();
  const info=await (await page.request.get(base+'/api/info')).json();
  assert.equal(info.mode,'panda');assert.equal(info.session,session);
  await ctx.routeWebSocket('**/*',ws=>ws.close());
  await ctx.route('**/*',async route=>{
    const u=new URL(route.request().url());
    if(u.origin!==base || !/^\/(?:$|api\/(?:info|sim|export)$|web\/|panda\/)/.test(u.pathname))
      return route.abort();
    if(u.pathname!=='/web/app.js') return route.continue();
    const res=await route.fetch();
    const orig=await res.text();
    const body=orig.replace('sim = window.createSimulation(', 'sim = window.trialSim = window.createSimulation(')
      .replace('events.push(entry);','events.push(entry); if(sim) window.reportState(entry);');
    await route.fulfill({response:res,body});
  });
  page.on('pageerror',e=>{log('errors',{message:String(e)});emit({fatal:'page error'});});
  await page.exposeFunction('saveState',state=>log('states',state));
  await page.addInitScript(()=>{
    window.readState=()=>{
      const {view,api}=window.trialSim;
      const block=view.objects().find(o=>o.id==='block');
      const {tcp,gripperMm}=api.getState();
      return {scene:document.querySelector('#task').value, tcp:tcp.positionMm,gripperMm,
        tcpQuat:tcp.quaternion,rzDeg:parseFloat(document.querySelector('#angle').textContent),
        blockBaseMm:block?.node.position.toArray().map(n=>n*1000)??null,
        step:document.querySelector('#counter').textContent};
    };
    window.reportState=entry=>window.saveState({event:entry.event,cmd:entry.cmd,...window.readState()});
    window.addEventListener('click',ev=>{
      const b=ev.target.closest('button');
      window.saveState({event:'pointer',x:ev.clientX,y:ev.clientY,button:b?.dataset.action||b?.id||b?.innerText||ev.target.tagName});
    },true);
  });
  await page.goto(base);
  // This isolated page is the shared screenshot source, never the operator's local tab.
  await page.locator('#diveTools').evaluate(toolbar=>{toolbar.hidden=true;});
  assert(await page.locator('#diveTools').isHidden());
  await page.waitForSelector('#status[data-phase="ready"]',{timeout:30000});
  assert.equal(await page.inputValue('#task'),'block');
  assert.equal(await page.textContent('#mode'),'Panda simulation');
  assert.equal(await page.locator('canvas').count(),2);
  await page.waitForTimeout(400);
  const start=await page.evaluate(()=>window.readState());
  assert.equal(start.scene,'block');assert(start.blockBaseMm && start.gripperMm>75);
  await page.screenshot({path:folder+'/start.png'});
  let testClicks;
  if(session.startsWith('panda-offline-')){
    testClicks=await page.evaluate(()=>['x+','x-','rz+','rz-'].map(action=>{
      const rect=document.querySelector('[data-action="'+action+'"]').getBoundingClientRect();
      return [Math.round(rect.x+rect.width/2),Math.round(rect.y+rect.height/2)];
    }));
  }
  emit({ready:true,initial:start,testClicks});
  let done=false,chain=Promise.resolve(),counter=0;
  const input=readline.createInterface({input:process.stdin});
  input.on('close',()=>{done=true});
  input.on('line',line=>{
   const m=JSON.parse(line);
   if(m.kind==='end'){done=true;return;}
   if(!(m.x>=0 && m.x<1280 && m.y>=0 && m.y<720))return;
   chain=chain.then(async()=>{
    if(m.kind!=='move') log('mouse',m);
    await page.mouse.move(m.x,m.y);
    if(m.kind==='down')await page.mouse.down();
    if(m.kind==='up')await page.mouse.up();
    if(m.kind==='wheel')await page.mouse.wheel(0,m.delta);
   }).catch(e=>{emit({fatal:String(e)});done=true;});
  });
  let last='',lastTime=0;
  while(!done){
    const at=Date.now();
    const jpg=await page.screenshot({type:'jpeg',quality:94,timeout:7500});
    const state=await page.evaluate(()=>window.readState());
    const key=state.step+'-'+state.scene;
    if(key!==last || at-lastTime>4000){
      lastTime=at;last=key;
      const frame='view-'+String(counter++).padStart(4,'0')+'.jpg';
      fs.writeFileSync(folder+'/'+frame,jpg);
      log('frames',{...state,frame});
    }
    if(!emit({jpeg:jpg.toString('base64'),state}))await new Promise(r=>process.stdout.once('drain',r));
    await new Promise(r=>setTimeout(r,Math.max(5,130-(Date.now()-at))));
  }
  await chain;
  await page.waitForTimeout(350);
  const end=await page.evaluate(()=>window.readState());
  log('states',{event:'end',...end});
  await page.screenshot({path:folder+'/end.png'});
  emit({end});
  input.close();
 }finally{await browser.close();}
})().then(()=>process.exit(0)).catch(e=>{console.error(e);process.exit(1)});
