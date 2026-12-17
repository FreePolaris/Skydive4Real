// Deterministic UI regression, no model. Measure the physics body only for assertions.
const {chromium}=require('../.cache/browser/node_modules/playwright-core');
const build=require('../.cache/browser/node_modules/@sparticuz/chromium');
const assert=require('node:assert/strict');
const fs=require('node:fs');
(async()=>{
 const browser=await chromium.launch({executablePath:await build.executablePath(),headless:true,
   args:['--use-gl=angle','--use-angle=swiftshader','--enable-unsafe-swiftshader','--ignore-gpu-blocklist']});
 const base='http://127.0.0.1:'+JSON.parse(process.env.DIVE_TEST_PORTS || '{"panda":18765}').panda;
 const report={type:'scripted simulation only',checkpoints:[],actions:[]};
 try{
   const page=await browser.newPage({viewport:{width:1440,height:900},locale:'zh-CN'});
   const info=await (await page.request.get(base+'/api/info')).json();
   assert.equal(info.mode,'panda');
   report.session=info.session;
   await page.route(base+'/web/app.js',async route=>{
     const response=await route.fetch();
     const body=(await response.text()).replace('sim = window.createSimulation(', 'sim = window.testScene = window.createSimulation(');
     await route.fulfill({response,body});
   });
   await page.goto(base);
   const ready=()=>page.waitForSelector('#status[data-phase=ready]');
   await ready();
   assert.equal(await page.inputValue('#task'),'block');
   async function record(name){
     await page.waitForTimeout(300);
     const data=await page.evaluate(()=>{
       const {view,api}=window.testScene;
       const block=view.objects().find(o=>o.id==='block');
       const {tcp,gripperMm}=api.getState();
       return {tcp:tcp.positionMm, gripperMm, blockBaseMm:block.node.position.toArray().map(n=>n*1000)};
     });
     report.checkpoints.push({name,...data});
     console.log(name,data);
     await page.screenshot({path:'evidence/block-'+name+'.png'});
     return data;
   }
   async function act(action,step=0,n=1){
     if(step) await page.click('#steps button:text-is("'+step+'")');
     for(let i=0;i<n;i++){
       await page.click('[data-action="'+action+'"]');
       await ready();
       const result=await page.textContent('#result');
       report.actions.push({action,step,result});
       assert.doesNotMatch(result,/blocked|failed/);
     }
   }
   await record('start');
   await act('x-',20); await act('x-',10);
   await act('y-',20,4); await act('y-',5);
   await act('z-',20,9); await act('z-',10);
   await act('close');
   const grasp=await record('grasp');
   assert(grasp.gripperMm>48 && grasp.gripperMm<57,'no block between fingers');
   await act('z+',20,5);
   const lift=await record('lift');
   assert(lift.blockBaseMm[2]>75,'block not lifted');
   await act('x+',20,6); await act('x+',10);
   await act('y+',20,11); await act('y+',10); await act('y+',5);
   await act('z-',20,4); await act('z-',10);
   await act('open');
   await record('release');
   await act('z+',20,6); await act('y-',20,6);
   const end=await record('finish');
   const [x,y,z]=end.blockBaseMm;
   assert(Math.hypot(x-550,y-150)<20 && Math.abs(z-4)<2 && end.gripperMm>75,'block off target');
   report.success=true;
 }finally{
   fs.writeFileSync('evidence/block.json',JSON.stringify(report,null,2)+'\n');
   await browser.close();
 }
})().catch(e=>{console.error(e);process.exitCode=1;});
