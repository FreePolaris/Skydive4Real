// Launched only by the offline fixture, with its random session ID.
const {chromium}=require('../.cache/browser/node_modules/playwright-core');
const build=require('../.cache/browser/node_modules/@sparticuz/chromium');
const assert=require('node:assert/strict');
(async()=>{
 const [port,session,scenario]=process.argv.slice(2);
 assert(/^fixture-/.test(session)&&Number(port)>20000);
 const base='http://127.0.0.1:'+port;
 const browser=await chromium.launch({executablePath:await build.executablePath(),headless:true,
   args:['--use-gl=angle','--use-angle=swiftshader','--enable-unsafe-swiftshader','--ignore-gpu-blocklist']});
 try{
   const page=await browser.newPage({viewport:{width:1440,height:900},locale:'zh-CN'});
   page.setDefaultTimeout(7500);
   const errors=[];
   page.on('pageerror',e=>errors.push(String(e)));
   const info=await (await page.request.get(base+'/api/info')).json();
   assert.equal(info.session,session);
   assert.equal(info.mode,'direct');
   assert.deepEqual(info.turn_degrees,scenario==='turn'?[2,5,10]:[]);
   assert(!('budget' in info));
   assert(!Object.keys(info).some(key=>key.startsWith('dive')));
   const sockets=[];
   page.on('websocket',ws=>sockets.push(new URL(ws.url()).pathname));
   await page.addInitScript(()=>{
     window.mediaRequests=0;
     for(const api of ['getDisplayMedia','getUserMedia']){
       Object.defineProperty(navigator.mediaDevices,api,{value:()=>{
         window.mediaRequests++;
         throw Error('Unexpected browser capture');
       }});
     }
   });
   await page.goto(base);
   const ready=()=>page.waitForSelector('#status[data-phase=ready]');
   const text=id=>page.textContent('#'+id);
   await ready();
   assert.match(await text('mode'),/UR5e direct control/);
   assert.match(await text('title'),/Motion commands run immediately/);
   assert.equal(await text('note'),'');
   assert.match(await text('counter'),/Actions/);
   const arrows=()=>page.locator('.guide .vector:visible').count();
   const checkFullView=async()=>{
     assert(await page.isHidden('#frontGuide'));
     assert(await page.locator('#mainView').evaluate(c=>c.clientHeight===c.closest('section').clientHeight));
   };
   assert.equal(await arrows(),scenario==='turn'?3:0);
   if(scenario==='standard') await checkFullView();
   assert.deepEqual(sockets,['/feed']);
   assert.equal(await page.locator('#diveTools,#diveConnect,#diveMic,#diveText').count(),0);
   assert(await page.isVisible('header #stop'));
   assert.equal(await page.textContent('.brand span'),'Skydive4Real');
   assert.equal(await page.locator('#wristGuide, .views section:nth-child(2) .guide').count(),0);
   assert.doesNotMatch(await page.textContent('body'),/\p{Script=Han}/u);
   assert.equal(await page.innerText('#status'),'Ready');
   assert.equal(await text('x'),'27.9');
   assert.deepEqual(await page.locator('#steps button').allTextContents(),['5','10']);
   assert.equal(await page.textContent('#steps [aria-pressed=true]'),'5');
   if(scenario==='turn') assert.equal(await page.textContent('#turnSteps [aria-pressed=true]'),'2°');
   if(scenario==='turn'){
     await page.click('#turnSteps button:text-is("5°")');
     assert.equal(await page.textContent('#turnSteps [aria-pressed=true]'),'5°');
     await page.click('#turnSteps button:text-is("2°")');
     await page.click('#steps button:text-is("10")');
     await page.dblclick('[data-action="rz+"]');
     await ready();
     assert.equal(await text('angle'),'2.0°');
     assert.match(await text('result'),/Rz rotation \+2\.0°/);
     assert.equal(await text('x'),'27.9');
     await page.screenshot({path:'evidence/direct-offline-turn.png'});
     await page.click('[data-action="rz-"]');
     await ready();
     assert.equal(await text('angle'),'0.0°');
     await page.click('#stop');
     await page.waitForSelector('#status[data-phase=stopped]');
     assert.equal(await page.evaluate(()=>window.mediaRequests),0);
     assert.deepEqual(sockets,['/feed']);
     assert(await page.isDisabled('[data-action="rz+"]'));
     assert.deepEqual(errors,[]);
     return;
   }
   assert(await page.isDisabled('[data-action="rz+"]'));
   assert.match(await text('turnReason'),/Unsupported TCP/);
   await page.screenshot({path:'evidence/direct-offline.png'});
   await page.click('#steps button:text-is("5")');
   const x='[data-action="x+"]';
   // headless_shell keeps every tab foregrounded. Trigger the browser handler
   // deterministically and drive the real WebSocket protocol and UI.
   const hide=hidden=>page.evaluate(value=>{
     Object.defineProperty(document,'hidden',{value,configurable:true});
     document.dispatchEvent(new Event('visibilitychange'));
   },hidden);
   await hide(true);
   assert.equal(await page.getAttribute('#status','data-phase'),'paused');
   assert.equal(await arrows(),0);
   assert(await page.isDisabled(x));
   await page.waitForTimeout(1450);
   assert.equal(await page.getAttribute('#status','data-phase'),'paused');
   await hide(false);
   assert.equal(await page.getAttribute('#status','data-phase'),'checking');
   assert(await page.isDisabled(x));
   await ready();
   assert.match(await text('result'),/Checks passed/);
   assert(await page.isDisabled('[data-action="rz-"]'));
   assert.equal(await arrows(),0);
   await checkFullView();
   assert.equal(await text('x'),'27.9');
   await page.dblclick(x);
   await page.waitForSelector('#status[data-phase=checking]');
   assert.match(await text('result'),/once the cameras sync/);
   assert(await page.isDisabled(x));
   assert.equal(await text('x'),'27.9');
   assert.equal(await arrows(),0);
   await ready();
   assert.equal(await text('x'),'32.9');
   assert.match(await text('counter'),/Actions 1$/);
   await hide(true);
   await hide(false);
   await hide(true);
   await hide(false);
   await ready();
   assert.match(await text('counter'),/Actions 1$/);
   assert.equal(await text('x'),'32.9');
   await page.click('[data-action="close"]');
   await ready();
   assert.equal(await text('grip'),'100.0%');
   assert.match(await text('counter'),/Actions 2$/);
   // Cross the previous session limit on the in-memory fixture only.
   for(let i=0;i<10;i++){
     await page.click(i%2?x:'[data-action="x-"]');
     await ready();
     assert.equal(await text('x'),i%2?'32.9':'27.9');
     assert((await text('counter')).endsWith('Actions '+(i+3)));
   }
   assert.doesNotMatch(await page.textContent('body'),/\p{Script=Han}/u);
   await page.screenshot({path:'evidence/direct-offline-12.png'});
   await page.keyboard.press('Escape');
   await page.waitForSelector('#status[data-phase=stopped]');
   assert.equal(await arrows(),0);
   await page.waitForFunction(()=>document.querySelector('#result').textContent.includes('Locked · Esc pressed'));
   await hide(true);
   await hide(false);
   assert(await page.isDisabled(x));
   await page.reload();
   await page.waitForSelector('#status[data-phase=stopped]');
   assert.match(await text('result'),/Esc pressed/);
   assert(await page.isDisabled(x));
   assert.deepEqual(errors,[]);
 }finally{await browser.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
