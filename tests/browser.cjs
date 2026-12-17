// Only connects to the simulation and recording fixtures.
const {chromium}=require('../.cache/browser/node_modules/playwright-core');
const build=require('../.cache/browser/node_modules/@sparticuz/chromium');
const assert=require('node:assert/strict');
const fs=require('node:fs');
(async()=>{
 const browser=await chromium.launch({executablePath:await build.executablePath(),headless:true,
   args:['--use-gl=angle','--use-angle=swiftshader','--enable-unsafe-swiftshader','--ignore-gpu-blocklist']});
 const result={};
 try {
  const ports=JSON.parse(process.env.DIVE_TEST_PORTS || '{"sim":18764,"panda":18765,"replay":18766}');
  for(const [mode,port] of Object.entries(ports)){
   const page=await browser.newPage({viewport:{width:1440,height:900},locale:'zh-CN'});
   const base='http://127.0.0.1:'+port;
   const info=await (await page.request.get(base+'/api/info')).json();
   assert.equal(info.mode,mode);
   assert.deepEqual(info.turn_degrees,[2,5,10]);
   assert.deepEqual(info.translation_mm,mode==='panda'?[5,10,20]:[5,10]);
   const errors=[],rejections=[];
   let physics, spec;
   page.on('websocket',socket=>{
     if(!socket.url().includes('/physics?'))return;
     socket.on('framereceived',({payload})=>{
       const msg=JSON.parse(payload);
       if(msg.type==='rejected')rejections.push(msg.reason);
       if(msg.type==='scene')spec=msg.spec;
       if(msg.type==='scene'||msg.type==='done')physics=msg.state;
     });
   });
   page.on('pageerror',e=>errors.push(String(e)));
   page.on('response',r=>{if(r.status()>=400)errors.push(r.url()+' '+r.status());});
   page.setDefaultTimeout(25000);
   await page.goto(base);
   await page.waitForSelector('#status[data-phase=ready],#status[data-phase=stopped]');
   const phase=()=>page.getAttribute('#status','data-phase');
   const text=id=>page.textContent('#'+id);
   assert.equal(await phase(),'ready',await text('result'));
   assert.equal(await page.textContent('.brand span'),'Skydive4Real');
   assert.equal(await page.locator('.guide .vector:visible').count(),mode==='panda'?0:3);
   assert.equal(await page.locator('#wristGuide, .views section:nth-child(2) .guide').count(),0);
   assert.equal(await page.getAttribute('html','lang'),'en');
   assert.doesNotMatch(await page.textContent('body'),/\p{Script=Han}/u);
   assert.equal(await page.locator('#reticle').isVisible(),false);
   await page.click('#aim');
   assert(await page.locator('#reticle').isVisible());
   await page.click('#aim');
   if(mode==='replay'){
     const labels=await page.locator('.guide .motion').allTextContents();
     assert.deepEqual(labels,['Right · Away','Left · Away','Up']);
     for(const width of [1280,1024,820,390]){
       await page.setViewportSize({width,height:800});
       assert(await page.locator('.guide,header .row,.deck,.bar,.axes,.turns,.hands').evaluateAll(
         nodes=>nodes.every(n=>n.scrollWidth<=n.clientWidth+1)), 'control overflow at '+width);
     }
     await page.setViewportSize({width:1440,height:900});
   }
   if(mode==='sim'){
     const direction=()=>page.locator('#frontGuide .x svg').evaluate(el=>el.style.transform);
     const original=await direction();
     const box=await page.locator('#mainView').boundingBox();
     const x0=box.x+box.width/2,y0=box.y+box.height/2;
     await page.mouse.move(x0,y0);await page.mouse.down();
     await page.mouse.move(x0+110,y0);await page.mouse.up();
     assert.notEqual(await direction(),original);
     await page.click('#center');
     assert.equal(await direction(),original);
   }
   const ready=()=>page.waitForSelector('#status[data-phase=ready]');
   const x=async()=>Number(await text('x'));
   const viewSizes=await page.locator('canvas').evaluateAll(cs=>cs.map(c=>c.toDataURL().length));
   assert(viewSizes.every(n=>n>20000),String(viewSizes));
   await page.screenshot({path:'evidence/'+mode+'.png'});
   const action=async name=>{
     await page.click('[data-action="'+name+'"]'); await ready();
   };
   await page.click('#turnSteps button:text-is("10°")');
   assert.deepEqual(await page.locator('#steps button').allTextContents(),info.translation_mm.map(String));
   assert.equal(await page.textContent('#steps [aria-pressed=true]'),'5');
   assert.equal(await page.textContent('#turnSteps [aria-pressed=true]'),'10°');
   const xyz=()=>Promise.all(['x','y','z'].map(async id=>Number(await text(id))));
   const before=await xyz(), grip=await text('grip');
   const angle=async()=>parseFloat(await text('angle'));
   const wrist=()=>page.locator('#wristView').evaluate(c=>c.toDataURL());
   const image=await wrist();
   await action('rz+');
   const rotation={before,after:await xyz(),angle:await angle(),result:await text('result')};
   if(mode==='replay'){
     assert.match(rotation.result,/Rz\+ 10°.*Not sent/);
   }else{
     assert(Math.abs(rotation.angle-10)<.3,JSON.stringify(rotation));
     assert(Math.hypot(...rotation.after.map((x,i)=>x-before[i]))<1,JSON.stringify(rotation));
     assert.equal(await text('grip'),grip);
     assert.notEqual(await wrist(),image,'wrist image unchanged');
     await page.screenshot({path:'evidence/'+mode+'-turn.png'});
     await action('rz-');
     rotation.returnAngle=await angle();
     assert(Math.abs(rotation.returnAngle)<.3);
     await action('rz-');
     assert(Math.abs((await angle())+10)<.3);
     await page.click('#resetBtn'); await ready();
     assert.equal(await angle(),0);
   }
   const start=await x();
   await action('x+');
   const moved=await x();
   result[mode]={session:info.session,viewSizes,rotation,start,moved};
   if(mode==='sim'){
     assert(Math.abs(moved-start-5)<.15);
     await action('x-');
     await page.click('#steps button:text-is("10")');
     const times=async (dir,n)=>{for(let i=0;i<n;i++)await action(dir);};
     const object=(name)=>physics.objects[name].slice(0,3).map(row=>row[3]*1000);
     const initial=object('cube_1');
     await times('z-',12);
     await action('close');
     assert.deepEqual(physics.pinched,['cube_1']);
     await times('z+',8);
     const lifted=object('cube_1');
     assert(lifted[2]-initial[2]>70);
     await page.screenshot({path:'evidence/workstation-lift.png'});
     await times('x-',14);await times('z-',6);
     await action('open');
     const final=object('cube_1'),tray=object('tray_1');
     assert(Math.hypot(final[0]-tray[0],final[1]-tray[1])<10 && Math.abs(final[2]-22)<1);
     assert.equal(await text('grip'),'0.0%');
     result[mode].pickPlace={initial,lifted,final,tray};
     await page.screenshot({path:'evidence/workstation-place.png'});
     for(const task of ['empty','stacking','sorting','kitchen']){
       await page.selectOption('#task',task); await ready();
       assert.equal(spec.scene,task);
       assert.equal(await page.isVisible('#shuffle'),task!=='empty');
     }
     await page.screenshot({path:'evidence/kitchen.png'});
     const old=object('carrot_1');
     await page.click('#shuffle');await ready();
     const next=object('carrot_1');
     assert.notDeepEqual(old,next);
     await page.click('#resetBtn');await ready();
     assert.deepEqual(next,object('carrot_1'));
     await page.selectOption('#task','pick_place');await ready();
     assert.deepEqual(initial,object('cube_1'));
     assert.deepEqual(rejections,[]);
   } else if(mode==='panda'){
     assert(Math.abs(moved-start-5)<1,await text('result'));
     await page.click('#steps button:text-is("20")');
     await action('x-');
     assert(Math.abs((await x())-moved+20)<1);
     await action('close');
     const closed=Number.parseFloat(await text('grip'));
     await action('open');
     assert(Number.parseFloat(await text('grip'))>closed+20);
     for(const task of ['spatial03','spatial06','can','ring','block']){
       await page.selectOption('#task',task);
       await ready();
       assert.doesNotMatch(await text('title'),/\p{Script=Han}/u);
       console.log(task,await text('title'));
     }
     await page.setViewportSize({width:1280,height:720});
     await page.screenshot({path:'evidence/compact.png'});
     assert(await page.evaluate(()=>document.querySelector('.hands').getBoundingClientRect().bottom<=innerHeight));
   } else {
     assert.match(await text('result'),/Not sent/);
     await action('x+');
     assert.equal(await phase(),'ready');
     assert(Math.abs(moved-start)<.5);
   }
   await page.click('#historyBtn');
   assert.doesNotMatch(await page.innerText('#history'),/\p{Script=Han}/u);
   await page.click('#export');
   await page.waitForFunction(()=>document.querySelector('#saved').textContent.startsWith('Saved to logs/'));
   const saved=(await text('saved')).slice('Saved to '.length);
   assert(saved.startsWith('logs/'+info.session+'/screen-'));
   assert(JSON.parse(fs.readFileSync(saved)).events.length>1);
   await page.click('#dismiss');
   await page.keyboard.press('Escape');
   assert(await page.isDisabled('[data-action="x+"]'));
   assert(await page.isDisabled('[data-action="rz+"]'));
   if(mode!=='replay'){await page.click('#resetBtn');await ready();}
   else {await page.waitForTimeout(250);await page.reload();await ready();}
   assert.deepEqual(errors,[]);
   result[mode].exported=saved;
   result[mode].stopTest=true;
   await page.close();
  }
  console.log(result);
  fs.writeFileSync('evidence/browser.json', JSON.stringify(result,null,2)+'\n');
 } finally {await browser.close();}
})().catch(e=>{console.error(e); process.exitCode=1;});
