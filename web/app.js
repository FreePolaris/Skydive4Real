import {createFrontGuide} from './directions.js';
import {displayMessage, scenes} from './english.js';

const $ = id => document.getElementById(id);
const show = (id, text) => { $(id).textContent = text; };
const events = [];
let phase = 'loading', step = 5, mode, session, sim, socket, frame = 0, latched = false;
let generation = 0, count = 0, lastImage = 0, active = false;
let model, pose, guides;
let turnStep = 5, canTurn = false, angleZero;
const names = {sim:'UR5e simulation',panda:'Panda simulation', replay:'UR5e replay', observe:'UR5e read-only', supervised:'UR5e supervised', direct:'UR5e direct control'};
const buttons = ['x', 'y', 'z'];
const units = {open:'Open gripper',close:'Close gripper'};
const stamp = () => new Date().toLocaleTimeString('en-GB',{hour12:false});
function log(event, data = {}) {
  const entry = {time:new Date().toISOString(), event, ...data};
  events.push(entry);
  const item = document.createElement('li');
  item.textContent = stamp() + '  ·  ' + event;
  $('events').prepend(item);
  if (mode === 'sim' || mode === 'panda') {
    fetch('/api/sim',{method:'POST',headers:{'Content-Type':'application/json'},
      body:JSON.stringify(entry),keepalive:true}).then(r=>{
        if (!r.ok) throw Error();
      }).catch(()=>show('note','Logging failed. Export events from the action log.'));
  }
}
function state(value, msg) {
  phase = value;
  const status = {loading:'Loading',ready:'Ready',pending:'Pending approval',busy:'Running',
    paused:'Paused',checking:'Checking',stopped:'Locked'};
  show('status', status[value]);
  if(socket && ['paused','checking','stopped'].includes(value)) guides(null);
  $('status').dataset.phase = value;
  show('result',msg);
  $('result').title = msg;
  document.querySelectorAll('[data-action], #steps button, #turnSteps button, #task, #shuffle').forEach(b=>{
    b.disabled=value!=='ready' || (!canTurn && b.closest('.turn')!==null);
  });
  $('resetBtn').disabled = value==='busy' || !(sim || model);
  $('stop').disabled = value==='stopped';
}
function stop(reason = 'Stopped by operator', source = 'button') {
  if (latched) return;
  latched = true;
  generation++;
  if (sim) sim.manual.stop();
  model?.stop();
  if (socket?.readyState === 1) socket.send(JSON.stringify({stop:true,source}));
  state('stopped',reason);
  log(reason, {frame});
}
// Extract the twist about tool Z from conjugate(start) * current (xyzw).
// This also handles the two equivalent quaternion signs and +/-180 degree wrap.
function turnAngle(start,current) {
  const [a,b,c,d]=start, [x,y,z,w]=current;
  const rz=d*z-a*y+b*x-c*w, rw=d*w+a*x+b*y+c*z;
  if(Math.hypot(rz,rw)<1e-8) return NaN;
  return Math.atan2(2*rw*rz,rw*rw-rz*rz)*180/Math.PI;
}
function degrees(angle) {
  return Number.isFinite(angle) ? (Math.abs(angle)<.05?0:angle).toFixed(1)+'°' : '—';
}
function measure(xyz, grip, quat) {
  buttons.forEach((axis,i)=>show(axis,xyz[i].toFixed(1)));
  show('grip',mode==='panda' ? grip.toFixed(1)+' mm' : (grip*100).toFixed(1)+'%');
  if (!Array.isArray(quat) || quat.length!==4 || !quat.every(Number.isFinite)) return show('angle','—');
  angleZero ??= quat;
  show('angle',degrees(turnAngle(angleZero,quat)));
}
function stepButtons(id, sizes, selected, suffix, choose) {
  for (const n of sizes) {
    const b = document.createElement('button');
    b.textContent=n+suffix;
    b.setAttribute('aria-pressed', n===selected);
    b.onclick = ()=>{
      choose(n);
      for(const x of $(id).children) x.setAttribute('aria-pressed',x===b);
    };
    $(id).append(b);
  }
}
function build(info) {
  buttons.forEach((axis,i)=>{
    const pair = document.createElement('div');
    pair.className = 'pair';
    pair.style.setProperty('--axis', ['#ee781e','#1489bd','#315ad3'][i]);
    for(const sign of ['-','+']){
      const b = document.createElement('button');
      b.dataset.action=axis+sign;
      b.textContent=axis.toUpperCase()+' '+(sign==='-'?'−':'+');
      pair.append(b);
    }
    $('axes').append(pair);
  });
  const steps=info.translation_mm ?? [5,10];
  if(!steps.includes(step)) step=steps[0];
  stepButtons('steps',steps,step,'',n=>step=n);
  canTurn=Array.isArray(info.turn_degrees) && info.turn_degrees.length>0;
  if (canTurn) {
    if(!info.turn_degrees.includes(turnStep)) turnStep=info.turn_degrees[0];
    stepButtons('turnSteps',info.turn_degrees,turnStep,'°',n=>turnStep=n);
  } else {
    $('turnSteps').hidden=true;
    $('turnReason').hidden=false;
    show('turnReason',info.turn_degrees ? 'Unsupported TCP' : 'Unavailable');
  }
  document.querySelectorAll('[data-action]').forEach(b=>b.onclick=e=>{
    if (mode==='direct' && (e.detail>1 || document.hidden)) return;
    move(b.dataset.action);
  });
  $('stop').onclick = ()=>stop();
  document.addEventListener('keydown', e=>{
    if(e.key==='Escape') stop('Esc pressed','escape');
    if(mode==='direct' && e.repeat && (e.key==='Enter' || e.key===' ')) e.preventDefault();
  });
  $('aim').onclick = ()=>{
    $('reticle').hidden = !$('reticle').hidden;
    $('aim').setAttribute('aria-pressed',!$('reticle').hidden);
  };
  $('historyBtn').onclick = ()=>$('history').showModal();
  $('dismiss').onclick = ()=>$('history').close();
  $('export').onclick = async ()=>{
    try {
      const response=await fetch('/api/export',{method:'POST',headers:{'Content-Type':'application/json'},
        body:JSON.stringify(events)});
      if(!response.ok) throw Error();
      show('saved','Saved to '+(await response.json()).path);
    } catch {show('saved','Export failed. Check the log directory and file size.');}
  };
  state('loading','Waiting for both cameras');
}

function move(action) {
  if (phase!=='ready' || latched) return;
  if ((mode==='direct'||mode==='supervised') && document.hidden) return;
  const turn=action.startsWith('rz');
  if (turn && !canTurn) return;
  const label = units[action] || (turn ? 'Rz'+action[2]+' '+turnStep+'°' : action.toUpperCase()+' '+step+' mm');
  const cmd = {action, step:units[action]?0:turn?turnStep:step, frame, id:crypto.randomUUID()};
  if (model) return model.move(cmd,label);
  if (!sim) {
    if (!socket || socket.readyState!==1 || performance.now()-lastImage>600) {
      stop('Stale camera feed','stale'); return;
    }
    state('busy','Sending '+label);
    active = cmd.id;
    socket.send(JSON.stringify(cmd));
    log((mode==='direct'?'Direct command · ':mode==='supervised'?'Proposal · ':'Recorded click · ')+label,cmd);
    return;
  }
  state('busy',label);
  const token = generation;
  const before = sim.api.getState();
  try {
    if (units[action]) sim.api.setGripper(action==='close'?0:80);
    else if (turn) sim.api.moveEE([0,0,0,0,0,action==='rz+'?turnStep:-turnStep],'tool');
    else {
      const delta = [0,0,0,0,0,0];
      delta[buttons.indexOf(action[0])] = (action[1]==='+'?step:-step);
      sim.api.moveEE(delta,'world');
    }
    sim.view.draw(true);
    const after=sim.api.getState();
    count++;
    let result;
    if (units[action]) result=label+' · Opening '+after.gripperMm.toFixed(1)+' mm';
    else if (turn) result=label+' · Rotation '+degrees(turnAngle(before.tcp.quaternion,after.tcp.quaternion));
    else {
      const i=buttons.indexOf(action[0]);
      const change=after.tcp.positionMm[i]-before.tcp.positionMm[i];
      result=label+' · Displacement '+change.toFixed(1)+' mm';
    }
    log(result,{cmd,before,after});
    show('counter','STEP '+String(count).padStart(3,'0'));
    requestAnimationFrame(()=>requestAnimationFrame(()=>{
      if(token===generation) state('ready',result);
    }));
  } catch(e) {
    state('ready','Motion blocked · '+displayMessage(e.message));
    log('Not executed · '+label, {reason:e.message});
  }
}
async function workstation(){
  show('title','Building the robot and tabletop…');
  await loadScript('vendor/three.min');
  const {createWorkstation}=await import('/web/workstation.js');
  const view=await createWorkstation($('mainView'),$('wristView'),guides);
  const {scenes,initial,cameras}=view.data;
  let pipe, pending, layout={...initial}, queued, repaint;
  function paint(s){
    pose=s;
    view.paint(s);
    measure(s.xyz,s.grip,s.tcp_quat);
    show('counter','STEP '+String(count).padStart(3,'0'));
  }
  function cancel(){
    cancelAnimationFrame(repaint);
    queued=pending=null;
    const old=pipe;pipe=null;old?.close();
  }
  function issue(cmd,label){
    if(!pipe || pipe.readyState!==1)return stop('Simulation disconnected');
    pending={cmd,label,before:pose};
    state('busy',label);
    pipe.send(JSON.stringify(cmd));
  }
  function receive(event){
    if(event.target!==pipe || latched)return;
    const msg=JSON.parse(event.data);
    if(msg.type==='moving'){
      queued=msg.state;
      if(!repaint) repaint=requestAnimationFrame(()=>{
        repaint=0;
        if(queued && !latched) paint(queued);
      });
      return;
    }
    cancelAnimationFrame(repaint);repaint=0;queued=null;
    if(msg.type==='rejected'){
      if(!pending)return stop('Scene could not load. Reset and try again.');
      log('Motion blocked · '+pending.label,{reason:msg.reason});
      pending=null;state('ready','Motion blocked · '+displayMessage(msg.reason));
      return;
    }
    frame=msg.frame;
    if(msg.type==='scene'){
      count=0;angleZero=undefined;
      view.setObjects(msg.spec.objects);
      paint(msg.state);
      show('title',msg.spec.instruction);
      show('note','MuJoCo · Seed '+msg.spec.seed+' · Drag to orbit, scroll to zoom. Reset repeats the current layout.');
      $('shuffle').hidden=msg.spec.objects.length===0;
      log('Scene · '+msg.spec.title,layout);
      state('ready','Simulated cameras ready');
      return;
    }
    if(!pending || msg.id!==pending.cmd.id)return stop('Unexpected simulation update');
    count++;paint(msg.state);
    const {cmd,label,before}=pending;
    pending=null;
    const axis=buttons.indexOf(cmd.action[0]);
    let result=label;
    if(cmd.action.startsWith('rz')) result+=' · Rotation '+degrees(turnAngle(before.tcp_quat,pose.tcp_quat));
    else if(axis>=0) result+=' · Displacement '+(pose.xyz[axis]-before.xyz[axis]).toFixed(1)+' mm';
    else result+=' · Closure '+(100*pose.grip).toFixed(1)+'%';
    if(pose.pinched.length) result+=' · Both fingers in contact';
    log(result,{cmd,xyz:pose.xyz,grip:pose.grip,contacts:pose.pinched});
    state('ready',result);
  }
  function reset(){
    cancel();repaint=0;latched=false;
    state('loading','Preparing the simulation…');
    $('resetBtn').disabled=true;
    const channel=pipe=new WebSocket('ws://'+location.host+'/physics?'+new URLSearchParams({session}));
    channel.onopen=()=>{if(channel===pipe) channel.send(JSON.stringify({reset:layout}));};
    channel.onmessage=receive;
    channel.onclose=()=>{if(channel===pipe) stop('Simulation disconnected. Reset to reconnect.');};
  }
  model={move:issue,stop:cancel};
  for(const [id,name] of Object.entries(scenes)) $('task').add(new Option(name,id));
  $('task').value=layout.scene;
  $('center').hidden=$('resetBtn').hidden=$('task').hidden=false;
  $('center').onclick=view.resetView;
  $('task').onchange=()=>{layout={...initial,scene:$('task').value};reset();};
  $('resetBtn').onclick=reset;
  $('shuffle').onclick=()=>{
    layout={...layout,shuffle:true,seed:(layout.seed+1)%2147483648};reset();
  };
  show('gripCaption','Closure');show('handType','Robotiq 2F-85');
  for(const role of ['front','wrist']) show(role+'Name',cameras[role].matched?'SIM · CAL':'VIRTUAL');
  if(!latched)reset();else $('resetBtn').disabled=false;
}
function loadScript(file){
  return new Promise((resolve,reject)=>{
    const s=document.createElement('script');
    s.src='/panda/'+file+'.js';
    s.onload=resolve;
    s.onerror=()=>reject(Error('Missing simulation asset '+file));
    document.head.append(s);
  });
}
async function simulate(){
  show('title','Loading MuJoCo simulation…');
  show('note','Drag the front view to orbit. Scroll to zoom. Each click moves one step.');
  for(const file of ['vendor/three.min','assets/wood','assets/panda-assets','src/kinematics',
    'src/props','src/kitchen','src/scene','vendor/mujoco','src/robot-shapes','src/physics','src/simulation']) {
    await loadScript(file);
  }
  sim = window.createSimulation(await window.loadPhysicsEngine(), s=>{
    frame=s.revision; measure(s.tcp.positionMm,s.gripperMm,s.tcp.quaternion);
  });
  sim.view.setCameras(false,true);
  for(const s of sim.api.listScenes()) $('task').add(new Option(scenes[s.id].name,s.id));
  $('task').value='block';
  for (const id of ['center','resetBtn','task']) $(id).hidden=false;
  $('center').onclick=()=>sim.view.resetView();
  function reset(){
    generation++;
    latched=false;
    count=0;
    angleZero=undefined;
    const s=sim.api.selectScene($('task').value);
    show('title',scenes[s.sceneId].instruction);
    show('counter','STEP 000');
    sim.view.draw(true);
    state('ready','Both simulated cameras ready');
    log('Scene · '+scenes[s.sceneId].name,{scene:s.sceneId});
  }
  $('task').onchange=reset;
  $('resetBtn').onclick=reset;
  if (!latched) reset();
  else $('resetBtn').disabled=false;
}

function connect(info){
  const direct=mode==='direct', controlled=mode==='supervised'||direct, replay=mode==='replay';
  const resumable=controlled && info.visibility_pause===true;
  const cameraLabel=role=>(info.cameras?.[role] || role.toUpperCase()).replace(/^(Intel )?RealSense /i,'');
  show('frontName',cameraLabel('front'));
  show('wristName',cameraLabel('wrist'));
  const handType=info.gripper_model || 'Robotiq 2F-85';
  show('handType',handType);
  show('gripCaption','Closure');
  show('title',direct?'Live robot · Motion commands run immediately':controlled?'Each move requires approval in the operator terminal':
       replay?'Recorded footage · Clicks are logged only':'Live view · Clicks are logged only');
  show('note',controlled?'':replay?'Recorded footage · Looping at 5 Hz. Controls do not change the recording.':
       'Read-only view. Robot and gripper commands are disabled.');
  const canvases=[$('mainView'),$('wristView')];
  const url=new URL('/feed',location.href);
  url.protocol='ws:';
  if(direct) url.searchParams.set('direct',session);
  socket=new WebSocket(url);
  let previous='', newest=0, view=0, hidden=false, started=performance.now();
  function visibility(){
    if(latched || hidden===document.hidden) return;
    if(!resumable){if(document.hidden) stop('Console hidden');return;}
    if(socket.readyState!==1) return;
    hidden=document.hidden;
    view++;
    active=false;
    lastImage=0;
    started=performance.now();
    const msg=hidden?'Tab hidden · Control paused':'Checking the robot and both camera feeds';
    state(hidden?'paused':'checking',msg);
    log(msg,{frame,view});
    socket.send(JSON.stringify({visible:!hidden,view}));
  }
  if(controlled){
    socket.onopen=visibility;
    document.addEventListener('visibilitychange',visibility);
  }
  socket.onmessage=async ({data})=>{
    const incomingView=view;
    try {
      const pkt=JSON.parse(data);
      if(pkt.error) {stop(displayMessage(pkt.error));return;}
      if(pkt.result) pkt.result=displayMessage(pkt.result);
      if(pkt.phase==='stopped'){
        latched=true;
        state('stopped',pkt.result);
        if(previous!==pkt.result) log(pkt.result,{frame});
        previous=pkt.result;
      }
      if(resumable && (document.hidden || (!latched && (hidden || pkt.view!==view)))) return;
      if(pkt.status_only){
        // Discard any earlier image pair that is still decoding.
        newest=Math.max(newest,pkt.seq);
        if(!latched){
          active=false;
          if(previous!==pkt.result) log(pkt.result,{frame});
          previous=pkt.result;
          state(pkt.phase,pkt.result);
        }
        return;
      }
      const images=await Promise.all(pkt.images.map(async encoded=>{
        const img=new Image();img.src='data:image/jpeg;base64,'+encoded;await img.decode();return img;
      }));
      if (pkt.seq<=newest || incomingView!==view) return;
      newest=frame=pkt.seq;
      images.forEach((img,i)=>{
        const c=canvases[i];
        if(c.width!==img.width||c.height!==img.height){c.width=img.width;c.height=img.height;}
        c.getContext('2d').drawImage(img,0,0);
      });
      lastImage=performance.now();
      measure(pkt.xyz,pkt.grip,pkt.tcp_quat);
      if(!latched && pkt.phase!=='checking' && pkt.phase!=='paused') guides(pkt.directions);
      show('counter',replay?'FRAME '+(pkt.frames[0]+1)+' / '+pkt.total:
        'F '+pkt.frames[0]+' · W '+pkt.frames[1]+'  |  Δ '+pkt.skew_ms+' ms'+(controlled?'  |  Actions '+pkt.count:''));
      if (latched) return;
      if (!document.hidden && socket.readyState===1) socket.send(JSON.stringify({ack:frame}));
      if (active && pkt.reply!==active && pkt.phase!=='checking') return;
      active=false;
      if(previous!==pkt.result) log(pkt.result,{frame,xyz:pkt.xyz,tcp_quat:pkt.tcp_quat,grip:pkt.grip});
      previous=pkt.result;
      state(pkt.phase,pkt.result);
      if(controlled){
        show('handType',pkt.activated?handType:'Activation unconfirmed');
        if(!pkt.activated) document.querySelectorAll('.hands button').forEach(b=>b.disabled=true);
      }
    } catch(e){
      if(incomingView===view && !hidden) stop('Image decoding or communication failed','decode');
    }
  };
  socket.onclose=()=>stop('Disconnected or console already in use');
  setInterval(()=>{
    if(resumable && (hidden || document.hidden)) return;
    if(!latched && performance.now()-(lastImage||started)>(lastImage?1100:10000)) stop('Camera feed timed out','timeout');
  },250);
}

async function init(){
  const info=await (await fetch('/api/info')).json();
  ({mode,session}=info);
  $('mode').dataset.mode=mode;
  show('mode',names[mode]);
  if(mode==='supervised'||mode==='direct') $('mode').classList.add('real');
  if(mode==='direct'){
    $('mode').classList.add('direct');
    turnStep=2;
  }
  if(mode!=='panda') guides=createFrontGuide(mode==='sim');
  build(info);
  if(mode==='panda') await simulate();
  else if(mode==='sim') await workstation();
  else connect(info);
}
init().catch(e=>{
  show('title','Could not start the console');
  state('stopped',displayMessage(e.message));
  show('note','Use a desktop browser with WebGL 2 and WebAssembly support.');
  console.error(e);
});
