// Display only. Python supplies all object and robot transforms. The two virtual cameras have no hardware connection.
export async function createWorkstation(front, wrist, guides) {
  const T=window.THREE;
  const data=await (await fetch('/api/model')).json();
  const scene=new T.Scene();
  scene.background=new T.Color(0xe5edf5);
  const world=new T.Group();
  scene.add(world);
  const v=(x,y,z)=>new T.Vector3(x,y,z);
  const mat=m=>new T.Matrix4().set(...m.flat());
  const ray=new T.DirectionalLight(0xfff4de,2);
  ray.position.set(.35,-.6,1.75);
  ray.castShadow=true;
  Object.assign(ray.shadow.camera,{left:-1,right:1,top:1,bottom:-1,near:.05,far:5});
  ray.shadow.mapSize.set(1024,1024);
  ray.shadow.bias=-.0003;
  scene.add(ray);
  const sky=new T.HemisphereLight(0xffffff,0x8698a3,2.2);
  sky.position.set(0,0,1);
  scene.add(sky);
  function shape(parent,geometry,color,at=[0,0,0],metal=.08){
    const mesh=new T.Mesh(geometry,new T.MeshStandardMaterial({color,metalness:metal,roughness:.64}));
    mesh.castShadow=true; mesh.receiveShadow=true;
    mesh.position.set(...at); parent.add(mesh);
    return mesh;
  }
  const box=(parent,size,color,at)=>shape(parent,new T.BoxGeometry(...size),color,at);
  const disc=(parent,r,h,color,at)=>{
    const n=shape(parent,new T.CylinderGeometry(r,r,h,48),color,at);
    n.rotation.x=Math.PI/2;
    return n;
  };
  const parts={};
  for (const [link,model] of Object.entries(data.geometry)){
    const g=new T.BufferGeometry();
    g.setAttribute('position',new T.Float32BufferAttribute(model.v,3));
    g.setIndex(model.f);g.computeVertexNormals();
    const obj=new T.Group();world.add(obj);
    const color=link.includes('finger')?0x253843:link.includes('base')?0x4b6267:
      ['shoulder_link','wrist_1_link','wrist_2_link'].includes(link)?0x69abce:0xc8d4da;
    const surface=shape(obj,g,color,[0,0,0],.32);
    surface.applyMatrix4(mat(model.offset));
    parts[link]=obj;
  }
  const tool=parts.tool0=new T.Group();
  world.add(tool);
  disc(tool,.037,.021,0x202d31,[0,0,.01]);
  disc(tool,.033,.070,0x536572,[0,0,.056]);
  disc(tool,.034,.008,0x2767da,[0,0,.089]);
  box(tool,[.036,.095,.048],0x202d31,[0,0,.118]);
  for(const sign of [-1,1]){
    box(tool,[.022,.024,.023],0x60717b,[0,sign*.039,.132]);
  }
  const [width,depth]=data.table;
  box(world,[width,depth,.048],0xb89169,[0,-.345,-.026]);
  box(world,[width,depth,.002],0xe5c6a1,[0,-.345,-.001]);
  box(world,[.76,.5,.001],0x2c5676,[0,-.455,-.0004]);
  const grid=new T.GridHelper(1,32,0x82acc4,0x86b3ce);
  grid.scale.set(.76,1,.50); grid.rotation.x=Math.PI/2;
  grid.position.set(0,-.455,.0003); grid.material.transparent=true;
  grid.material.opacity=.32; world.add(grid);
  const objects=new Map();
  function setObjects(descriptions){
    for(const group of objects.values()){
      group.traverse(n=>{n.geometry?.dispose();n.material?.dispose();});
      world.remove(group);
    }
    objects.clear();
    for(const {name,parts} of descriptions){
      const group=new T.Group();
      objects.set(name,group);world.add(group);
      for(const part of parts){
        const [x,y,z]=part.size;
        let node;
        if(part.kind==='box') node=box(group,[2*x,2*y,2*z],part.color,part.pos);
        else if(part.kind==='cylinder') node=disc(group,x,2*y,part.color,part.pos);
        else {
          node=shape(group,new T.SphereGeometry(1,24,16),part.color,part.pos);
          node.scale.set(x,y,z);
        }
        if(part.angle) node.rotation.z=part.angle;
      }
    }
  }
  const baseAxes=[v(1,0,0),v(0,1,0),v(0,0,1)];
  const axisOrigin=v(-.13,-.04,0);
  baseAxes.forEach((dir,i)=>{
    const arrow=new T.ArrowHelper(dir,axisOrigin,.09,[0xee781e,0x1489bd,0x315ad3][i],.023,.013);
    arrow.traverse(node=>node.layers.set(1));
    world.add(arrow);
  });
  const views=[front,wrist].map((canvas,i)=>{
    const renderer=new T.WebGLRenderer({canvas,antialias:true,preserveDrawingBuffer:true});
    renderer.setPixelRatio(Math.min(devicePixelRatio,1.6));
    renderer.shadowMap.enabled=true;
    renderer.shadowMap.type=T.PCFSoftShadowMap;
    const camera=new T.PerspectiveCamera(data.cameras[i?"wrist":"front"].fov,1,.005,8);
    if(i===0) camera.layers.enable(1); // Base axes belong to the front camera only.
    camera.up.set(0,0,1);
    return {canvas,renderer,camera};
  });
  const frontPose=mat(data.cameras.front.pose), wristPose=mat(data.cameras.wrist.pose);
  const target=v(.005,-.355,.295);
  let angle, height, radius, tcp, tcpPose, orbit=false;
  function projectedAxes(camera){
    // Three.js looks down -Z with +Y up. Convert to optical coordinates.
    const view=camera.matrixWorldInverse;
    const p=tcp.clone().applyMatrix4(view);
    const screen=p.clone().applyMatrix4(camera.projectionMatrix);
    if(p.z>=0 || Math.max(Math.abs(screen.x),Math.abs(screen.y),Math.abs(screen.z))>1) return null;
    return baseAxes.map(axis=>{
      const d=axis.clone().transformDirection(view);
      return [d.x-p.x*d.z/p.z, -d.y+p.y*d.z/p.z, -d.z];
    });
  }
  function draw(){
    if(!tcpPose)return;
    const eye=views[0].camera;
    if(orbit) {
      eye.position.copy(target).add(v(Math.cos(angle)*radius,Math.sin(angle)*radius,height));
      eye.lookAt(target);
    }else frontPose.decompose(eye.position,eye.quaternion,eye.scale);
    world.updateMatrixWorld(true);
    const cam=views[1].camera;
    tcpPose.clone().multiply(wristPose).decompose(cam.position,cam.quaternion,cam.scale);
    for(const {renderer,canvas,camera} of views){
      const {clientWidth:w,clientHeight:h}=canvas;
      if(!w||!h)continue;
      camera.aspect=w/h; camera.updateProjectionMatrix();
      renderer.setSize(w,h,false);
      renderer.render(scene,camera);
    }
    if(tcp) guides({front:projectedAxes(eye)});
  }
  function resetView(){
    orbit=false;
    const offset=v().setFromMatrixPosition(frontPose).sub(target);
    angle=Math.atan2(offset.y,offset.x);height=offset.z;radius=Math.hypot(offset.x,offset.y);
    draw();
  }
  let drag;
  front.style.cursor='grab';
  front.onpointerdown=e=>{drag=[e.clientX,e.clientY];front.setPointerCapture(e.pointerId);};
  front.onpointermove=e=>{
    if(!drag)return;
    orbit=true;angle-=(e.clientX-drag[0])*.009;
    height=T.MathUtils.clamp(height+(e.clientY-drag[1])*.004,.015,1.5);
    drag=[e.clientX,e.clientY];draw();
  };
  front.onlostpointercapture=()=>drag=null;
  front.onwheel=e=>{e.preventDefault();orbit=true;radius=T.MathUtils.clamp(radius+e.deltaY*.001,.63,2.2);draw();};
  new ResizeObserver(draw).observe(front);
  function paint(s){
    for(const [name,node] of Object.entries(parts)){
      node.matrixAutoUpdate=false; node.matrix.copy(mat(s.poses[name]));node.matrixWorldNeedsUpdate=true;
    }
    tcp=v(...s.xyz).multiplyScalar(.001);
    tcpPose=mat(s.poses.tcp_link);
    for(const [name,node] of objects){
      node.matrixAutoUpdate=false;node.matrix.copy(mat(s.objects[name]));node.matrixWorldNeedsUpdate=true;
    }
    draw();
  }
  resetView();
  return {data,paint,resetView,setObjects};
}
