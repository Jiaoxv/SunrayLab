'use strict';
const T=THREE,V=(x=0,y=0,z=0)=>new T.Vector3(x,y,z),api=Vue;
let residence;
const frames=[],scene=new T.Scene(),camera=new T.PerspectiveCamera(44,1,.025,200);
camera.up.set(0,0,1);
let renderer,container,az=-2.77,el=.28,radius=19,center=V(1.6,6.5,4.2),dirty=true,follow=true,animationTime=0,lastTime=0;
let xyz=new Float32Array(0),rgb=new Float32Array(0),source=new Uint8Array(0),faces=new Uint32Array(0);
let cloud,mesh,lidar,path,robot,gauge;
const objects=new T.Group(),alerts=new T.Group(),route=new T.Group(),ruler=new T.Group();
scene.add(objects,alerts,route,ruler);
const arrows=new T.Group();scene.add(arrows)
function showVLA(vm){
 clear(arrows);dirty=true
 if(vm.panel!==4||!vm.vecV||!vm.frame.p)return
 for(let [delta,color] of [[vm.refV?.y,0xffb147],[vm.vecV,0x58fbdf]]){
  if(!delta)continue
  let direction=V(...delta),length=direction.length()
  if(length<.005)continue
  let arrow=new T.ArrowHelper(direction.normalize(),V(...vm.frame.p),length,color,Math.min(length*.4,.13),.065)
  for(const part of arrow.children){part.material.depthTest=false;part.renderOrder=50}
  arrows.add(arrow)
 }
}
function grow(arr,n){
 if(arr.length>=n)return arr;
 const next=new arr.constructor(Math.max(n,arr.length*2,65536));next.set(arr);return next
}
function append(buf){
 const len=new Uint32Array(buf,0,1)[0],h=JSON.parse(new TextDecoder().decode(new Uint8Array(buf,4,len)));
 const base=h.count-h.n,start=4+len;
 if(h.i!==frames.length || base!==(frames.at(-1)?.count||0))throw Error('关键帧顺序异常');
 xyz=grow(xyz,h.count*3);rgb=grow(rgb,h.count*3);source=grow(source,h.count);faces=grow(faces,h.faces*3);
 xyz.set(new Float32Array(buf,start,h.n*3),base*3);
 const col=new Uint8Array(buf,start+h.n*12,h.n*4);
 for(let i=0;i<h.n;i++){
  source[base+i]=col[4*i+3];
  for(let k=0;k<3;k++){let v=col[4*i+k]/255;rgb[(base+i)*3+k]=v<.04045?v/12.92:Math.pow((v+.055)/1.055,2.4)}
 }
 faces.set(new Uint32Array(buf,start+16*h.n,h.nf*3),(h.faces-h.nf)*3);
 frames.push(h)
}
function dispose(obj){
 obj.traverse(o=>{o.geometry?.dispose();o.material?.dispose()});
 obj.removeFromParent()
}
function clear(group){[...group.children].forEach(dispose)}
function segment(a,b,r,color,group){
 const d=b.clone().sub(a),o=new T.Mesh(new T.CylinderGeometry(r,r,d.length(),16),new T.MeshBasicMaterial({color}));
 o.position.copy(a).lerp(b,.5);o.quaternion.setFromUnitVectors(V(0,1,0),d.normalize());group.add(o);return o
}
function dot(p,r,color,group){
 let o=new T.Mesh(new T.SphereGeometry(r,16,10),new T.MeshBasicMaterial({color}));o.position.copy(p);group.add(o);return o
}
function craft(){
 const g=new T.Group();dot(V(),.16,0xd9fff6,g);
 for(const i of [-1,1])for(const j of [-1,1]){
  let a=V(i*.26,j*.26,0);segment(V(),a,.04,0x46e2c2,g);
  const ring=new T.Mesh(new T.TorusGeometry(.147,.024,8,28),new T.MeshBasicMaterial({color:0x50eacc}));
  ring.position.copy(a);g.add(ring)
 }
 segment(V(.1,0,.02),V(.45,0,.02),.045,0xffc65d,g);return g
}
function allocate(){
 if(mesh)for(let v of [mesh,cloud,lidar,path])dispose(v);
 const pos=new T.BufferAttribute(xyz,3),col=new T.BufferAttribute(rgb,3);
 function geom(){let g=new T.BufferGeometry();g.setAttribute('position',pos);g.setAttribute('color',col);return g}
 let g=geom();g.setIndex(new T.BufferAttribute(faces,1));
 mesh=new T.Mesh(g,new T.MeshBasicMaterial({vertexColors:true,side:T.DoubleSide,polygonOffset:true,polygonOffsetFactor:1,polygonOffsetUnits:1}));
 cloud=new T.Points(geom(),new T.PointsMaterial({size:.045,vertexColors:true}));
 let gl=geom(),ls=[],n=0;
 frames.forEach(h=>{for(;n<h.count;n++)if(source[n])ls.push(n);h.nl=ls.length});
 gl.setIndex(ls);lidar=new T.Points(gl,new T.PointsMaterial({size:.039,color:0x4cbade,opacity:.68,transparent:true,depthWrite:false}));
 path=new T.LineSegments(new T.BufferGeometry().setFromPoints(frames.flatMap((f,i)=>i&&f.leg===frames[i-1].leg?[V(...frames[i-1].p),V(...f.p)]:[V(...f.p),V(...f.p)])),new T.LineBasicMaterial({color:0x63ffda}));
 for(const v of [mesh,cloud,lidar,path])v.frustumCulled=false;
 scene.add(mesh,cloud,lidar);route.add(path);
}
function position(){
 camera.position.copy(center).addScaledVector(V(Math.cos(el)*Math.cos(az),Math.cos(el)*Math.sin(az),Math.sin(el)),radius);
 camera.lookAt(center);camera.updateMatrixWorld();dirty=true
}
function mouse(vm){
 const c=renderer.domElement;let drag;
 c.oncontextmenu=e=>e.preventDefault();
 c.onpointerdown=e=>{c.setPointerCapture(e.pointerId);drag=[e.clientX,e.clientY,e.button,0]};
 c.onpointermove=e=>{
  if(!drag)return;
  let dx=e.clientX-drag[0],dy=e.clientY-drag[1];drag[0]=e.clientX;drag[1]=e.clientY;drag[3]+=Math.abs(dx)+Math.abs(dy);
  if(drag[2]===0&&!e.shiftKey){
   az-=dx*.007;el=T.MathUtils.clamp(el+dy*.007,-1.48,1.56)
  }else{
   const s=radius*.82/c.clientHeight;
   center.addScaledVector(V().setFromMatrixColumn(camera.matrixWorld,0),-dx*s).addScaledVector(V().setFromMatrixColumn(camera.matrixWorld,1),dy*s)
  }
  position()
 };
 c.onpointerup=e=>{
  if(drag&&drag[3]<5&&vm.measuring&&mesh){
   const r=c.getBoundingClientRect(),ray=new T.Raycaster();
   ray.params.Points.threshold=.055;
   ray.setFromCamera({x:(e.clientX-r.left)*2/r.width-1,y:1-(e.clientY-r.top)*2/r.height},camera);
   const hits=ray.intersectObjects(vm.mode===0?[mesh]:vm.mode===1?[cloud]:objects.children.filter(o=>o.visible),false);
   if(hits.length){
    const p=hits[0].point;
    if(!gauge){clear(ruler);gauge=p;vm.message='请选择第二点'}
    else{segment(p,gauge,.018,0xffe063,ruler);vm.message='两点距离　'+p.distanceTo(gauge).toFixed(3)+' m';gauge=null}
    dot(p,.057,0xffe063,ruler);dirty=true
   }
  }drag=null
 };
 c.onwheel=e=>{e.preventDefault();radius=T.MathUtils.clamp(radius*Math.exp(e.deltaY*.001),.6,90);position()}
}
function initialize(vm){
 container=vm.$refs.view;renderer=new T.WebGLRenderer({antialias:true,alpha:true,preserveDrawingBuffer:true});
 renderer.setPixelRatio(Math.min(devicePixelRatio,1.65));container.prepend(renderer.domElement);
 const grid=new T.GridHelper(54,54,0x31516a,0x273e50);grid.rotation.x=Math.PI/2;grid.position.z=-.09;scene.add(grid);
 robot=craft();route.add(robot);robot.visible=false;
 new ResizeObserver(()=>{let w=container.clientWidth,h=container.clientHeight;renderer.setSize(w,h);camera.aspect=w/h;camera.updateProjectionMatrix();position()}).observe(container);
 mouse(vm);vm.reset();
 function render(now){
  if(vm.playing){
   animationTime+=Math.min(.2,(now-lastTime)/1000)*vm.speed;
   let k=vm.idx;while(k+1<frames.length&&frames[k+1].t<=animationTime)k++;
   if(k!==vm.idx){vm.idx=k;vm.refresh()}
   if(k===frames.length-1)vm.playing=false
  }
  if(dirty){renderer.render(scene,camera);dirty=false}
  lastTime=now;requestAnimationFrame(render)
 }
 requestAnimationFrame(render)
}
function visibleSegments(segments,t){
 const out=[];
 for(const g of segments||[]){
  if(g.t>t)continue;
  if(!g.observed){out.push(g);continue}
  const d=V(...g.b).sub(V(...g.a)).normalize(),start=V(...g.a);
  let left=null,last=null;
  function emit(){
   if(left!==null&&last-left>.14)out.push({...g,a:start.clone().addScaledVector(d,left).toArray(),b:start.clone().addScaledVector(d,last).toArray()});
   left=null
  }
  for(const [offset,stamp] of g.observed){
   if(stamp>t)continue;
   if(last!==null&&offset-last>.11)emit();
   if(left===null)left=offset;
   last=offset
  }
  emit()
 }
 return out
}
function deliver(vm){
 if(!frames.length)return;
 allocate();vm.count=frames.length;
 if(follow)vm.idx=frames.length-1;
 vm.refresh();api.nextTick(()=>{vm.$refs.scrub.value=vm.idx})
}
async function connect(vm){
 if(window.archive){
  vm.meta=window.meta;
  const chunk=Uint8Array.from(atob(window.archive),s=>s.charCodeAt(0));window.archive=null;
  const stream=new Blob([chunk]).stream().pipeThrough(new DecompressionStream('gzip'));
  const a=await new Response(stream).arrayBuffer();
  for(let i=0;i<a.byteLength;){
   let n=new DataView(a,i,4).getUint32(0,true);i+=4;append(a.slice(i,i+n));i+=n
  }
  deliver(vm);vm.reset();if(vm.meta.vlaRef){vm.panel=4;vm.vlaJump('沿管巡检')}return
 }
 let ws=new WebSocket('ws://'+location.host+'/frames'),pending=false;
 ws.binaryType='arraybuffer';
 ws.onmessage=e=>{
  if(typeof e.data==='string'){
   vm.meta=JSON.parse(e.data);if(vm.meta.error)vm.error=vm.meta.error;
   if(vm.meta.done){deliver(vm);vm.reset()}else vm.refresh();return
  }
  append(e.data);
  if(!pending){pending=true;setTimeout(()=>{pending=false;deliver(vm)},360)}
 };
 ws.onclose=()=>{if(!vm.meta.done)vm.error='地面站数据流中断，已保留最后一帧'}
}
function download(name,parts){
 const a=document.createElement('a');a.download=name;a.href=URL.createObjectURL(new Blob(parts,{type:'application/octet-stream'}));a.click();setTimeout(()=>URL.revokeObjectURL(a.href),2000)
}
function saveFrame(kind,f){
 const n=f.count,m=f.faces*3,bb=[Infinity,Infinity,Infinity],top=bb.map(x=>-x);
 if(kind==='ply'){
  const raw=new ArrayBuffer(n*16),v=new DataView(raw);
  for(let i=0;i<n;i++){for(let k=0;k<3;k++){
   v.setFloat32(i*16+k*4,xyz[i*3+k],true);
   v.setUint8(i*16+12+k,Math.round(255*T.MathUtils.clamp(rgb[i*3+k]<=.0031308?rgb[i*3+k]*12.92:1.055*Math.pow(rgb[i*3+k],1/2.4)-.055,0,1)))
  }v.setUint8(i*16+15,source[i])}
  download('Survey-'+f.i+'.ply',['ply\nformat binary_little_endian 1.0\nelement vertex '+n+'\nproperty float x\nproperty float y\nproperty float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nproperty uchar sensor\nend_header\n',raw]);return
 }
 if(!m)return;
 const pos=new Float32Array(3*n),idx=faces.subarray(0,m);
 for(let i=0;i<n;i++){
  let j=i*3;pos[j]=xyz[j];pos[j+1]=xyz[j+2];pos[j+2]=-xyz[j+1];
  for(let k=0;k<3;k++){bb[k]=Math.min(bb[k],pos[j+k]);top[k]=Math.max(top[k],pos[j+k])}
 }
 let b=12*n,bl=b*2+m*4;
 const obj={asset:{version:'2.0'},scene:0,scenes:[{nodes:[0]}],nodes:[{mesh:0}],meshes:[{primitives:[{attributes:{POSITION:0,COLOR_0:1},indices:2,material:0}]}],materials:[{doubleSided:true,pbrMetallicRoughness:{metallicFactor:0}}],buffers:[{byteLength:bl}],bufferViews:[0,1,2].map(k=>({buffer:0,byteOffset:k*b,byteLength:k===2?m*4:b})),accessors:[{bufferView:0,componentType:5126,type:'VEC3',count:n,min:bb,max:top},{bufferView:1,componentType:5126,type:'VEC3',count:n},{bufferView:2,componentType:5125,type:'SCALAR',count:m}]};
 let s=JSON.stringify(obj);while(s.length%4)s+=' ';
 download('Survey-'+f.i+'.glb',[new Uint32Array([0x46546c67,2,28+s.length+bl,s.length,0x4e4f534a]),s,new Uint32Array([bl,0x004e4942]),pos,rgb.subarray(0,n*3),idx])
}
api.createApp({
 data:()=>({modes:window.reference?['彩色网格','融合点云','管线','纹理参考']:['彩色网格','融合点云','管线'],canClassify:location.protocol==='http:',vlaCmd:'',panel:0,lab:window.lab||null,prediction:'',meta:{},offline:!!window.archive,idx:0,count:0,frame:{},segments:[],hits:[],visible:[true,true,true,false],layers:['航迹','管段','异常点','雷达'],mode:0,playing:false,speed:4,error:'',message:'',measuring:false}),
 watch:{panel(){showVLA(this)},vlaCmd(){showVLA(this)}},
 computed:{
  refV(){return this.meta.vlaRef?.[this.idx]},
  vecV(){return this.frame.vla?.[this.vlaCmd||this.refV?.cmd]},
  heading(){let [x,y,z,w]=this.frame.q||[0,0,0,1];return (Math.round(90-Math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))*180/Math.PI)+360)%360},
  scans(){return (this.meta.scans||[]).filter(x=>x.t<=this.frame.t)},
  level(){let a=this.meta.signal||[],i=a.length-1;while(i>=0&&a[i][0]>this.frame.t)i--;return a[i]?.[1]||0},
  maxTime(){return this.meta.signal?.at(-1)?.[0]||1},
  plot(){let a=this.meta.signal||[],max=Math.max(.04,...a.map(p=>p[1]));return a.map(([t,v])=>[300*t/this.maxTime,63-59*v/max].join(',')).join(' ')},
  status(){return this.error?'连接异常':this.meta.complete&&!this.meta.success?(this.meta.side==='blind'?'未通过验收 · 回放':'任务中止 · 回放'):this.offline?'离线回放':this.meta.complete?'任务已结束':'实时接收'},
  side(){let s=this.meta.side||'local';return {name:({blind:'未知管网闭环搜索',west:'西墙立管巡检',east:'东墙立管巡检',north:'北侧连接管巡检',adaptive:'分层巡检与异常回访',loop:'单架次连续巡检',multi:'居民楼联合建图'})[s]||'局部三维建图',en:s.toUpperCase()}},
  vertical(){return this.segments.filter(g=>g.axis==='z').length},
  duration(){return this.count?frames[this.count-1].t:0}
 },
 methods:{
  vlaJump(cmd){
    const ids=Object.keys(this.meta.vlaRef).filter(i=>this.meta.vlaRef[i].cmd===cmd);
    if(!ids.length)return;
    this.vlaCmd='';this.seek({target:{value:ids[Math.floor(ids.length*.5)]}});
    this.focus(this.frame.p);radius=8;el=.48;az=1.04;position()
  },
  async classify(e){
   try{
    const file=e.target.files[0];if(!file)return;
    const im=await createImageBitmap(file),ctx=this.$refs.sample.getContext('2d');
    ctx.drawImage(im,0,0,80,48);im.close();
    const body=new Uint8Array(ctx.getImageData(0,0,80,48).data.filter((v,i)=>i%4!==3));
    const res=await fetch('/component',{method:'POST',body});if(!res.ok)throw Error();
    this.prediction='实验预测　'+(await res.json()).label;
   }catch{this.prediction='无法试算，请检查图片及本机服务'}
  },
  fmt(x){return x==null?'—':x.toLocaleString('en-US')},num(x){return x==null?'—':x.toFixed(2)},
  clock(v){let t=Math.max(0,Math.round((v||0)-(frames[0]?.t||0)));return [Math.floor(t/60),t%60].map(k=>('0'+k).slice(-2)).join(':')},
  reset(k=0){
   const north=this.meta.side==='north',half=north?7:6.5;
   center.set(1.65,half,north?2.45:4.25);
   az=k===0?-2.79:-Math.PI;el=k===2?1.565:k===1?0:.24;
   radius=Math.max(north?16:17,(2*half+6)*1.58/(container.clientWidth/container.clientHeight));
   if(['loop','multi','adaptive'].includes(this.meta.side)){
    if(this.meta.automatic||['loop','adaptive'].includes(this.meta.side))center.set(14,9,4);else center.set(10.74,2.5,4);radius=Math.max(39,52*container.clientHeight/container.clientWidth);
    az=k===0?2.38:k===1?Math.PI:Math.PI/2;el=k===2?1.56:k===0?.55:.015
   }
   if(this.meta.side==='blind'&&this.meta.bounds){
    const [x,y,r]=this.meta.bounds;
    center.set(x,y,2.3);radius=r*Math.max(1,1.3*container.clientHeight/container.clientWidth);
    az=k===0?2.38:k===1?Math.PI:Math.PI/2;el=k===2?1.56:k===0?.68:.015
   }
   position()
  },
  focus(p){center.set(...p);radius=4.5;el=.18;az=-2.85;position()},
  setMode(k){this.mode=k;if(k>=2)this.visible[1]=true;this.refresh()},
  measure(){this.measuring=!this.measuring;this.message=this.measuring?'请在模型表面选择两点':'';gauge=null;clear(ruler);dirty=true},
  refresh(){
   if(!this.count)return;
   const f=frames[this.idx];this.frame=f;showVLA(this);
   mesh.geometry.setDrawRange(0,f.faces*3);cloud.geometry.setDrawRange(0,f.count);lidar.geometry.setDrawRange(0,f.nl);
   mesh.visible=this.mode===0;cloud.visible=this.mode===1;lidar.visible=this.visible[3]&&this.mode!==1;
   if(window.reference&&!residence){
    const g=window.reference,geo=new T.BufferGeometry();
    geo.setAttribute('position',new T.Float32BufferAttribute(g.xyz,3));
    geo.setAttribute('uv',new T.Float32BufferAttribute(g.uv,2));geo.setIndex(g.indices);
    const map=new T.TextureLoader().load(g.image,()=>dirty=true);
    map.flipY=false;map.colorSpace=T.SRGBColorSpace;map.wrapS=map.wrapT=T.RepeatWrapping;
    residence=new T.Mesh(geo,new T.MeshBasicMaterial({map,side:T.DoubleSide}));scene.add(residence)
   }
   if(residence)residence.visible=this.mode===3;
   robot.visible=true;robot.position.set(...f.p);robot.quaternion.set(...f.q);
   path.geometry.setDrawRange(0,2*(this.idx+1));route.visible=this.visible[0];
   clear(objects);clear(alerts);
   this.segments=visibleSegments(this.meta.segments,f.t);
   for(let g of this.segments){
    const a=V(...g.a),b=V(...g.b);
    segment(a,b,g.r+.014,g.axis==="x"&&this.meta.side!=='loop'?0x32c9ff:0xffb136,objects);dot(a,g.r+.018,0xffdb78,objects);dot(b,g.r+.018,0xffdb78,objects)
   }
   this.hits=this.meta.gases?this.meta.gases.filter(g=>g.t<=f.t).flatMap(g=>g.points):f.t>=this.meta.gasT?this.meta.points||[]:[];
   for(let p of this.hits){
    let v=V(...p);dot(v,.136,0xff544b,alerts);
    let marker=new T.Mesh(new T.TorusGeometry(.23,.03,12,36),new T.MeshBasicMaterial({color:0xff7766}));
    marker.rotation.y=Math.PI/2;marker.position.copy(v);alerts.add(marker)
   }
   objects.visible=this.visible[1];alerts.visible=this.visible[2];dirty=true
  },
  plotJump(e){const b=e.currentTarget.getBoundingClientRect();this.jump((e.clientX-b.left)*this.maxTime/b.width)},
  jump(t){
   if(!this.count)return;
   const i=frames.findIndex(f=>f.t>=t);
   this.seek({target:{value:i<0?this.count-1:i}})
  },
  seek(e){follow=false;this.playing=false;this.idx=+e.target.value;this.refresh()},
  play(){if(!this.count)return;follow=false;if(!this.playing&&this.idx===this.count-1){this.idx=0;this.refresh()}animationTime=frames[this.idx].t;this.playing=!this.playing},
  end(){follow=true;this.idx=Math.max(0,this.count-1);this.playing=false;this.refresh()},
  exportMap(k){if(this.count)saveFrame(k,this.frame)}
 },
 mounted(){if(!this.offline)fetch('/defect.json').then(r=>r.json()).then(d=>this.lab=d).catch(()=>{});try{initialize(this);connect(this).catch(e=>{this.error='加载失败 · '+e.message;console.error(e)})}catch(e){this.error=e.message}}
}).mount('#app');
