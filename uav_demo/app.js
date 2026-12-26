const $=id=>document.getElementById(id),T=THREE,host=$('scene'),r=new T.WebGLRenderer({antialias:true}),world=new T.Scene(),camera=new T.PerspectiveCamera(42,1,.05,120),down=new T.PerspectiveCamera(90,1,.03,30)
host.append(r.domElement);r.setPixelRatio(Math.min(devicePixelRatio,1.6))
world.background=new T.Color(0xa5c5cb)
world.fog=new T.Fog(0xa5c5cb,18,55)
world.add(new T.HemisphereLight(0xdcefff,0x87969d,1.6))
const sun=new T.DirectionalLight(0xffefcb,2.2);sun.position.set(6,10,4);world.add(sun)
const vec=(...p)=>new T.Vector3(...p)
function mesh(geo,color,x,y,z,parent=world,flat=false){
 let m=new T.Mesh(geo,flat?new T.MeshBasicMaterial({color}):new T.MeshStandardMaterial({color,roughness:.69}))
 parent.add(m);m.position.set(x,y,z);return m
}
function box(w,h,d,c,...p){return mesh(new T.BoxGeometry(w,h,d),c,...p)}
function cyl(a,h,c,...p){return mesh(new T.CylinderGeometry(a,a,h,32),c,...p)}
box(100,.2,100,0x263942,0,-.11,0)
world.add(new T.GridHelper(32,32,0x68848b,0x41555e))
for(let j=-5;j<=5;j++){
 let h=1+((j+6)*37%8)*.55
 box(2.75,h,3,0x465863,j*3,h/2,-10)
 box(2.8,.16,3.1,0x718390,j*3,h,-10)
 for(let i=0;i<4;i++)box(.41,.34,.08,0x243f50,j*3+i*.63-.95,h-.61,-8.49)
}
for(let x of [-8,8])for(let z of [-4,0,4]){
 cyl(1.42,2.6,0x657882,x,1.3,z);cyl(1.45,.13,0x2b4a54,x,2.4,z)
 cyl(1.45,.14,0x8496a0,x,2.65,z);cyl(.35,.32,0x334855,x,2.86,z)
}
const marks=[[-2,-2,0xff1f2e],[2,-2,0x146eff],[1,2,0xffd60a]]
function pipe(a,b){
 let start=vec(a[0],.23,a[1]),end=vec(b[0],.23,b[1]),v=end.clone().sub(start)
 for(let i=0;i<11;i++){
 let p=start.clone().lerp(end,i/10)
 cyl(.165,.062,0x26343d,...p.toArray()).quaternion.setFromUnitVectors(vec(0,1,0),v.clone().normalize())
 if(i%3===1)box(.34,.22,.34,0x384653,p.x,.11,p.z)
 }
 cyl(.13,v.length(),0x5c7179,...start.lerp(end,.5).toArray()).quaternion.setFromUnitVectors(vec(0,1,0),v.normalize())
}
pipe([-6,-2],marks[0]);pipe(marks[0],marks[1]);pipe(marks[1],marks[2]);pipe(marks[2],[.1,6])
for(let [x,z,c] of marks){
 cyl(.56,.4,0x20313b,x,.21,z);cyl(.46,.04,0x798b92,x,.42,z);cyl(.375,.025,c,x,.46,z,world,true)
}
cyl(.93,.04,0x132734,0,.02,0)
for(let x of [-.23,.23])box(.1,.01,.74,0x71848a,x,.047,0)
box(.46,.01,.1,0x71848a,0,.048,0)
const drone=new T.Group();world.add(drone)
box(.49,.22,.72,0xe1e9eb,0,0,0,drone);box(.39,.08,.52,0x3b5262,0,.14,.03,drone)
box(.19,.18,.17,0x101f26,0,-.1,-.35,drone)
const rotors=[]
for(let a of [-1,1])for(let b of [-1,1]){
 let arm=box(.82,.075,.085,0x162532,a*.28,0,b*.25,drone);arm.rotation.y=-a*b*.73
 cyl(.1,.14,0x1a2b36,a*.55,.05,b*.5,drone)
 cyl(.063,.12,b<0?0x12edc2:0xff5738,a*.55,-.064,b*.5,drone,true)
 rotors.push(box(.86,.025,.081,0x263d49,a*.55,.14,b*.5,drone))
}
let shadow=cyl(.52,.01,0x0d1d22,0,.06,0)
shadow.material.transparent=true;shadow.material.opacity=.43
const trail=new T.Line(new T.BufferGeometry(),new T.LineBasicMaterial({color:0x68ffe1}));world.add(trail)
let points=[],yaw=.55,topView=false,dist=13.4
new ResizeObserver(()=>{let w=host.clientWidth,h=host.clientHeight;r.setSize(w,h);camera.aspect=w/h;camera.updateProjectionMatrix()}).observe(host)
host.onpointerdown=e=>host.setPointerCapture(e.pointerId)
host.onpointermove=e=>{if(host.hasPointerCapture(e.pointerId))yaw-=e.movementX*.008}
host.onwheel=e=>{e.preventDefault();dist=T.MathUtils.clamp(dist+e.deltaY*.008,7,23)}
$('views').onclick=()=>{topView=!topView;$('views').textContent=topView?'切换斜视':'切换俯视'}
const rt=new T.WebGLRenderTarget(65,65),buf=new Uint8Array(65*65*4),ctx=$('cam').getContext('2d'),im=ctx.createImageData(65,65)
rt.texture.colorSpace=T.SRGBColorSpace
const [W,B,V,C]=policy
const names='红蓝黄'
function score(r,g,b,k){
 let s=C[0]
 for(let j=0;j<B.length;j++){let w=W[j];s+=V[0][j]*Math.max(0,B[j]+w[0]*r+w[1]*g+w[2]*b+w[3+k])}
 return s
}
function sense(k){
 drone.visible=shadow.visible=trail.visible=false
 down.position.copy(p);down.up.set(0,0,-1);down.lookAt(p.x,-1,p.z)
 r.setRenderTarget(rt);r.render(world,down);r.readRenderTargetPixels(rt,0,0,65,65,buf);r.setRenderTarget(null)
 drone.visible=shadow.visible=trail.visible=true
 let x=0,y=0,n=0,peak=8
 for(let i=0;i<65;i++){
 im.data.set(buf.subarray(260*i,260*(i+1)),260*(64-i))
 if(k>=0)for(let j=0;j<65;j++){
 let l=4*(65*i+j)
 let value=score(buf[l]/255,buf[l+1]/255,buf[l+2]/255,k);if(value>peak+.001){peak=value;x=y=n=0}if(value>=peak-.001){x+=j-32;y+=32-i;n++}
 }}
 ctx.putImageData(im,0,0)
 ctx.strokeStyle='#fff';ctx.strokeRect(30.5,30.5,4,4)
 if(!n)return null
 ctx.strokeStyle='#64ffbf';ctx.strokeRect(27+x/n,27+y/n,10,10)
 return vec(x/n,0,y/n).multiplyScalar((p.y-.47)/32.5)
}
let p=vec(0,.24,0),goal=p.clone(),v=vec(),queue=[],mode='待命',playing=false,t=0,idx=0,elapsed=0
function hold(label='悬停'){
 playing=false;queue=[];goal.copy(p);v.set(0,0,0);mode=label
}
function clearPath(){points=[];trail.geometry.dispose();trail.geometry=new T.BufferGeometry()}
function reset(){p.set(0,.24,0);hold('待命');clearPath();$('msg').textContent='已复位，可以重新起飞。'}
$('reset').onclick=reset
$('stop').onclick=()=>{hold();$('msg').textContent='已停止执行任务。'}
function run(text){
 text=text.trim()
 if(playing)reset()
 if(/不要|别|取消|停止|^悬停$/.test(text)){$('stop').click();return}
 const colors=[...text].filter(c=>names.includes(c))
 let tasks=[]
 if(colors.length)tasks=colors
 else if(/巡检|巡查|巡视/.test(text))tasks=['黄','蓝','红']
 else if(/异常/.test(text))tasks=['红']
 else if(/起飞/.test(text))tasks=['起飞']
 if(/返航|回家/.test(text))tasks.push('返航','降落')
 else if(/降落/.test(text))tasks.push('降落')
 if(!tasks.length){hold();$('msg').textContent='未识别指令，已保持位置。试试“先去蓝标再去黄标”。';return}
 if(tasks[0]!=='降落'&&p.y<4.9&&tasks[0]!=='起飞')tasks.unshift('起飞')
 hold();queue=tasks;mode='执行中';$('msg').textContent='任务顺序　'+tasks.join(' → ')
}
$('form').onsubmit=e=>{e.preventDefault();run($('cmd').value)}
for(let s of ['巡检管道','去红标','去蓝标','去黄标','返航降落']){
 let b=document.createElement('button');b.textContent=s;b.onclick=()=>{ $('cmd').value=s;run(s) };$('presets').append(b)
}
$('replay').onclick=()=>{reset();playing=true;t=0;idx=0;$('msg').textContent='正在回放 PX4 位置估计。估计高度可能漂移至负值。三色标记为虚拟投影。'}
function control(){
 let action=queue[0],k=action?names.indexOf(action):-1
 let offset=sense(k)
 $('target').textContent=playing?'记录回放':k<0?(mode==='悬停'?'保持位置':'无跟踪目标'):names[k]+'标 · '+(offset?offset.length().toFixed(2)+' m':'未发现')
 if(playing||!action)return
 mode=k>=0?'靠近'+action+'标':action
 if(k>=0){
 if(!offset){hold('悬停');$('msg').textContent='目标不在视野中，已暂停。';return}
 goal.copy(p).add(offset);goal.y=5
 }else if(action==='起飞')goal.set(p.x,5,p.z)
 else if(action==='返航')goal.set(0,5,0)
 else goal.set(p.x,.24,p.z)
 if(goal.distanceTo(p)<.09&&v.length()<.19){
 queue.shift()
 if(!queue.length){
 hold(action==='降落'?'已降落':'悬停')
 $('msg').textContent=action==='红'?'已到达红色模拟异常点，保持悬停。':'指令执行完毕。'
 }}
}
let clock=new T.Clock()
function frame(){
 let dt=Math.min(.08,clock.getDelta());elapsed+=dt
 if(playing){
 t+=dt*2
 while(idx<record.length-1&&record[idx+1][0]<=t)idx++
 let [time,stage,n,e,h]=record[idx]
 mode='回放 · '+stage+' '+time.toFixed(1)+'s'
 p.set(e,Math.max(.24,h),-n)
 if(idx===record.length-1){hold('回放结束');$('msg').textContent='PX4 已降落并解除锁定。'}
 }else{
 let wanted=goal.clone().sub(p).multiplyScalar(2.1).clampLength(0,2.6)
 v.lerp(wanted,1-Math.exp(-6*dt));p.addScaledVector(v,dt)
 }
 if(elapsed>.105){
 elapsed=0;control()
 if(!points.length||points.at(-1).distanceTo(p)>.07){points.push(p.clone());if(points.length>900)points.shift();trail.geometry.dispose();trail.geometry=new T.BufferGeometry().setFromPoints(points)}
 $('hud').textContent='●　'+mode
 $('meters').innerHTML=['北向','东向',playing?'估计高度':'高度'].map((s,i)=>'<div><small>'+s+' / m</small><strong>'+[-p.z,p.x,playing?record[idx][4]:p.y<=.25?0:p.y][i].toFixed(2)+'</strong></div>').join('')
 }
 drone.position.copy(p);shadow.position.set(p.x,.06,p.z)
 drone.rotation.set(v.z*.06,0,-v.x*.06)
 rotors.forEach((a,i)=>a.rotation.y+=dt*(p.y>.26?52:0)*(i%2?1:-1))
 if(topView)camera.position.set(0,dist+.9,.001)
 else camera.position.set(Math.sin(yaw)*dist*.82,dist*.58+2,Math.cos(yaw)*dist*.82)
 camera.lookAt(0,2,0);r.render(world,camera);requestAnimationFrame(frame)
}
frame()
