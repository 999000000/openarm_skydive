'use strict'
const $=id=>document.getElementById(id)
const names={global:'ZED · 左目全局',twin:'3D · 数字孪生',right_wrist:'右腕相机',left_wrist:'左腕相机'}
const phases={idle:'待命',open:'张开',opening:'张开中',closing:'闭合中',holding:'已抓稳',empty:'空夹',lost:'物体滑落',feedback_lost:'反馈丢失',timeout:'抓取超时'}
const cameras=Object.keys(names).filter(n=>n!=='twin')
let state,pending=false,offline=true,notice='',first=true,devices=[]
const set=(id,v)=>$(id).textContent=v
async function api(path,data){
  const res=await fetch('/api/'+path,data?{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(data)}:{signal:AbortSignal.timeout(3000)})
  const json=await res.json()
  if(!res.ok)throw Error(json.detail)
  return json
}
function stream(name){
  const ws=new WebSocket('ws://'+location.host+'/ws/'+name), img=$(name)
  let url
  ws.onmessage=e=>{
    if(url)URL.revokeObjectURL(url)
    img.src=url=URL.createObjectURL(e.data)
    img.dataset.received=Date.now()
  }
  ws.onclose=()=>{if(url)URL.revokeObjectURL(url);img.removeAttribute('src');setTimeout(()=>stream(name),1200)}
}
for(const [n,title] of Object.entries(names)){
  const f=document.createElement('figure')
  f.innerHTML='<img draggable="false" id="'+n+'" alt=""><figcaption id="title-'+n+'">'+title+'</figcaption><em id="err-'+n+'"></em>'+
    (n==='twin'?'<div class="legend">■ +X 前　<b>■ +Y 左</b>　<span>■ +Z 上</span></div><button title="左拖旋转，右拖平移，滚轮缩放">复位视角</button>':'<button>↻ 90°</button>')
  f.querySelector('button').onclick=()=>n==='twin'?view('reset'):command('rotate',{name:n})
  $('screens').append(f)
  stream(n)
}
const view=(action,args={})=>api('view',{action,...args}).catch(()=>{})
const t=$('twin')
t.oncontextmenu=e=>e.preventDefault()
t.onpointerdown=e=>t.setPointerCapture(e.pointerId)
t.onpointermove=e=>{if(e.buttons)view(e.buttons===1&&!e.shiftKey?'rotate':'pan',{dx:e.movementX,dy:e.movementY})}
t.onwheel=e=>{e.preventDefault();view('zoom',{delta:e.deltaY})}
const directions={'x+':'+X 前','x-':'-X 后','y+':'+Y 左','y-':'-Y 右','z+':'+Z 升','z-':'-Z 降',yawL:'Yaw 左转',yawR:'Yaw 右转',pitchDown:'J7 低头',pitchUp:'J7 抬头'}
function controls(){
  const s=state
  const busy=pending||s?.busy
  const jog=s?.jog,active=jog?.action
  const connected=s?.online,enabled=s?.enabled
  const ready=connected&&enabled&&!s.teach&&!s.error
  const can={left:true,right:true,connect:!enabled,enable:connected&&!enabled&&!s.error,
    disable:connected&&enabled,teach:connected&&enabled&&!s.error,save:connected&&enabled,home:ready&&s.saved}
  document.querySelectorAll('button').forEach(b=>{
    const a=b.dataset.act
    if(b.id==='stop'){b.disabled=false;return}
    b.disabled=!!(offline||busy||(a&&!(can[a]??ready))||(directions[a]&&!jog))
    if(a?.startsWith('pitch')&&s?.pitch_mode!=='j7'){
      b.disabled=true
      b.title='旧版后端，请安全失能后重启服务'
    }
    if(directions[a])b.classList.toggle('running',!!active&&a===active)
    if(a==='left'||a==='right')b.classList.toggle('chosen',s?.side===a)
  })
  $('banner').className=offline?'':busy?'moving':active?'jogging':ready?'ready':''
  set('status',offline?'控制台离线':busy?'MOVING · 请等待':s.error?'反馈异常':!connected?'双臂未连接':!enabled?'双臂未使能':s.teach?'TEACH · 拖动中':'READY · 可点击')
  if(active&&!offline&&!busy){
    const speed=active.length===2?(jog.speed*100).toFixed(1)+' cm/s':(jog.speed*180/Math.PI).toFixed(1)+'°/s'
    set('status','MOVING · '+directions[active]+' ('+speed+') · '+(!jog.requested?'刹停中':'再点或按■停'))
  }
}
function render(){
  controls()
  if(offline){set('msg','控制台连接中断');return}
  if(!state.jog){
    document.querySelectorAll('button').forEach(b=>b.disabled=true)
    set('status','旧版服务 · 需安全重启')
    set('msg','请确认双臂安全失能后重启后端')
    return
  }
  const s=state,a=s.arms[s.side],side=s.side==='right'?'右臂':'左臂'
  const phase=s.enabled&&s.online?phases[a.phase]:s.online?'未使能':'未连接'
  set('lamp',phase)
  $('lamp').style.color=({holding:'#53fac0',lost:'#ff5e69',empty:'#ffbf50',closing:'#ffbf50',open:'#65d6ff'})[a.phase]||'#dfdfef'
  set('badge',side+' · '+phase)
  set('link',side+' '+a.can+'　/　'+(s.enabled&&s.online?'已使能':s.online?'已连接':'等待双臂连接'))
  set('speed',s.speed_mm_s+' mm/s')
  set('tcp',s.tcp?s.tcp.map((x,i)=>['X','Y','Z','Yaw'][i]+' '+x.toFixed(1)+['','',' mm','°'][i]).join('  '):'X —  Y —  Z — mm   Yaw —°')
  set('title-twin',names.twin+(s.online?'':' · 无实时反馈'))
  const detail=s.error||notice||s.jog?.error||s.message
  const missing=detail.match(/(right|left) (can\d+) 连接反馈未就绪/)
  const bothOffline=!s.arms.right.online&&!s.arms.left.online
  const reason=bothOffline?'双臂离线':(missing?.[1]==='right'?'右臂':'左臂')+'离线'
  set('msg',missing?reason+' · '+missing[2]+' 反馈异常，请检查供电和接线':detail)
  $('msg').title=detail
  $('msg').classList.toggle('fault',!!(s.error||notice||s.jog?.error))
  set('hz','CAN '+[s.arms.right,s.arms.left].map(a=>a.online?Math.round(a.hz):'—').join('/')+' Hz　重力前馈 '+(s.enabled&&s.online?'ON':'OFF'))
  set('summary',(s.saved?'观察位已保存':'观察位未设置')+'　·　摩擦补偿 '+(s.friction?'ON':'OFF'))
  for(const [n,err] of Object.entries(s.video)){
    const stale=Date.now()-Number($(n).dataset.received||0)>1000
    $(n).style.opacity=stale||err?0:1
    set('err-'+n,err||(stale?'等待画面':''))
  }
  document.querySelector('[data-act=teach]').textContent=s.teach?'退出拖动并锁定':'开启零重力拖动'
  for(const arm of ['left','right'])document.querySelector('[data-act='+arm+'] small').textContent=s.arms[arm].can
  if(first){
    first=false
    $('mm').value=s.speed_mm_s
    $('stiffness').value=s.stiffness
    $('friction').checked=s.friction
    ;['dx','dy','dz'].forEach((id,i)=>$(id).value=s.offset[i])
    bindings()
  }
}
let seq=0
async function refresh(){
  const id=++seq
  try{
    const result=await api('state')
    if(id!==seq)return
    state=result;offline=false
  }catch{if(id===seq)offline=true}
  render()
}
async function poll(){await refresh();setTimeout(poll,state?.jog?.action?60:120)}
async function command(action,params={}){
  if(offline||pending||state.busy)return
  pending=true;notice='';controls()
  try{await api('command',{action,side:state.side,...params})}
  catch(e){notice=e.message}
  await refresh()
  pending=false;render()
  if(action==='rotate'||action==='bind')bindings()
}
async function sendJog(action){
  notice=''
  try{
    await api(action?'jog':'stop',action?{action,side:state.side}:{})
  }catch(e){notice=e.message}
  await refresh()
}
$('stop').onclick=()=>sendJog(null)
document.querySelectorAll('[data-act]').forEach(b=>{
  const a=b.dataset.act
  b.onclick=()=>directions[a]?sendJog(a):command(a)
})
$('apply').onclick=()=>command('settings',{speed_mm_s:$('mm').valueAsNumber,stiffness:$('stiffness').value,friction:$('friction').checked,offset:['dx','dy','dz'].map(id=>$(id).valueAsNumber)})
function bindings(){
  $('devices').replaceChildren()
  for(const name of cameras){
    const c=state.cameras[name], row=document.createElement('label')
    row.textContent=names[name]
    const port=document.createElement('select'),angle=document.createElement('select')
    port.id='port-'+name;angle.id='angle-'+name
    port.add(new Option('不绑定',''))
    for(const d of devices.filter(d=>d.backend===c.backend))port.add(new Option(d.label+' · '+d.device,d.device))
    if(c.device&&!devices.some(d=>d.device===c.device))port.add(new Option(c.backend.toUpperCase()+' · '+c.device,c.device))
    port.value=c.device||''
    for(const a of [0,90,180,270])angle.add(new Option(a+'°',a))
    angle.value=c.rotation
    row.append(port,angle);$('devices').append(row)
  }
}
$('scan').onclick=async()=>{
  set('scanMsg','扫描中…')
  try{
    const r=await api('scan')
    devices=r.devices;bindings()
    set('scanMsg',r.errors.join(' ')||'发现 '+devices.length+' 台设备')
  }catch(e){set('scanMsg',e.message)}
}
$('bind').onclick=()=>command('bind',{cameras:Object.fromEntries(cameras.map(n=>[n,{device:$('port-'+n).value,rotation:Number($('angle-'+n).value)}]))})
controls();poll()
