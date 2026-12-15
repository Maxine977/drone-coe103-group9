'use strict';
const $=id=>document.getElementById(id), $$=s=>[...document.querySelectorAll(s)];
const titles={overview:'飞行监测',sensors:'传感器与控制环',mission:'航线任务',parameters:'参数与标定',recordings:'记录与回放'};
const states=['待机','起飞','航段跟踪','航点停留','降落','完成','故障','返航','等待观测'];
const fastGroups={position_control:'位置环',scope_roll:'横滚角速度',scope_pitch:'俯仰角速度',scope_yaw:'偏航角速度',scope_accel:'三轴加速度',scope_gyro:'三轴陀螺仪'};
const groups={...fastGroups,status:'飞行状态',attitude:'姿态',raw_imu:'IMU 原始计数',navigation:'位置与速度 / SI',target:'位置环目标 / SI',motors:'电机与混控',flow:'光流与测距',timing:'运行耗时',rate_control:'角速度环',velocity_control:'速度环',magnetic:'磁场',barometer:'气压与高度',attitude_control:'姿态环',link:'通信统计',origin:'任务原点',calibrated_imu:'标定后 IMU',resources:'遥控间隔与栈水位',phases:'中断分相位耗时',sensor_health:'传感器启动与采样',navigation_health:'延迟融合与观测队列'};
let state={},token='',catalog=[],catalogCount=null,parameterValues={},parameterEdits={},calibrationReport=null,activeView='overview',renderBusy=false;
let mission={waypoints:[[5,0,.477],[5,5,.477],[0,5,.477],[0,0,.477]],cruise_height:.477,speed:.2,acceleration:.3,dwell:2,fence:6,timeout:240};
const format=(v,n=2)=>v==null||!Number.isFinite(v)?'—':v.toFixed(n);
const escape=s=>String(s).replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
const delta=(a,b)=>((a-b+2147483648)>>>0)-2147483648;
const latest=name=>state.latest?.[name]?.values||{};
const fresh=name=>(state.connected||state.mode==='replay')&&state.latest?.[name]&&state.latest[name].sample_state==='current';
const sampleLabels={current:'当前快照',stale:'样本或遥测过期',unknown:'采样有效性未知',init_failed:'初始化失败',unseen:'尚无成功样本'};
const validNav=bit=>fresh('status')&&Boolean(latest('status').flags&bit);
function notify(text,error=false){$('message').hidden=false;$('message').textContent=text;$('message').className=error?'error':'';}
async function api(path,options={}){const r=await fetch(path,{...options,cache:'no-store'});const data=await r.json();if(!r.ok)throw Error(data.error||r.statusText);return data;}
async function action(name,args={},options={}){
  const key=crypto.randomUUID();
  const submit=()=>api('/api/action',{method:'POST',headers:{'Content-Type':'application/json','X-G9-Token':token},body:JSON.stringify({action:name,args,key})});
  try{
    if(!options.quiet)notify('正在执行…');
    let result;
    try{result=await submit();}catch(e){if(e instanceof TypeError)result=await submit();else throw e;}
    for(let i=0;i<900;i++){
      const j=await api('/api/job/'+result.job);
      if(j.state==='error')throw Error(j.error);
      if(j.state==='done'){if(!options.quiet)notify(j.value?.result==='QUEUED'?'已排队，等待 Flash 校验结果。':'操作完成。');return j.value;}
      await new Promise(r=>setTimeout(r,100));
    }
    throw Error('操作仍在处理中。请查看操作记录，勿重复提交。');
  }catch(e){notify(e.message,true);throw e;}
}
function on(id,callback){$(id).addEventListener('click',()=>Promise.resolve().then(callback).catch(()=>{}));}
function numeric(id,value,digits=2){const e=$(id);e.textContent=format(value,digits);e.classList.toggle('missing',value==null);}
function route(){
  activeView=location.hash.slice(1);if(!titles[activeView])activeView='overview';
  $$('[data-view]').forEach(e=>e.hidden=e.dataset.view!==activeView);$$('nav a').forEach(e=>e.classList.toggle('active',e.hash==='#'+activeView));
  $('page-title').textContent=titles[activeView];
  if(activeView==='recordings')loadLogs().catch(e=>notify(e.message,true));
  if(activeView==='mission')drawMap('plan-map',mission);
  render();
}
window.addEventListener('hashchange',route);
function drawMap(id,plan,history=[],origin={x_m:0,y_m:0}){
  const el=$(id),ns='http://www.w3.org/2000/svg';el.replaceChildren();
  const add=(tag,attrs,text)=>{const n=document.createElementNS(ns,tag);Object.entries(attrs).forEach(([k,v])=>n.setAttribute(k,v));if(text!=null)n.textContent=text;el.append(n);return n;};
  const points=[[origin.x_m||0,origin.y_m||0],...(plan?.waypoints||[]).map(p=>[p[0]+(origin.x_m||0),p[1]+(origin.y_m||0)])];
  const path=history.filter(d=>d.name==='navigation'&&d.values.x_m!=null&&d.values.y_m!=null).map(d=>[d.values.x_m,d.values.y_m]);
  const all=[...points,...path],lo=Math.floor(Math.min(-.5,...all.flat())),hi=Math.ceil(Math.max(.5,...all.flat()));
  const width=Math.max(260,el.clientWidth||600),height=el.clientHeight||210,side=Math.min(width-100,height-60);
  el.setAttribute('viewBox',`0 0 ${width} ${height}`);
  const span=Math.max(2,hi-lo),s=side/span,left=(width-side)/2,top=24;
  const px=p=>left+(p[1]-lo)*s,py=p=>top+(hi-p[0])*s;
  const step=Math.max(1,Math.ceil(span/5));
  for(let v=lo;v<=hi;v+=step){
    add('line',{x1:left,y1:py([v,lo]),x2:left+side,y2:py([v,lo]),stroke:'var(--grid)'});
    add('line',{x1:px([lo,v]),y1:top,x2:px([lo,v]),y2:top+side,stroke:'var(--grid)'});
    add('text',{x:left-12,y:py([v,lo])+4,'text-anchor':'end',fill:'var(--muted)','font-size':12},v);
    add('text',{x:px([lo,v]),y:top+side+20,'text-anchor':'middle',fill:'var(--muted)','font-size':12},v);
  }
  add('text',{x:left-32,y:13,fill:'var(--muted)','font-size':12},'x 前 / m');
  add('text',{x:width-2,y:height-3,'text-anchor':'end',fill:'var(--muted)','font-size':12},'y 右 / m');
  add('polyline',{points:points.map(p=>`${px(p)},${py(p)}`).join(' '),fill:'none',stroke:'var(--muted)','stroke-width':1.5,'stroke-dasharray':'5 4'});
  points.forEach((p,i)=>{if(i&&p[0]===points[0][0]&&p[1]===points[0][1])return;add('circle',{cx:px(p),cy:py(p),r:3,fill:'var(--surface)',stroke:'var(--muted)'});add('text',{x:px(p)+7,y:py(p)-7,fill:'var(--muted)','font-size':12},i===0?'起点':i);});
  if(path.length){add('polyline',{points:path.map(p=>`${px(p)},${py(p)}`).join(' '),fill:'none',stroke:'var(--chart-1)','stroke-width':2});const p=path.at(-1);add('circle',{cx:px(p),cy:py(p),r:5,fill:'var(--chart-1)'});}
}
function chart(id,spec,legend){
  const entries=(id==='height-chart'?state.trends:state.history)||[],times=entries.filter(d=>spec.some(s=>s.group===d.name)).map(d=>d.sample_ms),end=times.at(-1);
  const series=spec.map(s=>{
    const values=Array(id==='height-chart'?61:101).fill(null);
    for(const row of entries){if(row.name!==s.group)continue;const age=Math.round(delta(end,row.sample_ms)/(id==='height-chart'?1000:40));if(age>=0&&age<values.length)values[values.length-1-age]=row.values[s.field]??null;}
    return {name:s.name,values,color:s.color};
  });
  Charts.line($(id),{labels:Array.from({length:series[0].values.length},(_,i)=>id==='height-chart'?`${i-60}s`:`${(i-100)*40}ms`),series,format:Charts.fmt.dec(2),legend:$(legend)});
}
function renderScope(){
  const group=state.history.findLast(row=>fastGroups[row.name])?.name;
  const show=group&&(state.mode==='replay'||state.samples_per_second?.[group]);
  $('scope-panel').hidden=!show;
  if(!show)return;
  const position=group==='position_control',imu=['scope_accel','scope_gyro'].includes(group);
  const fields=position?['x_m','target_x_m','y_m','target_y_m']:imu?Object.keys(latest(group)):['actual','target'];
  const names=position?['估计 x','目标 x','估计 y','目标 y']:imu?['X','Y','Z']:['反馈','目标'];
  $('scope-name').textContent=fastGroups[group]+' · '+(position?'m':imu?'原始计数':'°/s');
  $('scope-rate').textContent=(state.mode==='replay'?'回放':(state.distinct_per_second[group]||0)+' 样本/秒')+' · 1 s';
  const rows=state.history.filter(row=>row.name===group);
  const end=rows.at(-1).sample_ms,step=position?8:2,n=1000/step;
  const series=fields.map((field,i)=>{
    const values=Array(n+1).fill(null);
    for(const row of rows){
      const j=n-Math.round(delta(end,row.sample_ms)/step);
      if(j>=0&&j<=n)values[j]=row.values[field]??null;
    }
    return {name:names[i],values,colour:['var(--chart-1)','var(--muted)','#b45b23','#3c8367'][i]};
  });
  Charts.line($('scope-chart'),{labels:Array.from({length:n+1},(_,i)=>(i-n)*step+'ms'),series,format:Charts.fmt.dec(2),legend:$('scope-legend')});
  $('scope-info').textContent=!position&&!imu?(state.source_simulation?'仿真未建模角速度内环':'混控输出 '+format(latest(group).output)+' %'):'';
}
function render(){
  if(!state.latest)return;
  const status=latest('status'),nav=latest('navigation'),target=latest('target'),timing=latest('timing'),resources=latest('resources'),stats=state.statistics||{};
  const mode=state.mode==='simulation'?'离线仿真':state.mode==='live'?'实机':state.mode==='replay'?'记录回放':'未连接';
  $('connection-state').textContent=mode+(state.connected?(fresh('status')?' · 已连接':' · 数据过期'):'');$('mode-label').textContent=mode;
  $('stop').disabled=!state.connected||!state.owner;
  const zeroBusy=state.zero_result==='QUEUED';
  $('imu-zero').disabled=!state.connected||!state.owner||!state.zero_supported||state.saving!=null||state.unresolved!=null||zeroBusy||state.latest.status?.values.run_state!==0;
  const zeroMsg={
    UNKNOWN:'结果未知，请核对连接与待确认操作。',
    QUEUED:'正在采样与校验，请保持水平静止。',
    OK:state.mode==='simulation'?'仿真校准完成，未写入实机。':'校准完成，Flash 校验通过。',
    IO_ERROR:'Flash 校验失败，旧零偏已保留。',
    DENIED:'校准未完成。检查静止状态、电量、摇杆及参数 19、20。',
    STALE:'操作记录已失效，结果未知。'
  };
  $('zero-status').textContent=!state.connected?'未连接':!state.zero_supported?'当前固件不支持静置校准':zeroMsg[state.zero_result]||state.zero_result||'停机 · 拆桨 · 水平静置约 2 秒';
  $$('[data-command]').forEach(e=>e.disabled=!state.connected||!state.owner||Boolean(state.unresolved)||Boolean(state.saving));
  $('uncertain').hidden=state.unresolved==null;
  const recordingError=state.recording?.error;
  const errors=(state.error?` · ${state.error}`:'')+(recordingError?` · 记录失败，数据不完整：${recordingError}（丢失 ${state.recording.dropped} 条）`:'');
  $('finding').textContent=state.mode==='simulation'?'仿真速度响应模型 · 机载估计与任务服务使用真实 C++ 核心。'+errors:
    state.mode==='replay'?'历史记录回放 · 已断开实时链路。'+errors:state.connected?
      `${state.owner?'已获取控制会话':'只读监测'} · ${fresh('status')?(states[status.mission_state]||'等待状态'):'遥测过期，当前状态未知'}${errors}`:'连接后查看位置、传感器有效性和控制结果。'+errors;
  numeric('position-error',validNav(1)&&fresh('navigation')&&fresh('target')&&nav.x_m!=null&&target.x_m!=null?Math.hypot(nav.x_m-target.x_m,nav.y_m-target.y_m):null,3);
  numeric('height',validNav(2)&&fresh('navigation')?nav.height_m:null,3);numeric('battery',fresh('status')?status.battery_v:null);
  $('progress').textContent=fresh('status')?`${status.completed} / ${state.mission?.waypoints.length||'—'}`:'—';
  $('mission-state').textContent=fresh('status')?(states[status.mission_state]||'未知'):'等待有效状态';
  $('nav-fresh').textContent=state.latest.navigation?`采样 ${state.latest.navigation.sample_ms} ms · 样本约 ${state.latest.navigation.sample_age_ms??'未知'} ms 前 · 接收距今 ${state.latest.navigation.received_age_ms} ms`:'等待样本';
  if(activeView==='overview'){
    drawMap('map',state.mission||mission,state.trends,latest('origin'));
    chart('height-chart',[{group:'navigation',field:'height_m',name:'估计高度',color:'var(--chart-1)'},{group:'target',field:'height_m',name:'目标高度',color:'var(--muted)'}],'height-legend');
    const health=latest('sensor_health'), healthCurrent=fresh('sensor_health');
    const healthRows=[['IMU',0,'imu',20],['测距',1,'range',120],['光流',2,'flow',120],['气压',3,'baro',500],['磁场',4,'mag',120]].map(([label,bit,name,limit])=>{
      const age=health[name+'_raw_age_ms'];
      const verdict=!healthCurrent?'状态未知':!(health.ready_mask&(1<<bit))?'初始化失败':!(health.seen_mask&(1<<bit))?'尚无成功样本':age==null||age>limit?'样本过期':'已采样';
      const synthetic=state.source_simulation||Boolean(health.ready_mask&128);
      return [label,healthCurrent?age:null,synthetic?'仿真 · '+(verdict==='初始化失败'?'未建模':verdict):verdict];
    });
    healthRows.push(['遥控心跳',fresh('status')?status.rc_age_ms:null,!fresh('status')?'状态未知':status.rc_age_ms==null||status.rc_age_ms>500?'过期':'已接收']);
    $('health-rows').innerHTML=healthRows.map(([label,age,verdict])=>`<tr><td>${label}</td><td class="num">${age==null?'—':age+' ms'}</td><td>${verdict}</td></tr>`).join('');
    const pairs=[['中断最大耗时',timing.isr_max_us==null?'—':timing.isr_max_us+' µs'],['超期次数',timing.overruns??'—'],['总线错误',timing.bus_errors??'—'],['请求 / 重试',`${stats.sent||0} / ${stats.retries||0}`],['坏帧 / 丢弃字节',`${stats.bad_crc||0} / ${stats.discarded||0}`],['时钟往返',stats.clock_rtt_ms==null?'—':format(stats.clock_rtt_ms,1)+' ms'],['RC 接收最大间隔',resources.rc_rx_gap_max_ms==null?'—':resources.rc_rx_gap_max_ms+' ms'],['RC 控制更新最大间隔',resources.rc_apply_gap_max_ms==null?'—':resources.rc_apply_gap_max_ms+' ms'],['栈未触及字节',resources.stack_free_bytes==null?'—':resources.stack_free_bytes+' / '+resources.stack_size_bytes]];
    $('stream-status').textContent=state.connected?[(state.streaming?'主动推流':'轮询')+' · 实收 '+state.frames_per_second+' 帧/秒 · 累计缺口 '+state.stream_gaps+' 帧',state.stream_warning].filter(Boolean).join(' · '):'';
    $('link-values').innerHTML=pairs.map(([k,v],i)=>`<dt>${k}</dt><dd>${state.source_simulation&&(i<3||i>=6)?'未做板上测量':v}</dd>`).join('');
  }
  if(activeView==='sensors'){
    renderScope();
    const group=$('loop').value,axis=Number($('axis').value),name=(group==='velocity_control'?['forward','right','climb']:['roll','pitch','yaw'])[axis];
    chart('loop-chart',[{group,field:name+'_actual',name:'实际',color:'var(--chart-1)'},{group,field:name+'_target',name:'目标',color:'var(--muted)'}],'loop-legend');
    $('loop-output').textContent=`当前输出 ${format(fresh(group)?latest(group)[name+'_output']:null)}${state.mode==='simulation'?' · 仿真未建模内环与电机，相关输出留空。':''}`;
    $('loop-rows').innerHTML=['rate_control','attitude_control','velocity_control'].map(g=>`<tr><td>${groups[g]}</td>${(g==='velocity_control'?['forward','right','climb']:['roll','pitch','yaw']).map(a=>`<td class="num">${format(fresh(g)?latest(g)[a+'_output']:null)}</td>`).join('')}</tr>`).join('');
    $('motors').innerHTML=[1,2,3,4].map(n=>`<div><small>电机 ${n}</small><strong>${format(fresh('motors')?latest('motors')[`pwm${n}_percent`]:null,0)}</strong></div>`).join('');
    $('sensor-groups').innerHTML=Object.entries(groups).filter(([key])=>!fastGroups[key]||state.latest[key]).map(([key,label])=>{const d=state.latest[key];return `<section class="sensor-group"><h3>${label}</h3><p>${d?`${sampleLabels[d.sample_state]||'有效性未知'} · ${state.connected?(state.distinct_per_second?.[key]??0)+' 样本/秒 · ':''}采样 ${d.sample_ms} ms / 样本约 ${d.sample_age_ms??'未知'} ms 前 / 接收 ${d.received_age_ms} ms 前；下列保留原始值`:'尚无样本'}</p><dl class="key-values">${d?Object.entries(d.values).map(([k,v])=>`<dt>${escape(k)}</dt><dd>${key==='navigation_health'&&k==='flow_result'?(['0 · 拒绝或尚无输入','1 · 已融合','2 · 已排队，尚未融合'][v]??'未知'):v==null?'—':Number.isInteger(v)?v:format(v,3)}</dd>`).join(''):'<dt>等待遥测</dt><dd>—</dd>'}</dl></section>`;}).join('');
    $('sim-faults').hidden=state.mode!=='simulation';
  }
  if(activeView==='recordings')$('events').innerHTML=(state.events||[]).map(e=>`<li><time>${escape(e.time)}</time>${escape(e.action)}<br>${escape(e.result)}</li>`).join('')||'<li>还没有操作记录。</li>';
}
async function refresh(){
  if(renderBusy)return;renderBusy=true;
  try{state=await api('/api/state');token=state.token;if(state.parameter_count!==catalogCount){catalog=(await api('/api/catalog')).parameters;catalogCount=state.parameter_count;parameterValues={};parameterEdits={};renderParameters();}render();}
  catch(e){$('connection-state').textContent='本地服务不可用';$('stop').disabled=true;notify(e.message,true);}
  finally{renderBusy=false;}
}
function editMission(){
  const fields=[['cruise_height','巡航高度 / m',.15,2],['speed','速度 / m/s',.02,.5],['acceleration','加速度 / m/s²',.05,1],['dwell','停留 / s',.5,10],['fence','围栏半宽 / m',.5,10],['timeout','任务超时 / s',10,900]];
  $('mission-fields').innerHTML=fields.map(([key,label,min,max])=>`<div><label for="mission-${key}">${label}</label><input id="mission-${key}" data-field="${key}" type="number" min="${min}" max="${max}" step="any" value="${mission[key]}"></div>`).join('');
  $$('[data-field]').forEach(e=>e.oninput=()=>{mission[e.dataset.field]=Number(e.value);drawMap('plan-map',mission);});
  $('waypoints').innerHTML=mission.waypoints.map((p,i)=>`<tr><td>${i+1}</td>${p.map((v,j)=>`<td><input aria-label="航点 ${i+1} ${['x','y','高度'][j]}" data-index="${i}" data-axis="${j}" type="number" step=".001" value="${v}"></td>`).join('')}<td><button data-remove="${i}" aria-label="删除航点 ${i+1}">删除</button></td></tr>`).join('');
  $$('[data-index]').forEach(e=>e.oninput=()=>{mission.waypoints[Number(e.dataset.index)][Number(e.dataset.axis)]=Number(e.value);drawMap('plan-map',mission);});
  $$('[data-remove]').forEach(e=>e.onclick=()=>{mission.waypoints.splice(Number(e.dataset.remove),1);editMission();});
  drawMap('plan-map',mission);
}
function download(name,text,type='application/json'){const url=URL.createObjectURL(new Blob([text],{type}));const a=document.createElement('a');a.href=url;a.download=name;a.click();setTimeout(()=>URL.revokeObjectURL(url),5000);}
function renderParameters(){
  $('parameter-rows').innerHTML=catalog.filter(p=>p.category===$('parameter-category').value).map(p=>{const v=parameterValues[p.id],edited=p.id in parameterEdits;return `<tr><td>${escape(p.name)}<br><small>ID ${p.id}</small></td><td class="num">${v?format(v.active,5):'—'}</td><td class="num">${v?format(v.pending,5):'—'}</td><td class="num"><input aria-label="${escape(p.name)}编辑值" data-parameter="${p.id}" class="${edited?'dirty':''}" type="number" step="${p.step}" min="${p.minimum}" max="${p.maximum}" value="${edited?parameterEdits[p.id]:v?v.pending:''}" placeholder="先读取"></td><td>${p.minimum.toPrecision(3)} … ${p.maximum.toPrecision(3)}<br>${escape(p.unit)}</td></tr>`;}).join('');
  $$('[data-parameter]').forEach(e=>e.oninput=()=>{if(e.value===''){delete parameterEdits[e.dataset.parameter];e.classList.remove('dirty');}else{parameterEdits[e.dataset.parameter]=Number(e.value);e.classList.add('dirty');}});
}
async function loadLogs(){
  const logs=await api('/api/logs');$('log-list').innerHTML=logs.map(p=>`<div class="log-row"><p>${escape(p.name)}</p><small>${format(p.bytes/1024,1)} KiB</small><div class="controls"><a href="/api/log/${encodeURIComponent(p.name)}" download>原始记录</a><a href="/api/csv/${encodeURIComponent(p.name)}" download>导出 CSV</a><button data-replay="${escape(p.name)}">回放</button></div></div>`).join('')||'<p>连接飞控或仿真后，这里会出现原始记录。</p>';
  $$('[data-replay]').forEach(e=>e.onclick=()=>action('replay',{file:e.dataset.replay,speed:Number($('replay-speed').value)}).then(()=>{location.hash='overview';}).catch(()=>{}));
}
on('connect',async()=>{await action('connect',{profile:$('profile').value,port:$('port').value,baud:Number($('baud').value)});catalog=(await api('/api/catalog')).parameters;parameterValues={};parameterEdits={};renderParameters();await refresh();});
on('imu-zero',async()=>{
  const prompt=state.mode==='simulation'?'离线模拟静置校准，继续吗？':'已拆桨并水平放稳？将覆盖六轴旧零偏，清除横滚和俯仰微调，并将当前有效配置写入 Flash。';
  if(!window.confirm(prompt))return;
  await action('command',{command:8},{quiet:true});
});
on('disconnect',()=>action('disconnect'));on('stop',()=>action('command',{command:0}));on('claim',()=>action('claim'));on('retry',()=>action('retry'));
$$('[data-command]').forEach(e=>e.onclick=()=>action('command',{command:Number(e.dataset.command)}).then(async()=>{if(Number(e.dataset.command)>=5)parameterValues=await action('parameter_read',{ids:catalog.filter(p=>p.category===$('parameter-category').value).map(p=>p.id)},{quiet:true});renderParameters();}).catch(()=>{}));
$('schedule').onchange=()=>{
  const mode=$('schedule').value,rate=$('poll-rate');
  const scope=['roll','pitch','yaw','accel','gyro'].includes(mode);
  rate.disabled=scope;
  if(scope)rate.value='250';
  else if(!['overview','control','sensors'].includes(mode)&&Number(rate.value)<50)rate.value='125';
  for(const option of rate.options)option.disabled=Number(option.value)<50&&!['overview','control','sensors'].includes(mode);
};
on('set-schedule',()=>action('schedule',{name:$('schedule').value,rate:Number($('poll-rate').value)}));
on('waypoint-add',()=>{if(mission.waypoints.length>=16){notify('最多 16 个航点',true);return;}mission.waypoints.push([0,0,mission.cruise_height]);editMission();});
on('mission-read',async()=>{mission=await action('mission_read');editMission();$('mission-result').textContent='已从飞控读取当前有效任务。';});
on('mission-upload',async()=>{mission=await action('mission_upload',{mission});editMission();$('mission-result').textContent='上传、提交 CRC 和逐点回读一致。';});
on('mission-export',()=>download('group9-mission.json',JSON.stringify(mission,null,2)));
$('mission-import').onchange=async e=>{try{const f=e.target.files[0];if(!f)return;if(f.size>16384)throw Error('任务文件不得超过 16 KiB');const m=JSON.parse(await f.text());if(!Array.isArray(m.waypoints)||m.waypoints.length>16||!m.waypoints.every(p=>p.length===3&&p.every(Number.isFinite)))throw Error('航点格式错误');for(const k of ['cruise_height','speed','acceleration','dwell','fence','timeout'])if(!Number.isFinite(m[k]))throw Error('任务参数缺失');mission=m;editMission();notify('已导入编辑区，尚未上传。');}catch(err){notify(err.message,true);}e.target.value='';};
on('parameters-read',async()=>{parameterValues={...parameterValues,...await action('parameter_read',{ids:catalog.filter(p=>p.category===$('parameter-category').value).map(p=>p.id)})};renderParameters();});
on('parameters-stage',async()=>{if(!Object.keys(parameterEdits).length){notify('没有编辑值。');return;}await action('parameter_stage',{values:parameterEdits});const ids=Object.keys(parameterEdits).map(Number);parameterValues={...parameterValues,...await action('parameter_read',{ids},{quiet:true})};parameterEdits={};renderParameters();});
$('calibration-import').onchange=async e=>{
  calibrationReport=null;$('calibration-stage').disabled=true;
  try{
    const file=e.target.files[0];if(!file)return;if(file.size>32768)throw Error('标定报告不得超过 32 KiB');
    const report=JSON.parse(await file.text());
    if(report.schema!=='g9.calibration.v1'||report.accepted!==true)throw Error('标定报告格式不符或独立验证未通过');
    calibrationReport=report;$('calibration-stage').disabled=false;
    const name={accelerometer:'加速度',gyroscope:'陀螺',magnetometer:'磁场',optical_flow:'光流'}[report.kind]||report.kind;
    const activation=report.kind==='optical_flow'?'光流参数在应用后生效。':'传感器启用保持关闭。';
    $('calibration-summary').textContent=`${name} · 验证 ${report.validation.samples} 个样本 · RMS ${format(report.validation.rms,5)} ${report.details.error_unit}。导入仅暂存参数，${activation}`;
    notify('标定报告已载入预览，尚未发送。');
  }catch(err){notify(err.message,true);$('calibration-summary').textContent='未载入有效标定报告。';}
  e.target.value='';
};
on('calibration-stage',async()=>{
  if(!calibrationReport)return;
  await action('calibration_stage',{report:calibrationReport});
  const ids=Object.keys(calibrationReport.parameters).map(Number);
  parameterValues={...parameterValues,...await action('parameter_read',{ids},{quiet:true})};
  parameterEdits={};renderParameters();notify('标定参数已暂存并回读一致。检查后应用，再显式启用相应标定。');
});
$('parameter-category').onchange=renderParameters;$('loop').onchange=render;$('axis').onchange=render;
on('logs-refresh',loadLogs);
const faultNames=['光流丢失','测距丢失','气压丢失','遥控心跳丢失','电池临界','Flash 校验失败'];
$('fault-options').innerHTML=faultNames.map((n,i)=>`<label><input type="checkbox" value="${1<<i}">${n}</label>`).join('');
on('set-faults',()=>action('faults',{mask:$$('#fault-options input:checked').reduce((a,e)=>a+Number(e.value),0)}));
$('profile').onchange=()=>{const sim=$('profile').value==='simulation';$('port').disabled=$('baud').disabled=sim;$('profile-note').textContent=sim?'运行真实 C++ 核心，传感器和速度响应使用仿真输入。':$('profile').value==='uart-raw32'?'USART1 直连，115200 / 8N1。':'适用于明确配置为原样转发 32 字节的桥。PC 地址 91 92 93 94 95；须在模块端配置。';};
// On narrow screens the product name opens the connection panel without hiding navigation.
document.querySelector('.brand').addEventListener('click',e=>{if(innerWidth<=1100){e.preventDefault();document.querySelector('.connection').classList.toggle('mobile-open');}});
on('open-connection',()=>document.querySelector('.connection').classList.toggle('mobile-open'));
(async()=>{try{const data=await api('/api/catalog');catalog=data.parameters;const ports=await api('/api/ports');$('ports').innerHTML=ports.map(p=>`<option value="${escape(p.device)}">${escape(p.description)}</option>`).join('');renderParameters();editMission();$('profile').onchange();await document.fonts.ready;await refresh();route();setInterval(refresh,250);}catch(e){notify(e.message,true);}})();
