'use strict';
const $=id=>document.getElementById(id), $$=s=>[...document.querySelectorAll(s)];
const titles={overview:'飞行监测',sensors:'传感器与控制环',mission:'航线任务',parameters:'参数与标定',recordings:'记录与回放'};
const states=['待机','起飞','航段跟踪','航点停留','降落','完成','故障','返航','等待观测'];
const fastGroups={position_control:'位置环',scope_roll:'横滚角速度',scope_pitch:'俯仰角速度',scope_yaw:'偏航角速度',scope_accel:'三轴加速度',scope_gyro:'三轴陀螺仪'};
const groups={...fastGroups,flight:'飞行阶段与操纵输入',status:'飞行状态',attitude:'姿态',raw_imu:'IMU 原始计数',navigation:'位置与速度 / SI',target:'位置环目标 / SI',motors:'电机与混控',flow:'光流与测距',timing:'运行耗时',rate_control:'角速度环',velocity_control:'速度环',magnetic:'磁场',barometer:'气压与高度',attitude_control:'姿态环',link:'通信统计',origin:'任务原点',calibrated_imu:'标定后 IMU',resources:'遥控间隔与栈水位',phases:'中断分相位耗时',sensor_health:'传感器启动与采样',navigation_health:'延迟融合与观测队列',flow_health:'光流拒收与陀螺预计算',controller_gains:'水平环增益与启用状态'};
groups.zero_health='微调与静置校准';
function zeroDetail(v){
  if(!v)return '暂无有效微调回读。请确认飞控支持第 59 组。';
  const modes=['本次开机尚未校准','正在采样','正在保存','已保存','采样中止','条件不满足','写入失败','已取消'];
  const axes=['AX','AY','AZ','GX','GY','GZ'];
  const reasons={13:'采样间隔异常',14:'IMU 缺样',15:'未停机',16:'摇杆未回中',17:'IMU 未就绪',18:'电池电压不足',19:'参数 19 或 20 已启用'};
  const r=v.zero_reason;
  const reason=r>=1&&r<=6?axes[r-1]+' 超限（原始计数 '+v.zero_detail+'）':
    r>=7&&r<=12?axes[r-7]+' 波动过大（极差 '+v.zero_detail+'）':reasons[r];
  return ['横滚微调 '+format(v.roll_trim_deg)+'°','俯仰微调 '+format(v.pitch_trim_deg)+'°',
    'Z 轴零偏 '+v.az_offset+' 计数',modes[v.zero_mode]||'未知状态',
    v.zero_mode===1?v.zero_count+' / 1024':reason].filter(Boolean).join(' · ');
}
let state={},token='',catalog=[],catalogCount=undefined,parameterValues={},parameterEdits={},calibrationReport=null,activeView='overview',renderBusy=false;
const arrivalDefaults={arrival_radius:.25,arrival_speed:.12,dwell:2};
let mission={waypoints:[[5,0,1],[5,3.5,1],[0,3.5,1],[0,0,1]],cruise_height:1,speed:.4,acceleration:.3,...arrivalDefaults,fence:6,timeout:240};
const format=(v,n=2)=>v==null||!Number.isFinite(v)?'—':v.toFixed(n);
const escape=s=>String(s).replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
const delta=(a,b)=>((a-b+2147483648)>>>0)-2147483648;
const latest=name=>state.latest?.[name]?.values||{};
const fresh=name=>(state.connected||state.mode==='replay')&&state.latest?.[name]&&state.latest[name].sample_state==='current';
const sampleLabels={current:'当前快照',stale:'样本或遥测过期',unknown:'采样有效性未知',init_failed:'初始化失败',unseen:'尚无成功样本'};
const validNav=bit=>fresh('status')&&Boolean(latest('status').flags&bit);
let noticeTimer;
function notify(message, error=false){
    const notice = $('notice');
    const parent = $('connection-dialog').open ? $('connection-dialog') : document.body;
    parent.append(notice);
    notice.hidden = false;
    text($('message'), message);
    notice.classList.toggle('error', error);
    clearTimeout(noticeTimer);
    if (!error) noticeTimer = setTimeout(() => notice.hidden=true, 3500);
}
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
  $('monitor-tools').hidden=!['overview','sensors'].includes(activeView);
  document.querySelector('.title-row .controls').hidden=!['overview','mission'].includes(activeView);
  window.scrollTo(0,0);
  if(activeView==='recordings')loadLogs().catch(e=>notify(e.message,true));
  if(activeView==='mission')drawMap('plan-map',mission);
  render();
}
window.addEventListener('hashchange',route);
function drawMap(id,plan,path=[],origin={x_m:0,y_m:0}){
  const el=$(id);let index=0;
  const add=(tag,props,label)=>{
    let node=el.children[index++];
    if(node?.localName!==tag){
      if(node)while(el.lastChild!==node)el.lastChild.remove();
      node?.remove();
      node=svgNode(el,tag);
    }
    attrs(node,props);
    if(label!=null)text(node,label);
  };
  const points=[[origin.x_m||0,origin.y_m||0],...(plan?.waypoints||[]).map(p=>[p[0]+(origin.x_m||0),p[1]+(origin.y_m||0)])];
  const all=[...points.flat(),...path.flatMap(p=>p ? [p[0],p[1]] : [])];
  const lo=Math.floor(Math.min(-.5,...all)),hi=Math.ceil(Math.max(.5,...all));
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
  add('polyline',{points:[...points,points[0]].map(p=>`${px(p)},${py(p)}`).join(' '),fill:'none',stroke:'var(--muted)','stroke-width':1.5,'stroke-dasharray':'5 4'});
  points.forEach((p,i)=>{if(i&&p[0]===points[0][0]&&p[1]===points[0][1])return;add('circle',{cx:px(p),cy:py(p),r:3,fill:'var(--surface)',stroke:'var(--muted)'});add('text',{x:px(p)+7,y:py(p)-7,fill:'var(--muted)','font-size':12},i===0?'起点':i);});
  if(path.length){
    const lines=['',''];
    let prev,pen;
    for(const p of path){
      if(!p){prev=pen=null;continue;}
      const point=`${px(p).toFixed(2)} ${py(p).toFixed(2)}`;
      if(prev){
        // Both endpoints must be fused to claim a solid segment.
        const kind=prev.fused&&p[2]?1:0;
        if(pen!==kind)lines[kind]+='M'+prev.point;
        lines[kind]+='L'+point;
        pen=kind;
      }
      prev={point,fused:p[2]};
    }
    const colors=['#ae5a00','var(--chart-1)'];
    lines.forEach((d,i)=>add('path',{d,fill:'none',stroke:colors[i],'stroke-width':1.5,
      'stroke-dasharray':i?'none':'4 3','stroke-linejoin':'round'}));
    const p=path.at(-1);
    if(p && (paused||fresh('navigation')))add('circle',{cx:px(p),cy:py(p),r:3,fill:colors[p[2]?1:0]});
  }
  while(el.children.length>index)el.lastChild.remove();
}

function manualPosFeedback(flight,lock,version){
  const stick=flight.rh||flight.rv;
  const [major,minor,patch]=String(version||'').split('.').map(Number);
  const inertial=major===1 && (minor>0 || (minor===0 && patch>=6));
  if(!(flight.control&16)){
    if(major===1 && (minor>0 || patch>=8) && flight.phase===4 && flight.cause===2)
      return stick?'右杆控倾角':'失锁 · 仅在速度可信时辅助制动，无法定点';
    if(inertial && stick && [2,4,5].includes(flight.phase))return '右杆控倾角';
    return '水平闭环未启用';
  }
  const mode=stick?'右杆控速':lock?'已锁定位置':'水平速度控制';
  return inertial && !(flight.control&2) ? mode+' · 惯导推算' : mode;
}

const trackLegend=document.querySelector('#map + .legend .actual');
text(trackLegend.previousElementSibling,'计划');
text(trackLegend,'融合');
const inertialLegend=document.createElement('div');
const marker=svgNode(inertialLegend,'svg',{width:18,height:10,'aria-hidden':true});
svgNode(marker,'line',{x1:0,x2:16,y1:5,y2:5,stroke:'#ae5a00','stroke-width':2,'stroke-dasharray':'4 3'});
inertialLegend.append('惯导');
trackLegend.after(inertialLegend);

const plots = new Map();
let traces = new TraceBuffer(), paused = null, applied = '';
const spanMs = () => Number($('span').value)*1000;
const source = () => paused?.buffer || traces;
function chart(id,spec,legend){
    if (!plots.has(id)) plots.set(id,new TracePlot($(id),$(legend)));
    plots.get(id).draw(source(),spanMs(),spec);
}
function scopeGroup(){
    if (state.mode==='replay') {
        return Object.keys(fastGroups).filter(k => state.latest[k])
            .sort((a,b) => state.latest[b].event_id-state.latest[a].event_id)[0];
    }
    const key = state.schedule==='position' ? 'position_control' : 'scope_'+state.schedule;
    return fastGroups[key] ? key : null;
}
function renderScope(){
    const group = paused ? paused.group : scopeGroup();
    $('scope-panel').hidden = !group;
    if (!group) return;
    const position = group==='position_control', imu = ['scope_accel','scope_gyro'].includes(group);
    const fields = position ? ['x_m','target_x_m','y_m','target_y_m'] :
        imu ? (group==='scope_accel'?['ax','ay','az']:['gx','gy','gz']) : ['actual','target'];
    const names = position ? ['估计 x','目标 x','估计 y','目标 y'] : imu ? ['X','Y','Z'] : ['反馈','目标'];
    text($('scope-name'),fastGroups[group]+' · '+(position?'m':imu?'原始计数':'°/s'));
    text($('scope-rate'),paused?'曲线已暂停':state.mode==='replay'?'回放':(state.distinct_per_second[group]||0)+' 样本/秒');
    chart('scope-chart',fields.map((field,i)=>({field,group,name:names[i]})),'scope-legend');
    text($('scope-info'),position||imu?'':state.source_simulation?'仿真未模拟角速度内环':
        '实时混控输出 '+format(fresh(group)?latest(group).output:null)+' %');
}

// Each scope frame expands to three rows. Count its sequence once, even
// when the HTTP snapshot splits the batch. Ignore history on first load.
class LinkWindow {
    points = [];
    add(next, now=performance.now()) {
        const key = `${next.epoch}/${next.schedule}/${next.poll_rate}`;
        const prev = this.points.at(-1);
        if (!next.connected || !next.streaming || next.mode==='replay') {
            this.points = [];
            return;
        }
        if (!prev || prev.key!==key || now-prev.now>2000 || prev.lost>next.stream_gaps ||
            next.sequence-prev.event!==next.history.length) {
            this.points = [{now,key,event:next.sequence,seq:next.history.at(-1)?.sequence,
                got:0,lost:next.stream_gaps}];
            return;
        }
        let {seq,got} = prev;
        for (const row of next.history) {
            if (seq!==row.sequence) got++;
            seq = row.sequence;
        }
        this.points.push({now,key,event:next.sequence,seq,got,lost:next.stream_gaps});
        while (this.points[0].now < now-10000) this.points.shift();
    }
    read() {
        const a = this.points[0], b = this.points.at(-1);
        if (!a || b.now-a.now<1000 || b.got===a.got) return null;
        const got = b.got-a.got, lost = b.lost-a.lost;
        return {got,lost,seconds:Math.round((b.now-a.now)/1000),pct:format(100*lost/(got+lost),1)};
    }
}
const linkWindow = new LinkWindow();
const signals = [
    ['陀螺仪 · 原始计数','raw_imu','gx gy gz'],
    ['加速度 · 原始计数','raw_imu','ax ay az'],
    ['标定角速度 · °/s','calibrated_imu','gx_dps gy_dps gz_dps'],
    ['标定加速度 · g','calibrated_imu','ax_g ay_g az_g'],
    ['横滚与俯仰 · °','attitude','roll_deg pitch_deg','横滚 俯仰'],
    ['航向 · °','attitude','yaw_deg','航向'],
    ['磁场 · 原始计数','magnetic','mx my mz'],
    ['光流 · 位移计数','flow','dx dy'],
    ['光流速度 · m/s','flow','forward_mps right_mps','前向 右向'],
    ['测距 · m','flow','range_m','测距'],
    ['气压 · Pa','barometer','pressure_pa','气压'],
    ['温度 · °C','barometer','temperature_c','温度'],
    ['气压高度与估计高度 · m','barometer','baro_height_m height_m','气压高度 估计高度'],
    ['水平位置 · m','navigation','x_m y_m','X Y'],
    ['速度 · m/s','navigation','vx_mps vy_mps climb_mps','X Y 垂直'],
    ['电池 · V','status','battery_v','电压'],
    ['中断耗时 · µs','timing','isr_us','耗时'],
];
const picker = $('signal');
signals.forEach(([title],i)=>picker.add(new Option(title,i)));
picker.onchange = renderSignal;
$('sensor-groups').onclick = e => {
    const btn = e.target.closest('.plot-field');
    if (!btn) return;
    const {group,field} = btn.dataset;
    const title = groups[group]+' · '+field;
    signals[+picker.dataset.custom || signals.length] = [title,group,field];
    const index = signals.length-1;
    picker.dataset.custom = index;
    picker.options[index] = new Option(title,index);
    picker.value = index;
    renderSignal();
    $('signal-panel').scrollIntoView({block:'start'});
    picker.focus({preventScroll:true});
};
function renderSignal() {
    const [,group,fields,labels] = signals[picker.value];
    const names = (labels || fields).split(' ');
    chart('signal-chart',fields.split(' ').map((field,i)=>({group,field,name:names[i]})),'signal-legend');
    const rate = state.distinct_per_second?.[group] || 0;
    const invalid = group==='navigation' && latest('navigation_health').horizontal_valid===0;
    text($('signal-rate'),paused?'曲线已暂停':state.mode==='replay'?'回放':invalid?'水平定位无效':
        !state.connected?'未连接':rate?`${rate} 样本/秒`:'近 1 秒无新样本');
    const w = linkWindow.read();
    $('link-strip').hidden = !state.connected || state.mode==='replay';
    text($('frame-window'), w?`近 ${w.seconds} 秒收 ${w.got} 帧`:state.streaming?'等待推流帧':'轮询模式');
    text($('frame-loss'), w?`缺 ${w.lost} 帧 · ${w.pct}%`:'缺帧率 —');
    const count = (g,k) => state.source_simulation ? '—' : latest(g)[k] ?? '—';
    text($('sample-miss'),'IMU 累计漏采 '+count('sensor_health','imu_misses'));
    text($('tx-drops'),'队列累计丢弃 '+count('timing','queue_drops'));
    text($('radio-fail'),'无线累计错误 '+count('timing','radio_errors'));
    text($('crc-fail'),'串口累计坏帧 '+(state.statistics?.bad_crc ?? '—'));
}

function syncTools(){
    const current = `${state.epoch}/${state.schedule}/${state.poll_rate}`;
    if (current!==applied) {
        applied=current;
        $('schedule').value=state.schedule;
        $('poll-rate').value=state.poll_rate;
        $('schedule').onchange();
    }
    const replay = state.mode==='replay';
    $('set-schedule').disabled = replay || !state.connected;
    $('schedule').disabled = replay;
    $('disconnect').disabled = !state.connected && !replay;
    $('claim').disabled = !state.connected;
    $('freeze').disabled = traces.end==null;
    $('freeze').setAttribute('aria-pressed',String(!!paused));
    text($('freeze'), paused?'恢复滚动':'暂停曲线');
    const w = linkWindow.read();
    const stream = state.connected ? `${state.streaming?'主动推流':'轮询'} · 实收 ${state.frames_per_second} 帧/秒${w?` · 近 ${w.seconds} 秒缺 ${w.pct}%`:``}` :
        replay ? '回放按记录时间推进' : '先连接飞控或启动离线仿真';
    text($('stream-status'),paused?'曲线已暂停，读数继续更新':stream);
    $('stream-status').title=stream;
}

// Keep field and row nodes alive while the operator is reading or selecting text.
const cards = new Map();
function renderGroups(){
    const term = $('filter').value.trim().toLowerCase();
    let count = 0;
    for (const [key,label] of Object.entries(groups)) {
        const d = state.latest[key];
        if (!cards.has(key)) {
            const el = document.createElement('section');
            el.className='sensor-group';
            el.innerHTML=`<h3>${label}</h3><p></p><dl class="key-values"></dl>`;
            $('sensor-groups').append(el);
            cards.set(key,el);
        }
        const el = cards.get(key), fields=Object.keys(d?.values || {});
        el.hidden = (!d && !!fastGroups[key]) || ![key,label,...fields].join(' ').toLowerCase().includes(term);
        if (el.hidden) continue;
        count++;
        const summary = d ? `${sampleLabels[d.sample_state]||'状态未知'} · ${state.connected?(state.distinct_per_second?.[key]??0)+' 样本/秒 · ':''}采样 ${d.sample_ms} ms` : '尚未收到样本';
        const p = el.querySelector('p');
        text(p,summary+(d?`\n样本约 ${d.sample_age_ms??'—'} ms 前 · 接收 ${d.received_age_ms} ms 前`:''));
        const list=el.querySelector('dl');
        if(list.dataset.fields!==fields.join(',')){
            list.dataset.fields=fields.join(',');
            list.innerHTML=fields.map(k=>`<dt><button type="button" class="plot-field" data-group="${key}" data-field="${escape(k)}" title="查看 ${escape(k)} 曲线">${escape(k)}</button></dt><dd></dd>`).join('');
        }
        fields.forEach((k,i)=>{
            const v=d.values[k];
            const value=key==='navigation_health' && k==='flow_result' ?
                (['0 · 无输入或拒绝','1 · 已融合','2 · 已排队',
                  '3 · 缺陀螺窗口','4 · 几何窗口无效','5 · 图像或帧间隔未通过',
                  '6 · 累计连续观测','7 · 速度观测未通过融合检验'][v]??'未知') :
                v==null?'—':Number.isInteger(v)?v:format(v,3);
            text(list.children[2*i+1],value);
        });
    }
    text($('match-count'),count?`${count} 组`:'无匹配项');
}

function updateRows(id, rows){
    const body=$(id);
    rows.forEach((values,i)=>{
        const row=body.rows[i] || body.insertRow();
        values.forEach((value,j)=>{
            const cell=row.cells[j] || row.insertCell();
            if(j) cell.className='num';
            text(cell,value);
        });
    });
}

function render(){
  if(!state.latest)return;
  const status=latest('status'),nav=latest('navigation'),target=latest('target'),timing=latest('timing'),resources=latest('resources'),stats=state.statistics||{};
  const mode=state.mode==='simulation'?'离线仿真':state.mode==='live'?'实机':state.mode==='replay'?'记录回放':'未连接';
  const flight=latest('flight');
  const liveFlight=fresh('flight') && flight.schema===1 && !(flight.control&128);
  const flightNewer=liveFlight && (!fresh('status') ||
      state.latest.flight.received_age_ms <= state.latest.status.received_age_ms);
  const run=flightNewer ? Math.min(2,flight.phase) : fresh('status') ? status.run_state : null;
  const release=state.connected||state.mode==='replay' ? ' · 固件 '+(state.firmware_version||'未申报') : '';
  $('connection-state').textContent=mode+(state.connected?(run!=null?' · 已连接':' · 数据过期'):'')+release;
  $('mode-label').textContent=mode;
  $('stop').disabled=!state.connected||!state.owner;
  syncTools();
  const zeroBusy=state.zero_result==='QUEUED';
  $('imu-zero').disabled=!state.connected||!state.owner||!state.zero_supported||state.saving!=null||state.unresolved!=null||zeroBusy||state.latest.status?.values.run_state!==0;
  text($('zero-detail'),zeroDetail(fresh('zero_health')?latest('zero_health'):null));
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
  const start=document.querySelector('[data-command="2"]');
  start.disabled ||= !fresh('status') || status.run_state!==1 || run!==1;
  const selectable=fresh('status') && (status.flags&1024);
  text($('auto-height'),selectable ? '自主测高 · '+(status.flags&2048?'气压优先，激光辅助':'激光优先，气压辅助') : '自主测高优先级未知或固件不支持');
  for(const id of [9,10]){
    const button=document.querySelector('[data-command="'+id+'"]');
    button.disabled ||= !selectable || status.run_state!==0;
  }
  $('uncertain').hidden=state.unresolved==null;
  const recordingError=state.recording?.error;
  const logError=recordingError && `记录失败，数据不完整：${recordingError}（丢失 ${state.recording.dropped} 条）`;
  const phases=['停机','准备','起飞','起飞 · 惯性测速','飞行','下降','保护降落','保护限推'];
  const causes=['','气压突变','水平观测失效','遥控超时','电池欠压','测高失效','任务降落','请核对参数 21'];
  const modes=['STAB','ALT','POS'];
  if(state.navigation_profiles===1)causes[7]='当前固件要求参数 21 为 0';
  if(state.navigation_profiles===2)causes[7]='当前固件要求参数 21 为 1';
  const selected=modes[flight.selected_mode], effective=modes[flight.effective_mode];
  const phaseLabel=liveFlight && Math.min(2,flight.phase)===run ? [phases[flight.phase],selected===effective?effective:selected+' → '+effective,
    causes[flight.cause],flight.phase>=2?'基础油门 '+flight.collective_percent+'%':''].filter(Boolean).join(' · ') : '';
  const missionState=flightNewer ? flight.mission_state : status.mission_state;
  const activity=run==null?'遥测过期，当前状态未知':missionState===0?
    ['停机','准备','手动控制'][run]:(states[missionState]||'等待状态');
  const missionReason=fresh('status') && missionState && missionState===status.mission_state ?
    ['','输入异常','水平定位丢失','测高失效','超出航线范围','任务超时','低电压','急停','手动接管'][status.mission_reason] : '';
  const info = state.mode==='simulation'?'离线仿真 · 使用模拟传感器和速度响应':
    state.mode==='replay'?'正在回放记录，实时连接已断开':state.connected?
    [state.owner?'可控制':'只读',phaseLabel && !missionState?'':activity].filter(Boolean).join(' · '):
    '打开右上角的连接设置，选择串口或离线仿真。';
  const manualPos=run===2 && !missionState && liveFlight && effective==='POS';
  const lock=fresh('status') && status.fly_mode===2 && (status.flags&128) && !(status.flags&256) &&
    (!liveFlight || (manualPos && (flight.control&16) && !flight.rh && !flight.rv));
  const feedback=manualPos ? manualPosFeedback(flight,lock,state.firmware_version) : '';
  const warning = [state.error,logError,state.connected && state.stream_warning].filter(Boolean).join(' · ');
  text($('finding'),[info, phaseLabel, feedback, missionReason, warning].filter(Boolean).join(' · '));
  $('finding').classList.toggle('error',Boolean(warning || (phaseLabel && (flight.phase>=6 || flight.cause===7))));
  $('finding').title=$('finding').textContent;
  numeric('roll',fresh('attitude')?latest('attitude').roll_deg:null);
  numeric('pitch',fresh('attitude')?latest('attitude').pitch_deg:null);
  const hasReference=run===2 && (missionState || lock);
  numeric('position-error',hasReference&&validNav(1)&&fresh('navigation')&&fresh('target')&&nav.x_m!=null&&target.x_m!=null?Math.hypot(nav.x_m-target.x_m,nav.y_m-target.y_m):null,3);
  numeric('height',validNav(2)&&fresh('navigation')?nav.height_m:null,status.flags&256?3:1);numeric('battery',fresh('status')?status.battery_v:null);
  $('progress').textContent=fresh('status')?`${status.completed} / ${state.mission?.waypoints.length||'—'}`:'—';
  $('mission-state').textContent=fresh('status')?(states[status.mission_state]||'未知'):'等待有效状态';
  const point=source().track.at(-1);
  text($('nav-fresh'),paused?'轨迹已暂停':!state.latest.navigation?'等待位置样本':
      !point||!fresh('navigation')?'位置样本缺失或过期':point[2]===null?'定位状态未知 · 虚线':
      !point[2]?'IMU 惯导推算 · 可能漂移':`上次接收 ${state.latest.navigation.received_age_ms} ms 前`);
  if(activeView==='overview'){
    text($('height-info'), paused?'曲线已暂停 · m':state.latest.navigation && !validNav(2)?'高度无效 · 仅供排查 / m':'单位：m');
    $('clear-track').disabled=!!paused||traces.track.length<2;
    drawMap('map',paused?.plan||state.mission||mission,source().track,paused?.origin||latest('origin'));
    chart('height-chart',[{group:'navigation',field:'height_m',name:'估计高度'},{group:'target',field:'height_m',name:'目标高度'}],'height-legend');
    const health=latest('sensor_health'), healthCurrent=fresh('sensor_health');
    const healthRows=[['IMU',0,'imu',20],['测距',1,'range',120],['光流',2,'flow',120],['气压',3,'baro',500],['磁场',4,'mag',120]].map(([label,bit,name,limit])=>{
      const age=health[name+'_raw_age_ms'];
      const verdict=!healthCurrent?'状态未知':!(health.ready_mask&(1<<bit))?'初始化失败':!(health.seen_mask&(1<<bit))?'尚无成功样本':age==null||age>limit?'样本过期':'已采样';
      const synthetic=state.source_simulation||Boolean(health.ready_mask&128);
      if(!synthetic && healthCurrent && (name==='flow'||name==='range')){
        const stage=(name==='range'?health.ready_mask:health.seen_mask)>>>5&3;
        if(name==='range' && stage && verdict==='初始化失败')
          return [label,null,'初始化失败 · '+['','设备 ID','测距初始化','配置或启动'][stage]];
        if(stage && (health.ready_mask&(1<<bit)))
          return [label,age,verdict+' · '+(name==='flow'&&stage===1?'SPI':'设备 ID')+' 重试后恢复'];
      }
      if(!synthetic && name==='flow' && verdict==='初始化失败' && fresh('status')){
        const reason=['','SPI 通信','复位前 ID','复位后 ID','ID 反码','方向配置','模式回读'][status.flags>>>12];
        if(reason)return [label,null,'初始化失败 · '+reason];
      }
      return [label,healthCurrent?age:null,synthetic?'仿真 · '+(verdict==='初始化失败'?'未建模':verdict):verdict];
    });
    healthRows.push(['遥控心跳',fresh('status')?status.rc_age_ms:null,!fresh('status')?'状态未知':status.rc_age_ms==null||status.rc_age_ms>500?'过期':'已接收']);
    updateRows('health-rows',healthRows.map(([label,age,verdict])=>[label,age==null?'—':age+' ms',verdict]));
    for(const row of $('health-rows').rows){
      const cell=row.cells[2];
      cell.classList.toggle('bad',/失败|过期/.test(cell.textContent));
    }
    const pairs=[['中断最大耗时',timing.isr_max_us==null?'—':timing.isr_max_us+' µs'],['超期次数',timing.overruns??'—'],['总线错误',timing.bus_errors??'—'],['请求 / 重试',`${stats.sent||0} / ${stats.retries||0}`],['坏帧 / 丢弃字节',`${stats.bad_crc||0} / ${stats.discarded||0}`],['时钟往返',stats.clock_rtt_ms==null?'—':format(stats.clock_rtt_ms,1)+' ms'],['RC 接收最大间隔',resources.rc_rx_gap_max_ms==null?'—':resources.rc_rx_gap_max_ms+' ms'],['RC 控制更新最大间隔',resources.rc_apply_gap_max_ms==null?'—':resources.rc_apply_gap_max_ms+' ms'],['栈未触及字节',resources.stack_free_bytes==null?'—':resources.stack_free_bytes+' / '+resources.stack_size_bytes]];
    const stopCauses=['—','控制中断超时','导航数据超时','导航提交失败','IMU 未就绪或超时','姿态解算异常','倾角超过 70°','高度失效超时','遥控失联超时','已着陆','低电压着陆','失联着陆','遥控器急停','地面站急停','任务停机','维护停机'];
    pairs.push(['最近停机原因',liveFlight && (!fresh('resources') || state.latest.flight.received_age_ms<=state.latest.resources.received_age_ms)?stopCauses[flight.stop_code]:fresh('resources')?stopCauses[resources.flags>>>12]:'—']);
    const link=$('link-values');
    if(!link.children.length) link.innerHTML=pairs.map(([k])=>`<dt>${k}</dt><dd></dd>`).join('');
    pairs.forEach(([,v],i)=>text(link.children[2*i+1],state.source_simulation&&(i<3||i>=6)?'未做板上测量':v));
  }
  if(activeView==='sensors'){
    renderScope();
    renderSignal();
    const group=$('loop').value,axis=Number($('axis').value),name=(group==='velocity_control'?['forward','right','climb']:['roll','pitch','yaw'])[axis];
    chart('loop-chart',[{group,field:name+'_actual',name:'实际'},{group,field:name+'_target',name:'目标'}],'loop-legend');
    $('loop-output').textContent=`当前输出 ${format(fresh(group)?latest(group)[name+'_output']:null)}${state.mode==='simulation'?' · 仿真未建模内环与电机，相关输出留空。':''}`;
    updateRows('loop-rows',['rate_control','attitude_control','velocity_control'].map(g=>{
      const axes=g==='velocity_control'?['forward','right','climb']:['roll','pitch','yaw'];
      return [groups[g],...axes.map(a=>format(fresh(g)?latest(g)[a+'_output']:null))];
    }));
    const motors=$('motors');
    if(!motors.children.length) motors.innerHTML=[1,2,3,4].map(n=>`<div><small>电机 ${n}</small><strong></strong></div>`).join('');
    $$('#motors strong').forEach((node,i)=>text(node,format(fresh('motors')?latest('motors')[`pwm${i+1}_percent`]:null,0)));
    renderGroups();
    $('sim-faults').hidden=state.mode!=='simulation';
  }
  if(activeView==='recordings' && $('events').dataset.key!==JSON.stringify(state.events)){
    $('events').dataset.key=JSON.stringify(state.events);
    $('events').innerHTML=(state.events||[]).map(e=>`<li><time>${escape(e.time)}</time>${escape(e.action)}<br>${escape(e.result)}</li>`).join('')||'<li>还没有操作记录。</li>';
  }
}
async function refresh(){
  if(renderBusy)return;renderBusy=true;
  try{
    const next=await api(`/api/state?after=${state.sequence||0}&epoch=${state.epoch||''}`);
    if(next.epoch!==state.epoch || next.token!==token){
      traces=new TraceBuffer(); paused=null;
    }
    linkWindow.add(next);
    traces.add(next.history);
    state=next;
    token=state.token;
    if(state.parameter_count!==catalogCount){
      catalog=(await api('/api/catalog')).parameters;
      catalogCount=state.parameter_count;
      parameterValues={};parameterEdits={};renderParameters();
    }
    render();
  }
  catch(e){$('connection-state').textContent='本地服务不可用';$('stop').disabled=true;notify(e.message,true);}
  finally{renderBusy=false;}
}
const missionFields=[
  ['cruise_height','巡航高度 / m',.15,2],
  ['speed','水平限速 / m/s',.02,.4],
  ['acceleration','加速度 / m/s²',.05,1],
  ['fence','围栏半宽 / m',.5,10],
  ['timeout','任务超时 / s',10,900],
  ['arrival_radius','到点水平偏差 / cm',1,100,100],
  ['arrival_speed','到点水平速度低于 / cm/s',1,40,100],
  ['dwell','连续停留 / s',.5,10]
];
function missionValid(){
  return $$('[data-field]').every(input=>input.reportValidity());
}
function editMission(){
  $('mission-fields').innerHTML=missionFields.map(([key,label,min,max,scale=1])=>{
    const value=scale===1?mission[key]:Number((mission[key]*scale).toFixed(8));
    return `<div><label for="mission-${key}">${label}</label><input id="mission-${key}" data-field="${key}" data-scale="${scale}" type="number" required min="${min}" max="${max}" step="${scale===1?'any':1}" value="${value}"></div>`;
  }).join('');
  $$('[data-field]').forEach(e=>e.oninput=()=>{
    mission[e.dataset.field]=Number(e.value)/Number(e.dataset.scale);
    drawMap('plan-map',mission);
  });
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
on('connect',async()=>{await action('connect',{profile:$('profile').value,port:$('port').value,baud:Number($('baud').value)});$('connection-dialog').close();catalog=(await api('/api/catalog')).parameters;parameterValues={};parameterEdits={};renderParameters();await refresh();});
on('imu-zero',async()=>{
  const prompt=state.mode==='simulation'?'离线模拟静置校准，继续吗？':'已拆桨并放稳？飞控 1.0.29 仅更新三轴陀螺零偏。旧版可能覆盖六轴零偏并清除姿态微调，须先确认水平。将同时保存当前有效配置。';
  if(!window.confirm(prompt))return;
  await action('command',{command:8},{quiet:true});
});
on('disconnect',()=>action('disconnect'));on('stop',()=>action('command',{command:0}));on('claim',()=>action('claim'));on('retry',()=>action('retry'));
$$('[data-command]').forEach(e=>e.onclick=()=>action('command',{command:Number(e.dataset.command)}).then(async()=>{if(Number(e.dataset.command)>=5 && Number(e.dataset.command)<=7)parameterValues=await action('parameter_read',{ids:catalog.filter(p=>p.category===$('parameter-category').value).map(p=>p.id)},{quiet:true});renderParameters();}).catch(()=>{}));
$('schedule').onchange=()=>{
  const mode=$('schedule').value,rate=$('poll-rate');
  const scope=['roll','pitch','yaw','accel','gyro'].includes(mode);
  rate.disabled=scope;
  if(scope)rate.value='250';
  else if(!['overview','control','sensors'].includes(mode)&&Number(rate.value)<50)rate.value='125';
  for(const option of rate.options)option.disabled=Number(option.value)<50&&!['overview','control','sensors'].includes(mode);
};
on('set-schedule',async()=>{
    const name=$('schedule').value;
    await action('schedule',{name,rate:Number($('poll-rate').value)});
    paused=null;
    const loop={angle:'attitude_control',rate:'rate_control',velocity:'velocity_control'}[name];
    if(loop){$('loop').value=loop;$('loop').onchange();}
    if(name!=='overview') location.hash='sensors';
    await refresh();
});
on('waypoint-add',()=>{if(mission.waypoints.length>=16){notify('最多 16 个航点',true);return;}mission.waypoints.push([0,0,mission.cruise_height]);editMission();});
on('mission-read',async()=>{
  mission={...arrivalDefaults,...await action('mission_read')};
  editMission();
  $('mission-result').textContent='已从飞控读取当前有效任务。';
});
on('mission-upload',async()=>{
  if(!missionValid())return;
  mission=await action('mission_upload',{mission});
  editMission();
  $('mission-result').textContent='上传、提交 CRC 和逐点回读一致。';
});
on('mission-export',()=>{
  if(missionValid())download('group9-mission.json',JSON.stringify(mission,null,2));
});
$('mission-import').onchange=async e=>{
  try{
    const f=e.target.files[0];
    if(!f)return;
    if(f.size>16384)throw Error('任务文件不得超过 16 KiB');
    const m={...arrivalDefaults,...JSON.parse(await f.text())};
    if(!Array.isArray(m.waypoints)||m.waypoints.length>16||!m.waypoints.every(p=>Array.isArray(p)&&p.length===3&&p.every(Number.isFinite)))throw Error('航点格式错误');
    for(const [key,label,min,max,scale=1] of missionFields){
      if(!Number.isFinite(m[key]))throw Error(`缺少有效的任务参数「${label}」`);
      if(scale!==1){
        const value=m[key]*scale;
        if(value<min||value>max||Math.abs(value-Math.round(value))>1e-8)
          throw Error(`「${label}」应为 ${min}～${max} 的整数`);
      }
    }
    mission=m;
    editMission();
    notify('已导入编辑区，尚未上传。');
  }catch(err){notify(err.message,true);}
  e.target.value='';
};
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
$('profile').onchange=()=>{const sim=$('profile').value==='simulation';$('port').disabled=sim;const usb=$('profile').value==='nrf-v2';$('baud').disabled=sim||usb;if(usb)$('baud').value='115200';$('profile-note').textContent=sim?'运行真实 C++ 核心，传感器和速度响应使用仿真输入。':$('profile').value==='uart-raw32'?'USART1 直连，115200 / 8N1。':'选择 CH340 串口。USB V2 使用 115200 / 8N1，配对设置见通信协议第 7.1 节。';};
on('dismiss',()=> $('notice').hidden=true);
on('open-connection',async()=>{
    if(state.connected){
        $('profile').value=state.profile;
        $('port').value=state.port||'';
        $('baud').value=state.baud||115200;
        $('profile').onchange();
    }
    if($('connection-dialog').open){$('connection-dialog').close();return;}
    $('connection-dialog').show();
    $('open-connection').setAttribute('aria-expanded','true');
    const ports=await api('/api/ports');
    $('ports').innerHTML=ports.map(p=>`<option value="${escape(p.device)}">${escape(p.description)}</option>`).join('');
    if(ports.length===1 && !$('port').value) $('port').value=ports[0].device;
});
on('close-connection',()=> $('connection-dialog').close());
$('connection-dialog').onclose=()=>{
    $('open-connection').setAttribute('aria-expanded','false');
    document.body.append($('notice'));
};
document.addEventListener('keydown',e=>{
    if(e.key==='Escape' && $('connection-dialog').open){
        $('connection-dialog').close();
        $('open-connection').focus();
    }
});
document.addEventListener('pointerdown',e=>{
    if($('connection-dialog').open && !e.target.closest('#connection-dialog,#open-connection')) $('connection-dialog').close();
});
$('freeze').onclick=()=>{
    paused=paused?null:{buffer:traces.copy(),plan:structuredClone(state.mission||mission),
        origin:latest('origin'),group:scopeGroup()};
    render();
};
$('clear-track').onclick=()=>{
    traces.clearTrack();
    render();
};
$('span').onchange=render;
$('filter').oninput=renderGroups;
$('loop').onchange=()=>{
    const names=$('loop').value==='velocity_control'?['前向','右向','垂直']:['横滚','俯仰','偏航'];
    names.forEach((name,i)=>text($('axis').options[i],name));
    render();
};
window.addEventListener('resize',()=>{
    render();
    if(activeView==='mission')drawMap('plan-map',mission);
});
(async()=>{
    try{
        editMission();
        $('profile').onchange();
        $('loop').onchange();
        await document.fonts.ready;
        await refresh();
        route();
        setInterval(refresh,200);
    }catch(e){notify(e.message,true);}
})();
