// Optional real-browser integration check. Requires Node 22 and the local skill's CDP helper.
// All control actions are confined to an explicitly selected simulator.
import {pathToFileURL} from 'node:url';
import {mkdirSync,writeFileSync,existsSync} from 'node:fs';
import {resolve} from 'node:path';
const helper=process.env.G9_CDP_HELPER||'C:/Users/Qiushi/.agents/skills/design-taste-frontend/scripts/lib/cdp.mjs';
const {Browser,sleep}=await import(pathToFileURL(helper).href);
const url=process.argv[2]||'http://127.0.0.1:8765/';
const browser=await Browser.launch();const outcomes=[];
mkdirSync('build/browser-check',{recursive:true});
try{
 const page=await browser.newPage();await page.goto(url);
 const mode=await page.eval(()=>state.mode);
 if(mode!=='simulation')throw Error('Browser test requires an explicitly connected simulator');
 const check=async(name,fn)=>{const result=await page.eval(fn);if(!result)throw Error(name);outcomes.push({name,passed:true});};
 await check('simulation identified and telemetry received',()=>state.connected&&state.latest.navigation&&document.querySelector('#mode-label').textContent==='离线仿真');
 await check('board performance metrics not fabricated in simulator',()=>{
   const resources=state.latest.resources?.values;
   return resources&&resources.stack_free_bytes===null&&resources.rc_rx_gap_max_ms===null&&document.querySelector('#link-values').textContent.includes('未做板上测量');
 });
 await check('recording failure visible without disabling STOP',()=>{
   const prior=state.recording;state.recording={error:'injected disk full',dropped:7};render();
   const ok=document.querySelector('#finding').textContent.includes('数据不完整')&&!document.querySelector('#stop').disabled;
   state.recording=prior;render();return ok;
 });
 await check('long errors do not shift plots or replace their SVG',()=>{
   const plot=$('height-chart'), svg=plot.querySelector('svg'), prior=state.error;
   const before=plot.getBoundingClientRect();
   state.error='记录失败，暂时无法写入数据。'.repeat(20);render();
   const after=plot.getBoundingClientRect();
   state.error=prior;render();
   return svg && svg===plot.querySelector('svg') && before.top===after.top && before.width===after.width;
 });
 await check('gaps are blank and subpixel peaks survive compression',()=>{
   const rows=[0,1,2,3,4,5,6,7,8,9].map(t=>({t,values:{v:t===2?500:t===4?null:1}}));
   const path=tracePath({rows,field:'v',gap:2}, t=>t/10, v=>v);
   return path.includes('500.00') && path.split('M').length===3;
 });
 await check('sensor diagnostics explicit simulated origin',()=>state.latest.sensor_health?.values.ready_mask&128);
 await check('delayed diagnostics distinguish queued from fused',()=>{
   const saved=state.latest.navigation_health,view=activeView;
   if(!saved||saved.values.delayed_enabled!==0)return false;
   state.latest.navigation_health={...saved,values:{...saved.values,flow_result:2,pending_flow:13}};
   activeView='sensors';render();
   const ok=document.querySelector('#sensor-groups').textContent.includes('2 · 已排队，尚未融合');
   state.latest.navigation_health=saved;activeView=view;render();return ok;
 });
 await check('invalid navigation hidden without rewriting raw values',()=>{
   const old=state.latest.status.values.flags;state.latest.status.values.flags=0;render();
   const ok=document.querySelector('#height').textContent==='—'&&document.querySelector('#position-error').textContent==='—'&&state.latest.navigation.values.height_m!=null;
   state.latest.status.values.flags=old;render();return ok;
 });
 await check('initialization and missing samples distinguished',()=>{
   const old=state.latest.sensor_health;const prior=state.source_simulation;state.source_simulation=false;
   state.latest.sensor_health={...old,values:{...old.values,ready_mask:30,seen_mask:0}};render();
   const ok=document.querySelector('#health-rows').textContent.includes('初始化失败')&&document.querySelector('#health-rows').textContent.includes('尚无成功样本');
   state.latest.sensor_health=old;state.source_simulation=prior;render();return ok;
 });
 await check('fresh receipt cannot show old motor or control output as current',()=>{
   const saved=state.latest,view=activeView;state.latest=structuredClone(saved);activeView='sensors';
   for(const name of ['motors','rate_control','attitude_control','velocity_control'])state.latest[name].sample_state='stale';
   state.latest.motors.values.pwm1_percent=99;state.latest.rate_control.values.roll_output=99;render();
   const ok=!document.querySelector('#motors').textContent.includes('99')&&!document.querySelector('#loop-rows').textContent.includes('99')&&document.querySelector('#sensor-groups').textContent.includes('样本或遥测过期');
   state.latest=saved;activeView=view;render();return ok;
 });
 await page.eval(async()=>{await action('command',{command:0});mission={waypoints:[[.5,0,.3],[.5,.5,.3],[0,0,.3]],cruise_height:.3,speed:.2,acceleration:.3,dwell:.5,fence:6,timeout:60};location.hash='mission';editMission();});
 await page.eval(async()=>{document.querySelector('#mission-upload').click();});await sleep(800);
 await check('mission upload/readback visible',()=>document.querySelector('#mission-result').textContent.includes('逐点回读一致'));
 await page.eval(()=>{location.hash='parameters';});
 await sleep(400);
 await check('zero command available while stopped',()=>!document.querySelector('#imu-zero').disabled);
 await page.eval(()=>{const saved=window.confirm;window.confirm=()=>true;document.querySelector('#imu-zero').click();setTimeout(()=>window.confirm=saved,100);});
 await sleep(550);
 await check('zero operation blocks duplicate commands',()=>state.zero_result==='QUEUED'&&document.querySelector('#imu-zero').disabled);
 await sleep(2300);
 await check('zero operation completed',()=>state.zero_result==='OK'&&document.querySelector('#zero-status').textContent.includes('仿真'));
 await page.eval(async()=>{location.hash='parameters';document.querySelector('#parameters-read').click();});await sleep(800);
 await check('parameter bank read',()=>Object.keys(parameterValues).length===24&&catalog.length===87);
 await page.eval(async()=>{const e=document.querySelector('[data-parameter="1"]');e.value='1.1';e.dispatchEvent(new Event('input'));document.querySelector('#parameters-stage').click();});await sleep(800);
 await check('staged differs from active',()=>Math.abs(parameterValues[1].pending-1.1)<1e-5&&Math.abs(parameterValues[1].active-.8)<1e-5);
 if(existsSync('build/research/calibration-browser.json')){
   const doc=await page.send('DOM.getDocument');
   const field=await page.send('DOM.querySelector',{nodeId:doc.root.nodeId,selector:'#calibration-import'});
   await page.send('DOM.setFileInputFiles',{nodeId:field.nodeId,files:[resolve('build/research/calibration-browser.json')]});await sleep(300);
   await check('calibration report preview',()=>calibrationReport?.accepted&&!document.querySelector('#calibration-stage').disabled);
   await page.eval(()=>document.querySelector('#calibration-stage').click());await sleep(800);
   await check('calibration staged and read back without applying',()=>parameterValues[35]?.active===1&&Math.abs(parameterValues[35].pending-1.03)<.002&&parameterValues[19].pending===0);
 }
 await page.eval(async()=>{await action('command',{command:7});await action('command',{command:1});await action('command',{command:2});location.hash='overview';});await sleep(1500);
 await check('real mission starts through UI API',()=>state.latest.status.values.run_state===2&&state.latest.status.values.mission_state!==0);
 for(const width of [1440,768,390]){
   await page.setViewport({width,height:width===390?844:900});await sleep(500);
   for(const view of ['overview','sensors','mission','parameters','recordings']){
     await page.eval(v=>{location.hash=v;},view);await sleep(350);
     await check(`${view} fits ${width}`,()=>document.documentElement.scrollWidth<=innerWidth+1);
     await page.screenshot({path:`build/browser-check/${view}-${width}.jpg`});
   }
 }
 await page.setViewport({width:1440,height:900});
 await page.eval(()=>{location.hash='sensors';$('schedule').value='imu';$('schedule').onchange();$('poll-rate').value='50';$('set-schedule').click();});
 await sleep(2000);
 await check('ordinary IMU mode plots three axes without scope',()=>state.schedule==='imu'&&$('scope-panel').hidden&&$('signal-chart').querySelectorAll('path[d*="L"]').length===3);
 await check('raw fields open single traces, even when paused',()=>{
    $('freeze').click();
    const draw = field=>document.querySelector(`.plot-field[data-group="raw_imu"][data-field="${field}"]`).click();
    draw('ax'); draw('gy');
    const ok=$('signal-legend').textContent==='gy'&&$('signal-chart').querySelectorAll('path[d*="L"]').length===1;
    $('freeze').click(); return ok;
 });
 await check('frame counter handles split bursts, wrap, gaps and mode changes',()=>{
    const counter=new LinkWindow();
    const sample=(now,sequence,stream_gaps,seq,schedule='gyro')=>counter.add({connected:true,streaming:true,epoch:'test',schedule,poll_rate:250,sequence,stream_gaps,history:seq.map(sequence=>({sequence}))},now);
    sample(0,1,18,[65535]);sample(400,5,18,[65535,65535,0,0]);sample(1200,9,19,[0,2,2,2]);
    const w=counter.read(); sample(1400,10,19,[1],'accel');
    return w.got===2&&w.lost===1&&w.pct==='33.3'&&!counter.read();
 });
 await page.eval(async()=>{location.hash='overview';document.querySelector('#schedule').value='accel';document.querySelector('#schedule').onchange();document.querySelector('#set-schedule').click();});
 await sleep(1500);
 await check('scope subscription and distinct sample clock',()=>state.streaming&&state.poll_rate===250&&state.distinct_per_second.scope_accel>400&&document.querySelector('#stream-status').textContent.includes('主动推流'));
 await page.eval(()=>{location.hash='sensors';});await sleep(500);
 await check('scope renders samples',()=>!document.querySelector('#scope-panel').hidden&&document.querySelector('#scope-chart path[d*="L"]')&&document.querySelector('#scope-rate').textContent.includes('样本/秒'));
 await sleep(3600);
 await check('scope history spans multiple seconds and polling is incremental',()=>{
   const rows=traces.window('scope_accel',15000);
   return rows.length>1800 && rows.at(-1).t-rows[0].t>4000 && state.history.length<1000;
 });
 await page.eval(()=>{
   $('span').value='60';$('span').onchange();$('freeze').click();
   const p=$('scope-chart').querySelector('path');
   window.savedTrace={node:p, d:p.getAttribute('d'), sequence:state.sequence};
 });
 await sleep(700);
 await check('freeze holds geometry while telemetry advances',()=>{
   const p=$('scope-chart').querySelector('path');
   return p===savedTrace.node && p.getAttribute('d')===savedTrace.d && state.sequence>savedTrace.sequence;
 });
 await check('resume catches up without dropping the old samples',()=>{
   $('freeze').click();
   const rows=traces.window('scope_accel',60000);
   return savedTrace.node.getAttribute('d')!==savedTrace.d && rows.at(-1).t-rows[0].t>4500;
 });
 await check('raw field search survives refresh',()=>{
   $('filter').value='ax';render();
   const ok=!cards.get('scope_accel').hidden && cards.get('barometer').hidden;
   $('filter').value='';render();return ok;
 });
 await page.screenshot({path:'build/browser-check/scope.jpg'});
 await page.setViewport({width:390,height:844});await sleep(500);
 await check('scope fits phone',()=>document.documentElement.scrollWidth<=innerWidth+1);
 await page.screenshot({path:'build/browser-check/scope-phone.jpg'});
 await page.eval(async()=>{await action('command',{command:0});location.hash='recordings';await loadLogs();});
 await check('raw logs and CSV downloads present',()=>document.querySelectorAll('[data-replay]').length>0&&document.querySelector('a[href^="/api/csv/"]'));
 await page.eval(async()=>{const name=document.querySelector('[data-replay]').dataset.replay;await action('replay',{file:name,speed:5});location.hash='overview';});await sleep(500);
 await check('replay disconnects commands',()=>state.mode==='replay'&&!state.connected&&document.querySelector('#stop').disabled);
 if(page.consoleErrors.length)throw Error(page.consoleErrors.join('\n'));
 outcomes.push({name:'browser console',passed:true});
 console.log(JSON.stringify(outcomes,null,2));
}finally{writeFileSync('build/browser-check/results.json',JSON.stringify(outcomes,null,2));await browser.close();}
