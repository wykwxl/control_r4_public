// 功能与用途：显示R5遥测、联合步骤和诊断，并提交绑定现场状态的操作。
'use strict';
const $ = id => document.getElementById(id);
const COLORS = ['#087e83', '#dc8b38', '#4378d0', '#9c74c9'];
const CUPS = [[4, '左前'], [8, '右后'], [12, '右前'], [16, '左后']];
const LEG = ['左前', '右前', '左后', '右后'];
const PHASE = {IDLE:'空闲', CHECKING:'检查起始状态', STARTING:'正在建立任务', MANUAL_WAIT:'等待人工放行', POSITIONING:'准备姿态', BUILD_FOUR:'四杯建压', BODY_SHIFT:'推身及停稳', VENT_LEG:'目标脚排气', SWING_LEG:'摆腿及落脚', REATTACH_LEG:'落脚后重新抽气', VENT_PAIR:'对角组排气', SWING_PAIR:'对角组摆腿及落脚', REATTACH_PAIR:'对角组重抽', COMPLETE:'已完成', STOPPED:'已停止', FAULT:'本轮故障结束', INTERRUPTED:'任务进程中断'};
const SOURCE = {WAIT:'回零就绪', RETURN_HOME:'回零中', VERIFY_HOME:'回零收敛', BRIDGE:'准备姿态过渡', VERIFY_START:'准备姿态确认', R5_STAGE_READY:'准备姿态保持', body_shift:'机身前移', body_settle:'推身收敛', R5_STAGE_BEFORE_LIFT:'抬腿前保持', lift:'抬腿', travel:'前摆', lower:'下降', touchdown:'落脚', R5_STAGE_LANDING_SETTLE:'落脚收敛', R5_STAGE_LANDED:'落脚后保持', STAGE_COMPLETE:'末态保持', done:'末态保持', CURRENT_HOLD:'当前姿态保持', FAULT_HOLD:'电机故障保持'};
const G2_PHASE = {LIFT:'抬升', LIFT_ADVANCE:'抬升及前摆', PEAK_HOLD_ADVANCE:'保持抬升高度及前摆', LOWER_ADVANCE:'下降及前摆', LOWER:'下降', CONTACT_HOLD:'落脚保持'};
const DEVICE_CONFIRM = {
  motor_start:'确认已独立承托、足端脱附、泵阀全 OFF，可以启动电机并回零。',
  motor_service_stop:'停服将尝试撤掉电机控制力。确认已独立承托、足端脱附且泵阀全 OFF。',
  gas_service_stop:'确认足端脱附且八路已 OFF，可以停止吸盘监测。',
  motor_home:'确认已独立承托、足端脱附、泵阀全 OFF，可以回零。',
  motor_hold:'确认让电机停止推进并保持当前输出。', motor_check:'确认独立承托。该检查将发送 STOP 并读取反馈。',
  motor_trial:'确认已独立承托、足端脱附、活动范围无阻挡且泵阀全 OFF。',
  motor_next:'确认已独立承托、足端脱附、活动范围无阻挡且泵阀全 OFF。',
  joint_release:'确认机身已独立承托，选中轴卸除控制力时机身和腿部有支撑。',
  joint_lock:'确认待锁回关节已停稳，周围无人手或物体妨碍。',
  gas_pump:'确认机身已独立承托，可以让所选吸盘抽气。', gas_vent:'确认机身已独立承托，可以让所选吸盘排气。',
  gas_off:'确认机身已独立承托，可以停泵关阀。实际脱附需现场核对。',
  gas_cancel:'确认结束旧气路许可。泵阀保持当前输出。',
};
const DEVICE_READ = new Set(['motor_validate','motor_logs','gas_status','gas_logs','scheduler_status']);
const DEVICE_SESSION = new Set(['motor_home','motor_hold','motor_trial','motor_next','joint_release','joint_lock']);
const GAS_MANUAL_STATES = new Set(['WAIT','CURRENT_HOLD','MOTION_HOLD','MANUAL_HOLD','STAGE_COMPLETE','FAULT_HOLD']);
const HOME_STATES = new Set(['WAIT','CURRENT_HOLD','MOTION_HOLD','MANUAL_HOLD','STAGE_COMPLETE','STAGE_BLOCKED','STICK_PARK']);
const FAILED_TASK = new Set(['FAULT','INTERRUPTED']);
const fragmentKey = new URLSearchParams(location.hash.slice(1)).get('control');
let key = fragmentKey || '', keyBoot = null;
if (location.hash) history.replaceState(null, '', location.pathname);
let state = {}, trends = [], online = false, boot = null, pending = null, submittedOffer = null, held = false, trendReady = false, historyBusy = false;
let catalogBoot = null;
let displayedJob = null;
const fmt = (n, digits=2) => Number.isFinite(n) ? n.toFixed(digits) : '—';
const text = (id, value) => { $(id).textContent = value; };
function node(tag, content, cls) { const n=document.createElement(tag); if (content!==undefined) n.textContent=content; if (cls) n.className=cls; return n; }
function message(value, error=false) { text('action-message', value); $('action-message').classList.toggle('error', error); }
let approvedFree=null, pendingFree=null;
function saveKey(value){
  approvedFree=null; pendingFree=null;
  key=value;keyBoot=value?boot:null;
  if(value&&boot){sessionStorage.setItem('r5-control',value);sessionStorage.setItem('r5-control-boot',boot);}
  else{sessionStorage.removeItem('r5-control');sessionStorage.removeItem('r5-control-boot');}
}
function requestId() { const a=new Uint8Array(16); crypto.getRandomValues(a); return Array.from(a, v=>v.toString(16).padStart(2,'0')).join(''); }
async function api(url, options={}, timeout=1800) {
  const abort=new AbortController(), timer=setTimeout(()=>abort.abort(), timeout);
  try { const r=await fetch(url, {...options, signal:abort.signal, cache:'no-store'}); const v=await r.json(); if(!r.ok){const e=new Error(v.error||`HTTP ${r.status}`);e.status=r.status;throw e;} return v; }
  finally { clearTimeout(timer); }
}
function sourcePhase(phase){
  if(phase==='R5_STAGE_FREE_READY')return '准备姿态保持';
  if(phase==='R5_STAGE_V3_READY')return 'V3 准备姿态保持';
  if(phase==='R5_STAGE_V3_LANDED')return 'V3 落脚后保持';
  if(phase==='R5_STAGE_FREE_LANDED')return '落脚后保持';
  const g2 = /^R5_BIPED_G2_([AB])_(.+)$/.exec(phase||'');
  return g2?`${g2[1]} 组${G2_PHASE[g2[2]]||g2[2]}`:SOURCE[phase]||phase||'—';
}
function profileList(){
  const free=state.catalog?.free_combined;
  return [...(state.catalog?.profiles||[]),...(free?.variants?[free]:[])];
}
function freeScope(){
  return JSON.stringify([boot,state.task?.job,state.motor?.stage_session,state.gas?.stage?.session,
    $('free-key').value,$('free-variant').value]);
}
function loadFreeKeys(){
  const free=state.catalog?.free_combined, variant=$('free-variant').value;
  const keys=variant?free?.variants?.[variant]:free?.keys;
  const select=$('free-key'), previous=select.value;
  select.replaceChildren(new Option('请选择方向与首腿',''),...(keys||[]).map(k=>
    new Option(({w:'前进',s:'后退',a:'左转 90°',d:'右转 90°'})[k[1]]+' · '+LEG[Number(k[0])-1]+' · '+k,k)));
  if(keys?.includes(previous))select.value=previous;
}
function previewFree(){
  const key=$('free-key').value, variant=$('free-variant').value;
  if(!key)return [];
  const order=[0,3,1,2], offset=order.indexOf(Number(key[0])-1);
  const first=[...order.slice(offset),...order.slice(0,offset)];
  const count='ad'.includes(key[1])?90/Number(variant.split('-')[0]||10):1;
  return [first,...Array.from({length:count-1},()=>variant?first:order)].flat();
}
function loadCatalog() {
  if(!state.catalog || catalogBoot===boot)return;
  for(const [id, list] of [['profile',profileList()],['motor-trial',state.catalog.motor_trials]]){
    const select=$(id), selected=select.value;
    select.replaceChildren(...list.map(p=>new Option(p.label,p.id)));
    if(list.some(p=>p.id===selected))select.value=selected;
  }
  loadFreeKeys();approvedFree=null;catalogBoot=boot;
}
function profile(){return profileList().find(p=>p.id===$('profile').value);}
function selectedAutoAdvance(p=profile()) {
  return p?.id==='single_four' && p.auto_advance===true && $('advance-mode').value==='auto';
}
function taskProfile(task){
  if(task.mode==='manual_free'&&state.catalog?.free_combined?.variants)return 'free_combined';
  if(task.mode==='manual_single_swing')return 'single_swing70';
  if(task.mode==='manual_biped'){
    if(task.timing==='g2')return 'pair_g2';
    if(task.j2_lift_deg===60&&task.j1_swing_deg===25)return 'pair_60_25';
    if(task.j2_lift_deg===35&&task.j1_swing_deg===40)return 'pair_default';
  }
  if(task.mode==='manual_four_legs'){
    if(task.pid_trial===true)return 'single_four70_pid';
    return task.lift_profile==='lift70'?'single_four70':'single_four';
  }
  return '';
}
function program(steps, cycles, leftRear=false, body=false, swingAdvance=false) {
  const result=['准备姿态并停稳', '四杯抽气确认'];
  if(body)return [...result,'四吸推身及停稳'];
  if(cycles){
    for(let i=0;i<cycles;i++)for(const group of ['A组（左前＋右后）','B组（右前＋左后）'])
      result.push(`第${i+1}周期 ${group}排气`,`${group}摆腿并落脚`,`${group}重抽确认`);
    return result;
  }
  const legs=leftRear?[[16,'左后']]:CUPS.slice(0,steps);
  if(swingAdvance){
    legs.forEach(([,name])=>result.push(`${name}排气并确认脱附`,`${name}摆腿、机身推进与落脚`,`${name}重新抽气确认`));
    return result;
  }
  legs.forEach(([,name],i)=>result.push(i===0?'首次推身并停稳':`推身，为${name}准备`, `${name}排气确认`, `${name}摆腿、落脚并收敛`, `${name}重新抽气确认`));
  return result;
}
// The motor stop does not share PAUSE's queue, job identity or telemetry gate.
let motorStopRequest=null, motorStopNotice='';
function updateMotorStop(){
  const b=$('motor-estop'), stop=state.motor_estop;
  const supported=stop?.revision===1;
  if(online && stop?.latched===true)motorStopNotice='';
  const locked=stop?.latched===true;
  b.disabled=!key || !boot || !supported || !!motorStopRequest;
  b.textContent=motorStopRequest?'软急停发送中':motorStopNotice ||
    (locked?(online?'已锁定 · 卸力待核':'失联 · 上次已锁'):
      !boot?'软急停未连接':!supported?'板端无软急停':!key?'软急停需授权':
      stop.latched!==false?'锁定未知 · 软急停':online?'电机软急停':'失联 · 尝试软急停');
  if(locked || motorStopRequest || motorStopNotice || (supported && stop.latched!==false)){
    // Block stale action callbacks until the board reports a deliberate reset.
    return true;
  }
  return false;
}
async function requestMotorStop(){
  if(!key || !boot || motorStopRequest || state.motor_estop?.revision!==1)return;
  const payload={request_id:requestId(),op:'motor_estop',boot_id:boot};
  motorStopRequest=payload;
  updateMotorStop();
  try{
    const reply=await api('/api/action',{method:'POST',headers:{'Content-Type':'application/json',Authorization:'Bearer '+key},body:JSON.stringify(payload)},2500);
    if(boot!==payload.boot_id || reply.request_id!==payload.request_id || reply.op!=='motor_estop' ||
       reply.status!=='DONE' || reply.result?.ok!==true)throw new Error(reply.result?.message || '锁定回执未确认');
    motorStopNotice='已受理 · 卸力待核';
    message('板端已受理软急停。各轴卸力未确认，泵阀未主动切换。',true);
  }catch(error){
    motorStopNotice='软急停未确认';
    message('软急停未确认，请立即按现场规程隔离动力。'+error.message,true);
  }finally{
    motorStopRequest=null;
    controls();
  }
}
$('motor-estop').addEventListener('click',requestMotorStop);

function onceArgs(direction){
  const m=state.motor||{}, profile=$('once-profile').value, pair=profile==='pair-v2';
  const keys=pair?direction:($('once-leg').value||(direction==='s'?'4':'1'))+direction;
  if(!state.catalog?.motor_once?.[profile]?.includes(keys))return null;
  const cycles='ws'.includes(direction)?Number($('once-cycles').value):1;
  if(![1,2,4].includes(cycles))return null;
  const args={session:m.stage_session,run:m.stage_run,profile,keys,isolated:$('once-isolated').checked};
  if(cycles>1){
    if(m.motor_cycles_revision!==1||!state.catalog.motor_cycles?.includes(cycles))return null;
    args.cycles=cycles;
  }
  return args;
}
function onceControls(eligible,busy){
  const m=state.motor||{}, profile=$('once-profile').value, pair=profile==='pair-v2';
  const supported=state.catalog?.motor_once?.[profile]&&m.motor_once_revision===1;
  const matching=pair?m.turn30_p002_match===true:m.free_v3_config_ready===true;
  const multi=m.motor_cycles_revision===1&&state.catalog?.motor_cycles?.includes(4);
  $('once-cycles').disabled=busy||!multi;
  for(const id of ['once-profile','once-leg','once-isolated'])$(id).disabled=busy;
  $('once-leg-field').classList.toggle('hidden',pair);
  for(const dir of 'wsad'){
    $('once-'+dir).disabled=!(eligible&&!busy&&supported&&matching&&onceArgs(dir));
  }
  const note=pair?'双足转向目标 30°':profile.endsWith('-optimized')?'优化档仅前进':'单足转向目标 90°，默认后退右后起步，其余左前';
  const leg=['左前','右前','左后','右后'][m.stage_leg];
  const cycles=m.motor_cycles>0?['周期 '+m.motor_cycle+'/'+m.motor_cycles,
    '已停稳 '+m.motor_cycles_completed+' 周期',
    m.motor_once_action==='v3'&&m.status_state!=='PREPARE_RUN'?'摆腿完成 '+m.completed_steps+'/'+m.requested_steps:'',
    leg&&m.status_state==='CSV'?leg:'',
    m.motor_last_cycle_s>0?'上周期 '+m.motor_last_cycle_s.toFixed(2)+' s':''].filter(Boolean).join(' · '):'';
  const progress=m.stage_profile==='r5_motor_once'?[m.status_fresh?'':'末次记录',m.status_state,m.motor_once_action,
    cycles,m.source_samples_sent+' 帧',m.request_error].filter(Boolean).join(' · '):'';
  text('once-note',progress||(!supported?'等待支持独立步态的新版电机后台':!matching?'档位与电机配置不匹配':note+'。仅开放可用方向，需已回零 WAIT。'));
}
function onceDirection(direction){
  controls();
  const button=$('once-'+direction), args=onceArgs(direction);
  if(!args||!button||button.disabled||!$('once-panel').open)return;
  const target='ad'.includes(direction)?(args.profile==='pair-v2'?'一次，目标 30°':'一次，目标 90°'):
    '连续 '+(args.cycles||1)+' 周期'+(args.profile==='pair-v2'?'':'，共 '+4*(args.cycles||1)+' 次摆腿');
  const context=args.isolated?'气路已物理隔离且服务已停。':'将核对泵阀 OFF。';
  if(!window.confirm($('once-profile').selectedOptions[0].text+' · '+button.textContent+' '+args.keys+' · '+target+
    '。确认独立承托、足端脱附、泵阀 OFF、净空充足。'+context+'停稳自动推进，失联可能完成全部已确认动作。'))return;
  return sendAction('device',{command:'motor_once',args,confirmed:true});
}

function controls() {
  const motorBlocked=updateMotorStop();
  const task=state.task||{}, m=task.manual||{}, fresh=online && Number.isFinite(state.collector_age_s) && state.collector_age_s<2;
  const access=Boolean(key), terminal=task.active===false && !state.task_read_error;
  text('access',access?'已载入控制密钥':'只读连接'); $('access').className=`pill ${access?'good':'muted'}`;
  $('connect-key').disabled=!online;
  $('disconnect-key').disabled=!access||!!pending;
  const gas=state.gas||{}, motor=state.motor||{};
  const motorFresh=fresh && motor.status_fresh && Boolean(motor.stage_session);
  const released=(motor.released_joints||[]).flatMap((yes,i)=>yes?[`J${i+1}`]:[]);
  const gasInactive=gas.stage?.active===false && gas.biped_stage?.active===false;
  const gasFault=Boolean(gas.stage?.fault || gas.biped_stage?.fault);
  const gasOutputsOff=gas.live && !gas.relay_error && Array.isArray(gas.coils) && gas.coils.length===8 && gas.coils.every(v=>v===false);
  const gasIdle=gasOutputsOff && gasInactive && !gasFault && !gas.pressure_monitor_error;
  const validPressure=CUPS.every(([id])=>gas.pressures?.[id]?.fresh_now===true);
  const atWait=motorFresh && motor.status_state==='WAIT' && motor.home_verified && !motor.stage_active && !motor.fault_hold && !released.length;
  const gasOk=$('once-isolated').checked?!gas.live:gasOutputsOff&&gasInactive&&!gasFault;
  onceControls(!motorBlocked&&access&&terminal&&atWait&&motor.live&&gasOk&&motor.ready&&
    motor.foc_confirmed&&motor.foc_ready===16&&!motor.request_error&&Number.isInteger(motor.stage_run),
    Boolean(pending||task.active||motor.stage_active));
  const gasManual=gas.live && (!motorFresh || (!motor.stage_active && GAS_MANUAL_STATES.has(motor.status_state)));
  const chosen=profile(), hasAutoAdvance=chosen?.id==='single_four' && chosen.auto_advance===true;
  const free=chosen?.id==='free_combined';
  for(const name of ['free-variant','free-key']){
    $(name+'-field').classList.toggle('hidden',!free);
    $(name).disabled=Boolean(task.active||pending);
  }
  const taskReady=!motorBlocked && fresh && access && terminal && !pending && Boolean(chosen) && (!free||Boolean($('free-key').value));
  $('start').disabled=!(taskReady && atWait && motor.live && gasIdle && validPressure && (!free||approvedFree===freeScope()));
  text('start',free&&!task.active&&approvedFree!==freeScope()?'请先实时预检':selectedAutoAdvance(chosen)?'开始自动推进':terminal&&task.job?'开始新任务':'开始任务');
  $('preflight').disabled=!taskReady;
  $('profile').disabled=Boolean(task.active||pending);
  $('advance-mode-field').classList.toggle('hidden',!hasAutoAdvance || task.active===true);
  $('advance-mode').disabled=$('profile').disabled || !hasAutoAdvance;
  $('cycles').disabled=$('profile').disabled;
  $('cycles-field').classList.toggle('hidden',!chosen?.biped);
  const offer=m.offer?`${task.job}:${m.step}:${m.offer}`:null;
  $('next').disabled=!(!motorBlocked && fresh && access && task.active && !m.automatic && m.state==='WAIT_OPERATOR' && m.ready && offer && offer!==submittedOffer && !pending);
  $('stop').disabled=!(access && task.job && task.active && pending?.op!=='stop');
  text('stop',terminal&&task.job?'本轮已停止推进':'停止推进，保持输出');
  $('next').firstChild.textContent=terminal&&task.job?'本轮已结束 ':m.automatic?'板端自动推进 ':m.ready?`放行第${m.step+1}段 `:'等待当前段完成 ';
  text('joint-release-state',motorFresh?(released.length?`已释放 ${released.join('、')}`:'当前没有释放轴'):'电机反馈尚未确认');
  text('device-state',`电机 ${motorFresh?motor.status_state:'未确认'} · 吸盘 ${gas.live?'监测中':'离线'}`);
  text('key-hint',state.persistent_key?'固定网址由板端提供，控制密钥存放在板端。':'临时启动时，板端输出的完整地址可以自动载入控制密钥。');
  const enabled={
    gas_start:!gas.live, motor_start:!motorFresh && gasIdle && validPressure, motor_check:!motorFresh,
    motor_hold:motorFresh,
    motor_service_stop:gasIdle, gas_service_stop:gasOutputsOff && gasInactive,
    motor_home:motorFresh && gasIdle && !motor.stage_active && !motor.fault_hold && !released.length && HOME_STATES.has(motor.status_state),
    motor_trial:motorFresh && gasIdle && motor.status_state==='WAIT' && motor.home_verified && !!$('motor-trial').value,
    motor_next:motorFresh && gasIdle && motor.stage_active && motor.stage_ready && ['r5_single_leg','r5_biped'].includes(motor.stage_profile),
    joint_release:motorFresh && gasIdle && !motor.stage_active && !motor.fault_hold,
    joint_lock:motorFresh && gasIdle && !motor.stage_active && !motor.fault_hold && released.length>0,
    gas_pump:gasManual, gas_vent:gasManual, gas_off:gasManual, gas_cancel:gas.live,
  };
  document.querySelectorAll('[data-device]').forEach(button=>{
    const command=button.dataset.device;
    const blocked=motorBlocked && ['motor_start','motor_home','motor_trial','motor_next','joint_release','joint_lock'].includes(command);
    button.disabled=!(!blocked && fresh && access && !pending && (DEVICE_READ.has(command) || (terminal && enabled[command])));
  });
  const recovering=terminal && Boolean(task.job);
  $('recovery').classList.toggle('hidden', !recovering);
  if(!recovering)return;
  const show={
    motor_hold:motorFresh && !motor.fault_hold && (motor.stage_active || !GAS_MANUAL_STATES.has(motor.status_state)),
    gas_start:!gas.live,
    gas_vent:gas.live && (!gasOutputsOff || !atWait),
    gas_off:gas.live && !gasOutputsOff,
    gas_service_stop:gas.live && (gasFault || Boolean(gas.pressure_monitor_error)),
    motor_service_stop:!motorFresh || Boolean(motor.fault_hold),
    motor_start:!motorFresh,
    motor_home:motorFresh && !motor.fault_hold && !atWait,
  };
  $('recovery').querySelectorAll('[data-device]').forEach(button=>{
    const command=button.dataset.device;
    const stage=button.dataset.profile==='biped'?gas.biped_stage:gas.stage;
    const visible=command==='gas_cancel'?gas.live && Boolean(stage?.active || stage?.fault):show[command];
    button.classList.toggle('hidden', !visible);
  });
  let guidance;
  if(!fresh)guidance='等待板端实时状态，恢复按钮暂不可用。';
  else if(!access)guidance='载入控制密钥后可执行恢复操作。';
  else if(pending)guidance='正在核对上一条操作的结果。';
  else if(motorFresh && motor.stage_active)guidance='电机分段仍活动。先保持当前电机输出，再处理吸盘和回零。';
  else if(motorFresh && ['RETURN_HOME','VERIFY_HOME'].includes(motor.status_state))guidance='电机正在回零，等待 WAIT。';
  else if(!gas.live)guidance='启动吸盘监测，确认泵阀读回、许可和压力。';
  else if(!gasInactive)guidance='先撤销仍活动的气路许可，再处理吸盘。';
  else if(!gasOutputsOff)guidance='独立承托机身，四杯排气并确认实际脱附，再停泵关阀。';
  else if(gasFault || gas.pressure_monitor_error)guidance='泵阀已 OFF。处理气路问题后，若故障仍锁存，确认脱附后停止并重新启动吸盘监测。';
  else if(!motorFresh || motor.fault_hold)guidance='核对电机故障与实际支撑。排故后按停电机服务、启动电机并回零的顺序恢复。';
  else if(released.length)guidance='在「关节释放与锁回」锁回已释放轴，再回零。';
  else if(!atWait)guidance='四泵四阀已 OFF。确认四脚实际脱附，再回零到 WAIT。';
  else if(!motor.live || !validPressure)guidance='已回零到 WAIT，正在等待电机和四杯有效反馈。';
  else guidance='电机已回零到 WAIT，泵阀全 OFF。选择档位，实时预检后开始新任务。';
  text('recovery-state',guidance);
}
function renderProgram() {
  const task=state.task||{}, manual=task.manual||{}, p=profile(), active=task.active===true;
  const cycles=active?(task.mode==='manual_biped'?task.cycles:0):(p?.biped?Number($('cycles').value):0);
  const count=active?task.steps||4:4;
  const freeOrder=active?(task.mode==='manual_free'?task.free_order||[]:null):p?.id==='free_combined'?previewFree():null;
  const names=freeOrder&&!freeOrder.length?[]:freeOrder?['准备姿态并停稳','四杯抽气确认',...freeOrder.flatMap(leg=>
    [LEG[leg]+'排气确认',LEG[leg]+'连续摆腿与落脚',LEG[leg]+'重新抽气确认'])]:
    program(count,cycles,active&&task.left_rear,active&&task.mode==='body_test',
      active?task.mode==='manual_single_swing':p?.id==='single_swing70');
  const completed=new Set(active?(manual.history||[]).map(h=>h.step):[]);
  const list=$('program'); list.replaceChildren();
  names.forEach((name,i)=>{ const item=node('li',name); if(completed.has(i))item.classList.add('done'); if(active&&manual.step===i){item.classList.add('current'); if(['FAULT','INTERRUPTED'].includes(task.phase))item.classList.add('failed');} list.append(item); });
  text('progress-text',`${completed.size} / ${names.length}`);
  const ended=task.active===false&&Boolean(task.job);
  const caption=manual.automatic?'自动推进':manual.ready&&manual.human_confirmation?'待现场确认':'当前等待放行';
  text('step-caption',ended?'本轮最后一步':caption);
  text('step-label',Number.isInteger(manual.step)?`第${manual.step+1}/${manual.total_steps}步 · ${manual.label}`:'尚未建立任务');
  const fault=FAILED_TASK.has(task.phase);
  const endNote=fault?[PHASE[task.phase],task.reason,task.motor_hold,task.suction_cancel].filter(Boolean).join('。'):
    '本轮已结束。可在下方恢复并开始新一轮。';
  text('step-condition',ended?endNote:manual.block_reason || (manual.ready?(manual.human_confirmation||'条件已就绪，等待你放行。'):task.active?'当前段执行中；此时点击和按键不会排队。':'开始前需两套后台正常、四泵四阀OFF、电机回零到WAIT。'));
}
function renderCups() {
  const gas=state.gas||{}, pair=(state.task?.active&&state.task?.mode==='manual_biped')||gas.biped_stage?.active;
  const stage=(pair?gas.biped_stage:gas.stage)||{}, coils=gas.coils;
  $('cups').replaceChildren();
  CUPS.forEach(([id,name],i)=>{
    const p=gas.pressures?.[id]||{}, cup=stage.cups?.[id]||{}, fresh=online&&gas.live&&p.fresh_now, card=node('article',undefined,'cup'+(fresh?'':' stale'));
    card.style.setProperty('--cup',COLORS[i]);
    const title=node('div',undefined,'cup-name'); title.append(node('b',name),node('small',`ID${id}`));card.append(title);
    const pressure=node('div',fmt(p.pressure_kpa,1),'pressure');pressure.append(node('em','kPa'));card.append(pressure);
    const bit=index=>Array.isArray(coils)&&typeof coils[index]==='boolean'?(coils[index]?'ON':'OFF'):'—';
    card.append(node('div',`泵CH${i+1} ${bit(i)}　阀CH${i+5} ${bit(i+4)}`,'cup-output'));
    card.append(node('small',`有效采样距今 ${fmt(p.age_s,2)} s`));
    card.append(node('div',fresh?(cup.ready?'本次动作已确认':cup.reason||'监测中'):'未连接或数据过期',`pill ${fresh?(cup.ready?'good':'warn'):'muted'}`));
    $('cups').append(card);
  });
  text('gas-fresh',gas.live?`继电器读回年龄 ${fmt(gas.relay_age_now_s,2)} s`:'吸盘反馈不可用');
}
function renderJoints() {
  const motor=state.motor||{}, rows=motor.joints||[], fraction=Number(state.config?.values?.support_gate_headroom_fraction), errorLimit=Number(state.config?.values?.support_gate_error_deg);
  $('joints').classList.toggle('stale',!motor.live);
  $('joints').replaceChildren();
  for(let i=0;i<16;i++){
    const j=rows.find(x=>x.joint===i+1)||{}, tr=node('tr'); if(i+1===Number($('joint-select').value))tr.classList.add('selected');
    const name=node('td',undefined,'joint-name'); name.append(node('span',`J${i+1}`),node('small',`${LEG[Math.floor(i/4)]} · 关节${i%4+1}`)); tr.append(name);
    const angle=node('td');angle.append(node('span',fmt(j.target_deg),'joint-target'),node('span',`/ ${fmt(j.q_deg)}`));tr.append(angle);
    const values=[fmt(j.error_deg),fmt(j.speed_deg_s),`${fmt(j.torque_nm)} / ${fmt(j.demand_nm)}`,fmt(j.margin_nm),`${fmt(j.kp,1)} / ${fmt(j.kd,2)}`,`${fmt(j.driver_c,0)} / ${fmt(j.winding_c,0)}`,motor.live?(j.fresh&&j.available?'新鲜':'未确认'):'过期'];
    values.forEach((v,k)=>{const td=node('td',v);if(k===0&&Number.isFinite(j.error_deg)&&Math.abs(j.error_deg)>errorLimit)td.className='warn-cell';if(k===3&&Number.isFinite(j.margin_nm)&&j.margin_nm<fraction*j.budget_nm)td.className='warn-cell';if(k===6&&(!motor.live||!j.fresh))td.className='danger-cell';tr.append(td);});
    tr.addEventListener('click',()=>{$('joint-select').value=String(i+1);renderJoints();drawCharts();});$('joints').append(tr);
  }
  text('motor-fresh',motor.live?`完整16轴采样 · 日志年龄 ${fmt(motor.age_s,2)} s`:'当前16轴数据未确认，保留数值仅供回看');
}
function render() {
  loadCatalog();
  const motor=state.motor||{}, task=state.task||{}, m=task.manual||{}, gas=state.gas||{};
  const currentProfile=taskProfile(task);
  if(currentProfile&&(task.active||task.job!==displayedJob)){
    $('profile').value=currentProfile;
    if(currentProfile==='free_combined'){
      $('free-variant').value=task.free_variant||'';loadFreeKeys();
      const direction={forward:'w',backward:'s',left:'a',right:'d'}[task.commands?.[0]];
      $('free-key').value=task.round_starts?.length===1||direction==='a'||direction==='d'?
        String((task.round_starts?.[0]??-1)+1)+direction:'';
    }
    if(task.mode==='manual_biped')$('cycles').value=String(task.cycles);
  }
  displayedJob=task.job||null;
  text('network',online?'已连接驱动板':'连接中断');$('network').className=`pill ${online?'good':'bad'}`;
  text('clock',state.wall_time_ms?new Date(state.wall_time_ms).toLocaleTimeString():'—');
  text('motor-state',`${motor.state||'未连接'}${motor.live?'':' · 未确认'}`);
  for(const id of ['dt','work','margin','margin-detail'])$(id).classList.toggle('stale-number',!motor.live);
  text('motor-detail',`${sourcePhase(motor.source_phase)} · index ${motor.index??'—'}`);
  const taskPhase=task.phase==='MANUAL_WAIT' && task.manual?.automatic?'正在核对自动放行条件':PHASE[task.phase]||task.phase;
  text('task-state',taskPhase||'未开始');
  const taskName=(task.mode==='manual_free'?state.catalog?.free_combined?.label:state.catalog?.profiles?.find(p=>p.id===currentProfile)?.label) ||
    (task.mode==='manual_biped'&&task.j2_lift_deg&&task.j1_swing_deg
      ? `双足 · ${task.j2_lift_deg}°/${task.j1_swing_deg}°` : null);
  text('task-detail',[taskName,task.free_label,Number.isInteger(m.step)?`第${m.step+1}/${m.total_steps}步 · ${m.label}`:null].filter(Boolean).join(' · ')||'尚无人工动作记录');
  $('dt').replaceChildren(document.createTextNode(fmt(motor.dt_ms,3)),node('em','ms'));
  text('work',`最近采样工作耗时 ${fmt(motor.work_ms,3)} ms；历史异常不因当前周期正常而清除`);
  const joints=motor.joints||[], margins=joints.filter(j=>Number.isFinite(j.margin_nm)), minimum=margins.length?Math.min(...margins.map(j=>j.margin_nm)):null;
  $('margin').replaceChildren(document.createTextNode(fmt(minimum)),node('em','N·m'));
  const worst=margins.find(j=>j.margin_nm===minimum), f=Number(state.config?.values?.support_gate_headroom_fraction);
  text('margin-detail',worst?`J${worst.joint} ${worst.leg}；支撑放行要求 ≥${fmt(worst.budget_nm*f)} N·m`:'由同帧PD需求与扭矩反馈重算');
  const currentError=motor.status_fresh&&motor.status_state===motor.state?(motor.request_error||motor.fault_reason):'';
  const notices=[];
  if(motor.state==='FAULT_HOLD')notices.push('当前电机：'+(currentError||'故障保持，等待原因状态刷新'));
  else if(currentError)notices.push('当前电机：'+currentError);
  if(gas.live&&(gas.stage?.fault||gas.biped_stage?.fault))notices.push('当前吸盘：'+(gas.stage?.fault||gas.biped_stage?.fault));
  if(task.reason)notices.push('本轮记录：'+task.reason);
  let reason=notices.join('；');
  if(reason.includes('torque_headroom'))reason+=' ｜ 支撑扭矩余量不足，请查看逐轴余量。';
  else if(reason.includes('30ms'))reason+=' ｜ 曾发生周期延迟；当前dt正常也不会自动清除锁存。';
  else if(reason.includes('失去压力就绪'))reason+=' ｜ 检查当前动作脚压力、排气许可及反馈有效性。';
  $('fault').classList.toggle('hidden',!reason);text('fault',(task.active?'当前异常：':'任务历史／当前告警：')+reason);
  renderProgram();renderCups();renderJoints();
  const facts=[['当前电机会话',motor.stage_session||'—'],['当前电机日志',motor.log||'—'],['任务编号',task.job||'—'],['任务采样说明',task.active?'任务活动中，持续更新':'本轮已结束；其中电机/吸盘字段为任务末次记录'],['本轮最后电机状态',task.motor?`${task.motor.state} · index ${task.motor.index}`:'—'],['当前支撑原因',motor.gate_reason||'—'],['边界等待 / 连续稳定',`${fmt(motor.gate_elapsed_s)} / ${fmt(motor.gate_stable_s)} s`],['当前压力日志',gas.pressure_log||'—'],['电机状态查询年龄',`${fmt(motor.status_age_s)} s${motor.rpc_error?' · '+motor.rpc_error:''}`],['采集器状态',state.collector_error||state.task_read_error||state.config?.error||'单一采集器；浏览器刷新不增加硬件查询频率']];
  $('diagnostics').replaceChildren();facts.forEach(([a,b])=>$('diagnostics').append(node('dt',a),node('dd',b)));
  if($('raw').parentElement.open)text('raw',JSON.stringify(state,null,2));
  controls();drawCharts();
}
function chart(canvas, lines, opts={}) {
  const rect=canvas.getBoundingClientRect(), ratio=Math.min(devicePixelRatio||1,2), w=Math.max(250,rect.width),h=205;
  canvas.width=Math.round(w*ratio);canvas.height=Math.round(h*ratio);const c=canvas.getContext('2d');c.scale(ratio,ratio);
  const plot={x:44,y:12,w:w-54,h:h-34}, all=lines.flatMap(l=>l.values).filter(Number.isFinite);
  if(!all.length){c.fillStyle='#93a1ac';c.font='12px sans-serif';c.fillText('等待有效数据…',44,95);return;}
  let low=opts.min??Math.min(...all),high=opts.max??Math.max(...all);if(high-low<1){low-=.5;high+=.5;}else if(!opts.fixed){const pad=(high-low)*.1;low-=pad;high+=pad;}
  const y=v=>plot.y+plot.h-(v-low)/(high-low)*plot.h;c.font='10px sans-serif';c.lineWidth=1;
  for(let i=0;i<=4;i++){const v=low+(high-low)*i/4,yy=y(v);c.strokeStyle='#edf1f4';c.beginPath();c.moveTo(plot.x,yy);c.lineTo(plot.x+plot.w,yy);c.stroke();c.fillStyle='#8a9aa5';c.fillText(v.toFixed(1),2,yy+3);}
  if(Number.isFinite(opts.reference)&&opts.reference>=low&&opts.reference<=high){c.setLineDash([4,4]);c.strokeStyle='#c0cbd1';c.beginPath();c.moveTo(plot.x,y(opts.reference));c.lineTo(plot.x+plot.w,y(opts.reference));c.stroke();c.setLineDash([]);}
  const first=trends[0]?.wall_time_ms,last=trends.at(-1)?.wall_time_ms;
  for(const line of lines){c.strokeStyle=line.color;c.lineWidth=1.7;c.beginPath();let started=false;line.values.forEach((v,i)=>{if(!Number.isFinite(v)){started=false;return;}const xx=plot.x+(trends[i].wall_time_ms-first)/Math.max(1000,last-first)*plot.w;if(!started){c.moveTo(xx,y(v));started=true;}else c.lineTo(xx,y(v));});c.stroke();}
  c.fillStyle='#8a9aa5';c.fillText(first?new Date(first).toLocaleTimeString():'',plot.x,h-4);const t=last?new Date(last).toLocaleTimeString():'';c.fillText(t,w-c.measureText(t).width-10,h-4);
}
function drawCharts(){
  const pressureValues=trends.flatMap(s=>s.pressures||[]).filter(Number.isFinite);
  chart($('pressure-chart'),CUPS.map((_,i)=>({color:COLORS[i],values:trends.map(s=>s.pressures?.[i])})),{min:Math.min(-70,...pressureValues),max:Math.max(10,...pressureValues),fixed:true,reference:-20});
  const j=Number($('joint-select').value),mode=$('metric-select').value, data=trends.map(s=>s.joints?.find(v=>v.joint===j)||{});
  const map={angle:['q_deg','target_deg'],torque:['torque_nm','demand_nm'],error:['error_deg'],speed:['speed_deg_s'],margin:['margin_nm']},names={angle:'青色：实际　蓝色：目标',torque:'青色：反馈　蓝色：重算需求',error:'青色：目标减实际',speed:'青色：实际速度',margin:'青色：重算支撑余量'};
  chart($('joint-chart'),map[mode].map((k,i)=>({color:i?'#4378d0':'#087e83',values:data.map(v=>v[k])})),{reference:mode==='error'?0:undefined});text('joint-legend',names[mode]);
}
async function pollResult(){
  if(!pending)return;
  const request=pending;
  try {
    const r=await api('/api/requests/'+request.request_id,{headers:{Authorization:'Bearer '+key}});
    if(pending?.request_id!==request.request_id||r.status==='PENDING')return;
    const task=state.task||{};
    const failedAfterNext=request.op==='next'&&request.job===task.job&&FAILED_TASK.has(task.phase);
    message(failedAfterNext?'本轮已结束，请查看故障原因和恢复步骤。':r.result?.message||'操作已处理',
      failedAfterNext||r.result?.ok!==true);
    if(r.result?.output){
      text('device-output',r.result.output);
      $('device-result').classList.remove('hidden');$('device-result').open=true;
    }
    if(request.op==='preflight' && request.profile==='free_combined'){
      approvedFree=r.result?.ok===true && pendingFree===freeScope()?pendingFree:null;
      pendingFree=null;
    }
    if(r.result?.dispatched===false)submittedOffer=null;
    pending=null;controls();
  }
  catch(e){
    if(pending?.request_id!==request.request_id)return;
    if(e.status===403){pending=null;saveKey('');controls();}
    message('操作结果尚未确认，请核对实时状态。'+e.message,true);
  }
}
async function sendAction(op,fields={}){
  const task=state.task||{},m=task.manual||{};
  if(!key||!boot){message('请连接驱动板并输入控制密钥。',true);return;}
  if(updateMotorStop() &&
      (['start','preflight','next'].includes(op) || ['motor_start','motor_home','motor_trial','motor_next','joint_release','joint_lock','motor_once'].includes(fields.command))){
    message('电机软急停已锁定或尚未确认，请在板端核对。',true);return;
  }
  if(pending&&op!=='stop')return;
  const payload={request_id:requestId(),op,boot_id:boot,...fields};
  if(op==='start'||op==='preflight'){
    const p=profile();if(!p||$(op).disabled)return;
    if(p.id==='free_combined'){
      payload.keys=$('free-key').value;
      const variant=$('free-variant').value;
      if(variant)payload.free_variant=variant;
      if(op==='preflight'){approvedFree=null;pendingFree=freeScope();}
      if(op==='start'&&approvedFree!==freeScope())return;
    }
    if(op==='start'){
      const automatic=selectedAutoAdvance(p);
      const notice=automatic?'准备姿态和四吸推身将在放行条件满足后自动执行。':'';
      const selection=payload.keys?$('free-variant').selectedOptions[0].text+' · '+$('free-key').selectedOptions[0].text+'。':'';
      if(!window.confirm(selection+notice+'确认机身已独立承托、足端脱附且四泵四阀 OFF。'))return;
      approvedFree=null;payload.confirmed=true;
      if(automatic)payload.auto_advance=true;
    }
    Object.assign(payload,{profile:p.id,cycles:p.biped?Number($('cycles').value):null,expected_job:task.job||null});
  }else if(op==='next'){
    if(m.human_confirmation&&!window.confirm(m.human_confirmation))return;
    Object.assign(payload,{job:task.job,step:m.step,offer:m.offer,mode:task.mode});
    submittedOffer=`${task.job}:${m.step}:${m.offer}`;
  }else if(op==='stop')payload.job=task.job;
  else payload.expected_job=task.job||null;
  pending=payload;controls();message('正在提交'+({start:'新任务',next:'当前一段',stop:'停止推进',preflight:'实时预检',device:'设备操作'}[op])+'…');
  try {await api('/api/action',{method:'POST',headers:{'Content-Type':'application/json',Authorization:'Bearer '+key},body:JSON.stringify(payload)},2500);await pollResult();}
  catch(e){if(pending?.request_id!==payload.request_id)return;if(e.status>=400&&e.status<500){pending=null;if(op==='next')submittedOffer=null;if(e.status===403)saveKey('');message(e.message,true);controls();}else message('请求结果未确认，未自动重发；请看任务进度。'+e.message,true);}
}
function sendDevice(button){
  if(button.disabled)return;
  const command=button.dataset.device, m=state.motor||{}, args={};
  if(DEVICE_SESSION.has(command))args.session=m.stage_session;
  if(command==='motor_hold'&&m.stage_profile==='r5_motor_once'&&m.stage_active)args.run=m.stage_run;
  if(command==='motor_trial')args.trial=$('motor-trial').value;
  if(command==='motor_next')Object.assign(args,{run:m.stage_run,gate:m.stage_gate,profile:m.stage_profile});
  if(command==='joint_release'||command==='joint_lock')args.joint=button.dataset.all==='true'?'all':Number($('diagnostic-joint').value);
  if(['gas_pump','gas_vent','gas_off'].includes(command)){
    const cup=button.dataset.cup||$('device-cup').value;
    args.cup=cup==='all'?'all':Number(cup);
  }
  if(command==='gas_cancel')args.profile=button.dataset.profile;
  const prompt=command==='gas_off'&&button.dataset.cup==='all'?'确认机身已独立承托、四脚已实际脱附，可以停泵关阀。':DEVICE_CONFIRM[command];
  const target=args.joint==='all'?'全部已释放轴':args.joint?`J${args.joint}`:args.cup==='all'?'全部四杯':args.cup?`ID${args.cup}`:'';
  if(prompt&&!window.confirm(target?`${target}。${prompt}`:prompt))return;
  return sendAction('device',{command,args,confirmed:Boolean(prompt)});
}
async function tick(){
  try {
    const next=await api('/api/state');
    const first=boot===null;
    const taskFailed=boot===next.boot_id && state.task?.active && state.task.job===next.task?.job &&
      FAILED_TASK.has(next.task?.phase);
    if(boot&&boot!==next.boot_id){saveKey('');pending=null;submittedOffer=null;trends=[];trendReady=false;message('网页服务已重启，请重新输入控制密钥并核对任务状态。',true);}
    boot=next.boot_id;state=next;online=true;
    if(first){
      if(key&&!keyBoot)saveKey(key);
      else if(sessionStorage.getItem('r5-control-boot')===boot)saveKey(sessionStorage.getItem('r5-control')||'');
      else saveKey('');
    }
    if(taskFailed && (!pending || pending.op==='next'))message('本轮已结束，请查看故障原因和恢复步骤。',true);
    render();loadHistory();await pollResult();
  } catch(e) {online=false;if(state.motor)state.motor.live=false;if(state.gas)state.gas.live=false;render();}
  setTimeout(tick,500);
}
async function loadHistory(){
  if(historyBusy)return;historyBusy=true;const currentBoot=boot;
  try{const after=trendReady?(trends.at(-1)?.sequence||0):0,incoming=await api('/api/history?after='+after,{},4000);
    if(boot!==currentBoot)return;trendReady=true;if(incoming.length){trends.push(...incoming);trends=trends.slice(-600);drawCharts();}}
  catch(e){/* A slow history transfer never blocks live state or operator controls. */}
  finally{historyBusy=false;}
}
$('start').addEventListener('click',()=>sendAction('start'));
$('preflight').addEventListener('click',()=>sendAction('preflight'));
$('next').addEventListener('click',()=>{if(!$('next').disabled)sendAction('next');});
$('stop').addEventListener('click',()=>sendAction('stop'));
$('connect-key').addEventListener('click',()=>{saveKey($('control-key').value.trim());$('control-key').value='';controls();message(key?'控制密钥已载入；动作是否允许仍由板端核对。':'只读连接');});
$('disconnect-key').addEventListener('click',()=>{saveKey('');controls();message('已退出控制，继续显示监测数据。');});
for(const id of ['profile','advance-mode','cycles','motor-trial','free-variant','free-key'])$(id).addEventListener('change',()=>{
  approvedFree=null;
  if(id==='free-variant')loadFreeKeys();
  if(id==='profile')$('advance-mode').value='manual';
  renderProgram();controls();
});
for(const dir of 'wsad')$('once-'+dir).addEventListener('click',()=>onceDirection(dir));
for(const id of ['once-profile','once-leg','once-isolated','once-cycles'])$(id).addEventListener('change',controls);
$('once-panel').addEventListener('toggle',controls);
document.querySelectorAll('[data-device]').forEach(button=>button.addEventListener('click',()=>sendDevice(button)));
for(let j=1;j<=16;j++)for(const id of ['joint-select','diagnostic-joint'])$(id).append(new Option(`J${j} · ${LEG[Math.floor((j-1)/4)]}`,String(j)));
$('joint-select').value='13';
$('joint-select').addEventListener('change',()=>{renderJoints();drawCharts();});$('metric-select').addEventListener('change',drawCharts);
$('export').addEventListener('click',()=>{const blob=new Blob([JSON.stringify({state,samples:trends},null,2)],{type:'application/json'}),url=URL.createObjectURL(blob),a=node('a');a.href=url;a.download='r5-monitor-'+new Date().toISOString().replaceAll(':','-')+'.json';a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);});
window.addEventListener('resize',drawCharts);
document.addEventListener('keydown',e=>{if(e.key!=='Enter'||(e.target!==$('next')&&e.target!==document.body))return;e.preventDefault();if(e.repeat||held)return;held=true;if(!$('next').disabled)sendAction('next');});
document.addEventListener('keyup',e=>{if(e.key==='Enter')held=false;});window.addEventListener('blur',()=>{held=false;});
CUPS.forEach(([,name],i)=>{const s=node('span');const dot=node('i');dot.style.background=COLORS[i];s.append(dot,document.createTextNode(name));$('pressure-legend').append(s);});
renderProgram();controls();tick();
