// OMX Teach Pendant — Phase 2 Main UI Controller (Multi-Vendor + Task Editor + movej/movel)

import { api } from './api.js';
import { createNumpad } from './numpad.js';
import { applyVendorProfile, getVendorProfile } from './vendors.js';
import { PendantViewer3D } from './viewer3d.js';
import { createVision } from './vision.js';

const ui = {
  activeTab: 'jog',
  homeSub: 'robot',
  jogSub: 'jog',
  jogHand: 'right',
  useInc: true,
  angInc: 5.0,
  posInc: 10.0,
  refFrame: 'Base',
  selectedAxis: { kind: 'joint', idx: 0, label: 'J1' },
  directMode: 'posj',
  directVals: [0, -45, 45, 90, 0],
  bezelMode: false,
  portraitMode: false,
  tpeHeldPointer: false,
  tpeHeldShift: false,
  tpeLatched: false,
  // Phase 2 Task Editor UI state
  teMode: 'tree', // 'tree' | 'script'
  teRightTab: 'monitoring', // 'command' | 'property' | 'monitoring'
  teGlobalsOpen: false,
  selectedCmdIdx: -1,
  clipboardCmd: null,
  scriptEditing: false,
};

let snap = null;
let lastPoseListKey = '';
let lastTcpKey = '';
let lastLogsKey = '';
let lastProgListKey = '';
let lastTaskKey = '';
let lastScriptKey = '';
let lastVendorId = '';
let jogBeatTimer = null;
let holdingPad = null;

const numpad = createNumpad();
const vision = createVision({ api, numpad, showToast: (m) => showToast(m), getSnap: () => snap, isActive: () => ui.activeTab === 'vision' });
const viewer = new PendantViewer3D();

const $ = (sel) => document.querySelector(sel);
const toastEl = $('#toast');
let toastTimer = null;

function showToast(msg) {
  toastEl.textContent = msg;
  toastEl.classList.remove('hidden');
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => toastEl.classList.add('hidden'), 2600);
}

function tpeRequired() { return Boolean(snap?.safety?.require_3pe); }
function tpeSatisfied() { return !tpeRequired() || ui.tpeHeldPointer || ui.tpeHeldShift || ui.tpeLatched; }
function check3peOrToast() {
  if (!tpeSatisfied()) {
    showToast('3PE 안전 스위치를 누른 상태에서 조작하세요 (PC: Shift 키 또는 좌측 3PE 버튼)');
    return false;
  }
  return true;
}

function syncViewerSlot() {
  if (ui.activeTab === 'home' && ui.homeSub === 'robot') {
    viewer.mountTo($('#slotHome3D'));
  } else if (ui.activeTab === 'jog') {
    viewer.mountTo($('#slotJog3D'));
  } else if (ui.activeTab === 'task' && ui.teRightTab === 'monitoring') {
    viewer.mountTo($('#slotTask3D'));
  } else if (ui.activeTab === 'vision') {
    viewer.mountTo($('#slotVision3D'));
  }
}

function switchTab(tab) {
  ui.activeTab = tab;
  document.querySelectorAll('.module-view').forEach((el) => el.classList.add('hidden'));
  $(`#tab${tab[0].toUpperCase()}${tab.slice(1)}`)?.classList.remove('hidden');
  document.querySelectorAll('.mod-tab').forEach((b) => b.classList.toggle('active', b.dataset.tab === tab));
  document.querySelectorAll('.dock-btn').forEach((b) => b.classList.toggle('active', b.dataset.tab === tab));
  syncViewerSlot();
  if (tab === 'vision') {
    vision.render();
    setTimeout(() => viewer.resize(), 120);
  }
  if (tab === 'jog') ensureJogPipLoop();
}

function switchJogSub(sub) {
  ui.jogSub = sub;
  document.querySelectorAll('.jog-sub').forEach((b) => b.classList.toggle('active', b.dataset.jogsub === sub));
  $('#jogSubJog').classList.toggle('hidden', sub !== 'jog');
  $('#jogSubMove').classList.toggle('hidden', sub !== 'move');
  $('#jogSubAlign').classList.toggle('hidden', sub !== 'align');
  if (sub === 'move') renderDirectFields();
}

function switchTeRightTab(rtab) {
  ui.teRightTab = rtab;
  document.querySelectorAll('.te-rtab').forEach((b) => b.classList.toggle('active', b.dataset.tertab === rtab));
  $('#teRtabCommand').classList.toggle('hidden', rtab !== 'command');
  $('#teRtabProperty').classList.toggle('hidden', rtab !== 'property');
  $('#teRtabMonitoring').classList.toggle('hidden', rtab !== 'monitoring');
  if (rtab === 'monitoring') syncViewerSlot();
  if (rtab === 'property') renderPropertyPanel();
}

function applyFrameModes() {
  $('#deviceStage').className = ui.bezelMode ? 'mode-bezel' : 'mode-fullscreen';
  $('#pendantHousing').className = ui.bezelMode ? 'mode-bezel' : 'mode-fullscreen';
  $('#pendantScreen').classList.toggle('force-portrait', ui.portraitMode);
  setTimeout(() => viewer.resize(), 80);
}

// ---------------- Rendering ----------------
function render3pe() {
  const req = tpeRequired();
  const held = tpeSatisfied();
  const pill = $('#header3pePill');
  pill.classList.toggle('hidden', !req);
  pill.classList.toggle('held', req && held);
  pill.textContent = held ? '3PE: HELD' : '3PE: 대기';
  $('#hwTpeLed').classList.toggle('held', req && held);
  $('#hwTpeLed').classList.toggle('warn', req && !held);
  $('#hw3peHoldBtn').classList.toggle('held', req && held);
  const f3 = $('#footer3peBtn');
  if (f3) {
    f3.classList.toggle('held', req && held);
    f3.textContent = (req && held) ? '3PE 허용됨' : '3PE 안전허용';
  }
}

function renderHeaderFooter() {
  if (!snap) return;
  const vendor = snap.ui?.vendor || 'doosan';
  if (vendor !== lastVendorId) {
    lastVendorId = vendor;
    applyVendorProfile(vendor);
    $('#headerVendorSelect').value = vendor;
    $('#vendorSelect').value = vendor;
    setTimeout(() => viewer.resize(), 80);
  }

  const isAuto = snap.op_mode === 'Auto';
  $('#dartHeader').classList.toggle('auto-mode', isAuto);
  $('#dartFooter').classList.toggle('auto-mode', isAuto);
  $('#opManualBtn').classList.toggle('active', !isAuto);
  $('#opAutoBtn').classList.toggle('active', isAuto);

  const badge = $('#fsmBadge');
  badge.textContent = snap.fsm;
  badge.className = `fsm-pill ${snap.fsm.toLowerCase()}`;
  $('#headerStatusText').textContent = snap.status_text || '';
  $('#headerConnTag').textContent = snap.hw_mode === 'Real' ? 'REAL ROS2' : 'VIRTUAL';
  $('#headerTcpLabel').textContent = snap.active_tcp;

  $('#estopBanner').classList.toggle('hidden', !snap.estop);
  $('#safeStopBanner').classList.toggle('hidden', !snap.safe_stop_msg || snap.estop);
  if (snap.safe_stop_msg) $('#safeStopText').textContent = `⚠ SAFE_STOP — ${snap.safe_stop_msg}`;

  $('#servoToggleBtn').textContent = snap.servo_on ? 'SERVO ON' : 'SERVO OFF';
  $('#servoToggleBtn').classList.toggle('on', snap.servo_on);
  $('#estopBtn').classList.toggle('active', Boolean(snap.estop));
  $('#hwModeBtn').textContent = snap.hw_mode === 'Real' ? 'Robot' : 'Virtual';
  $('#hwModeBtn').className = `hw-mode-btn ${snap.hw_mode === 'Real' ? 'real' : 'virtual'}`;
  $('#speedVal').textContent = `${snap.speed_override}%`;

  $('#homeHeadline').textContent = snap.hw_mode === 'Real' ? 'Operating with the Real Robot.' : 'Operating with the Virtual Robot.';
  $('#homeTcpVal').textContent = snap.active_tcp;
  $('#homePortVal').textContent = snap.hw_mode === 'Real'
    ? 'open_manipulator (ROS 2)'
    : (snap.openrb_ports?.length ? `Virtual (USB 감지됨: ${snap.openrb_ports.length})` : 'Virtual Simulator');

  const grasped = snap.grip_deg < 20;
  $('#stGripDot').classList.toggle('on', grasped);
  $('#stGripLbl').textContent = grasped ? `GRASP (${snap.grip_deg.toFixed(0)}°)` : `OPEN (${snap.grip_deg.toFixed(0)}°)`;

  const lowEl = $('#lowestZBadge');
  lowEl.textContent = `Z하단 ${snap.lowest_z_mm.toFixed(1)}mm`;
  lowEl.classList.toggle('warn', snap.lowest_z_mm < (snap.safety?.floor_z_mm || 5) + 5);

  render3pe();
  renderBringup();
}

function renderBringup() {
  const b = snap?.bringup;
  if (!b) return;
  const hBtn = $('#headerBringupBtn');
  if (hBtn) {
    hBtn.classList.toggle('ready', Boolean(b.ready) && !b.busy);
    hBtn.classList.toggle('busy', Boolean(b.busy));
    hBtn.textContent = b.busy ? '⏳ 준비 중...' : (b.ready ? '✔ 시스템 준비됨' : '🚀 시스템 준비');
  }
  const modal = $('#bringupModal');
  if (!modal || modal.classList.contains('hidden')) return;
  const items = [
    ['1. Docker · open_manipulator', b.open_manipulator],
    ['2. Docker · cyclo_intelligence', b.cyclo_intelligence],
    ['3. Docker · lerobot_server (ACT)', b.lerobot_server],
    ['4. Zenoh 라우터 (포트 7447)', b.zenoh],
    [`5. Cyclo 정책 런타임 (Domain ${b.domain_id || 38})`, b.cyclo_runtime],
    [`6. OMX-F 팔로워 드라이버${b.detected_port ? ` (${b.detected_port})` : ''}`, b.omx_driver],
  ];
  $('#bringupChecklist').innerHTML = items.map(([lbl, ok]) => `
    <div class="bringup-row">
      <span>${lbl}</span>
      <span class="bringup-pill ${ok ? 'ok' : 'off'}">${ok ? '● ON' : '○ OFF'}</span>
    </div>`).join('');
  const stepEl = $('#bringupStepBox');
  stepEl.textContent = b.step_msg || '대기 중';
  stepEl.classList.toggle('err', Boolean(b.last_error));
  const startBtn = $('#bringupStartAllBtn');
  if (startBtn) {
    startBtn.disabled = Boolean(b.busy);
    startBtn.textContent = b.busy ? '⏳ 자동 준비 진행 중...' : '🚀 원클릭 전체 준비';
  }
}

function renderJogAxes() {
  if (!snap) return;
  const q = snap.q_deg;
  const prof = getVendorProfile(snap.ui?.vendor);
  const taskPose = ui.refFrame === 'User' ? snap.posx_user : snap.posx_base;
  const jItems = [
    ['J1', `${q[0].toFixed(2)}°`, 0], ['J2', `${q[1].toFixed(2)}°`, 1],
    ['J3', `${q[2].toFixed(2)}°`, 2], ['J4', `${q[3].toFixed(2)}°`, 3],
    ['J5', `${q[4].toFixed(2)}°`, 4], ['Grip', `${snap.grip_deg.toFixed(1)}°`, 5],
  ];
  const tItems = ui.refFrame === 'Tool'
    ? [['X', 'Tool +X', 0], ['Y', 'Tool +Y', 1], ['Z', 'Tool +Z', 2], ['Pitch', `${snap.posx_base[3].toFixed(1)}°`, 3], ['Roll', `${snap.posx_base[4].toFixed(1)}°`, 4]]
    : [['X', `${taskPose[0].toFixed(1)}mm`, 0], ['Y', `${taskPose[1].toFixed(1)}mm`, 1], ['Z', `${taskPose[2].toFixed(1)}mm`, 2], ['Pitch', `${taskPose[3].toFixed(1)}°`, 3], ['Roll', `${taskPose[4].toFixed(1)}°`, 4]];

  // Build axis button DOM once so 30Hz REAL ROS2 updates never swallow clicks
  const jCol = $('#jogJointCol');
  const tCol = $('#jogTaskCol');
  if (!jCol.children.length) {
    const mk = (kind, lbl, idx) => `<div class="axis-row"><button data-ak="${kind}" data-ai="${idx}" data-al="${lbl}" type="button" class="axis-btn">${lbl}</button><div class="axis-val mono" data-av="${kind}-${idx}">--</div></div>`;
    jCol.innerHTML = jItems.map(([l, , i]) => mk('joint', l, i)).join('');
    tCol.innerHTML = tItems.map(([l, , i]) => mk('task', l, i)).join('');
    [jCol, tCol].forEach((col) => col.addEventListener('pointerdown', (e) => {
      const btn = e.target.closest('.axis-btn');
      if (!btn) return;
      ui.selectedAxis = { kind: btn.dataset.ak, idx: Number(btn.dataset.ai), label: btn.dataset.al };
      renderJogAxes();
    }));
  }

  for (const [, val, i] of jItems) {
    const el = jCol.querySelector(`[data-av="joint-${i}"]`);
    if (el) el.textContent = val;
  }
  for (const [, val, i] of tItems) {
    const el = tCol.querySelector(`[data-av="task-${i}"]`);
    if (el) el.textContent = val;
  }
  document.querySelectorAll('.axis-btn').forEach((btn) => {
    const act = ui.selectedAxis.kind === btn.dataset.ak && ui.selectedAxis.idx === Number(btn.dataset.ai);
    btn.classList.toggle('active', act);
  });

  $('#angVal').textContent = `${ui.angInc.toFixed(2)} ° ⌨`;
  $('#posVal').textContent = `${ui.posInc.toFixed(1)} mm ⌨`;
  $('#useIncSwitch').classList.toggle('on', ui.useInc);
  $('#incHint').textContent = ui.useInc ? 'ON: 탭 단위' : 'OFF: 길게 눌러 연속 이동';
  $('#jogSelectedHint').textContent = `선택 축: ${ui.selectedAxis.label}  |  좌표계: ${prof.coordLabels[ui.refFrame]}  |  ${ui.useInc ? 'Increment' : 'Continuous Hold'}`;
  renderJogPipInfo();
}

// ---------------- Jog Left-Bottom Live Camera PiP ----------------
let jogPipLoopOn = false;
function ensureJogPipLoop() {
  const img = $('#jogPipImg');
  if (!img || ui.activeTab !== 'jog' || jogPipLoopOn) return;
  jogPipLoopOn = true;
  const tick = () => {
    if (ui.activeTab !== 'jog') { jogPipLoopOn = false; return; }
    img.onload = () => setTimeout(tick, 260);
    img.onerror = () => setTimeout(tick, 1000);
    img.src = `/api/vision/frame.jpg?pip=1&ts=${Date.now()}`;
  };
  tick();
}

function renderJogPipInfo() {
  if (!snap) return;
  const v = snap.vision;
  const srcEl = $('#jogPipSrc');
  const vEl = $('#jogPipVerdict');
  const tcpEl = $('#jogPipTcp');
  const ioEl = $('#jogPipIo');
  if (srcEl && v) {
    srcEl.textContent = v.source === 'virtual' ? 'LIVE CAM · Virtual' : `LIVE CAM · ${v.source}`;
  }
  if (vEl && v) {
    const r = v.result;
    if (!r) { vEl.textContent = 'IDLE'; vEl.className = 'pip-badge right idle'; }
    else if (r.count === 0) { vEl.textContent = 'NO PART'; vEl.className = 'pip-badge right ng'; }
    else if (r.passed) { vEl.textContent = 'PASS'; vEl.className = 'pip-badge right ok'; }
    else { vEl.textContent = 'FAIL'; vEl.className = 'pip-badge right ng'; }
  }
  if (tcpEl && snap.posx_base) {
    const p = snap.posx_base;
    tcpEl.textContent = `TCP ${p[0].toFixed(0)}, ${p[1].toFixed(0)}, ${p[2].toFixed(0)}mm`;
  }
  if (ioEl && snap.io) {
    const di = (snap.io.di || []).slice(0, 4).join('');
    const d0 = (snap.io.do || []).slice(0, 4).join('');
    ioEl.textContent = `DI[${di}] DO[${d0}]`;
  }
}

function cmdSummary(cmd) {
  const p = cmd.params || {};
  switch (cmd.type) {
    case 'MOVE_J':
      return p.target_mode === 'pose' && p.target
        ? `${p.target}  v=${p.vel ?? 60} a=${p.acc ?? 80}`
        : `posj(${(p.q_deg || []).join(', ')})  v=${p.vel ?? 60}`;
    case 'MOVE_L': {
      const tgt = p.target_mode === 'expr' ? (p.expr || '?') : (p.target_mode === 'pose' && p.target ? p.target : `[${(p.posx || []).join(', ')}]`);
      return `${tgt}  ${p.mod || 'ABS'} ${p.ref || 'Base'}  v=${p.vel ?? 50}`;
    }
    case 'GRIPPER': return `${p.action || 'grasp'} (${p.pos_deg ?? 8}°)`;
    case 'WAIT': return `${p.sec ?? 0.5} s`;
    case 'SET_REF': return `${p.ref || 'Base'}`;
    case 'SET_TCP': return `${p.name || 'Gripper_TCP'}`;
    case 'SET_VEL': return `j=${p.velj}/${p.accj}  x=${p.velx}/${p.accx}`;
    case 'SET_VAR': return `${p.name} = ${p.expr}`;
    case 'IF': return `${p.cond}`;
    case 'REPEAT': return `${p.times} 회`;
    case 'LOG': return `"${p.msg || ''}"`;
    case 'VISION': return `${p.var || 'vision'} = vision_inspect("${p.job || 'job_top'}")`;
    case 'RUN_POLICY': return `ACT ${p.model || 'act_stack_box_v2'} (${p.checkpoint || '060000'})  ${p.duration_s ?? 15}s`;
    case 'SET_DO': return `DO ${p.ch ?? 1} → ${p.val ? 'ON' : 'OFF'}`;
    case 'WAIT_DI': return `DI ${p.ch ?? 1} == ${p.val ? 'ON' : 'OFF'}  timeout=${p.timeout ?? 5}s${p.continue_on_timeout ? ' (계속)' : ''}`;
    default: return JSON.stringify(p);
  }
}

function renderTaskEditor() {
  if (!snap) return;
  const prog = snap.active_program || { name: 'Task', commands: [] };
  const runner = snap.runner || {};

  // Program dropdown
  const plistKey = JSON.stringify({ list: snap.program_list, cur: prog.name });
  if (plistKey !== lastProgListKey) {
    lastProgListKey = plistKey;
    $('#progSelect').innerHTML = (snap.program_list || [])
      .map((n) => `<option value="${n}" ${n === prog.name ? 'selected' : ''}>${n}</option>`)
      .join('');
  }
  $('#progRepeatBtn').textContent = runner.repeat_mode ? '연속 반복' : '1회';
  $('#progRepeatBtn').classList.toggle('btn-primary', Boolean(runner.repeat_mode));
  $('#progRepeatBtn').classList.toggle('btn-outline', !runner.repeat_mode);

  // Runner monitoring stats
  $('#teRunStatus').textContent = runner.status || 'IDLE';
  $('#teCycleCount').textContent = String(runner.cycle_count ?? 0);
  $('#teCycleTime').textContent = `${(runner.cycle_time_s ?? 0).toFixed(2)}s`;
  $('#teTotalTime').textContent = `${(runner.total_time_s ?? 0).toFixed(2)}s`;
  const fmtVar = (v) => {
    if (v && typeof v === 'object') {
      if ('passed' in v) return `${v.passed ? 'PASS' : 'FAIL'}${v.posx ? ` (${v.x},${v.y})` : ''}`;
      return JSON.stringify(v);
    }
    return String(v);
  };
  const vars = Object.entries(runner.variables || {}).map(([k, v]) => `${k} = ${fmtVar(v)}`).join('  |  ');
  $('#teVarsBox').textContent = vars || '변수 없음';

  // Suppress button highlight
  const selCmd = prog.commands?.[ui.selectedCmdIdx];
  $('#ctrSuppressBtn').classList.toggle('active', Boolean(selCmd?.suppressed));

  // Tree view
  const taskKey = JSON.stringify({ cmds: prog.commands, sel: ui.selectedCmdIdx, act: runner.active_idx, open: ui.teGlobalsOpen });
  if (taskKey !== lastTaskKey) {
    lastTaskKey = taskKey;
    $('#teGlobalsCaret').textContent = ui.teGlobalsOpen ? '▾' : '▸';
    $('#taskGlobalPoses').classList.toggle('hidden', !ui.teGlobalsOpen);
    $('#taskCmdList').innerHTML = (prog.commands || []).map((cmd, idx) => {
      const isSel = idx === ui.selectedCmdIdx;
      const isAct = idx === runner.active_idx;
      const bCls = ['IF', 'ELSE', 'REPEAT', 'WAIT', 'SET_VAR', 'LOG'].includes(cmd.type) ? 'flow'
        : (cmd.type === 'SET_DO' || cmd.type === 'WAIT_DI' || cmd.type === 'VISION' || cmd.type === 'RUN_POLICY') ? 'tool'
        : (cmd.type === 'GRIPPER' ? 'tool' : '');
      return `<div data-cidx="${idx}" class="cmd-row ${isSel ? 'selected' : ''} ${isAct ? 'active-exec' : ''} ${cmd.suppressed ? 'suppressed' : ''}" style="margin-left:${(cmd.indent || 0) * 18}px">
        <span class="cmd-num mono">${isAct ? '▶' : idx + 1}</span>
        <span class="cmd-badge ${bCls}">${cmd.type}</span>
        <span class="cmd-summary mono">${cmdSummary(cmd)}</span>
        ${cmd.suppressed ? '<span>⊘</span>' : ''}
      </div>`;
    }).join('');
    $('#taskCmdList').querySelectorAll('[data-cidx]').forEach((el) => {
      el.addEventListener('click', () => {
        ui.selectedCmdIdx = Number(el.dataset.cidx);
        renderTaskEditor();
        if (ui.teRightTab === 'property') renderPropertyPanel();
      });
    });
  }

  // Script view (auto-synced with active vendor dialect)
  const scKey = JSON.stringify({ sc: snap.program_script, lm: snap.program_line_map, act: runner.active_idx });
  if (scKey !== lastScriptKey) {
    lastScriptKey = scKey;
    const activeLine = runner.active_idx >= 0 ? snap.program_line_map?.[runner.active_idx] : -1;
    const lines = (snap.program_script || '').split('\n');
    $('#scriptReadView').innerHTML = lines.map((line, i) => {
      const ln = i + 1;
      const isAct = ln === activeLine;
      const isCom = line.trim().startsWith('#');
      return `<div class="script-line ${isAct ? 'active-exec' : (isCom ? 'comment' : '')}"><span class="script-ln">${ln}</span><span>${line.replace(/</g, '&lt;')}</span></div>`;
    }).join('');
    if (!ui.scriptEditing) {
      $('#scriptEditArea').value = snap.program_script || '';
    }
  }
}

async function saveActiveProgram(cmds, showMsg = false) {
  const prog = { ...(snap.active_program || { name: 'Task_Untitled' }), commands: cmds };
  const r = await api.program('save', { program: prog });
  if (!r.ok || showMsg) showToast(r.message);
  return r;
}

function renderPropertyPanel() {
  if (!snap) return;
  const cmds = snap.active_program?.commands || [];
  const cmd = cmds[ui.selectedCmdIdx];
  const form = $('#propForm');
  if (!cmd) {
    $('#propLineTitle').textContent = '명령어를 선택하세요';
    $('#propTypeBadge').textContent = '-';
    form.innerHTML = '<div class="muted small">중앙 Task Tree에서 줄을 클릭하면 상세 속성을 편집할 수 있습니다.</div>';
    return;
  }
  $('#propLineTitle').textContent = `#${ui.selectedCmdIdx + 1} 속성 편집`;
  $('#propTypeBadge').textContent = cmd.type;
  const p = cmd.params || (cmd.params = {});
  const poseNames = Object.keys(snap.poses || {});
  const tcpNames = Object.keys(snap.tcps || {});

  const commit = async () => { await saveActiveProgram(cmds, false); };
  let html = '';

  if (cmd.type === 'MOVE_J' || cmd.type === 'MOVE_L') {
    const isL = cmd.type === 'MOVE_L';
    html += `<div class="prop-row"><span>Target 방식</span><select id="ppTmode"><option value="pose" ${!['direct', 'expr'].includes(p.target_mode) ? 'selected' : ''}>Global Pose</option><option value="direct" ${p.target_mode === 'direct' ? 'selected' : ''}>직접 입력 (${isL ? 'posx' : 'posj'})</option>${isL ? `<option value="expr" ${p.target_mode === 'expr' ? 'selected' : ''}>변수/비전 식</option>` : ''}</select></div>`;
    if (p.target_mode === 'expr') {
      html += `<div class="prop-row"><span>posx 식</span><input id="ppExpr" value="${(p.expr || 'vision[\"posx\"]').replace(/"/g, '&quot;')}" /></div>`;
      html += `<div class="row-gap"><button id="ppExprA" type="button" class="btn-outline flex-1">posx_above</button><button id="ppExprB" type="button" class="btn-outline flex-1">posx</button></div>`;
    } else if (p.target_mode !== 'direct') {
      html += `<div class="prop-row"><span>Pose</span><select id="ppTarget">${poseNames.map((n) => `<option value="${n}" ${p.target === n ? 'selected' : ''}>${n}</option>`).join('')}</select></div>`;
      html += `<div class="row-gap"><button id="ppGetPoseBtn" type="button" class="btn-primary flex-1">⌖ Get Pose</button><button id="ppMovePoseBtn" type="button" class="btn-outline flex-1">▶ Move to Pose</button></div>`;
    } else {
      const vec = isL ? (p.posx || [0, 0, 0, 0, 0]) : (p.q_deg || [0, 0, 0, 0, 0]);
      const lbls = isL ? ['X', 'Y', 'Z', 'Pitch', 'Roll'] : ['J1', 'J2', 'J3', 'J4', 'J5'];
      html += `<div class="direct-fields">${lbls.map((l, i) => `<button data-pvec="${i}" type="button" class="direct-field"><span>${l}</span><strong class="mono">${Number(vec[i] || 0).toFixed(1)}</strong></button>`).join('')}</div>`;
      html += `<button id="ppLoadCurVecBtn" type="button" class="btn-outline full">현재 ${isL ? 'posx' : 'posj'} 불러오기</button>`;
    }
    html += `<div class="prop-row"><span>Mode</span><select id="ppMod"><option value="ABS" ${p.mod !== 'REL' ? 'selected' : ''}>ABS (절대)</option><option value="REL" ${p.mod === 'REL' ? 'selected' : ''}>REL (상대)</option></select></div>`;
    if (isL) {
      html += `<div class="prop-row"><span>Ref Coord</span><select id="ppRef"><option value="Base" ${p.ref === 'Base' ? 'selected' : ''}>Base</option><option value="User" ${p.ref === 'User' ? 'selected' : ''}>User</option><option value="Tool" ${p.ref === 'Tool' ? 'selected' : ''}>Tool</option></select></div>`;
    }
    html += `<div class="prop-row"><span>Velocity (${isL ? 'mm/s' : '°/s'})</span><button id="ppVelBtn" type="button" class="prop-num-btn mono">${p.vel ?? (isL ? 50 : 60)} ⌨</button></div>`;
    html += `<div class="prop-row"><span>Accel</span><button id="ppAccBtn" type="button" class="prop-num-btn mono">${p.acc ?? 100} ⌨</button></div>`;
  } else if (cmd.type === 'GRIPPER') {
    html += `<div class="prop-row"><span>Action</span><select id="ppGact"><option value="grasp" ${p.action === 'grasp' ? 'selected' : ''}>Grasp (닫기)</option><option value="release" ${p.action === 'release' ? 'selected' : ''}>Release (열기)</option></select></div>`;
    html += `<div class="prop-row"><span>Angle (°)</span><button id="ppGpos" type="button" class="prop-num-btn mono">${p.pos_deg ?? 8}° ⌨</button></div>`;
  } else if (cmd.type === 'WAIT') {
    html += `<div class="prop-row"><span>대기 시간 (s)</span><button id="ppWaitSec" type="button" class="prop-num-btn mono">${p.sec ?? 0.5} s ⌨</button></div>`;
  } else if (cmd.type === 'RUN_POLICY') {
    const models = snap.policy?.models || [];
    const mNames = models.length ? models.map((m) => m.name) : ['act_stack_box_v2'];
    const curM = p.model || mNames[0];
    const mObj = models.find((m) => m.name === curM);
    const ckpts = mObj?.checkpoints?.length ? mObj.checkpoints : ['060000', '040000', '020000'];
    html += `<div class="prop-row"><span>ACT 모델</span><select id="ppPolModel">${mNames.map((n) => `<option value="${n}" ${curM === n ? 'selected' : ''}>${n}</option>`).join('')}</select></div>`;
    html += `<div class="prop-row"><span>체크포인트</span><select id="ppPolCkpt">${ckpts.map((c) => `<option value="${c}" ${(p.checkpoint || ckpts[0]) === c ? 'selected' : ''}>${c}</option>`).join('')}</select></div>`;
    html += `<div class="prop-row"><span>실행 시간 (s)</span><button id="ppPolDur" type="button" class="prop-num-btn mono">${p.duration_s ?? 15} s ⌨</button></div>`;
    html += `<div class="prop-row"><span>실물 로봇 출력</span><select id="ppPolPub"><option value="1" ${p.publish_to_robot !== false ? 'selected' : ''}>예 (실제 구동)</option><option value="0" ${p.publish_to_robot === false ? 'selected' : ''}>아니오 (Dry-Run)</option></select></div>`;
  } else if (cmd.type === 'VISION') {
    const jobs = Object.keys(snap.vision?.jobs || { job_top: 1 });
    html += `<div class="prop-row"><span>Job</span><select id="ppVisJob">${jobs.map((j) => `<option value="${j}" ${p.job === j ? 'selected' : ''}>${j}</option>`).join('')}</select></div>`;
    html += `<div class="prop-row"><span>결과 변수명</span><input id="ppVisVar" value="${p.var || 'vision'}" /></div>`;
    html += `<div class="muted small">결과: <code>${p.var || 'vision'}["passed"]</code>, <code>["count"]</code>, <code>["posx"]</code>, <code>["posx_above"]</code>, <code>["x"]</code>…</div>`;
  } else if (cmd.type === 'SET_DO' || cmd.type === 'WAIT_DI') {
    const kind = cmd.type === 'SET_DO' ? 'DO' : 'DI';
    const labs = snap.io?.labels?.[kind] || {};
    html += `<div class="prop-row"><span>채널 (${kind})</span><button id="ppIoCh" type="button" class="prop-num-btn mono">${kind} ${p.ch ?? 1}${labs[p.ch ?? 1] ? ' · ' + labs[p.ch ?? 1] : ''} ⌨</button></div>`;
    html += `<div class="prop-row"><span>값</span><select id="ppIoVal"><option value="1" ${p.val ? 'selected' : ''}>ON</option><option value="0" ${p.val ? '' : 'selected'}>OFF</option></select></div>`;
    if (cmd.type === 'WAIT_DI') {
      html += `<div class="prop-row"><span>Timeout (s, 0=무한)</span><button id="ppIoTo" type="button" class="prop-num-btn mono">${p.timeout ?? 5} s ⌨</button></div>`;
      html += `<div class="prop-row"><span>타임아웃 시</span><select id="ppIoCont"><option value="0" ${p.continue_on_timeout ? '' : 'selected'}>알람 후 정지</option><option value="1" ${p.continue_on_timeout ? 'selected' : ''}>계속 진행 (io_timeout=1)</option></select></div>`;
    }
  } else if (cmd.type === 'SET_REF') {
    html += `<div class="prop-row"><span>Ref Coord</span><select id="ppRefOnly"><option value="Base" ${p.ref === 'Base' ? 'selected' : ''}>Base</option><option value="User" ${p.ref === 'User' ? 'selected' : ''}>User</option><option value="Tool" ${p.ref === 'Tool' ? 'selected' : ''}>Tool</option></select></div>`;
  } else if (cmd.type === 'SET_TCP') {
    html += `<div class="prop-row"><span>TCP</span><select id="ppTcpName">${tcpNames.map((n) => `<option value="${n}" ${p.name === n ? 'selected' : ''}>${n}</option>`).join('')}</select></div>`;
  } else if (cmd.type === 'REPEAT') {
    html += `<div class="prop-row"><span>반복 횟수</span><button id="ppRepBtn" type="button" class="prop-num-btn mono">${p.times ?? 2} 회 ⌨</button></div>`;
  } else if (cmd.type === 'IF') {
    html += `<div class="prop-row"><span>조건식</span><input id="ppCond" value="${p.cond || 'count >= 1'}" /></div>`;
  } else if (cmd.type === 'SET_VAR') {
    html += `<div class="prop-row"><span>변수명</span><input id="ppVname" value="${p.name || 'count'}" /></div>`;
    html += `<div class="prop-row"><span>수식</span><input id="ppVexpr" value="${p.expr || '0'}" /></div>`;
  } else if (cmd.type === 'LOG') {
    html += `<div class="prop-row"><span>메시지</span><input id="ppLogMsg" value="${p.msg || ''}" /></div>`;
  } else {
    html += `<div class="muted small">세부 편집 항목 없음 (${cmd.type})</div>`;
  }

  form.innerHTML = html;

  // Bind controls
  $('#ppTmode')?.addEventListener('change', (e) => {
    p.target_mode = e.target.value;
    if (p.target_mode === 'expr') {
      if (!p.expr) p.expr = 'vision["posx"]';
    } else if (p.target_mode === 'direct') {
      if (cmd.type === 'MOVE_L' && !p.posx) p.posx = [...snap.posx_base];
      if (cmd.type === 'MOVE_J' && !p.q_deg) p.q_deg = [...snap.q_deg];
    } else if (!p.target) p.target = poseNames[0] || 'P1_Home';
    commit().then(renderPropertyPanel);
  });
  $('#ppExpr')?.addEventListener('change', (e) => { p.expr = e.target.value; commit(); });
  $('#ppExprA')?.addEventListener('click', () => { p.expr = 'vision["posx_above"]'; commit().then(renderPropertyPanel); });
  $('#ppExprB')?.addEventListener('click', () => { p.expr = 'vision["posx"]'; commit().then(renderPropertyPanel); });
  $('#ppPolModel')?.addEventListener('change', (e) => {
    p.model = e.target.value;
    const mObj = (snap.policy?.models || []).find((m) => m.name === p.model);
    if (mObj?.latest) p.checkpoint = mObj.latest;
    commit().then(renderPropertyPanel);
  });
  $('#ppPolCkpt')?.addEventListener('change', (e) => { p.checkpoint = e.target.value; commit(); });
  $('#ppPolDur')?.addEventListener('click', () => numpad.open({ title: 'ACT 실행 시간', value: p.duration_s ?? 15, min: 1, max: 120, unit: 's', decimals: 0, onApply: (v) => { p.duration_s = Math.round(v); commit().then(renderPropertyPanel); } }));
  $('#ppPolPub')?.addEventListener('change', (e) => { p.publish_to_robot = e.target.value === '1'; commit(); });
  $('#ppVisJob')?.addEventListener('change', (e) => { p.job = e.target.value; commit(); });
  $('#ppVisVar')?.addEventListener('change', (e) => { p.var = e.target.value.trim() || 'vision'; commit(); });
  $('#ppTarget')?.addEventListener('change', (e) => { p.target = e.target.value; commit(); });
  $('#ppGetPoseBtn')?.addEventListener('click', async () => {
    const r = await api.poses({ action: 'save', name: p.target || 'P1_Home' });
    showToast(r.message);
  });
  $('#ppMovePoseBtn')?.addEventListener('click', async () => {
    const r = await api.movePose({ name: p.target || 'P1_Home', mode: cmd.type === 'MOVE_L' ? 'movel' : 'movej', vel: p.vel, acc: p.acc });
    showToast(r.message);
  });
  $('#ppLoadCurVecBtn')?.addEventListener('click', () => {
    if (cmd.type === 'MOVE_L') p.posx = snap.posx_base.map((v) => Number(v.toFixed(1)));
    else p.q_deg = snap.q_deg.map((v) => Number(v.toFixed(1)));
    p.mod = 'ABS';
    commit().then(renderPropertyPanel);
  });
  form.querySelectorAll('[data-pvec]').forEach((b) => {
    b.addEventListener('click', () => {
      const i = Number(b.dataset.pvec);
      const isL = cmd.type === 'MOVE_L';
      const arr = isL ? (p.posx || (p.posx = [0, 0, 0, 0, 0])) : (p.q_deg || (p.q_deg = [0, 0, 0, 0, 0]));
      numpad.open({ title: `${cmd.type} [${i}]`, value: arr[i] || 0, min: -350, max: 350, decimals: 1, onApply: (v) => { arr[i] = v; commit().then(renderPropertyPanel); } });
    });
  });
  $('#ppMod')?.addEventListener('change', (e) => { p.mod = e.target.value; commit(); });
  $('#ppRef')?.addEventListener('change', (e) => { p.ref = e.target.value; commit(); });
  $('#ppVelBtn')?.addEventListener('click', () => numpad.open({ title: 'Velocity', value: p.vel ?? 50, min: 5, max: 150, decimals: 0, onApply: (v) => { p.vel = v; commit().then(renderPropertyPanel); } }));
  $('#ppAccBtn')?.addEventListener('click', () => numpad.open({ title: 'Acceleration', value: p.acc ?? 100, min: 10, max: 300, decimals: 0, onApply: (v) => { p.acc = v; commit().then(renderPropertyPanel); } }));
  $('#ppGact')?.addEventListener('change', (e) => { p.action = e.target.value; p.pos_deg = p.action === 'grasp' ? 8 : 45; commit().then(renderPropertyPanel); });
  $('#ppGpos')?.addEventListener('click', () => numpad.open({ title: 'Gripper Angle', value: p.pos_deg ?? 8, min: 0, max: 63, unit: '°', decimals: 0, onApply: (v) => { p.pos_deg = v; commit().then(renderPropertyPanel); } }));
  $('#ppWaitSec')?.addEventListener('click', () => numpad.open({ title: 'Wait Time', value: p.sec ?? 0.5, min: 0.1, max: 30, unit: 's', decimals: 1, onApply: (v) => { p.sec = v; commit().then(renderPropertyPanel); } }));
  $('#ppIoCh')?.addEventListener('click', () => numpad.open({ title: 'I/O Channel', value: p.ch ?? 1, min: 1, max: 16, decimals: 0, onApply: (v) => { p.ch = Math.round(v); commit().then(renderPropertyPanel); } }));
  $('#ppIoVal')?.addEventListener('change', (e) => { p.val = Number(e.target.value); commit(); });
  $('#ppIoTo')?.addEventListener('click', () => numpad.open({ title: 'DI Timeout', value: p.timeout ?? 5, min: 0, max: 600, unit: 's', decimals: 1, onApply: (v) => { p.timeout = v; commit().then(renderPropertyPanel); } }));
  $('#ppIoCont')?.addEventListener('change', (e) => { p.continue_on_timeout = e.target.value === '1'; commit(); });
  $('#ppRefOnly')?.addEventListener('change', (e) => { p.ref = e.target.value; commit(); });
  $('#ppTcpName')?.addEventListener('change', (e) => { p.name = e.target.value; commit(); });
  $('#ppRepBtn')?.addEventListener('click', () => numpad.open({ title: 'Repeat Times', value: p.times ?? 2, min: 1, max: 100, decimals: 0, onApply: (v) => { p.times = Math.round(v); commit().then(renderPropertyPanel); } }));
  $('#ppCond')?.addEventListener('change', (e) => { p.cond = e.target.value; commit(); });
  $('#ppVname')?.addEventListener('change', (e) => { p.name = e.target.value; commit(); });
  $('#ppVexpr')?.addEventListener('change', (e) => { p.expr = e.target.value; commit(); });
  $('#ppLogMsg')?.addEventListener('change', (e) => { p.msg = e.target.value; commit(); });
}

function renderCockpit() {
  if (!snap || $('#cockpitDrawer').classList.contains('hidden')) return;
  const rows = [
    ...snap.q_deg.slice(0, 5).map((v, i) => ({ kind: 'joint', idx: i, lbl: `J${i + 1}`, val: `${v.toFixed(1)}°` })),
    { kind: 'task', idx: 0, lbl: 'X', val: `${snap.posx_base[0].toFixed(1)}mm` },
    { kind: 'task', idx: 1, lbl: 'Y', val: `${snap.posx_base[1].toFixed(1)}mm` },
    { kind: 'task', idx: 2, lbl: 'Z', val: `${snap.posx_base[2].toFixed(1)}mm` },
  ];
  const root = $('#cockpitAxes');
  if (!root.children.length) {
    root.innerHTML = rows.map((r) => `
      <div class="ck-row"><strong>${r.lbl}</strong><span class="mono" data-ckv="${r.kind}-${r.idx}">${r.val}</span>
        <button data-ckk="${r.kind}" data-cki="${r.idx}" data-ckd="-1" type="button">−</button>
        <button data-ckk="${r.kind}" data-cki="${r.idx}" data-ckd="1" type="button">+</button>
      </div>`).join('');
    root.addEventListener('click', async (e) => {
      const b = e.target.closest('button[data-ckk]');
      if (!b || !check3peOrToast()) return;
      const step = b.dataset.ckk === 'joint' ? ui.angInc : ui.posInc;
      const r = await api.jogStep(b.dataset.ckk, Number(b.dataset.cki), Number(b.dataset.ckd), step, ui.refFrame);
      if (!r.ok) showToast(r.message);
    });
  }
  for (const r of rows) {
    const el = root.querySelector(`[data-ckv="${r.kind}-${r.idx}"]`);
    if (el) el.textContent = r.val;
  }
}

function renderPoses() {
  if (!snap) return;
  const key = JSON.stringify(snap.poses || {});
  if (key === lastPoseListKey) return;
  lastPoseListKey = key;
  const entries = Object.entries(snap.poses || {});
  $('#poseListContainer').innerHTML = entries.map(([name, p]) => `
    <div class="pose-item">
      <div class="pose-item-info">
        <strong>${name}</strong>
        <span class="mono">posj(${p.q_deg.map((v) => v.toFixed(1)).join(', ')}) · grip ${p.grip_deg}°</span><br/>
        <span class="mono">posx(${p.posx_base.slice(0, 3).map((v) => v.toFixed(1)).join(', ')}) mm</span>
      </div>
      <div class="pose-item-btns">
        <button data-pmove="${name}" data-pmode="movej" type="button" class="btn-primary">▶ J</button>
        <button data-pmove="${name}" data-pmode="movel" type="button" class="btn-outline">━ L</button>
        <button data-pget="${name}" type="button" class="btn-outline">⌖</button>
        <button data-pdel="${name}" type="button" class="btn-outline danger">삭제</button>
      </div>
    </div>`).join('');
  $('#taskGlobalPoses').innerHTML = entries.map(([n, p]) => `<div class="mono">• <strong>${n}</strong>: [${p.q_deg.map((v) => v.toFixed(1)).join(', ')}]</div>`).join('');
  $('#poseListContainer').querySelectorAll('[data-pmove]').forEach((b) => b.addEventListener('click', async () => {
    const r = await api.movePose({ name: b.dataset.pmove, mode: b.dataset.pmode });
    if (!r.ok) showToast(r.message);
  }));
  $('#poseListContainer').querySelectorAll('[data-pget]').forEach((b) => b.addEventListener('click', async () => {
    const r = await api.poses({ action: 'save', name: b.dataset.pget });
    showToast(r.message);
  }));
  $('#poseListContainer').querySelectorAll('[data-pdel]').forEach((b) => b.addEventListener('click', async () => {
    const r = await api.poses({ action: 'delete', name: b.dataset.pdel });
    showToast(r.message);
  }));
}

function renderDirectFields() {
  const labels = ui.directMode === 'posj' ? ['J1 (°)', 'J2 (°)', 'J3 (°)', 'J4 (°)', 'J5 (°)'] : ['X (mm)', 'Y (mm)', 'Z (mm)', 'Pitch (°)', 'Roll (°)'];
  const ranges = ui.directMode === 'posj' ? [[-150, 150], [-105, 93], [-88, 94], [-110, 110], [-175, 175]] : [[-350, 350], [-350, 350], [0, 420], [-110, 110], [-175, 175]];
  $('#directMoveModeBtn').textContent = `기준: ${ui.directMode}`;
  $('#directFields').innerHTML = labels.map((lbl, i) => `<button data-dfi="${i}" type="button" class="direct-field"><span>${lbl}</span><strong class="mono">${Number(ui.directVals[i]).toFixed(1)}</strong></button>`).join('');
  $('#directFields').querySelectorAll('[data-dfi]').forEach((btn) => btn.addEventListener('click', () => {
    const i = Number(btn.dataset.dfi);
    numpad.open({ title: `${ui.directMode.toUpperCase()} · ${labels[i]}`, value: ui.directVals[i], min: ranges[i][0], max: ranges[i][1], decimals: 1, onApply: (v) => { ui.directVals[i] = v; renderDirectFields(); } });
  }));
}

let lastIoKey = '';
function runnerWaitKey() { const w = snap?.runner?.wait_di; return w ? [w.ch, w.val] : null; }
function ioPills(kind, arr, labels) {
  return arr.map((v, i) => `<button type="button" data-iok="${kind}" data-ioc="${i + 1}" class="io-pill live ${v ? 'is-on' : ''}"><span class="io-dot ${v ? 'on' : ''}">${i + 1}</span><span>${kind} ${i + 1}${labels[i + 1] ? ' · ' + labels[i + 1] : ''}</span></button>`).join('');
}
function renderStatusIo() {
  if (!snap) return;
  const io = snap.io;
  if (io) {
    const key = JSON.stringify([io.di, io.do, io.labels, runnerWaitKey()]);
    if (key !== lastIoKey) {
      lastIoKey = key;
      $('#stDiGrid').innerHTML = ioPills('DI', io.di, io.labels.DI);
      $('#stDoGrid').innerHTML = ioPills('DO', io.do, io.labels.DO);
      const ck = $('#ckIo');
      if (ck) ck.innerHTML = `<div class="ck-io-row">${ioPills('DI', io.di.slice(0, 4), io.labels.DI)}</div><div class="ck-io-row">${ioPills('DO', io.do.slice(0, 4), io.labels.DO)}</div>`;
    }
  }
  const lims = snap.joint_limits || [];
  $('#motorTableBody').innerHTML = [
    ...snap.q_deg.map((v, i) => [`joint${i + 1}`, `ID ${11 + i}`, `${v.toFixed(2)}°`, `${lims[i]?.[0]}~${lims[i]?.[1]}°`]),
    ['gripper_joint_1', 'ID 16', `${snap.grip_deg.toFixed(2)}°`, '0~63°'],
  ].map(([n, id, p, l]) => `<div class="motor-row mono"><span>${n}</span><span>${id}</span><strong>${p}</strong><span class="muted">${l}</span><span class="ok">${snap.hw_mode}</span></div>`).join('');
}

function renderParams() {
  if (!snap) return;
  const tcpKey = JSON.stringify({ active: snap.active_tcp, tcps: snap.tcps });
  if (tcpKey !== lastTcpKey) {
    lastTcpKey = tcpKey;
    $('#pActiveTcpBadge').textContent = snap.active_tcp;
    $('#tcpList').innerHTML = Object.entries(snap.tcps || {}).map(([name, t]) => `
      <div class="tcp-row ${name === snap.active_tcp ? 'active' : ''}">
        <div><strong>${name}</strong> <span class="mono muted small">[${t.xyz_mm.join(', ')}] mm</span></div>
        <button data-settcp="${name}" type="button" class="btn-outline small">${name === snap.active_tcp ? '활성' : '선택'}</button>
      </div>`).join('');
    $('#tcpList').querySelectorAll('[data-settcp]').forEach((b) => b.addEventListener('click', async () => {
      const r = await api.workcell({ action: 'set_tcp', name: b.dataset.settcp });
      showToast(r.message);
    }));
    const uf = snap.user_frames?.[snap.active_user_frame];
    if (uf && document.activeElement?.tagName !== 'INPUT') {
      $('#ufX').value = uf.origin_mm[0]; $('#ufY').value = uf.origin_mm[1]; $('#ufZ').value = uf.origin_mm[2];
      $('#ufRx').value = uf.rpy_deg[0]; $('#ufRy').value = uf.rpy_deg[1]; $('#ufRz').value = uf.rpy_deg[2];
    }
    if (document.activeElement?.tagName !== 'INPUT') {
      $('#safeFloorIn').value = snap.safety?.floor_z_mm ?? 5.0;
      $('#safeMaxVelIn').value = snap.safety?.max_joint_vel_deg_s ?? 60.0;
    }
    $('#safe3peChk').checked = Boolean(snap.safety?.require_3pe);
  }
}

function renderLogs() {
  if (!snap) return;
  const key = `${snap.logs?.length || 0}:${snap.logs?.[0]?.ts || ''}:${snap.logs?.[0]?.msg || ''}`;
  if (key === lastLogsKey) return;
  lastLogsKey = key;
  $('#logsContainer').innerHTML = (snap.logs || []).map((l) => `<div class="log-row"><span class="muted">${l.ts}</span><span class="lv ${l.level}">${l.level}</span><span>${l.msg}</span></div>`).join('') || '<div class="muted">로그가 없습니다.</div>';
}

function applySnapshot(next) {
  snap = next;
  renderHeaderFooter();
  renderJogAxes();
  renderPoses();
  renderTaskEditor();
  renderCockpit();
  renderStatusIo();
  vision.render();
  renderParams();
  renderLogs();
  viewer.updateState(snap, ui.refFrame === 'User');
}

// ---------------- Continuous Jog Hold + Watchdog ----------------
function stopHoldJog(reason = '') {
  if (jogBeatTimer) { clearInterval(jogBeatTimer); jogBeatTimer = null; }
  if (holdingPad) { holdingPad.classList.remove('holding'); holdingPad = null; api.jogStop(reason); }
}
function bindJogPad(el, dir) {
  el.addEventListener('contextmenu', (e) => e.preventDefault());
  el.addEventListener('pointerdown', async (e) => {
    e.preventDefault();
    if (!check3peOrToast()) return;
    if (ui.useInc) {
      const step = ui.selectedAxis.kind === 'joint' ? ui.angInc : (ui.selectedAxis.idx <= 2 ? ui.posInc : ui.angInc);
      const r = await api.jogStep(ui.selectedAxis.kind, ui.selectedAxis.idx, dir, step, ui.refFrame);
      if (!r.ok) showToast(r.message);
    } else {
      holdingPad = el; el.classList.add('holding');
      const r = await api.jogStart(ui.selectedAxis.kind, ui.selectedAxis.idx, dir, ui.refFrame);
      if (!r.ok) { showToast(r.message); el.classList.remove('holding'); holdingPad = null; return; }
      clearInterval(jogBeatTimer);
      jogBeatTimer = setInterval(() => api.jogHeartbeat(), 100);
    }
  });
  ['pointerup', 'pointerleave', 'pointercancel'].forEach((ev) => el.addEventListener(ev, () => stopHoldJog()));
}
window.addEventListener('blur', () => { ui.tpeHeldShift = false; ui.tpeHeldPointer = false; render3pe(); stopHoldJog('포커스 해제로 정지'); });
document.addEventListener('visibilitychange', () => { if (document.hidden) stopHoldJog('화면 전환으로 정지'); });

// ---------------- Event Wiring ----------------
document.querySelectorAll('[data-tab]').forEach((b) => b.addEventListener('click', () => switchTab(b.dataset.tab)));
document.querySelectorAll('[data-goto]').forEach((b) => b.addEventListener('click', () => switchTab(b.dataset.goto)));
document.querySelectorAll('.jog-sub').forEach((b) => b.addEventListener('click', () => switchJogSub(b.dataset.jogsub)));
document.querySelectorAll('.te-rtab').forEach((b) => b.addEventListener('click', () => switchTeRightTab(b.dataset.tertab)));

$('#homeRobotSubBtn').addEventListener('click', () => { ui.homeSub = 'robot'; $('#homeRobotSubBtn').classList.add('active'); $('#homeAppsSubBtn').classList.remove('active'); $('#homeRobotPane').classList.remove('hidden'); $('#homeAppsPane').classList.add('hidden'); syncViewerSlot(); });
$('#homeAppsSubBtn').addEventListener('click', () => { ui.homeSub = 'apps'; $('#homeAppsSubBtn').classList.add('active'); $('#homeRobotSubBtn').classList.remove('active'); $('#homeAppsPane').classList.remove('hidden'); $('#homeRobotPane').classList.add('hidden'); });

// Vendor Switch (Header & Params)
const setVendor = async (vid) => {
  await api.workcell({ action: 'update_safety', updates: { vendor: vid } });
  const p = applyVendorProfile(vid);
  lastVendorId = vid;
  showToast(`제조사 프로필 전환: ${p.badge} (${p.scriptName})`);
  setTimeout(() => viewer.resize(), 80);
};
$('#headerVendorSelect').addEventListener('change', (e) => setVendor(e.target.value));
$('#vendorSelect').addEventListener('change', (e) => setVendor(e.target.value));

// Global Power & Program Controls
$('#opManualBtn').addEventListener('click', () => api.power('op_mode', 'Manual'));
$('#opAutoBtn').addEventListener('click', () => api.power('op_mode', 'Auto'));
$('#headerToolBtn').addEventListener('click', () => switchTab('params'));
$('#servoToggleBtn').addEventListener('click', async () => { const r = await api.power('servo', !snap?.servo_on); if (!r.ok) showToast(r.message); });
$('#hwModeBtn').addEventListener('click', async () => { const r = await api.power('real_mode', snap?.hw_mode !== 'Real'); showToast(r.message); });
$('#estopBtn').addEventListener('click', () => api.power('estop', true));
$('#hwEstopBtn').addEventListener('click', () => api.power(snap?.estop ? 'estop_reset' : 'estop', true));
$('#estopResetBtn').addEventListener('click', () => api.power('estop_reset', true));
$('#clearSafeStopBtn').addEventListener('click', () => api.power('clear_safe_stop', true));

$('#execPlayBtn').addEventListener('click', async () => { const r = await api.program('play'); if (!r.ok) showToast(r.message); });
$('#execPauseBtn').addEventListener('click', async () => {
  if (snap?.runner?.status === 'PAUSED') await api.program('play');
  else if (snap?.runner?.status === 'RUNNING' || snap?.runner?.status === 'STEPPING') await api.program('pause');
  else await api.haltMotion(snap?.traj_paused ? 'resume' : 'pause');
});
$('#execStopBtn').addEventListener('click', () => api.program('stop'));
$('#execStepBtn').addEventListener('click', async () => { const r = await api.program('step'); if (!r.ok) showToast(r.message); });

$('#speedBtn').addEventListener('click', () => numpad.open({ title: 'Speed Override', value: snap?.speed_override ?? 50, min: 1, max: 100, unit: '%', decimals: 0, onApply: (v) => api.power('speed', v) }));
$('#speedDecBtn')?.addEventListener('click', () => api.power('speed', Math.max(5, (snap?.speed_override ?? 50) - 10)));
$('#speedIncBtn')?.addEventListener('click', () => api.power('speed', Math.min(100, (snap?.speed_override ?? 50) + 10)));

// Cockpit Drawer
const toggleCockpit = () => { $('#cockpitDrawer').classList.toggle('hidden'); renderCockpit(); };
$('#ctrCockpitBtn').addEventListener('click', toggleCockpit);
$('#footerCockpitBtn').addEventListener('click', toggleCockpit);
$('#closeCockpitBtn').addEventListener('click', () => $('#cockpitDrawer').classList.add('hidden'));
$('#ckGripOpen').addEventListener('click', () => api.power('gripper', 45));
$('#ckGripClose').addEventListener('click', () => api.power('gripper', 8));
$('#ckSavePose').addEventListener('click', async () => {
  const n = `P${Object.keys(snap?.poses || {}).length + 1}_Taught`;
  const r = await api.poses({ action: 'save', name: n });
  showToast(r.message);
});

// Task Editor Actions & CTR Toolbar
$('#progSelect').addEventListener('change', (e) => api.program('load', { name: e.target.value }));
$('#progNewBtn').addEventListener('click', async () => {
  const n = `Task_Custom_${(snap?.program_list?.length || 0) + 1}`;
  const r = await api.program('save', { program: { name: n, description: '', commands: [{ id: 1, type: 'MOVE_J', indent: 0, suppressed: false, params: { target_mode: 'pose', target: 'P1_Home', vel: 60, acc: 120, r: 0, mod: 'ABS' } }] } });
  showToast(r.message);
});
$('#progSaveBtn').addEventListener('click', () => saveActiveProgram(snap?.active_program?.commands || [], true));
$('#progRepeatBtn').addEventListener('click', () => api.program('set_repeat', { value: !snap?.runner?.repeat_mode }));
$('#teGlobalsToggle').addEventListener('click', () => { ui.teGlobalsOpen = !ui.teGlobalsOpen; renderTaskEditor(); });

$('#teTreeModeBtn').addEventListener('click', () => {
  ui.teMode = 'tree'; ui.scriptEditing = false;
  $('#teTreeModeBtn').classList.add('active'); $('#teScriptModeBtn').classList.remove('active');
  $('#teTreePane').classList.remove('hidden'); $('#teScriptPane').classList.add('hidden');
});
$('#teScriptModeBtn').addEventListener('click', () => {
  ui.teMode = 'script';
  $('#teScriptModeBtn').classList.add('active'); $('#teTreeModeBtn').classList.remove('active');
  $('#teScriptPane').classList.remove('hidden'); $('#teTreePane').classList.add('hidden');
  renderTaskEditor();
});
$('#scriptEditToggleBtn').addEventListener('click', () => {
  ui.scriptEditing = !ui.scriptEditing;
  $('#scriptReadView').classList.toggle('hidden', ui.scriptEditing);
  $('#scriptEditArea').classList.toggle('hidden', !ui.scriptEditing);
  $('#scriptApplyBtn').classList.toggle('hidden', !ui.scriptEditing);
  $('#scriptErrBox').classList.add('hidden');
  if (ui.scriptEditing) $('#scriptEditArea').value = snap?.program_script || '';
});
$('#scriptApplyBtn').addEventListener('click', async () => {
  const r = await api.program('compile_script', { script: $('#scriptEditArea').value, vendor: snap?.ui?.vendor });
  if (!r.ok) { $('#scriptErrBox').textContent = r.message; $('#scriptErrBox').classList.remove('hidden'); return; }
  $('#scriptErrBox').classList.add('hidden');
  ui.scriptEditing = false;
  $('#scriptReadView').classList.remove('hidden');
  $('#scriptEditArea').classList.add('hidden');
  $('#scriptApplyBtn').classList.add('hidden');
  showToast(r.message);
});

// Command Library Add
const CMD_DEFAULTS = {
  MOVE_J: { target_mode: 'pose', target: 'P1_Home', vel: 60, acc: 120, r: 0, mod: 'ABS' },
  MOVE_L: { target_mode: 'direct', posx: [0, 0, -20, 0, 0], vel: 50, acc: 100, r: 0, ref: 'Base', mod: 'REL' },
  GRIPPER: { action: 'grasp', pos_deg: 8 },
  WAIT: { sec: 0.5 },
  SET_REF: { ref: 'Base' },
  SET_TCP: { name: 'Gripper_TCP' },
  SET_VEL: { velj: 60, accj: 80, velx: 50, accx: 100 },
  SET_VAR: { name: 'count', expr: 'count + 1' },
  IF: { cond: 'count >= 1' },
  ELSE: {},
  REPEAT: { times: 2 },
  LOG: { msg: 'Step OK' },
  VISION: { job: 'job_top', var: 'vision' },
  RUN_POLICY: { model: 'act_stack_box_v2', checkpoint: '060000', duration_s: 15, publish_to_robot: true },
  SET_DO: { ch: 1, val: 1 },
  WAIT_DI: { ch: 1, val: 1, timeout: 5, continue_on_timeout: false },
};
document.querySelectorAll('.cmd-add').forEach((b) => b.addEventListener('click', async () => {
  const cmds = JSON.parse(JSON.stringify(snap?.active_program?.commands || []));
  const maxId = cmds.reduce((m, c) => Math.max(m, Number(c.id) || 0), 0);
  const type = b.dataset.addCmd;
  const idx = ui.selectedCmdIdx >= 0 ? ui.selectedCmdIdx + 1 : cmds.length;
  const indent = ui.selectedCmdIdx >= 0 ? (cmds[ui.selectedCmdIdx]?.indent || 0) : 0;
  cmds.splice(idx, 0, { id: maxId + 1, type, indent, suppressed: false, params: JSON.parse(JSON.stringify(CMD_DEFAULTS[type] || {})) });
  ui.selectedCmdIdx = idx;
  await saveActiveProgram(cmds, false);
  showToast(`'${type}' 추가됨`);
}));

// CTR operations
const editCmds = async (fn, msg = '') => {
  const cmds = JSON.parse(JSON.stringify(snap?.active_program?.commands || []));
  if (fn(cmds) === false) return;
  await saveActiveProgram(cmds, false);
  if (msg) showToast(msg);
};
$('#ctrCopyBtn').addEventListener('click', () => {
  const c = snap?.active_program?.commands?.[ui.selectedCmdIdx];
  if (c) { ui.clipboardCmd = JSON.parse(JSON.stringify(c)); showToast('명령 복사됨'); }
});
$('#ctrCutBtn').addEventListener('click', () => editCmds((cs) => {
  if (ui.selectedCmdIdx < 0 || !cs[ui.selectedCmdIdx]) return false;
  ui.clipboardCmd = cs.splice(ui.selectedCmdIdx, 1)[0];
  ui.selectedCmdIdx = Math.min(ui.selectedCmdIdx, cs.length - 1);
}, '잘라냄'));
$('#ctrPasteBtn').addEventListener('click', () => editCmds((cs) => {
  if (!ui.clipboardCmd) return false;
  const c = JSON.parse(JSON.stringify(ui.clipboardCmd));
  c.id = cs.reduce((m, x) => Math.max(m, Number(x.id) || 0), 0) + 1;
  const at = ui.selectedCmdIdx >= 0 ? ui.selectedCmdIdx + 1 : cs.length;
  cs.splice(at, 0, c); ui.selectedCmdIdx = at;
}, '붙여넣기 완료'));
$('#ctrDeleteBtn').addEventListener('click', () => editCmds((cs) => {
  if (ui.selectedCmdIdx < 0 || !cs[ui.selectedCmdIdx]) return false;
  cs.splice(ui.selectedCmdIdx, 1); ui.selectedCmdIdx = Math.min(ui.selectedCmdIdx, cs.length - 1);
}, '삭제됨'));
$('#ctrUpBtn').addEventListener('click', () => editCmds((cs) => {
  const i = ui.selectedCmdIdx; if (i <= 0) return false;
  [cs[i - 1], cs[i]] = [cs[i], cs[i - 1]]; ui.selectedCmdIdx = i - 1;
}));
$('#ctrDownBtn').addEventListener('click', () => editCmds((cs) => {
  const i = ui.selectedCmdIdx; if (i < 0 || i >= cs.length - 1) return false;
  [cs[i + 1], cs[i]] = [cs[i], cs[i + 1]]; ui.selectedCmdIdx = i + 1;
}));
$('#ctrIndentBtn').addEventListener('click', () => editCmds((cs) => {
  const c = cs[ui.selectedCmdIdx]; if (!c) return false;
  c.indent = Math.min(4, (c.indent || 0) + 1);
}));
$('#ctrOutdentBtn').addEventListener('click', () => editCmds((cs) => {
  const c = cs[ui.selectedCmdIdx]; if (!c) return false;
  c.indent = Math.max(0, (c.indent || 0) - 1);
}));
$('#ctrSuppressBtn').addEventListener('click', () => editCmds((cs) => {
  const c = cs[ui.selectedCmdIdx]; if (!c) return false;
  c.suppressed = !c.suppressed;
}, 'Suppress 토글됨'));

// Top App Switcher (Teach Pendant / Digital Twin / Pen Drawing)
function switchAppMode(mode) {
  const isExt = mode === 'twin' || mode === 'drawing';
  $('#pendantScreen').classList.toggle('ext-app-mode', isExt);
  $('#workspaceRow').classList.toggle('hidden', isExt);
  $('#dartFooter').classList.toggle('hidden', isExt);
  $('#cockpitDrawer').classList.add('hidden');
  $('#externalAppPane').classList.toggle('hidden', !isExt);
  if (isExt) {
    const targetUrl = mode === 'twin' ? '/twin/' : '/twin/drawing.html';
    const fr = $('#externalAppFrame');
    if (!fr.getAttribute('src') || fr.getAttribute('src') !== targetUrl) {
      fr.setAttribute('src', targetUrl);
    }
  } else {
    setTimeout(() => viewer.resize(), 80);
  }
}
$('#appModeSelect')?.addEventListener('change', (e) => switchAppMode(e.target.value));

// One-Click System Bringup modal
$('#headerBringupBtn').addEventListener('click', () => {
  $('#bringupModal').classList.remove('hidden');
  api.bringup('refresh');
  renderBringup();
});
$('#closeBringupBtn').addEventListener('click', () => $('#bringupModal').classList.add('hidden'));
$('#bringupRefreshBtn').addEventListener('click', async () => {
  const r = await api.bringup('refresh');
  showToast(r.message);
});
$('#bringupStartAllBtn').addEventListener('click', async () => {
  const initPos = $('#bringupInitPosChk')?.checked ?? true;
  const r = await api.bringup('start_all', { init_position: initPos, auto_connect_real: true });
  showToast(r.message);
});
$('#bringupStopDrvBtn').addEventListener('click', async () => {
  const r = await api.bringup('stop_driver');
  showToast(r.message);
});

// Tablet Wi-Fi modal & fullscreen
$('#headerWifiBtn').addEventListener('click', () => {
  $('#wifiUrlList').innerHTML = (snap?.lan_urls || [`http://${location.host}`]).map((u) => `<div>${u}</div>`).join('');
  $('#wifiModal').classList.remove('hidden');
});
$('#closeWifiBtn').addEventListener('click', () => $('#wifiModal').classList.add('hidden'));
$('#enterFullscreenBtn').addEventListener('click', () => {
  if (!document.fullscreenElement) document.documentElement.requestFullscreen?.().catch(() => {});
  else document.exitFullscreen?.();
  $('#wifiModal').classList.add('hidden');
});

// 3PE switch (Bezel Grip + Bottom Bar)
const bind3peHold = (el) => {
  if (!el) return;
  el.addEventListener('contextmenu', (e) => e.preventDefault());
  el.addEventListener('pointerdown', (e) => { e.preventDefault(); ui.tpeHeldPointer = true; render3pe(); });
  ['pointerup', 'pointerleave', 'pointercancel'].forEach((ev) => el.addEventListener(ev, () => {
    ui.tpeHeldPointer = false; render3pe();
    if (tpeRequired() && !tpeSatisfied()) stopHoldJog('3PE 해제');
  }));
};
bind3peHold($('#hw3peHoldBtn'));
bind3peHold($('#footer3peBtn'));
$('#hwTpeLatch').addEventListener('change', (e) => { ui.tpeLatched = e.target.checked; render3pe(); });
window.addEventListener('keydown', (e) => { if (e.key === 'Shift') { ui.tpeHeldShift = true; render3pe(); } });
window.addEventListener('keyup', (e) => { if (e.key === 'Shift') { ui.tpeHeldShift = false; render3pe(); if (tpeRequired() && !tpeSatisfied()) stopHoldJog('3PE(Shift) 해제'); } });

// Jog Plus wiring
document.querySelectorAll('.hand-btn').forEach((b) => b.addEventListener('click', () => {
  ui.jogHand = b.dataset.hand; document.querySelectorAll('.hand-btn').forEach((x) => x.classList.toggle('active', x === b));
  $('#jogGrid').classList.toggle('left-hand', ui.jogHand === 'left'); setTimeout(() => viewer.resize(), 60);
}));
$('#useIncSwitch').addEventListener('click', () => { ui.useInc = !ui.useInc; renderJogAxes(); });
$('#angDec').addEventListener('click', () => { ui.angInc = Math.max(0.5, Number((ui.angInc - 1).toFixed(2))); renderJogAxes(); });
$('#angInc').addEventListener('click', () => { ui.angInc = Math.min(45, Number((ui.angInc + 1).toFixed(2))); renderJogAxes(); });
$('#posDec').addEventListener('click', () => { ui.posInc = Math.max(1, Number((ui.posInc - 2).toFixed(1))); renderJogAxes(); });
$('#posInc').addEventListener('click', () => { ui.posInc = Math.min(50, Number((ui.posInc + 2).toFixed(1))); renderJogAxes(); });
$('#angVal').addEventListener('click', () => numpad.open({ title: 'Angle Increment', value: ui.angInc, min: 0.1, max: 45, unit: '°', decimals: 2, onApply: (v) => { ui.angInc = v; renderJogAxes(); } }));
$('#posVal').addEventListener('click', () => numpad.open({ title: 'Position Increment', value: ui.posInc, min: 0.5, max: 50, unit: 'mm', decimals: 1, onApply: (v) => { ui.posInc = v; renderJogAxes(); } }));
document.querySelectorAll('input[name="jogRef"]').forEach((r) => r.addEventListener('change', (e) => { ui.refFrame = e.target.value; renderJogAxes(); if (snap) viewer.updateState(snap, ui.refFrame === 'User'); }));
bindJogPad($('#jogMinusPad'), -1);
bindJogPad($('#jogPlusPad'), 1);

$('#copyJointBtn').addEventListener('click', () => { if (!snap) return; const t = `posj(${snap.q_deg.map((v) => v.toFixed(2)).join(', ')})`; navigator.clipboard?.writeText(t).catch(() => {}); showToast(`복사: ${t}`); });
$('#copyTaskBtn').addEventListener('click', () => { if (!snap) return; const t = `posx(${snap.posx_base.map((v) => v.toFixed(2)).join(', ')})`; navigator.clipboard?.writeText(t).catch(() => {}); showToast(`복사: ${t}`); });
$('#saveCurrentPoseBtn').addEventListener('click', async () => { const r = await api.poses({ action: 'save', name: `P${Object.keys(snap?.poses || {}).length + 1}_Taught` }); showToast(r.message); });
$('#jogGripOpen').addEventListener('click', () => api.power('gripper', 45));
$('#jogGripClose').addEventListener('click', () => api.power('gripper', 8));
$('#jogBackdriveBtn').addEventListener('click', async () => { const r = await api.power('backdrive_read', true); showToast(r.message); });

// Move sub-tab
$('#addPoseBtn').addEventListener('click', async () => { const inp = $('#newPoseName'); const r = await api.poses({ action: 'save', name: inp.value.trim() || `P${Object.keys(snap?.poses || {}).length + 1}_Custom` }); showToast(r.message); if (r.ok) inp.value = ''; });
$('#directMoveModeBtn').addEventListener('click', () => { ui.directMode = ui.directMode === 'posj' ? 'posx' : 'posj'; if (snap) ui.directVals = ui.directMode === 'posj' ? [...snap.q_deg] : [...snap.posx_base]; renderDirectFields(); });
$('#directLoadCurBtn').addEventListener('click', () => { if (!snap) return; ui.directVals = ui.directMode === 'posj' ? [...snap.q_deg] : [...snap.posx_base]; renderDirectFields(); });
$('#directExecBtn').addEventListener('click', async () => {
  const payload = ui.directMode === 'posj' ? { mode: 'movej', q_deg: ui.directVals } : { mode: 'movej', posx: ui.directVals, ref_frame: ui.refFrame === 'User' ? 'User' : 'Base' };
  const r = await api.movePose(payload); showToast(r.message);
});
$('#directMoveLBtn').addEventListener('click', async () => {
  if (ui.directMode !== 'posx') { showToast('MoveL은 posx 모드에서 실행하세요.'); return; }
  const r = await api.movePose({ mode: 'movel', posx: ui.directVals, ref_frame: ui.refFrame === 'User' ? 'User' : 'Base' }); showToast(r.message);
});

// Align / Status / Params / Logs
document.querySelectorAll('[data-align]').forEach((b) => b.addEventListener('click', async () => { const r = await api.power('align', b.dataset.align); if (!r.ok) showToast(r.message); }));
document.querySelectorAll('.st-sub').forEach((b) => b.addEventListener('click', () => {
  const isIo = b.dataset.stsub === 'io';
  document.querySelectorAll('.st-sub').forEach((x) => x.classList.toggle('active', x === b));
  $('#stIoPane').classList.toggle('hidden', !isIo); $('#stMotorPane').classList.toggle('hidden', isIo);
}));
$('#stGripToggleBtn').addEventListener('click', () => api.power('gripper', (snap?.grip_deg ?? 45) < 20 ? 45 : 8));
$('#saveTcpBtn').addEventListener('click', async () => { const r = await api.workcell({ action: 'save_tcp', name: $('#tcpNameIn').value.trim(), xyz_mm: [Number($('#tcpXIn').value) || 0, Number($('#tcpYIn').value) || 0, Number($('#tcpZIn').value) || 0] }); showToast(r.message); if (r.ok) $('#tcpNameIn').value = ''; });
$('#saveUfBtn').addEventListener('click', async () => { const r = await api.workcell({ action: 'set_user_frame', name: snap?.active_user_frame || 'User_Workbench', origin_mm: [Number($('#ufX').value) || 0, Number($('#ufY').value) || 0, Number($('#ufZ').value) || 0], rpy_deg: [Number($('#ufRx').value) || 0, Number($('#ufRy').value) || 0, Number($('#ufRz').value) || 0] }); showToast(r.message); });
$('#teachUfBtn').addEventListener('click', async () => { const r = await api.workcell({ action: 'teach_user_origin' }); showToast(r.message); });
$('#saveSafetyBtn').addEventListener('click', async () => { const r = await api.workcell({ action: 'update_safety', updates: { floor_z_mm: Number($('#safeFloorIn').value), max_joint_vel_deg_s: Number($('#safeMaxVelIn').value), require_3pe: $('#safe3peChk').checked } }); showToast(r.message); });
$('#safe3peChk').addEventListener('change', async (e) => { await api.workcell({ action: 'update_safety', updates: { require_3pe: e.target.checked } }); showToast(e.target.checked ? '3PE 활성화' : '3PE 비활성화'); });
$('#bezelModeChk').addEventListener('change', (e) => { ui.bezelMode = e.target.checked; applyFrameModes(); });
$('#portraitPreviewChk').addEventListener('change', (e) => { ui.portraitMode = e.target.checked; applyFrameModes(); });
$('#clearLogsBtn').addEventListener('click', () => api.power('clear_logs', true));

const tickClock = () => { const d = new Date(), h = d.getHours(); $('#headerClock').textContent = `${h >= 12 ? 'PM' : 'AM'} ${String(h % 12 || 12).padStart(2, '0')}:${String(d.getMinutes()).padStart(2, '0')}`; };
tickClock(); setInterval(tickClock, 30000);

async function boot() {
  switchTab('jog');
  try {
    const initial = await api.getState();
    applySnapshot(initial);
    ui.directVals = [...initial.q_deg];
    if (initial.active_program?.commands?.length) ui.selectedCmdIdx = 0;
  } catch (err) {
    showToast(`백엔드 연결 실패: ${err.message}`);
  }
  api.subscribeEvents((s) => applySnapshot(s));
}
boot();


// ---------------- Digital I/O interaction (event delegation) ----------------
function bindIoClicks(root) {
  root.addEventListener('click', async (e) => {
    const b = e.target.closest('[data-iok]');
    if (!b) return;
    const r = await api.io(b.dataset.iok === 'DI' ? 'toggle_di' : 'toggle_do', { ch: Number(b.dataset.ioc) });
    if (!r.ok) showToast(r.message);
  });
  root.addEventListener('dblclick', async (e) => {
    const b = e.target.closest('[data-iok]');
    if (!b) return;
    const kind = b.dataset.iok; const ch = Number(b.dataset.ioc);
    const cur = snap?.io?.labels?.[kind]?.[ch] || '';
    const text = window.prompt(`${kind} ${ch} 이름`, cur);
    if (text === null) return;
    const r = await api.io('label', { kind, ch, text });
    showToast(r.message);
  });
}
bindIoClicks($('#stDiGrid'));
bindIoClicks($('#stDoGrid'));
bindIoClicks($('#ckIo'));
