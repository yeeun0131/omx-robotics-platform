// 로보티즈 AI Worker(휴머노이드)의 팔을 OMX-L로 움직이는 화면. 실물에는 아무 명령도 보내지 않는다.
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { ROBOTS } from './config.js';
import { fetchBuffer, fetchText } from './files.js';
import { createLab, dressHumanoid, dressLeader } from './humanoid-looks.js';
import { armPose, handPose, REST } from './humanoid-map.js';
import { Things } from './humanoid-things.js';
import { buildPanel } from './panel.js';
import { loadRobot } from './robot.js';

const RAD = Math.PI / 180;
const $ = (s) => document.querySelector(s);
const view = $('#view');

THREE.Object3D.DEFAULT_UP.set(0, 0, 1);
let renderer;
try {
  renderer = new THREE.WebGLRenderer({ antialias: true });
} catch (e) {
  $('#status').textContent = '이 창에서는 3D 그래픽(WebGL)을 쓸 수 없습니다. Chrome이나 Firefox에서 열어 주세요.';
  $('#tools').hidden = true;
  throw e;
}
renderer.setPixelRatio(Math.min(devicePixelRatio, 1.5));
view.prepend(renderer.domElement);
const scene = new THREE.Scene();
const camera = new THREE.PerspectiveCamera(30, 1, 0.05, 30);
const lab = createLab(scene, camera, renderer);
const controls = new OrbitControls(camera, renderer.domElement);
controls.maxDistance = 8;
function resetView() {
  const k = Math.max(1, 1.25 / camera.aspect);
  controls.target.set(0.1, -0.3, 1.06);
  camera.position.set(3.75, -1.7, 0.8).multiplyScalar(k).add(controls.target);
  controls.update();
}

let queued = false;
function draw() {
  if (queued) return;
  queued = true;
  requestAnimationFrame(() => { queued = false; lab.render(); });
}
controls.addEventListener('change', draw);
let first = true;
new ResizeObserver(() => {
  const { clientWidth: w, clientHeight: h } = view;
  if (!w || !h) return;
  renderer.setSize(w, h);
  lab.resize(w, h);
  const panel = getComputedStyle($('#panel')).position === 'absolute' ? $('#panel').offsetWidth + 22 : 0;
  camera.aspect = (w - panel) / h;
  camera.setViewOffset(w - panel, h, 0, 0, w, h);
  if (first) { first = false; resetView(); }
  draw();
}).observe(view);

function connectLive(panel) {
  const note = $('#note'), delays = [];
  let latest = null;
  const say = (text) => { if (note.textContent !== text) note.textContent = text; };
  const source = new EventSource('events');
  source.onmessage = (e) => {
    const { arms, notes } = JSON.parse(e.data);
    latest = arms.omx_l;
    if (latest) delays.push(Date.now() - latest.t * 1000);
    panel.setLive(latest ?? null);
    const mine = notes.filter((n) => !n.startsWith('omx_f'));
    say(latest || mine.length ? mine.join('\n') : '실물 OMX-L을 찾는 중입니다. 지금은 슬라이더로 움직일 수 있어요.');
  };
  source.onerror = () => { panel.setLive(null); say('서버와 연결이 끊겼습니다. 터미널에서 run.sh가 실행 중인지 확인하세요.'); };
  setInterval(() => {
    const d = delays.splice(0).sort((a, b) => a - b);
    if (latest && d.length) panel.showStats(Math.max(0, Math.round(d[d.length >> 1])));
  }, 500);
}

try {
  const files = { fetchText, fetchBuffer };
  const [body, leader] = await Promise.all([loadRobot('aiw', files), loadRobot('omx_l', files)]);
  scene.add(body.root);
  body.joints.lift_joint.node.position.z = -0.08;
  lab.stand.add(leader.root);
  const dress = [dressHumanoid(body), dressLeader(leader)];

  let mode = 'r';
  const deg = {};
  const now = {}; // 지금 보이는 관절 각도(rad). 목표까지 부드럽게 따라간다.
  let target = {};
  const uses = (side) => mode === side || mode === 'both';
  const retarget = () => {
    target = {};
    for (const side of ['r', 'l']) {
      // 거울 모드에서는 왼팔이 오른팔과 좌우 대칭으로 움직인다.
      const source = uses(side) ? (mode === 'both' && side === 'l' ? { ...deg, joint1: -deg.joint1, joint5: -deg.joint5 } : deg) : null;
      Object.assign(target, source ? armPose(side, source) : REST[side], handPose(side, source ? 1 + deg.gripper_joint_1 / 50 : 0.25));
    }
    wake();
  };

  const things = new Things(scene, lab.tray, (text) => { if ($('#gift-note').textContent !== text) $('#gift-note').textContent = text; });
  const palms = { r: body.links.hx5_d20_right_base, l: body.links.hx5_d20_left_base };
  const palm = new THREE.Vector3();
  const lookAtHand = () => {
    const side = mode === 'l' ? 'l' : 'r';
    const p = mode === 'both' ? palm.set(0.5, 0, 0.9) : palms[side].getWorldPosition(palm);
    const dx = Math.max(0.15, p.x - 0.03), dz = p.z - 1.5;
    target.head_joint2 = THREE.MathUtils.clamp(Math.atan2(p.y, dx) * 0.7, -0.35, 0.35);
    target.head_joint1 = THREE.MathUtils.clamp(Math.atan2(-dz, dx) * 0.6, -0.23, 0.69);
  };

  let running = false, last = 0;
  function wake() {
    if (running) return;
    running = true;
    last = 0;
    requestAnimationFrame(step);
  }
  function step(time) {
    const dt = last ? Math.min(0.1, (time - last) / 1000) : 1 / 60;
    last = time;
    const k = 1 - Math.exp(-14 * dt);
    lookAtHand();
    let moving = false;
    for (const [joint, goal] of Object.entries(target)) {
      const from = now[joint] ?? goal, gap = goal - from;
      now[joint] = Math.abs(gap) < 2e-4 ? goal : from + gap * k;
      if (now[joint] !== goal) moving = true;
      body.setJoint(joint, now[joint]);
    }
    body.root.updateMatrixWorld(true);
    for (const side of ['r', 'l']) things.hold(side, palms[side], uses(side) ? THREE.MathUtils.clamp(1 + deg.gripper_joint_1 / 50, 0, 1) : 0);
    const falling = things.tick(dt);
    draw();
    running = moving || falling;
    if (running) requestAnimationFrame(step);
  }

  const base = ROBOTS.find((c) => c.id === 'omx_l');
  const cfg = { ...base, leader: undefined,
    labels: { joint1: '1 어깨 벌리기', joint2: '2 어깨 들기', joint3: '3 팔꿈치', joint4: '4 손목 굽힘', joint5: '5 손목 회전', gripper_joint_1: '6 손 쥐기' },
    poses: { '기본': [0, 0, 0, 0, 0, -45], '집기': [0, 0, 8, 0, 0, -63], '인사': [-45, -5, -60, 0, 0, -63], '만세': [-15, 0, -90, 0, 0, -63], '앞으로': [0, 80, -90, 0, 0, -63] }, first: '기본' };
  let ready = false;
  const panel = buildPanel(cfg, leader, draw, (joint, value) => { deg[joint] = value; if (ready) retarget(); });
  ready = true;
  retarget();
  $('#arms').addEventListener('change', (e) => { mode = e.target.value; dress[0].setActive(mode); retarget(); });
  dress[0].setActive(mode);

  // ---- 디자인: dark(홀로그램) / light(일반) ----
  const setLook = (look) => {
    document.documentElement.dataset.look = look;
    document.documentElement.style.setProperty('--omx_l', base.colors[look]);
    $(`#looks input[value=${look}]`).checked = true;
    lab.setLook(look);
    things.setLook(look);
    dress.forEach((d) => d.setLook(look));
    try { localStorage.setItem('humanoid-look', look); } catch { /* 저장할 수 없는 창에서는 기억하지 않는다 */ }
    draw();
  };
  $('#looks').addEventListener('change', (e) => setLook(e.target.value));
  $('#glow').addEventListener('change', (e) => { lab.glow = e.target.checked; draw(); });
  $('#reset').addEventListener('click', resetView);
  $('#things-reset').addEventListener('click', () => { things.reset(); wake(); });
  let saved;
  try { saved = localStorage.getItem('humanoid-look'); } catch { /* 기본 디자인을 쓴다 */ }
  setLook(saved === 'light' ? 'light' : 'dark');

  window.humanoid = { body, leader, panel, things, lab, palms, get target() { return target; }, get busy() { return running; } }; // 개발자 콘솔용
  $('#status').remove();
  if (!window.OMX_ASSETS) connectLive(panel);
} catch (e) {
  $('#status').textContent = `모델을 불러오지 못했습니다: ${e.message}`;
  console.error(e);
}
