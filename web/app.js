import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { loadRobot } from './robot.js';
import { createStage, dressGift, dressRobot } from './looks.js';
import { Gifts } from './gifts.js';
import { setMusic } from './xmas/music.js';
import { effects, Sparks } from './xmas/sparks.js';
import { ROBOTS } from './config.js';
import { buildPanel } from './panel.js';
import { fetchBuffer, fetchText } from './files.js';
import { mountTerminalPanel } from './terminal-panel.js';
import { mountRecorder } from './recorder.js';
import { addAxes } from './axes.js';

const RAD = Math.PI / 180;
const $ = (s) => document.querySelector(s);
const view = $('#view');

// ---- 3D 화면 (ROS와 같은 Z축이 위인 좌표계) ----
THREE.Object3D.DEFAULT_UP.set(0, 0, 1);
let renderer;
try {
  renderer = new THREE.WebGLRenderer({ antialias: true });
} catch (e) {
  $('#status').textContent = '이 창에서는 3D 그래픽(WebGL)을 쓸 수 없습니다. 파일을 내려받아 Chrome이나 Firefox에서 열어 주세요. '
    + '브라우저에서도 이 문구가 보이면 하드웨어 가속 설정과 그래픽 드라이버를 확인하세요.';
  $('#tools').hidden = true;
  throw e;
}
renderer.setPixelRatio(Math.min(devicePixelRatio, 1.5));
view.prepend(renderer.domElement);
const scene = new THREE.Scene();
const camera = new THREE.PerspectiveCamera(38, 1, 0.01, 10);
const stage = createStage(scene, camera, renderer);
const sparks = new Sparks(scene);
const controls = new OrbitControls(camera, renderer.domElement);
controls.maxDistance = 2;
function resetView() {
  const k = Math.max(1, 1.35 / camera.aspect); // 좁은 화면에서는 더 멀리서 본다
  // 크리스마스 모드는 하늘이 보이도록 조금 넓고 낮게 잡는다.
  const xmas = stage.look === 'xmas';
  camera.fov = xmas ? 42 : 38;
  camera.updateProjectionMatrix();
  controls.target.set(...(xmas ? [0.0, 0.03, 0.17] : [0.06, 0, 0.115]));
  camera.position.copy(xmas ? new THREE.Vector3(0.76, -0.59, 0.17) : new THREE.Vector3(0.72, -0.64, 0.27)).multiplyScalar(k).add(controls.target);
  controls.update();
}

let queued = false;
function draw() {
  if (queued) return;
  queued = true;
  requestAnimationFrame(() => { queued = false; stage.render(); });
}
controls.addEventListener('change', draw);
let first = true;
function fit() {
  const { clientWidth: w, clientHeight: h } = view;
  if (!w || !h) return;
  renderer.setSize(w, h);
  stage.resize(w, h);
  sparks.points.material.uniforms.height.value = h * renderer.getPixelRatio();
  // 넓은 화면에서는 패널이 3D 화면 위에 떠 있으므로 남은 공간의 가운데에 로봇을 둔다.
  const panel = !tour && getComputedStyle($('#panel')).position === 'absolute' ? $('#panel').offsetWidth + 22 : 0;
  camera.aspect = (w - panel) / h;
  camera.setViewOffset(w - panel, h, 0, 0, w, h);
  camera.updateProjectionMatrix();
  if (first) { first = false; resetView(); }
  draw();
}
new ResizeObserver(fit).observe(view);

// 실제 OMX-F 조종 (ROS로 실행했을 때만 보인다)
const STATES = {
  stopped: '멈춰 있습니다. 팔은 현재 자세를 유지합니다.',
  aligning: 'OMX-L 자세로 천천히 맞추는 중입니다.',
  following: 'OMX-L을 따라가는 중입니다.',
  floor: '바닥에 가까워 멈췄습니다. OMX-L을 위로 올리세요.',
};
const control = $('#control');
function send(action) {
  return fetch('control', { method: 'POST', headers: { 'X-OMX-Twin': '1', 'Content-Type': 'application/json' },
    body: JSON.stringify({ action, speed: $('#speed').value }) })
    .then((r) => { if (!r.ok) throw new Error(r.status); })
    .catch(() => { $('#control-state').textContent = '명령을 보내지 못했습니다. 위험하면 팔의 전원을 끄세요.'; });
}
function showControl(c) {
  control.hidden = !c;
  $('#tour').hidden = !!c;
  if (c && tour) setTour(false);
  if (!c) return;
  const on = c.state !== 'stopped';
  control.classList.toggle('on', on);
  $('#speed').disabled = on;
  $('#go').disabled = !c.ready;
  const text = c.message || (c.ready ? STATES[c.state] : 'OMX-F 드라이버를 기다리는 중입니다.');
  if ($('#control-state').textContent !== text) $('#control-state').textContent = text;
}
$('#go').addEventListener('click', () => { $('#go').blur(); send('start'); });
$('#stop').addEventListener('click', () => send('stop'));
addEventListener('keydown', (e) => {
  if (e.code !== 'Space' || !control.classList.contains('on')) return;
  e.preventDefault();
  send('stop');
}, true);

function connectLive() {
  const note = $('#note');
  const delays = {};
  let latest = {};
  const say = (text) => { if (note.textContent !== text) note.textContent = text; };
  const source = new EventSource('events');
  source.onmessage = (e) => {
    const { arms, notes, control: c } = JSON.parse(e.data);
    latest = arms;
    showControl(c);
    for (const cfg of ROBOTS) {
      const a = arms[cfg.id];
      if (a) (delays[cfg.id] ??= []).push(Date.now() - a.t * 1000);
      window.twin[cfg.id].setLive(a ?? null);
    }
    const none = Object.keys(arms).length ? [] : ['실물 팔을 찾는 중입니다. 지금은 슬라이더로 움직일 수 있어요.'];
    say([...notes, ...(notes.length ? [] : none)].join('\n'));
  };
  source.onerror = () => {
    for (const cfg of ROBOTS) window.twin[cfg.id].setLive(null);
    showControl(null);
    say('서버와 연결이 끊겼습니다. 터미널에서 run.sh가 실행 중인지 확인하세요.');
  };
  setInterval(() => {
    for (const cfg of ROBOTS) {
      const d = delays[cfg.id]?.splice(0).sort((a, b) => a - b);
      if (latest[cfg.id] && d?.length) window.twin[cfg.id].showStats(Math.max(0, Math.round(d[d.length >> 1])));
    }
  }, 500);
}

$('#reset').addEventListener('click', resetView);
$('#glow').addEventListener('change', (e) => { stage.glow = e.target.checked; draw(); });

// ---- 디자인 모드: dark(어두운 홀로그램) / light(밝은 반투명) / xmas(크리스마스), 마지막 선택을 기억한다 ----
const dress = [];
let gifts = null;
function setLook(look) {
  const moved = (stage.look === 'xmas') !== (look === 'xmas');
  document.documentElement.dataset.look = look;
  for (const cfg of ROBOTS) document.documentElement.style.setProperty(`--${cfg.id}`, cfg.colors[look]);
  $(`#looks input[value=${look}]`).checked = true;
  stage.setLook(look);
  if (moved) resetView();
  dress.forEach((apply) => apply(look));
  sparks.setLook(look);
  if (look !== 'xmas') $('#music').checked = false;
  setMusic($('#music').checked);
  wake();
  try { localStorage.setItem('look', look); } catch { /* 저장할 수 없는 창에서는 기억하지 않는다 */ }
  draw();
}
// ---- 움직이는 효과: 크리스마스 모드, 감상 모드, 반짝이가 있을 때만 화면을 계속 그린다 ----
const calm = matchMedia('(prefers-reduced-motion: reduce)'); // 움직임을 줄이도록 설정한 컴퓨터
const nose = new THREE.Vector3(), beard = new THREE.Vector3();
const trails = [[nose, new THREE.Vector3(), ['#ffd76a', '#ff9a3a', '#fff3c8']], [beard, new THREE.Vector3(), ['#cfe4ff', '#8fc0ff', '#ffffff']]];
let running = false, last = 0, frames = [], tour = 0;
function wake() {
  if (running) return;
  running = true;
  last = 0;
  requestAnimationFrame(animate);
}
function animate(now) {
  const xmas = stage.look === 'xmas' && !calm.matches;
  running = xmas || sparks.alive || !!tour;
  if (!running) return;
  requestAnimationFrame(animate);
  if (last && now - last < 14) return; // 화면 주사율이 높아도 초당 60번 정도만 그린다
  const gap = last ? now - last : 16, dt = Math.min(0.1, gap / 1000);
  last = now;
  if (xmas) {
    window.twin.omx_f.robot.links.link5.localToWorld(nose.set(0.074, 0, 0.03));
    window.twin.omx_l.robot.links.link5.localToWorld(beard.set(0.08, 0, 0));
    // 팔이 움직이면 별가루가 따라온다.
    for (const [at, before, colors] of trails) {
      const step = at.distanceTo(before);
      if (step > 0.003) { if (step < 0.15) effects.dust(sparks, at, colors); before.copy(at); }
    }
    stage.world.tick(dt, sparks, nose);
    watchSpeed(gap);
  }
  sparks.tick(dt);
  if (tour) {
    tour += dt;
    const a = Math.sin(tour * 0.16) * 0.62, r = home.offset.length() * (1 - 0.13 * Math.sin(tour * 0.11));
    camera.position.copy(home.offset).applyAxisAngle(camera.up, a).setLength(r).add(home.target);
    camera.position.z += 0.07 * (1 - Math.cos(tour * 0.13));
    controls.update();
  }
  draw();
}
// 그래픽이 느린 컴퓨터에서는 바닥 반사 같은 무거운 효과를 한 번 자동으로 끈다. 직접 켜고 끄면 그대로 둔다.
let chosen = false;
function watchSpeed(gap) {
  if (chosen || !$('#fx').checked || document.hidden) return;
  frames.push(gap);
  if (frames.length < 90) return;
  const typical = frames.slice(30).sort((a, b) => a - b)[30];
  frames = [];
  if (typical > 45) { $('#fx').checked = false; setQuality(); $('#fx-note').textContent = '(느려서 자동으로 껐어요)'; }
}
function setQuality() {
  const high = $('#fx').checked;
  stage.world.setQuality(high);
  renderer.setPixelRatio(high ? Math.min(devicePixelRatio, 1.5) : 1);
  fit();
}
$('#fx').addEventListener('change', () => { chosen = true; $('#fx-note').textContent = ''; setQuality(); });
$('#music').addEventListener('change', (e) => setMusic(e.target.checked));

// 상자 세 개를 모두 쌓으면 불꽃놀이
function celebrate() {
  for (let i = 0; i < 9; i++) setTimeout(() => {
    const a = Math.random() * 1.6 - 0.8;
    effects.firework(sparks, new THREE.Vector3(-0.55 - 0.5 * Math.random(), a + 0.45, 0.5 + 0.28 * Math.random()));
    wake();
  }, i * 330);
}

// ---- 감상 모드: 패널을 숨기고 카메라가 천천히 움직인다 ----
let home = null;
function setTour(on) {
  if (on && !control.hidden) return; // 실물을 조종할 때는 정지 버튼을 숨기지 않는다
  tour = on ? 0.001 : 0;
  document.documentElement.classList.toggle('tour', on);
  $('#tour').textContent = on ? '감상 끝내기 (Esc)' : '감상 모드';
  controls.enabled = !on;
  fit();
  resetView();
  if (on) { home = { target: controls.target.clone(), offset: camera.position.clone().sub(controls.target) }; wake(); }
}
$('#tour').addEventListener('click', () => setTour(!tour));
addEventListener('keydown', (e) => { if (e.code === 'Escape' && tour) setTour(false); });
$('#looks').addEventListener('change', (e) => setLook(e.target.value));
function savedLook() {
  let look;
  try { look = localStorage.getItem('look'); } catch { /* 기본 디자인을 쓴다 */ }
  return ['dark', 'light', 'xmas'].includes(look) ? look : 'dark';
}

try {
  const loaded = await Promise.all(ROBOTS.map((cfg) => loadRobot(cfg.id, {
    fetchText, fetchBuffer,
  })));
  window.twin = {}; // 개발자 콘솔용: twin.omx_f.set('joint1', 30)
  ROBOTS.forEach((cfg, i) => {
    loaded[i].root.position.y = cfg.y;
    dress.push(dressRobot(loaded[i], cfg.colors));
    scene.add(loaded[i].root);
    window.twin[cfg.id] = buildPanel(cfg, loaded[i], draw, (joint, deg) => {
      if (cfg.id === 'omx_f') gifts?.update(loaded[i].joints.gripper_joint_1.value / RAD);
      for (const f of ROBOTS) if (f.leader === cfg.id) window.twin[f.id]?.fromLeader(joint, deg);
    });
  });
  const follower = window.twin.omx_f.robot;
  const axes = addAxes(follower);
  $('#axes-chk').addEventListener('change', (e) => { axes.set(e.target.checked); draw(); });
  mountRecorder(window.twin, $('#arms-pane'));
  const termCtrl = mountTerminalPanel({
    containerEl: $('#terminal-pane'),
    estopBtnEl: $('#studio-estop'),
    resumeBtnEl: $('#studio-resume'),
    toastEl: $('#studio-toast'),
  });
  document.querySelectorAll('[data-subtab]').forEach((btn) => {
    btn.addEventListener('click', () => {
      const t = btn.dataset.subtab;
      document.querySelectorAll('[data-subtab]').forEach((b) => b.classList.toggle('active', b === btn));
      $('#arms-pane').hidden = t !== 'arms';
      $('#terminal-pane').hidden = t !== 'terminal';
      if (t === 'terminal') termCtrl.refreshStatus();
    });
  });
  const styles = [];
  const showGifts = (g) => {
    styles.forEach((s) => s.highlight());
    const text = g.held ? '선물을 집었습니다. 그리퍼를 벌리면 놓습니다.'
      : g.items.some((it) => it.near) ? '집을 수 있는 위치입니다. 그리퍼를 닫으세요.' : '';
    if ($('#gift-note').textContent !== text) $('#gift-note').textContent = text;
  };
  gifts = new Gifts(scene, follower, draw, showGifts, (type, item) => {
    if (type === 'tower') return celebrate();
    effects[type](sparks, type === 'land' ? item.group.position.clone().setZ(item.group.position.z - item.size / 2) : item.group.position);
    wake();
  });
  for (const it of gifts.items) styles.push(dressGift(it));
  dress.push((look) => styles.forEach((s) => s.setLook(look)));
  $('#gift-reset').addEventListener('click', () => gifts.reset());
  gifts.update(follower.joints.gripper_joint_1.value / RAD);
  window.twin.gifts = gifts;
  window.twin.stage = stage;
  window.twin.view = ([x, y, z, tx, ty, tz]) => { camera.position.set(x, y, z); controls.target.set(tx, ty, tz); controls.update(); };
  setLook(savedLook());
  $('#status').remove();
  if (!window.OMX_ASSETS) connectLive(); // 단일 HTML 버전에는 서버가 없다
  draw();
} catch (e) {
  $('#status').textContent = `모델을 불러오지 못했습니다: ${e.message}`;
  console.error(e);
}
