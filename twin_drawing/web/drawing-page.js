// OMX-F 펜 드로잉 전용 분리 화면 (drawing.html): 펜을 쥔 단독 팔로워 + 3D 보드/안전박스/누적 궤적 + 터미널 런처
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { ROBOTS } from './config.js';
import { BOUNDS, clipStrokeAgainstRects, Drawing3D } from './drawing3d.js';
import { fetchBuffer, fetchText } from './files.js';
import { createStage, dressRobot } from './looks.js';
import { loadRobot } from './robot.js';
import { addAxes } from './axes.js';
import { SHAPES_3D, generate3D, validate3D } from './shapes3d.js';
import { mountTerminalPanel, studioPost } from './terminal-panel.js';
import { setMusic } from './xmas/music.js';
import { Sparks } from './xmas/sparks.js';

const RAD = Math.PI / 180;
const TRAIL_HEX = { cyan: 0x35e0ff, red: 0xff4f4f, green: 0x33d977, yellow: 0xffe126, magenta: 0xff4fa3, orange: 0xff942e };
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
const camera = new THREE.PerspectiveCamera(35, 1, 0.01, 10);
const stage = createStage(scene, camera, renderer);
const sparks = new Sparks(scene);
const controls = new OrbitControls(camera, renderer.domElement);
controls.maxDistance = 2;

function resetView() {
  const k = Math.max(1, 1.3 / camera.aspect);
  camera.fov = 35;
  camera.updateProjectionMatrix();
  controls.target.set(0.13, 0.0, 0.085);
  camera.position.set(0.49, -0.45, 0.34).multiplyScalar(k).add(new THREE.Vector3(0.02, 0, 0));
  controls.update();
}

function setTopView() {
  camera.fov = 32;
  camera.updateProjectionMatrix();
  controls.target.set(0.18, 0.0, 0.025);
  camera.position.set(0.1795, 0.0, 0.56);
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
  const panel = getComputedStyle($('#panel')).position === 'absolute' ? $('#panel').offsetWidth + 22 : 0;
  camera.aspect = Math.max(0.2, (w - panel) / h);
  camera.setViewOffset(w - panel, h, 0, 0, w, h);
  camera.updateProjectionMatrix();
  if (first) { first = false; resetView(); }
  draw();
}
new ResizeObserver(fit).observe(view);

$('#reset').addEventListener('click', resetView);
$('#top-view').addEventListener('click', setTopView);
$('#glow').addEventListener('change', (e) => { stage.glow = e.target.checked; draw(); });

// ---- Shape geometry helpers ----
function interpolatePolyline(verts, numPoints, closed = true) {
  if (verts.length < 2) return [...verts];
  const pts = [...verts];
  if (closed && (pts[0][0] !== pts[pts.length - 1][0] || pts[0][1] !== pts[pts.length - 1][1])) {
    pts.push(pts[0]);
  }
  const segs = [];
  let total = 0;
  for (let i = 0; i < pts.length - 1; i++) {
    const len = Math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1]);
    segs.push(len);
    total += len;
  }
  if (total <= 1e-9 || numPoints <= 2) return pts;
  const out = [];
  const steps = Math.max(numPoints, pts.length);
  for (let k = 0; k < steps; k++) {
    const target = total * (k / (steps - 1));
    let acc = 0;
    for (let i = 0; i < segs.length; i++) {
      if (segs[i] <= 1e-12) continue;
      if (acc + segs[i] >= target || i === segs.length - 1) {
        const t = Math.max(0, Math.min(1, (target - acc) / segs[i]));
        out.push([pts[i][0] + t * (pts[i + 1][0] - pts[i][0]), pts[i][1] + t * (pts[i + 1][1] - pts[i][1])]);
        break;
      }
      acc += segs[i];
    }
  }
  return out;
}

function rotatePts(pts, cx, cy, deg) {
  const r = (deg * Math.PI) / 180;
  const c = Math.cos(r);
  const s = Math.sin(r);
  return pts.map(([x, y]) => [cx + (x - cx) * c - (y - cy) * s, cy + (x - cx) * s + (y - cy) * c]);
}

function generateShapeXY(shape, { cx, cy, radius, points, rotation, sides }) {
  if (shape === 'circle') {
    const n = Math.max(16, points);
    return Array.from({ length: n + 1 }, (_, i) => {
      const a = (2 * Math.PI * i) / n;
      return [cx + radius * Math.cos(a), cy + radius * Math.sin(a)];
    });
  }
  if (shape === 'triangle') {
    const v = [0, 1, 2].map((i) => {
      const a = ((90 + 120 * i) * Math.PI) / 180;
      return [cx + radius * Math.cos(a), cy + radius * Math.sin(a)];
    });
    return interpolatePolyline(rotatePts(v, cx, cy, rotation), points, true);
  }
  if (shape === 'square') {
    const v = [0, 1, 2, 3].map((i) => {
      const a = ((45 + 90 * i) * Math.PI) / 180;
      return [cx + radius * Math.cos(a), cy + radius * Math.sin(a)];
    });
    return interpolatePolyline(rotatePts(v, cx, cy, rotation), points, true);
  }
  if (shape === 'polygon') {
    const s = Math.max(3, sides);
    const v = Array.from({ length: s }, (_, i) => {
      const a = (2 * Math.PI * i) / s;
      return [cx + radius * Math.cos(a), cy + radius * Math.sin(a)];
    });
    return interpolatePolyline(rotatePts(v, cx, cy, rotation), points, true);
  }
  if (shape === 'star') {
    const v = Array.from({ length: 10 }, (_, i) => {
      const r = i % 2 === 0 ? radius : radius * 0.45;
      const a = ((90 + 36 * i) * Math.PI) / 180;
      return [cx + r * Math.cos(a), cy + r * Math.sin(a)];
    });
    return interpolatePolyline(rotatePts(v, cx, cy, rotation), Math.max(points, 120), true);
  }
  if (shape === 'heart') {
    const n = Math.max(60, points);
    const raw = Array.from({ length: n + 1 }, (_, i) => {
      const t = (2 * Math.PI * i) / n;
      const hx = 16 * Math.sin(t) ** 3;
      const hy = 13 * Math.cos(t) - 5 * Math.cos(2 * t) - 2 * Math.cos(3 * t) - Math.cos(4 * t);
      return [cx + (hy / 16) * radius, cy + (hx / 16) * radius];
    });
    return rotatePts(raw, cx, cy, rotation);
  }
  return [];
}

function validateXY(pts, z) {
  if (!pts.length) return { ok: false, errors: ['경로가 비어 있습니다.'] };
  const xs = pts.map((p) => p[0]);
  const ys = pts.map((p) => p[1]);
  const errs = [];
  if (Math.min(...xs) < BOUNDS.x_min || Math.max(...xs) > BOUNDS.x_max) {
    errs.push(`X 초과 [${Math.min(...xs).toFixed(3)}~${Math.max(...xs).toFixed(3)}]`);
  }
  if (Math.min(...ys) < BOUNDS.y_min || Math.max(...ys) > BOUNDS.y_max) {
    errs.push(`Y 초과 [${Math.min(...ys).toFixed(3)}~${Math.max(...ys).toFixed(3)}]`);
  }
  if (z < BOUNDS.z_min || z > BOUNDS.z_max) errs.push(`Z 초과 [${z.toFixed(3)}m]`);
  return { ok: errs.length === 0, errors: errs };
}

try {
  const cfg = ROBOTS.find((c) => c.id === 'omx_f');
  const follower = await loadRobot('omx_f', { fetchText, fetchBuffer });
  // Center OMX-F at (0, 0, 0) cleanly on the dedicated drawing stage
  follower.root.position.set(0, 0, 0);
  scene.add(follower.root);

  const dress = [dressRobot(follower, cfg.colors)];
  const axes = addAxes(follower);
  $('#axes-chk').addEventListener('change', (e) => { axes.set(e.target.checked); draw(); });
  const drawing3d = new Drawing3D(follower, draw, { attachPen: true });
  dress.push((look) => drawing3d.setLook(look));

  // Update top-left HUD live whenever pen tip updates
  const hudDot = $('#hud-dot');
  const hudText = $('#hud-text');
  drawing3d.onTipUpdate = (p, outOfBounds, isDrawing, strokeCount, inExcl = false) => {
    hudDot.className = outOfBounds ? 'dot bad' : 'dot';
    const stateTxt = outOfBounds
      ? '⚠ 안전 영역 이탈!'
      : inExcl
        ? '제외 구역 통과 중 (그리기 중지)'
        : isDrawing
          ? `그리는 중 (${strokeCount}획)`
          : '대기/이동 중';
    hudText.textContent = `OMX-F 펜 드로잉 · PEN TCP  x ${(p.x * 1000).toFixed(0)}  y ${(p.y * 1000).toFixed(0)}  z ${(p.z * 1000).toFixed(0)} mm  |  ${stateTxt}`;
  };

  // Ready-to-draw hover posture with gripper clamping the stylus pen (6°)
  const READY_POSE = { joint1: 0, joint2: 5, joint3: -8, joint4: 93, joint5: 0, gripper_joint_1: 6 };
  for (const [j, d] of Object.entries(READY_POSE)) follower.setJoint(j, d * RAD);
  drawing3d.update();

  // Theme management
  function setLook(look) {
    document.documentElement.dataset.look = look;
    for (const c of ROBOTS) document.documentElement.style.setProperty(`--${c.id}`, c.colors[look]);
    $(`#looks input[value=${look}]`).checked = true;
    stage.setLook(look);
    dress.forEach((fn) => fn(look));
    sparks.setLook(look);
    if (look !== 'xmas') $('#music').checked = false;
    setMusic($('#music').checked);
    try { localStorage.setItem('look', look); } catch { /* ignore */ }
    draw();
  }
  $('#looks').addEventListener('change', (e) => setLook(e.target.value));
  $('#fx').addEventListener('change', () => {
    stage.world.setQuality($('#fx').checked);
    renderer.setPixelRatio($('#fx').checked ? Math.min(devicePixelRatio, 1.5) : 1);
    fit();
  });
  $('#music').addEventListener('change', (e) => setMusic(e.target.checked));
  $('#safety-box-chk').addEventListener('change', (e) => drawing3d.setBoxVisible(e.target.checked));

  let saved = 'dark';
  try {
    const l = localStorage.getItem('look');
    if (['dark', 'light', 'xmas'].includes(l)) saved = l;
  } catch { /* ignore */ }
  setLook(saved);
  $('#status').remove();

  // ---- Shared Terminal Panel + Sub-tabs ----
  let activeColor = 'cyan';
  const els = {
    canvas: $('#draw-preview'),
    safeBadge: $('#draw-safe-badge'),
    cx: $('#d-cx'),
    cy: $('#d-cy'),
    radius: $('#d-radius'),
    z: $('#d-z'),
    h: $('#d-h'),
    rot: $('#d-rot'),
    pts: $('#d-pts'),
    sides: $('#d-sides'),
    speed: $('#d-speed'),
    width: $('#d-width'),
    exEnable: $('#ex-enable'),
    exCx: $('#ex-cx'),
    exCy: $('#ex-cy'),
    exWx: $('#ex-wx'),
    exWy: $('#ex-wy'),
    exDragBtn: $('#ex-drag-mode'),
    exClearBtn: $('#ex-clear-extra'),
    jsonInput: $('#d-json-file'),
    alwaysDraw: $('#d-always-draw'),
    leaderMode: $('#d-leader-mode'),
    leaderState: $('#d-leader-state'),
    gripThresh: $('#d-grip-thresh'),
    gripInvert: $('#d-grip-invert'),
    toast: $('#studio-toast'),
  };

  const termCtrl = mountTerminalPanel({
    containerEl: $('#terminal-pane'),
    estopBtnEl: $('#studio-estop'),
    resumeBtnEl: $('#studio-resume'),
    toastEl: els.toast,
    getDrawingHeight: () => Number(els.z.value) / 1000,
    getActiveColor: () => activeColor,
  });

  document.querySelectorAll('[data-subtab]').forEach((btn) => {
    btn.addEventListener('click', () => {
      const t = btn.dataset.subtab;
      document.querySelectorAll('[data-subtab]').forEach((b) => b.classList.toggle('active', b === btn));
      $('#drawing-pane').hidden = t !== 'drawing';
      $('#terminal-pane').hidden = t !== 'terminal';
      if (t === 'drawing') renderPreview();
      if (t === 'terminal') termCtrl.refreshStatus();
    });
  });

  // ---- Live SSE (/events) from Docker ROS 2 /joint_states or USB OMX-F / OMX-L ----
  function updateLeaderStatus(text, active = false, warn = false) {
    els.leaderState.textContent = text;
    els.leaderState.style.color = warn ? '#ff6b6b' : active ? '#33d977' : 'var(--muted)';
  }

  els.gripThresh.addEventListener('input', () => {
    $('#out-grip-thresh').textContent = `${els.gripThresh.value}°`;
  });

  els.leaderMode.addEventListener('change', () => {
    if (els.leaderMode.checked) {
      if (els.alwaysDraw.checked) setAirTrail(false, false);
      drawing3d.setPenSignal(false);
      updateLeaderStatus('OMX-L 리더 신호 대기 중… (USB 연결 확인)', false, false);
      termCtrl.showToast('OMX-L 리더 3D 드로잉 켜짐 — 집게를 닫으면 펜 선이 그려집니다!');
    } else {
      drawing3d.setPenSignal(null);
      updateLeaderStatus('꺼짐 (켜면 OMX-L 움직임이 3D 화면에 바로 그려집니다)', false, false);
      termCtrl.showToast('OMX-L 리더 3D 드로잉 꺼짐');
    }
  });

  if (!window.OMX_ASSETS) {
    const source = new EventSource('events');
    source.onmessage = (e) => {
      const { arms, pen } = JSON.parse(e.data);

      // Mode 1: OMX-L Leader direct 3D air-drawing (gripper closed = draw, open = lift)
      if (els.leaderMode.checked) {
        const l = arms?.omx_l;
        if (!l?.deg) {
          drawing3d.setPenSignal(false);
          updateLeaderStatus('OMX-L 미연결 — OMX-L USB/전원을 연결하세요', false, true);
          return;
        }
        for (const [j, d] of Object.entries(l.deg)) {
          if (j === 'gripper_joint_1') continue;
          follower.setJoint(j, d * RAD);
        }
        // Keep simulated gripper visually holding the stylus pen
        follower.setJoint('gripper_joint_1', 6 * RAD);

        // In ROBOTIS config, OMX-L gripper is sign-reversed vs OMX-F (0°=closed, -63°=open)
        const rawGrip = Number(l.deg.gripper_joint_1 ?? 0);
        const openDeg = -rawGrip;
        const thresh = Number(els.gripThresh.value);
        let penDown = openDeg <= thresh;
        if (els.gripInvert.checked) penDown = !penDown;

        drawing3d.setPenSignal(penDown);
        updateLeaderStatus(
          penDown
            ? `● 그리는 중 (집게 닫힘 · 열림각 ${openDeg.toFixed(1)}° ≤ ${thresh}°)`
            : `○ 이동 중 (집게 열림 · 열림각 ${openDeg.toFixed(1)}° > ${thresh}°)`,
          penDown,
          false,
        );
        drawing3d.update();
        draw();
        return;
      }

      // Mode 2: Standard ROS 2 / OMX-F follower sync
      drawing3d.setPenSignal(pen);
      const a = arms?.omx_f;
      if (a?.deg) {
        for (const [j, d] of Object.entries(a.deg)) {
          // Keep gripper visually clamping the pen (6°) so pen never looks floating
          const val = j === 'gripper_joint_1' ? 6 : d;
          follower.setJoint(j, val * RAD);
        }
        drawing3d.update();
        draw();
      }
    };
  }

  // ---- 2D Preview / Freehand / Exclusion Zones / Shape Send ----
  let selectedShape = 'circle';
  let freehandStrokes = [];
  let jsonStrokes = null;
  let extraExclusionRects = [];
  let exDragActive = false;
  let exDragStart = null;
  let exDragCurrent = null;
  let isPointerDown = false;
  let previewSafe = true;

  function getParams() {
    return {
      cx: Number(els.cx.value) / 1000,
      cy: Number(els.cy.value) / 1000,
      radius: Number(els.radius.value) / 1000,
      z: Number(els.z.value) / 1000,
      height: Number(els.h.value) / 1000,
      rotation: Number(els.rot.value),
      points: Number(els.pts.value),
      sides: Number(els.sides.value),
      speed_mps: Number(els.speed.value) / 1000,
    };
  }

  function getActiveExclusionRects() {
    const rects = [];
    if (els.exEnable.checked) {
      const ecx = Number(els.exCx.value) / 1000;
      const ecy = Number(els.exCy.value) / 1000;
      const wx = Number(els.exWx.value) / 1000;
      const wy = Number(els.exWy.value) / 1000;
      rects.push({
        x_min: ecx - wx * 0.5,
        x_max: ecx + wx * 0.5,
        y_min: ecy - wy * 0.5,
        y_max: ecy + wy * 0.5,
      });
    }
    for (const r of extraExclusionRects) rects.push(r);
    if (exDragStart && exDragCurrent) {
      rects.push({
        x_min: Math.min(exDragStart[0], exDragCurrent[0]),
        x_max: Math.max(exDragStart[0], exDragCurrent[0]),
        y_min: Math.min(exDragStart[1], exDragCurrent[1]),
        y_max: Math.max(exDragStart[1], exDragCurrent[1]),
      });
    }
    return rects;
  }

  function canvasTransform(w, h) {
    const pad = 0.03;
    const xLo = BOUNDS.x_min - pad;
    const xHi = BOUNDS.x_max + pad;
    const yLo = BOUNDS.y_min - pad;
    const yHi = BOUNDS.y_max + pad;
    const margin = 14;
    const span = Math.max(xHi - xLo, yHi - yLo);
    const scale = Math.min(w - 2 * margin, h - 2 * margin) / span;
    const ox = w / 2;
    const oy = h / 2;
    const cxMid = 0.5 * (xLo + xHi);
    const cyMid = 0.5 * (yLo + yHi);
    return {
      toPx: (x, y) => [ox + (cyMid - y) * scale, oy + (cxMid - x) * scale],
      toXY: (px, py) => [cxMid - (py - oy) / scale, cyMid - (px - ox) / scale],
    };
  }

  function currentRawStrokes() {
    if (selectedShape === 'freehand') return { strokes: freehandStrokes.filter((s) => s.length >= 2), isClosed: false };
    if (selectedShape === 'custom_json') return { strokes: (jsonStrokes || []).filter((s) => s.length >= 2), isClosed: false };
    return { strokes: [generateShapeXY(selectedShape, getParams())], isClosed: true };
  }

  // 3D 도형 미리보기: 3D 화면에 경로를 선으로 보여준다 (펜이 들리는 구간은 이어 그리지 않는다)
  const previewLine = new THREE.LineSegments(new THREE.BufferGeometry(),
    new THREE.LineBasicMaterial({ color: 0x35e0ff, transparent: true, opacity: 0.9, depthTest: false }));
  previewLine.renderOrder = 10;
  previewLine.frustumCulled = false;
  scene.add(previewLine);
  function showPreview3D(strokes, colorHex) {
    const pos = [];
    for (const st of strokes || []) for (let i = 1; i < st.length; i++) pos.push(...st[i - 1], ...st[i]);
    previewLine.geometry.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
    previewLine.material.color.set(colorHex);
    previewLine.visible = pos.length > 0;
    draw();
  }

  function renderPreview() {
    const p = getParams();
    const is3d = SHAPES_3D.includes(selectedShape);
    $('#out-h').textContent = p.height.toFixed(3);
    const strokes3d = is3d ? generate3D(selectedShape, p) : null;
    $('#out-cx').textContent = p.cx.toFixed(3);
    $('#out-cy').textContent = p.cy.toFixed(3);
    $('#out-radius').textContent = p.radius.toFixed(3);
    $('#out-z').textContent = p.z.toFixed(3);
    $('#out-rot').textContent = `${p.rotation}°`;
    $('#out-pts').textContent = `${p.points}`;
    $('#out-sides').textContent = `${p.sides}`;
    $('#out-speed').textContent = `${Math.round(p.speed_mps * 1000)}mm/s`;
    $('#out-ex-cx').textContent = (Number(els.exCx.value) / 1000).toFixed(3);
    $('#out-ex-cy').textContent = (Number(els.exCy.value) / 1000).toFixed(3);
    $('#out-ex-wx').textContent = (Number(els.exWx.value) / 1000).toFixed(3);
    $('#out-ex-wy').textContent = (Number(els.exWy.value) / 1000).toFixed(3);

    const exRects = is3d ? [] : getActiveExclusionRects(); // 3D 도형에는 제외 구역을 적용하지 않는다
    drawing3d.setDrawingZ(p.z);
    drawing3d.setExclusionRects(exRects);

    const c = els.canvas;
    const ctx = c.getContext('2d');
    const { width: w, height: h } = c;
    const { toPx } = canvasTransform(w, h);
    const { strokes: rawStrokes, isClosed } = is3d
      ? { strokes: strokes3d.map((s) => s.map((q) => [q[0], q[1]])), isClosed: false } // 2D 캔버스에는 위에서 본 모양(XY)을 보여준다
      : currentRawStrokes();
    const clippedStrokes = [];
    for (const st of rawStrokes) {
      if (is3d) clippedStrokes.push(st);
      else clippedStrokes.push(...clipStrokeAgainstRects(st, exRects, isClosed));
    }
    const pts = clippedStrokes.flat();
    const rawPts = rawStrokes.flat();
    const check = is3d ? validate3D(strokes3d, BOUNDS) : validateXY(pts, p.z);
    if (is3d) {
      const zs = strokes3d.flat().map((q) => q[2]);
      check.zText = `Z=${Math.min(...zs).toFixed(3)}~${Math.max(...zs).toFixed(3)}m`;
    }
    showPreview3D(strokes3d, check.ok ? (activeColor && TRAIL_HEX[activeColor]) || 0x35e0ff : 0xff4f4f);
    previewSafe = check.ok;

    els.safeBadge.classList.toggle('bad', !check.ok);
    if (!rawPts.length) {
      els.safeBadge.textContent = selectedShape === 'freehand'
        ? '캔버스에 마우스로 선을 그려주세요.'
        : 'JSON 파일을 선택해 주세요.';
    } else if (!pts.length) {
      els.safeBadge.textContent = '⚠ 모든 경로가 제외 구역 안에 있어 그릴 구간이 없습니다.';
    } else if (check.ok) {
      const exclNote = exRects.length ? ` · 제외 회피 ${clippedStrokes.length}구간` : '';
      els.safeBadge.textContent = `✓ 안전 영역 OK (${pts.length}점${exclNote}, ${check.zText || `Z=${p.z.toFixed(3)}m`})`;
    } else {
      els.safeBadge.textContent = `⚠ 실행 차단: ${check.errors.join(' / ')}`;
    }

    ctx.clearRect(0, 0, w, h);
    ctx.fillStyle = '#040a12';
    ctx.fillRect(0, 0, w, h);

    // Safe workspace box
    const [bx0, by0] = toPx(BOUNDS.x_max, BOUNDS.y_max);
    const [bx1, by1] = toPx(BOUNDS.x_min, BOUNDS.y_min);
    ctx.strokeStyle = '#33d977cc';
    ctx.lineWidth = 1.4;
    ctx.setLineDash([5, 3]);
    ctx.strokeRect(bx0, by0, bx1 - bx0, by1 - by0);
    ctx.setLineDash([]);

    ctx.fillStyle = '#33d977';
    ctx.font = '10px sans-serif';
    ctx.fillText('안전 영역', bx0 + 5, by0 + 13);

    // Draw exclusion rectangles (translucent red + X cross)
    for (const r of exRects) {
      const [rx0, ry0] = toPx(r.x_max, r.y_max);
      const [rx1, ry1] = toPx(r.x_min, r.y_min);
      const rw = rx1 - rx0;
      const rh = ry1 - ry0;
      ctx.fillStyle = 'rgba(255, 59, 48, 0.22)';
      ctx.fillRect(rx0, ry0, rw, rh);
      ctx.strokeStyle = '#ff5a52';
      ctx.lineWidth = 1.3;
      ctx.strokeRect(rx0, ry0, rw, rh);
      ctx.beginPath();
      ctx.moveTo(rx0, ry0); ctx.lineTo(rx1, ry1);
      ctx.moveTo(rx1, ry0); ctx.lineTo(rx0, ry1);
      ctx.strokeStyle = 'rgba(255, 90, 82, 0.45)';
      ctx.lineWidth = 1.0;
      ctx.stroke();
    }

    // Ghost dotted path (pen-lifted section across exclusion zone)
    if (exRects.length && rawStrokes.length) {
      ctx.strokeStyle = 'rgba(134, 182, 205, 0.30)';
      ctx.lineWidth = 1.2;
      ctx.setLineDash([3, 3]);
      for (const st of rawStrokes) {
        if (st.length < 2) continue;
        ctx.beginPath();
        st.forEach(([x, y], idx) => {
          const [px, py] = toPx(x, y);
          if (idx === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
        });
        ctx.stroke();
      }
      ctx.setLineDash([]);
    }

    // Active clipped sub-strokes
    const colorCssMap = {
      cyan: '#35e0ff', red: '#ff4f4f', green: '#33d977',
      yellow: '#ffe126', magenta: '#ff4fa3', orange: '#ff942e',
    };
    ctx.strokeStyle = check.ok ? (colorCssMap[activeColor] || '#35e0ff') : '#ff4f4f';
    ctx.lineWidth = Math.max(1.4, Number(els.width.value) * 0.85);

    for (const st of clippedStrokes) {
      if (st.length < 2) continue;
      ctx.beginPath();
      st.forEach(([x, y], idx) => {
        const [px, py] = toPx(x, y);
        if (idx === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
      });
      ctx.stroke();

      if (exRects.length) {
        const [sx, sy] = toPx(st[0][0], st[0][1]);
        const [ex, ey] = toPx(st[st.length - 1][0], st[st.length - 1][1]);
        ctx.fillStyle = '#ffe126';
        ctx.beginPath(); ctx.arc(sx, sy, 2.8, 0, 2 * Math.PI); ctx.fill();
        ctx.fillStyle = '#ffffff';
        ctx.beginPath(); ctx.arc(ex, ey, 2.5, 0, 2 * Math.PI); ctx.fill();
      }
    }
  }

  function pointerXY(ev) {
    const rect = els.canvas.getBoundingClientRect();
    const px = ((ev.clientX - rect.left) / rect.width) * els.canvas.width;
    const py = ((ev.clientY - rect.top) / rect.height) * els.canvas.height;
    return canvasTransform(els.canvas.width, els.canvas.height).toXY(px, py);
  }
  els.canvas.addEventListener('pointerdown', (ev) => {
    if (exDragActive) {
      isPointerDown = true;
      els.canvas.setPointerCapture(ev.pointerId);
      exDragStart = pointerXY(ev);
      exDragCurrent = exDragStart;
      renderPreview();
      return;
    }
    if (selectedShape !== 'freehand') return;
    isPointerDown = true;
    els.canvas.setPointerCapture(ev.pointerId);
    freehandStrokes.push([pointerXY(ev)]);
    renderPreview();
  });
  els.canvas.addEventListener('pointermove', (ev) => {
    if (!isPointerDown) return;
    if (exDragActive && exDragStart) {
      exDragCurrent = pointerXY(ev);
      renderPreview();
      return;
    }
    if (selectedShape !== 'freehand') return;
    const pt = pointerXY(ev);
    const st = freehandStrokes[freehandStrokes.length - 1];
    const last = st[st.length - 1];
    if (Math.hypot(pt[0] - last[0], pt[1] - last[1]) >= 0.002) {
      st.push(pt);
      renderPreview();
    }
  });
  els.canvas.addEventListener('pointerup', () => {
    if (exDragActive && exDragStart && exDragCurrent) {
      const r = {
        x_min: Math.min(exDragStart[0], exDragCurrent[0]),
        x_max: Math.max(exDragStart[0], exDragCurrent[0]),
        y_min: Math.min(exDragStart[1], exDragCurrent[1]),
        y_max: Math.max(exDragStart[1], exDragCurrent[1]),
      };
      exDragStart = null;
      exDragCurrent = null;
      if ((r.x_max - r.x_min) > 0.005 && (r.y_max - r.y_min) > 0.005) {
        extraExclusionRects.push(r);
        termCtrl.showToast(`제외 구역 추가됨 (총 ${getActiveExclusionRects().length}개)`);
      }
      exDragActive = false;
      els.exDragBtn.classList.remove('active');
      renderPreview();
    }
    isPointerDown = false;
  });

  $('#d-undo').addEventListener('click', () => { freehandStrokes.pop(); renderPreview(); });
  $('#d-clear-freehand').addEventListener('click', () => { freehandStrokes = []; renderPreview(); });

  const shapeBtns = document.querySelectorAll('[data-shape]');
  shapeBtns.forEach((btn) => {
    btn.addEventListener('click', () => {
      selectedShape = btn.dataset.shape;
      shapeBtns.forEach((b) => b.classList.toggle('active', b === btn));
      if (selectedShape === 'custom_json' && !jsonStrokes) els.jsonInput.click();
      renderPreview();
    });
  });

  els.jsonInput.addEventListener('change', async () => {
    const file = els.jsonInput.files?.[0];
    if (!file) return;
    try {
      const data = JSON.parse(await file.text());
      if (Array.isArray(data.strokes)) jsonStrokes = data.strokes;
      else if (Array.isArray(data.points)) jsonStrokes = [data.points];
      else if (Array.isArray(data)) jsonStrokes = [data];
      else throw new Error('strokes 또는 points 배열이 필요합니다.');
      selectedShape = 'custom_json';
      shapeBtns.forEach((b) => b.classList.toggle('active', b.dataset.shape === 'custom_json'));
      termCtrl.showToast(`JSON 로드 완료: ${file.name}`);
      renderPreview();
    } catch (e) {
      termCtrl.showToast(`JSON 오류: ${e.message}`, true);
    }
  });

  [els.cx, els.cy, els.radius, els.z, els.h, els.rot, els.pts, els.sides, els.speed, els.exEnable, els.exCx, els.exCy, els.exWx, els.exWy].forEach((el) => {
    el.addEventListener('input', renderPreview);
    el.addEventListener('change', renderPreview);
  });

  els.exDragBtn.addEventListener('click', () => {
    exDragActive = !exDragActive;
    els.exDragBtn.classList.toggle('active', exDragActive);
    termCtrl.showToast(exDragActive ? '2D 미리보기 캔버스에 마우스로 제외 사각형을 드래그하세요.' : '드래그 추가 취소됨');
  });

  els.exClearBtn.addEventListener('click', () => {
    extraExclusionRects = [];
    exDragActive = false;
    els.exDragBtn.classList.remove('active');
    renderPreview();
    termCtrl.showToast('드래그로 추가한 제외 구역을 지웠습니다.');
  });

  $('#d-send-shape').addEventListener('click', async () => {
    renderPreview();
    if (!previewSafe) {
      termCtrl.showToast('안전 영역 초과 또는 그릴 구간이 없어 차단했습니다!', true);
      return;
    }
    const p = getParams();
    const round5 = (v) => Math.round(v * 1e5) / 1e5;
    const res = await studioPost('/api/studio/draw', {
      shape: SHAPES_3D.includes(selectedShape) ? 'custom_3d' : selectedShape,
      strokes3d: SHAPES_3D.includes(selectedShape) ? generate3D(selectedShape, p).map((s) => s.map((q) => q.map(round5))) : undefined,
      ...p,
      container: termCtrl.getSelectedContainer(),
      exclude_rects: getActiveExclusionRects(),
      strokes: selectedShape === 'freehand' ? freehandStrokes : selectedShape === 'custom_json' ? jsonStrokes : undefined,
    });
    termCtrl.showToast(res.message || (res.ok ? '전송 완료' : '전송 실패'), !res.ok);
    termCtrl.refreshStatus();
  });

  $('#d-go-origin').addEventListener('click', async () => {
    const res = await studioPost('/api/studio/quick_action', { action: 'origin' });
    termCtrl.showToast(res.message || '원점 이동 전송됨', !res.ok);
    setTimeout(() => termCtrl.refreshStatus(), 400);
  });

  $('#d-go-home').addEventListener('click', async () => {
    const res = await studioPost('/api/studio/quick_action', { action: 'draw_home' });
    termCtrl.showToast(res.message || '드로잉 홈 이동 전송됨', !res.ok);
    setTimeout(() => termCtrl.refreshStatus(), 400);
  });

  const swatches = document.querySelectorAll('[data-color]');
  swatches.forEach((sw) => {
    sw.addEventListener('click', async () => {
      activeColor = sw.dataset.color;
      swatches.forEach((s) => s.classList.toggle('active', s === sw));
      drawing3d.setColor(activeColor);
      renderPreview();
      await studioPost('/api/studio/trail', { action: 'color', color: activeColor, container: termCtrl.getSelectedContainer() });
      termCtrl.showToast(`펜 색상: ${activeColor}`);
    });
  });

  els.width.addEventListener('input', () => {
    const mm = Number(els.width.value);
    $('#out-width').textContent = `${mm.toFixed(1)}mm`;
    drawing3d.setLineWidthMm(mm);
    renderPreview();
  });
  els.width.addEventListener('change', async () => {
    const mm = Number(els.width.value);
    await studioPost('/api/studio/trail', {
      action: 'width',
      width: mm * 0.001,
      container: termCtrl.getSelectedContainer(),
    });
  });

  async function clearAllTrails() {
    drawing3d.clear();
    await studioPost('/api/studio/trail', { action: 'clear', container: termCtrl.getSelectedContainer() });
    termCtrl.showToast('3D 궤적 지우기 완료');
  }
  $('#d-clear-3d').addEventListener('click', clearAllTrails);
  $('#clear-trail-bar').addEventListener('click', clearAllTrails);
  els.alwaysDraw.addEventListener('change', () => setAirTrail(els.alwaysDraw.checked));
  function setAirTrail(on, sync = true) {
    els.alwaysDraw.checked = on;
    drawing3d.setAlwaysDraw(on);
    if (sync) studioPost('/api/studio/trail', { action: 'always_draw', enabled: on, container: termCtrl.getSelectedContainer() });
  }

  window.twin = { follower, drawing3d, stage };
  renderPreview();
  draw();
} catch (e) {
  $('#status').textContent = `모델을 불러오지 못했습니다: ${e.message}`;
  console.error(e);
}
