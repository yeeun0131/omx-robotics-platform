// 3D 도형 경로 생성: 각 획은 [x, y, z] 점의 배열이다 (단위 m). 획 사이에서는 펜이 들린다.
export const SHAPES_3D = ['helix', 'cone', 'sphere', 'cube', 'wave', 'house', 'building', 'bicycle'];

const STEP = 0.002; // 점 사이 간격 2 mm (컨트롤러의 resample_step과 같다)

function resample(stroke, step = STEP) {
  const out = [stroke[0]];
  for (let i = 1; i < stroke.length; i++) {
    const a = stroke[i - 1], b = stroke[i];
    const n = Math.max(1, Math.ceil(Math.hypot(b[0] - a[0], b[1] - a[1], b[2] - a[2]) / step));
    for (let k = 1; k <= n; k++) out.push(a.map((v, j) => v + ((b[j] - v) * k) / n));
  }
  return out;
}

function rotateXY(strokes, cx, cy, deg) {
  const r = (deg * Math.PI) / 180, c = Math.cos(r), s = Math.sin(r);
  return strokes.map((st) => st.map(([x, y, z]) => [cx + (x - cx) * c - (y - cy) * s, cy + (x - cx) * s + (y - cy) * c, z]));
}

const ring = (cx, cy, rx, ry, z) => [[cx + rx, cy + ry, z], [cx - rx, cy + ry, z], [cx - rx, cy - ry, z], [cx + rx, cy - ry, z], [cx + rx, cy + ry, z]];

// 육면체 몸통: 아래 고리 → 모서리 하나 → 위 고리를 한 획으로, 나머지 모서리 3개는 따로
function boxFrame(cx, cy, rx, ry, z0, z1) {
  const b = ring(cx, cy, rx, ry, z0), t = ring(cx, cy, rx, ry, z1);
  const out = [[...b, ...t]];
  for (const [sx, sy] of [[-1, 1], [-1, -1], [1, -1]]) out.push([[cx + sx * rx, cy + sy * ry, z0], [cx + sx * rx, cy + sy * ry, z1]]);
  return out;
}

// 자전거 (세로 평면에 놓인 옆모습 + 핸들 폭). k: 도안 한 단위의 길이(m)
function bicycle(cx, cy, z0, k) {
  const P = (u, v, dx = 0) => [cx + dx * k, cy - u * k, z0 + (v + 0.85) * k]; // (앞뒤, 좌우, 높이)
  const wheel = (cu) => Array.from({ length: 49 }, (_, i) => P(cu + 0.45 * Math.cos((2 * Math.PI * i) / 48), -0.4 + 0.45 * Math.sin((2 * Math.PI * i) / 48)));
  return [
    wheel(-0.6), wheel(0.6),
    [P(-0.05, -0.4), P(-0.6, -0.4), P(-0.2, 0.35), P(-0.05, -0.4), P(0.4, 0.35), P(-0.2, 0.35)], // 프레임
    [P(0.6, -0.4), P(0.4, 0.35), P(0.36, 0.52)],                                                  // 앞포크
    [P(0.36, 0.52, -0.3), P(0.36, 0.52, 0.3)],                                                      // 핸들 (폭 방향)
    [P(-0.34, 0.43), P(-0.06, 0.43)],                                                              // 안장
    [P(-0.2, -0.4, -0.15), P(-0.2, -0.4, 0.15)],                                                   // 페달 축
  ];
}

// p: { cx, cy, radius, z(바닥 높이), height, rotation, points, sides }
export function generate3D(shape, p) {
  const { cx, cy, radius: r, z: z0, height: h } = p;
  const n = Math.max(60, p.points * 3);
  const t = (i) => i / n;
  let strokes = [];
  if (shape === 'helix') { // 스프링: 3바퀴 올라가는 나선
    const turns = 3;
    strokes = [Array.from({ length: n + 1 }, (_, i) => [cx + r * Math.cos(2 * Math.PI * turns * t(i)), cy + r * Math.sin(2 * Math.PI * turns * t(i)), z0 + h * t(i)])];
  } else if (shape === 'cone') { // 원뿔 나선: 반지름이 줄어들며 올라간다
    const turns = 4;
    strokes = [Array.from({ length: n + 1 }, (_, i) => {
      const k = 1 - 0.9 * t(i);
      return [cx + r * k * Math.cos(2 * Math.PI * turns * t(i)), cy + r * k * Math.sin(2 * Math.PI * turns * t(i)), z0 + h * t(i)];
    })];
  } else if (shape === 'sphere') { // 타원체 겉면을 따라 감는 나선 (세로 반지름 = 높이/2)
    const turns = 6, zc = z0 + h / 2;
    strokes = [Array.from({ length: n + 1 }, (_, i) => {
      const th = Math.PI * t(i), ph = 2 * Math.PI * turns * t(i);
      return [cx + r * Math.sin(th) * Math.cos(ph), cy + r * Math.sin(th) * Math.sin(ph), zc - (h / 2) * Math.cos(th)];
    })];
  } else if (shape === 'cube') { // 육면체 뼈대: 아래 사각형, 위 사각형, 세로 모서리 4개
    const q = [[1, 1], [-1, 1], [-1, -1], [1, -1]].map(([a, b]) => [cx + a * r, cy + b * r]);
    const ring = (z) => [...q, q[0]].map(([x, y]) => [x, y, z]);
    strokes = [ring(z0), ring(z0 + h), ...q.map(([x, y]) => [[x, y, z0], [x, y, z0 + h]])];
  } else if (shape === 'wave') { // 사인파 리본: 앞뒤로 움직이며 위아래로 출렁인다
    const lines = 3;
    strokes = Array.from({ length: lines }, (_, l) => {
      const y = cy + (l - (lines - 1) / 2) * r * 0.9;
      return Array.from({ length: n + 1 }, (_, i) => [cx - r + 2 * r * t(i), y, z0 + (h / 2) * (1 + Math.sin(2 * Math.PI * 2 * t(i) + l * 1.2))]);
    });
  }
  if (shape === 'house') { // 집: 벽(육면체) + 박공지붕 + 문
    const wt = z0 + 0.6 * h;
    strokes = [
      ...boxFrame(cx, cy, r, r, z0, wt),
      [[cx + r, cy + r, wt], [cx, cy + r, z0 + h], [cx - r, cy + r, wt]],
      [[cx + r, cy - r, wt], [cx, cy - r, z0 + h], [cx - r, cy - r, wt]],
      [[cx, cy + r, z0 + h], [cx, cy - r, z0 + h]],
      [[cx + r, cy - 0.25 * r, z0], [cx + r, cy - 0.25 * r, z0 + 0.35 * h], [cx + r, cy + 0.25 * r, z0 + 0.35 * h], [cx + r, cy + 0.25 * r, z0]],
    ];
  } else if (shape === 'building') { // 건물: 높은 직육면체 + 층 구분 고리 + 문 + 안테나
    const rr = 0.6 * r, top = z0 + 0.85 * h;
    strokes = [
      ...boxFrame(cx, cy, rr, rr, z0, top),
      ring(cx, cy, rr, rr, z0 + 0.28 * h), ring(cx, cy, rr, rr, z0 + 0.56 * h),
      [[cx + rr, cy - 0.2 * rr, z0], [cx + rr, cy - 0.2 * rr, z0 + 0.2 * h], [cx + rr, cy + 0.2 * rr, z0 + 0.2 * h], [cx + rr, cy + 0.2 * rr, z0]],
      [[cx, cy, top], [cx, cy, z0 + h]],
    ];
  } else if (shape === 'bicycle') { // 자전거: 크기는 높이(H)로 정한다
    strokes = bicycle(cx, cy, z0, h / 1.4);
  }
  return rotateXY(strokes, cx, cy, p.rotation).map((s) => resample(s));
}

// 안전 영역 검사 (서버도 같은 범위로 다시 검사한다)
export function validate3D(strokes, B) {
  const pts = strokes.flat();
  if (!pts.length) return { ok: false, errors: ['경로가 비어 있습니다.'] };
  const errs = [];
  for (const [k, i] of [['X', 0], ['Y', 1], ['Z', 2]]) {
    const v = pts.map((q) => q[i]), lo = Math.min(...v), hi = Math.max(...v);
    const a = B[`${k.toLowerCase()}_min`], b = B[`${k.toLowerCase()}_max`];
    if (lo < a || hi > b) errs.push(`${k} 초과 [${lo.toFixed(3)}~${hi.toFixed(3)}] (허용 ${a}~${b})`);
  }
  return { ok: errs.length === 0, errors: errs };
}
