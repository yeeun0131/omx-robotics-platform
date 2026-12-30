// 크리스마스 배경의 물건들: 트리, 오두막, 눈사람, 장난감 기차, 지팡이 사탕 전구, 하늘을 나는 썰매
import * as THREE from 'three';
import { add, around, ball, between, box, bulb, OUTPUT, part, pole, random, shared, striped, taper } from './paint.js';
import { groundHeight } from './ground.js';

// 기본 시점에서 본 깊이(d)와 좌우(s)를 바닥 좌표로 바꾼다.
const spot = (d, s) => [-0.79 * d + 0.61 * s, 0.61 * d + 0.79 * s];
function place(parent, [x, y], turn = 0) {
  const g = new THREE.Group();
  g.position.set(x, y, groundHeight(x, y));
  g.rotation.z = turn;
  parent.add(g);
  return g;
}

// 가지 끝이 뾰족뾰족하게 처진 침엽수 한 층
function branches(radius, height, z, points) {
  const p = [], tip = [0, 0, z + height], turn = random() * 6;
  const rim = around(points * 2, (a, i) => {
    const r = radius * (i % 2 ? 0.66 : between(0.9, 1.06));
    return [Math.cos(a + turn) * r, Math.sin(a + turn) * r, z - (i % 2 ? 0 : height * 0.2)];
  });
  rim.forEach((a, i) => {
    const b = rim[(i + 1) % rim.length];
    p.push(...tip, ...a, ...b, 0, 0, z + height * 0.12, ...b, ...a);
  });
  const g = new THREE.BufferGeometry().setAttribute('position', new THREE.Float32BufferAttribute(p, 3));
  g.computeVertexNormals();
  return g;
}
function treeParts(h, { tiers = 7, points = 11, snow = 1, greens = ['#0e4a34', '#12583a', '#0b3f31'] } = {}) {
  const parts = [part(pole(h * 0.03, h * 0.04, h * 0.2, 0, 0, h * 0.08, 8), '#3a2415')];
  for (let i = 0; i < tiers; i++) {
    const t = i / tiers;
    parts.push(part(branches(h * 0.31 * (1 - t * 0.88), h * (0.3 - 0.08 * t), h * (0.13 + 0.72 * t), points), greens[i % greens.length], { snow }));
  }
  return parts;
}

function star(r, inner, depth) {
  const s = new THREE.Shape(around(10, (a, i) => new THREE.Vector2(Math.sin(a), Math.cos(a)).multiplyScalar(i % 2 ? inner : r)));
  return new THREE.ExtrudeGeometry(s, { depth, bevelEnabled: false }).translate(0, 0, -depth / 2).rotateX(Math.PI / 2);
}

function heroTree(parent) {
  const h = 0.72, [x, y] = spot(0.86, 0.0), g = place(parent, [x, y]);
  const parts = treeParts(h, { tiers: 10, points: 15, snow: 0.55 });
  const radiusAt = (t) => h * 0.3 * (1 - t * 0.9), heightAt = (t) => h * (0.1 + 0.8 * t);
  // 나선으로 감은 전구와 금색 띠
  for (let i = 0; i < 120; i++) {
    const t = i / 120, a = t * Math.PI * 13, r = radiusAt(t) * 0.93;
    parts.push(bulb(i, 0.0052, Math.cos(a) * r, Math.sin(a) * r, heightAt(t)));
  }
  const ribbon = Array.from({ length: 90 }, (_, i) => {
    const t = i / 90 * 0.94, a = t * Math.PI * 9 + 1.5, r = radiusAt(t) * 0.92;
    return [Math.cos(a) * r, Math.sin(a) * r, heightAt(t) + 0.02];
  });
  parts.push(part(taper(ribbon, [0.0035, 0.002], 300, 6), '#ffc24a', { glow: 0.35 }));
  // 유리 구슬 장식
  for (let i = 0; i < 46; i++) {
    const t = random() * 0.85, a = random() * 6.28, r = radiusAt(t) * 0.97;
    parts.push(part(ball(between(0.009, 0.015), Math.cos(a) * r, Math.sin(a) * r, heightAt(t) - 0.012, 12), ['#ff2438', '#ffc23a', '#e8f0ff', '#2f7dff'][i % 4], { glow: 0.22 }));
  }
  const top = star(0.05, 0.021, 0.012).rotateZ(-0.9).translate(0, 0, h * 1.13);
  parts.push(part(top, '#ffd24a', { glow: 2.4 }));
  // 트리 밑 선물 더미 (장식용이라 집을 수 없다)
  for (const [a, r, s, c, k] of [[-1.0, 0.17, 0.07, '#c81d30', 1], [-0.35, 0.2, 0.055, '#1f5fc4', 1.3], [-1.6, 0.21, 0.06, '#e9e2d2', 0.8], [0.2, 0.17, 0.06, '#1c8a4a', 1]]) {
    const move = (q) => q.rotateZ(a * 2).translate(Math.cos(a) * r, Math.sin(a) * r, 0), tall = s * k;
    parts.push(part(move(box(s, s, tall, 0, 0, tall / 2)), c, { glow: 0.12 }));
    for (const q of [box(s * 1.03, s * 0.17, tall * 1.02, 0, 0, tall / 2), box(s * 0.17, s * 1.03, tall * 1.02, 0, 0, tall / 2),
      ...[-1, 1].map((e) => new THREE.TorusGeometry(s * 0.14, s * 0.045, 7, 16).rotateX(Math.PI / 2).translate(e * s * 0.15, 0, tall * 1.02 + s * 0.1))])
      parts.push(part(move(q), c === '#e9e2d2' ? '#c81d30' : '#ffd36a', { glow: 0.3 }));
  }
  add(g, parts);
  shared.lamps.value[1].set(x + 0.12, y - 0.1, g.position.z + 0.22, 0.55);
  return g;
}

function train(parent, center) {
  const R = 0.32, cars = [], wheels = [];
  const track = [];
  for (const r of [R - 0.012, R + 0.012]) track.push(part(new THREE.TorusGeometry(r, 0.0016, 6, 120).translate(0, 0, 0.004), '#c9a35a', { glow: 0.15 }));
  track.push(...around(56, (a) => part(box(0.038, 0.007, 0.003).translate(R, 0, 0.0015).rotateZ(a), '#4a2b18')));
  const base = new THREE.Group();
  base.position.copy(center.position).z += 0.012;
  parent.add(base);
  add(base, track);
  const wheel = (x) => [-1, 1].flatMap((s) => [part(new THREE.CylinderGeometry(0.0085, 0.0085, 0.004, 16).translate(x, s * 0.0135, 0.0125), '#ffc23a', { glow: 0.2 })]);
  const kinds = [
    // 기관차: 앞쪽이 +X
    [part(new THREE.CylinderGeometry(0.0135, 0.0135, 0.044, 20).rotateZ(Math.PI / 2).translate(0.006, 0, 0.031), '#c5162a', { glow: 0.1 }),
      part(box(0.024, 0.032, 0.04, -0.022, 0, 0.036), '#1c7a44', { glow: 0.1 }), part(box(0.032, 0.04, 0.005, -0.022, 0, 0.058), '#c5162a', { snow: 1 }),
      part(box(0.07, 0.028, 0.007, -0.002, 0, 0.0165), '#241a16'), part(pole(0.0065, 0.004, 0.018, 0.018, 0, 0.051), '#241a16'),
      part(box(0.012, 0.034, 0.015, -0.022, 0, 0.044), '#ffd27a', { glow: 1.6 }), part(ball(0.0055, 0.03, 0, 0.032), '#fff0c0', { glow: 3 }),
      ...wheel(0.018), ...wheel(-0.002), ...wheel(-0.024)],
    ...['#1f5fc4', '#d8a020', '#c5162a'].map((c, k) => [part(box(0.052, 0.034, 0.018, 0, 0, 0.0265), c, { glow: 0.12 }), part(box(0.06, 0.012, 0.005, 0, 0, 0.0165), '#241a16'),
      ...[[-0.013, '#e8e2d4', '#c5162a'], [0.012, ['#1c8a4a', '#c5162a', '#2f7dff'][k], '#ffd36a']].flatMap(([x, b, r]) => [part(box(0.02, 0.022, 0.02, x, 0, 0.043), b, { glow: 0.15 }), part(box(0.0205, 0.005, 0.0205, x, 0, 0.043), r, { glow: 0.3 })]),
      ...wheel(0.015), ...wheel(-0.015)]),
  ];
  kinds.forEach((parts) => { const car = new THREE.Group(); add(car, parts); base.add(car); cars.push(car); });
  const smoke = puffs(16, 0.05, 0.16, '#b9c8e8');
  parent.add(smoke.points);
  const chimney = new THREE.Vector3();
  return (time, dt) => {
    cars.forEach((car, i) => {
      const a = time * 0.42 - i * 0.215;
      car.position.set(Math.cos(a) * R, Math.sin(a) * R, 0);
      car.rotation.z = a + Math.PI / 2;
    });
    smoke.tick(dt, cars[0].localToWorld(chimney.set(0.018, 0, 0.062)));
  };
}

// 뭉게뭉게 피어오르는 연기
function puffs(count, size, rise, hex) {
  const g = new THREE.BufferGeometry(), pos = new Float32Array(count * 3).fill(-9), age = new Float32Array(count).map((_, i) => i / count);
  g.setAttribute('position', new THREE.BufferAttribute(pos, 3));
  g.setAttribute('age', new THREE.BufferAttribute(age, 1));
  const points = new THREE.Points(g, new THREE.ShaderMaterial({
    transparent: true, depthWrite: false, uniforms: { size: { value: size }, height: { value: 800 }, color: { value: new THREE.Color(hex) } },
    vertexShader: `uniform float size, height; attribute float age; varying float vAge;
      void main() { vAge = age; vec4 v = viewMatrix * vec4(position, 1.0); gl_Position = projectionMatrix * v;
        gl_PointSize = min(size * (0.35 + 0.9 * age) * height * 1.4 / -v.z, 120.0); }`,
    fragmentShader: `uniform vec3 color; varying float vAge;
      void main() { float r = length(gl_PointCoord - 0.5) * 2.0;
        gl_FragColor = vec4(color * 0.5, 0.3 * smoothstep(1.0, 0.0, r) * (1.0 - vAge) * smoothstep(0.0, 0.1, vAge));
        ${OUTPUT}
      }`,
  }));
  points.frustumCulled = false;
  points.renderOrder = 6;
  return { points, tick(dt, from) {
    for (let i = 0; i < count; i++) {
      age[i] += dt / 2.6;
      if (age[i] >= 1 || pos[i * 3 + 2] < -1) { age[i] %= 1; from.toArray(pos, i * 3); }
      pos[i * 3] += 0.012 * dt * Math.sin(i * 2.4 + age[i] * 5); pos[i * 3 + 1] += 0.018 * dt; pos[i * 3 + 2] += rise / 2.6 * dt;
    }
    g.attributes.position.needsUpdate = g.attributes.age.needsUpdate = true;
  } };
}

function cabin(parent) {
  const at = spot(1.45, 0.98), g = place(parent, at, -0.72); // 정면(-Y)이 카메라를 향한다
  g.scale.setScalar(1.15);
  const w = 0.42, d = 0.3, h = 0.17, parts = [];
  // 통나무 벽
  for (let i = 0; i < 7; i++) {
    const z = 0.012 + i * 0.0245;
    for (const y of [-d / 2, d / 2]) parts.push(part(new THREE.CylinderGeometry(0.0135, 0.0135, w + 0.05, 10).rotateZ(Math.PI / 2).translate(0, y, z), i % 2 ? '#5a331b' : '#6b3e20'));
    for (const x of [-w / 2, w / 2]) parts.push(part(new THREE.CylinderGeometry(0.0135, 0.0135, d + 0.05, 10).translate(x, 0, z + 0.012), i % 2 ? '#6b3e20' : '#5a331b'));
  }
  // 박공과 눈 덮인 지붕 (용마루는 X축 방향)
  const gable = new THREE.Shape([new THREE.Vector2(-d / 2, 0), new THREE.Vector2(d / 2, 0), new THREE.Vector2(0, 0.15)]);
  for (const x of [-w / 2, w / 2 - 0.02]) parts.push(part(new THREE.ExtrudeGeometry(gable, { depth: 0.02, bevelEnabled: false }).rotateX(Math.PI / 2).rotateZ(Math.PI / 2).translate(x, 0, h), '#5a331b'));
  const tilt = Math.atan2(0.15, d / 2), len = Math.hypot(0.15, d / 2) + 0.05;
  for (const s of [-1, 1]) {
    const roof = (thick, up, grow, hex, o) => part(new THREE.BoxGeometry(w + 0.09 + grow, len + grow, thick).translate(0, -len / 2 + 0.006, up)
      .rotateX(tilt).rotateZ(s > 0 ? Math.PI : 0).translate(0, 0, h + 0.15), hex, o);
    parts.push(roof(0.012, 0.012, 0, '#3b2213'), roof(0.024, 0.029, 0.012, '#c4d6f5'));
  }
  parts.push(part(box(0.05, 0.05, 0.15, 0.12, 0.05, h + 0.16), '#7a3a2c'), part(box(0.062, 0.062, 0.018, 0.12, 0.05, h + 0.24), '#c4d6f5'));
  // 문, 창문, 리스
  const front = -d / 2 - 0.014;
  parts.push(part(box(0.072, 0.008, 0.115, 0, front, 0.06), '#8c1d22'), part(ball(0.004, 0.024, front - 0.006, 0.06), '#ffc23a', { glow: 1 }));
  for (const x of [-0.13, 0.13]) {
    parts.push(part(box(0.078, 0.008, 0.07, x, front, 0.095), '#2c1a10'), part(box(0.064, 0.01, 0.056, x, front, 0.095), '#ff9c38', { glow: 1.5 }));
    parts.push(part(box(0.005, 0.013, 0.056, x, front, 0.095), '#2c1a10'), part(box(0.064, 0.013, 0.005, x, front, 0.095), '#2c1a10'), part(box(0.09, 0.022, 0.009, x, front - 0.004, 0.058), '#c4d6f5'));
  }
  parts.push(...around(16, (a, i) => part(ball(0.0065, Math.cos(a) * 0.018, front - 0.007, 0.085 + Math.sin(a) * 0.018, 6), i % 4 ? '#1c7a44' : '#ff2a2a', { glow: i % 4 ? 0.1 : 1.5 })));
  // 처마 전구
  for (let i = 0; i < 17; i++) parts.push(bulb(i, 0.0058, -0.245 + i * 0.0306, -d / 2 - 0.05, h - 0.052 - 0.007 * Math.abs(Math.sin(i * 1.05))));
  add(g, parts);
  g.updateMatrixWorld();
  const glow = g.localToWorld(new THREE.Vector3(0, front - 0.13, 0.09));
  shared.lamps.value[2].set(glow.x, glow.y, glow.z, 0.8);
  const smoke = puffs(22, 0.13, 0.42, '#aebcdc'), from = g.localToWorld(new THREE.Vector3(0.12, 0.05, h + 0.26));
  parent.add(smoke.points);
  return (time, dt) => smoke.tick(dt, from);
}

function snowman(parent) {
  const g = place(parent, spot(0.42, -0.5), 0.75), snow = '#c9d9f6', coal = '#0d0d12'; // 얼굴은 -Y 방향
  add(g, [
    part(ball(0.062, 0, 0, 0.05, 28), snow), part(ball(0.045, 0, 0, 0.128, 28), snow), part(ball(0.033, 0, 0, 0.188, 28), snow),
    ...[-1, 1].flatMap((s) => [part(ball(0.0042, s * 0.011, -0.0305, 0.196), coal),
      part(taper([[s * 0.04, 0, 0.14], [s * 0.075, -0.012, 0.165], [s * 0.1, -0.018, 0.195]], [0.003, 0.0024, 0.0014]), '#4a2b18'),
      part(taper([[s * 0.078, -0.012, 0.168], [s * 0.098, -0.02, 0.168]], [0.002, 0.001], 6), '#4a2b18')]),
    ...[-2, -1, 0, 1, 2].map((i) => part(ball(0.0024, i * 0.0052, -0.0318 + Math.abs(i) * 0.0005, 0.175 + i * i * 0.0014), coal)),
    part(taper([[0, -0.03, 0.188], [0.002, -0.066, 0.185]], [0.0055, 0.0008], 8), '#ff7a1a', { glow: 0.25 }),
    ...[0.112, 0.128, 0.144].map((z) => part(ball(0.0042, 0, -0.045 + Math.abs(z - 0.128) * 0.13, z), coal)),
    part(new THREE.TorusGeometry(0.031, 0.0085, 10, 32).translate(0, 0, 0.163), '#c5162a', { glow: 0.12 }),
    part(box(0.018, 0.009, 0.056, 0.018, -0.044, 0.133).rotateY(0.08), '#c5162a', { glow: 0.12 }),
    part(pole(0.037, 0.037, 0.005, 0, 0, 0.213, 28), '#16161e'), part(pole(0.026, 0.024, 0.042, 0, 0, 0.235, 28), '#16161e', { snow: 0.8 }), part(pole(0.0252, 0.0252, 0.009, 0, 0, 0.221, 28), '#c5162a', { glow: 0.2 }),
  ]);
}

// 연못 둘레의 지팡이 사탕과 그 사이에 늘어진 전구 줄
function candyLamps(parent) {
  const parts = [], hooks = [], R = 0.72;
  around(11, (a) => {
    if (Math.cos(a - Math.atan2(-0.61, 0.79)) > 0.5) { hooks.push(null); return; } // 카메라 앞은 비워 둔다
    const x = Math.cos(a) * R, y = Math.sin(a) * R, z = groundHeight(x, y) - 0.01, t = [-Math.sin(a), Math.cos(a)];
    const p = (s, h) => [x + t[0] * s, y + t[1] * s, z + h];
    parts.push(...striped([p(0, 0), p(0, 0.09), p(0, 0.17), p(0.01, 0.2), p(0.032, 0.212), p(0.052, 0.198), p(0.056, 0.176)], 0.0075, ['#e01a2c', '#f2f4ff'], 18, { glow: 0.22 }));
    hooks.push(p(0.012, 0.2));
  });
  let n = 0;
  hooks.forEach((a, i) => {
    const b = hooks[(i + 1) % hooks.length];
    if (!a || !b) return;
    const line = Array.from({ length: 11 }, (_, k) => { const t = k / 10; return [0, 1, 2].map((c) => a[c] + (b[c] - a[c]) * t - (c === 2 ? 0.055 * 4 * t * (1 - t) : 0)); });
    parts.push(part(taper(line, [0.0011, 0.0011], 24, 5), '#0c2a1c'));
    for (let k = 1; k < 10; k++) parts.push(bulb(n++, 0.0055, line[k][0], line[k][1], line[k][2] - 0.007));
  });
  add(parent, parts);
}

// 썰매: 금빛 산타 썰매와 순록 네 쌍이 하늘을 가로지르며 별가루를 남긴다.
function sleigh(parent) {
  const g = new THREE.Group(), gold = '#ffb84a', o = { glow: 0.75 }, body = [];
  const deer = (x, y) => [
    part(ball(1, 0, 0, 0, 12).scale(0.034, 0.013, 0.015).translate(x, y, 0.05), gold, o),
    part(taper([[x + 0.026, y, 0.055], [x + 0.04, y, 0.08]], [0.008, 0.0055], 6, 8), gold, o), part(ball(1, 0, 0, 0, 10).scale(0.0125, 0.006, 0.0065).translate(x + 0.047, y, 0.084), gold, o),
    ...[-1, 1].flatMap((s) => [part(taper([[x + 0.04, y + s * 0.003, 0.088], [x + 0.032, y + s * 0.011, 0.103], [x + 0.038, y + s * 0.016, 0.118]], [0.0018, 0.0009], 8, 5), '#ffe2a0', { glow: 1 }),
      part(taper([[x + 0.024, y + s * 0.006, 0.045], [x + 0.045, y + s * 0.007, 0.032], [x + 0.052, y + s * 0.007, 0.016]], [0.004, 0.002], 8, 6), gold, o),
      part(taper([[x - 0.026, y + s * 0.006, 0.045], [x - 0.04, y + s * 0.007, 0.028], [x - 0.056, y + s * 0.007, 0.02]], [0.0045, 0.002], 8, 6), gold, o)]),
  ];
  for (let i = 0; i < 4; i++) body.push(...deer(0.17 + i * 0.125, -0.024), ...deer(0.17 + i * 0.125, 0.024));
  body.push(part(ball(0.0062, 0.17 + 0.375 + 0.06, -0.024, 0.084), '#ff2030', { glow: 6 }));
  for (const y of [-0.024, 0.024]) body.push(part(taper([[0.05, y, 0.05], [0.3, y, 0.06], [0.54, y, 0.06]], [0.0012, 0.0012], 12, 5), '#ffe2a0', { glow: 1 }));
  const side = new THREE.Shape();
  side.moveTo(-0.07, 0.03); side.lineTo(0.04, 0.03); side.quadraticCurveTo(0.075, 0.035, 0.07, 0.075); side.quadraticCurveTo(0.045, 0.045, 0.015, 0.055); side.lineTo(-0.02, 0.055); side.quadraticCurveTo(-0.055, 0.06, -0.075, 0.105); side.closePath();
  body.push(part(new THREE.ExtrudeGeometry(side, { depth: 0.06, bevelEnabled: false }).rotateX(Math.PI / 2).translate(0, 0.03, 0), '#d8182c', { glow: 0.55 }));
  for (const y of [-0.026, 0.026]) body.push(part(taper([[-0.09, y, 0.012], [0.05, y, 0.012], [0.09, y, 0.024], [0.092, y, 0.045]], [0.003, 0.003], 20, 6), gold, { glow: 1.1 }));
  body.push(part(ball(0.025, -0.045, 0, 0.088), '#7a4a26', { glow: 0.5 }), part(ball(0.02, 0.012, 0, 0.078), '#d8182c', { glow: 0.6 }), part(ball(0.0115, 0.016, 0, 0.104), '#ffd8c0', { glow: 0.6 }),
    part(ball(0.0085, 0.024, 0, 0.097), '#ffffff', { glow: 0.8 }), part(taper([[0.015, 0, 0.11], [0.008, 0, 0.126], [-0.006, 0, 0.13]], [0.01, 0.001], 8, 8), '#d8182c', { glow: 0.6 }));
  add(g, body);
  g.scale.setScalar(1.5);
  parent.add(g);
  const tail = new THREE.Vector3();
  return (time, dt, sparks) => {
    // 34초마다 왼쪽에서 오른쪽으로 달 앞을 지나간다.
    const t = ((time + 8) % 34) / 34 * 2.1, u = -1.0 + t * 1.55;
    g.visible = t < 1.3;
    if (!g.visible) return;
    const pose = (k) => { const v = -1.0 + k * 1.55, r = 4.6; return [Math.cos(v) * r, Math.sin(v) * r, 0.86 + 0.16 * Math.sin(k * 3.2) + 0.03 * Math.sin(k * 26)]; };
    const world = ([d, s, z]) => new THREE.Vector3(...spot(d - 0.95, s), z);
    const here = world(pose(t)), next = world(pose(t + 0.01));
    g.position.copy(here);
    g.rotation.set(0, 0, 0);
    const dir = next.sub(here);
    g.rotation.order = 'ZYX';
    g.rotation.z = Math.atan2(dir.y, dir.x);
    g.rotation.y = -Math.atan2(dir.z, Math.hypot(dir.x, dir.y));
    g.updateMatrixWorld();
    if (dt && Math.random() < dt * 60) sparks.emit(g.localToWorld(tail.set(-0.1, 0, 0.03)), 2, { colors: ['#ffd76a', '#fff3c8', '#ffa030'], speed: 0.05, fall: 0.05, drag: 0.6, life: 2.4, size: 0.034, spread: 0.06 });
  };
}

// 받침대 둘레의 리스
export function wreath(root) {
  const parts = around(170, (a, i) => part(new THREE.ConeGeometry(0.0062, 0.03, 5).rotateZ(-Math.PI / 2 + between(-0.7, 0.7)).rotateY(between(-0.75, 0.15)).rotateZ(a + Math.PI / 2 * (i % 2 ? 1 : 0.6))
    .translate(Math.cos(a) * between(0.137, 0.15), Math.sin(a) * between(0.137, 0.15), between(0.004, 0.012)), ['#0f5a38', '#15703f', '#0c4a34'][i % 3], { snow: 0.5, glow: 0.12 }));
  parts.push(...around(28, (a, i) => bulb(i, 0.0052, Math.cos(a) * 0.1435, Math.sin(a) * 0.1435, 0.0175)));
  parts.push(...around(7, (a) => a + 0.25).flatMap((a) => [0, 1, 2].map((k) => part(ball(0.0048, Math.cos(a + k * 0.045) * (0.143 + (k % 2) * 0.006), Math.sin(a + k * 0.045) * (0.143 + (k % 2) * 0.006), 0.0165, 10), '#d8142a', { glow: 0.35 }))));
  // 앞쪽 리본
  const front = -0.66;
  for (const s of [-1, 1]) {
    parts.push(part(new THREE.TorusGeometry(0.0085, 0.0036, 8, 20).scale(1.35, 0.75, 1).rotateX(Math.PI / 2).translate(s * 0.0115, 0, 0.022).rotateZ(front + Math.PI / 2).translate(Math.cos(front) * 0.15, Math.sin(front) * 0.15, 0), '#e01a30', { glow: 0.35 }));
  }
  for (const s of [-1, 1]) parts.push(part(box(0.0065, 0.002, 0.02).rotateY(s * -0.45).translate(s * 0.0075, 0, 0.011).rotateZ(front + Math.PI / 2).translate(Math.cos(front) * 0.151, Math.sin(front) * 0.151, 0), '#e01a30', { glow: 0.3 }));
  parts.push(part(ball(0.006, Math.cos(front) * 0.15, Math.sin(front) * 0.15, 0.022), '#ffc23a', { glow: 0.6 }));
  add(root, parts);
}

export function scenery(parent) {
  const forest = [];
  for (const [d, s, h] of [[1.35, -0.62, 0.62], [1.7, -0.95, 0.78], [1.95, -0.35, 0.7], [1.5, -1.2, 0.55], [2.3, 0.05, 0.8], [1.9, 0.4, 0.62], [2.5, 0.75, 0.85], [2.2, 1.15, 0.75], [1.55, 1.3, 0.62], [2.7, -0.8, 0.9], [2.9, 0.35, 0.8],
    [1.0, -1.05, 0.45], [2.4, -1.5, 0.85], [2.9, 1.6, 0.9], [1.0, 1.35, 0.5], [0.2, 1.5, 0.6], [0.3, -1.45, 0.62], [-0.5, 1.9, 0.75], [-0.6, -1.9, 0.7], [-1.8, 1.2, 0.8], [-2.1, -0.9, 0.8], [-2.4, 0.2, 0.9], [3.4, -0.2, 0.9], [3.3, 1.0, 0.95], [3.5, -1.3, 1.0]]) {
    const [x, y] = spot(d, s);
    for (const p of treeParts(h)) { p.geometry.translate(x, y, groundHeight(x, y) - 0.02); forest.push(p); }
  }
  add(parent, forest);
  const moving = [train(parent, heroTree(parent)), cabin(parent), sleigh(parent)];
  snowman(parent);
  candyLamps(parent);
  return (time, dt, sparks) => moving.forEach((move) => move(time, dt, sparks));
}
