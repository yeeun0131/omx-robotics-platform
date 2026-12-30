// 크리스마스 배경이 함께 쓰는 재질과 도형 도우미
import * as THREE from 'three';

export const HORIZON = '#0d1a3e'; // 지평선 색. 먼 곳은 이 색으로 흐려진다.
// 모든 재질이 같은 객체를 참조하므로 여기 값만 바꾸면 화면 전체에 반영된다.
// lamps: 주변을 물들이는 빛 [x, y, z, 세기] (0: 루돌프 코, 1: 큰 트리, 2: 오두막 창문)
export const shared = {
  time: { value: 0 },
  horizon: { value: new THREE.Color(HORIZON) },
  lamps: { value: [new THREE.Vector4(), new THREE.Vector4(), new THREE.Vector4()] },
  lampColors: { value: ['#ff1424', '#ffa53a', '#ff9a3c'].map((c) => new THREE.Color(c)) },
};

export const NOISE = `
  float hash(vec2 p) { p = fract(p * vec2(123.34, 456.21)); p += dot(p, p + 45.32); return fract(p.x * p.y); }
  float noise(vec2 p) {
    vec2 i = floor(p), f = fract(p); f = f * f * (3.0 - 2.0 * f);
    return mix(mix(hash(i), hash(i + vec2(1, 0)), f.x), mix(hash(i + vec2(0, 1)), hash(i + vec2(1, 1)), f.x), f.y);
  }
  float fbm(vec2 p) { return 0.55 * noise(p) + 0.28 * noise(p * 2.1 + 7.0) + 0.17 * noise(p * 4.3 + 3.0); }`;
export const LAMPS = `
  uniform vec4 lamps[3];
  uniform vec3 lampColors[3];
  vec3 lampLight(vec3 world, vec3 n) {
    vec3 sum = vec3(0.0);
    for (int i = 0; i < 3; i++) {
      vec3 d = lamps[i].xyz - world;
      float r = length(d);
      sum += lampColors[i] * lamps[i].w * (0.25 + 0.75 * max(dot(n, d / r), 0.0)) / (1.0 + 80.0 * r * r);
    }
    return sum;
  }`;
export const OUTPUT = '#include <tonemapping_fragment>\n#include <colorspace_fragment>';

// 도형마다 색, 스스로 빛나는 정도(glow), 깜빡임(phase, 음수면 안 깜빡임), 쌓인 눈(snow)을 적어 두면
// 여러 도형을 한 번에 그릴 수 있다.
const NUMBERS = { glow: 0, phase: -1, snow: 0 };
export function part(geometry, hex, options = {}) {
  return { geometry, color: new THREE.Color(hex), ...NUMBERS, ...options };
}
export function merge(parts) {
  const flat = parts.map((p) => ({ ...p, g: p.geometry.index ? p.geometry.toNonIndexed() : p.geometry }));
  const count = flat.reduce((n, p) => n + p.g.attributes.position.count, 0);
  const out = new THREE.BufferGeometry();
  for (const name of ['position', 'normal', 'color']) out.setAttribute(name, new THREE.BufferAttribute(new Float32Array(count * 3), 3));
  for (const name of Object.keys(NUMBERS)) out.setAttribute(name, new THREE.BufferAttribute(new Float32Array(count), 1));
  let at = 0;
  for (const p of flat) {
    const n = p.g.attributes.position.count;
    out.attributes.position.array.set(p.g.attributes.position.array, at * 3);
    out.attributes.normal.array.set(p.g.attributes.normal.array, at * 3);
    for (let i = at; i < at + n; i++) p.color.toArray(out.attributes.color.array, i * 3);
    for (const name of Object.keys(NUMBERS)) out.attributes[name].array.fill(p[name], at, at + n);
    at += n;
  }
  return out;
}

const paint = new THREE.ShaderMaterial({
  uniforms: shared,
  vertexShader: `
    attribute vec3 color;
    attribute float glow, phase, snow;
    varying vec3 vColor, vNormal2, vWorld;
    varying float vGlow, vPhase, vSnow;
    void main() {
      vec4 w = modelMatrix * vec4(position, 1.0);
      vWorld = w.xyz;
      vNormal2 = mat3(modelMatrix) * normal;
      vColor = color; vGlow = glow; vPhase = phase; vSnow = snow;
      gl_Position = projectionMatrix * viewMatrix * w;
    }`,
  fragmentShader: `
    uniform float time;
    uniform vec3 horizon;
    varying vec3 vColor, vNormal2, vWorld;
    varying float vGlow, vPhase, vSnow;
    ${NOISE}${LAMPS}
    void main() {
      vec3 n = normalize(vNormal2), v = normalize(cameraPosition - vWorld);
      float cover = vSnow * smoothstep(0.3, 0.62, n.z + 0.5 * (noise(vWorld.xy * 45.0) - 0.5));
      vec3 base = mix(vColor, vec3(0.5, 0.64, 0.95), cover);
      float key = max(dot(n, normalize(vec3(0.6, -0.45, 0.65))), 0.0);
      float rim = pow(max(0.0, 1.0 - abs(dot(n, v))), 2.5);
      vec3 c = base * (vec3(0.10, 0.13, 0.22) * (1.0 + 0.6 * n.z) + vec3(0.42, 0.47, 0.6) * key + 2.2 * lampLight(vWorld, n));
      c += (0.35 * base + vec3(0.03, 0.06, 0.13)) * rim;
      float beat = vPhase < 0.0 ? 1.0 : 0.25 + 1.1 * pow(0.5 + 0.5 * sin(time * 2.2 + vPhase * 6.2832), 2.0);
      c += vColor * vGlow * beat;
      c = mix(c, horizon, smoothstep(1.7, 4.6, distance(cameraPosition, vWorld)) * (1.0 - min(1.0, vGlow)));
      gl_FragColor = vec4(c, 1.0);
      ${OUTPUT}
    }`,
});
export function add(parent, parts) {
  const mesh = new THREE.Mesh(merge(parts), paint);
  parent.add(mesh);
  return mesh;
}

// ---- 도형 ----
let seed = 5; // 켤 때마다 같은 모양이 나오도록 정해진 난수를 쓴다
export const random = () => (seed = (seed * 16807) % 2147483647) / 2147483647;
export const between = (a, b) => a + (b - a) * random();
export const LIGHTS = ['#ff2a2a', '#ffc02a', '#25e060', '#3a96ff'];
export const ball = (r, x = 0, y = 0, z = 0, detail = 14) => new THREE.SphereGeometry(r, detail, Math.ceil(detail * 0.7)).translate(x, y, z);
export const box = (w, d, h, x = 0, y = 0, z = 0) => new THREE.BoxGeometry(w, d, h).translate(x, y, z);
// 세워진 원기둥과 원뿔 (Z축이 위)
export const pole = (top, bottom, h, x = 0, y = 0, z = 0, sides = 20) =>
  new THREE.CylinderGeometry(top, bottom, h, sides).rotateX(Math.PI / 2).translate(x, y, z);
export const bulb = (i, r, x, y, z) => part(ball(r, x, y, z, 8), LIGHTS[i % 4], { glow: 3.2, phase: random() });
export const around = (n, f) => Array.from({ length: n }, (_, i) => f(i / n * 2 * Math.PI, i));

// 굵기가 변하는 휘어진 관
export function taper(points, radii, segments = 28, sides = 14) {
  const curve = new THREE.CatmullRomCurve3(points.map((p) => new THREE.Vector3(...p)));
  const g = new THREE.TubeGeometry(curve, segments, 1, sides, false);
  const pos = g.attributes.position, p = new THREE.Vector3();
  for (let i = 0; i <= segments; i++) {
    const c = curve.getPointAt(i / segments), x = i / segments * (radii.length - 1), k = Math.min(radii.length - 2, Math.floor(x));
    const r = radii[k] + (radii[k + 1] - radii[k]) * (x - k);
    for (let n = i * (sides + 1); n < (i + 1) * (sides + 1); n++) {
      p.fromBufferAttribute(pos, n).sub(c).multiplyScalar(r).add(c);
      pos.setXYZ(n, p.x, p.y, p.z);
    }
  }
  g.computeVertexNormals();
  return g;
}
// 줄무늬 지팡이나 기둥: 관을 색이 번갈아 나오는 조각으로 자른다.
export function striped(points, r, colors, bands = 14, options = {}) {
  const curve = new THREE.CatmullRomCurve3(points.map((p) => new THREE.Vector3(...p)));
  return Array.from({ length: bands }, (_, i) => {
    const piece = [0, 1, 2].map((k) => curve.getPointAt(Math.min(1, (i + k / 2) / bands)));
    return part(new THREE.TubeGeometry(new THREE.CatmullRomCurve3(piece), 4, r, 10, false), colors[i % colors.length], options);
  });
}
