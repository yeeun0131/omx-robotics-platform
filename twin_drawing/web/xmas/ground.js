// 바닥: 로봇이 비치는 얼음 연못과 언덕진 눈밭, 내리는 눈
import * as THREE from 'three';
import { Reflector } from 'three/addons/objects/Reflector.js';
import { LAMPS, NOISE, OUTPUT, shared } from './paint.js';

const POND = 0.56; // 연못의 대략적인 반지름(m)
// (x, y)에서 눈밭의 높이. 나무와 집도 이 높이에 세운다.
export function groundHeight(x, y) {
  const t = Math.min(1, Math.max(0, (Math.hypot(x, y) - POND + 0.06) / 0.5)), hill = t * t * (3 - 2 * t);
  return -0.012 + hill * (0.045 + 0.04 * (Math.sin(x * 4.1 + 1) + Math.sin(y * 3.3)));
}

export function snowfield() {
  const g = new THREE.PlaneGeometry(13, 13, 260, 260), p = g.attributes.position;
  for (let i = 0; i < p.count; i++) p.setZ(i, groundHeight(p.getX(i), p.getY(i)));
  g.computeVertexNormals();
  return new THREE.Mesh(g, new THREE.ShaderMaterial({
    uniforms: shared,
    vertexShader: `
      varying vec3 vWorld, vNormal2;
      void main() { vWorld = position; vNormal2 = normal; gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0); }`,
    fragmentShader: `
      uniform float time;
      uniform vec3 horizon;
      varying vec3 vWorld, vNormal2;
      ${NOISE}${LAMPS}
      void main() {
        vec3 toEye = cameraPosition - vWorld;
        float far = length(toEye);
        vec2 p = vWorld.xy;
        vec2 bump = vec2(fbm(p * 9.0 + 0.4) - fbm(p * 9.0), fbm(p * 9.0 + 4.4) - fbm(p * 9.0 + 4.0)) * 0.9;
        vec3 n = normalize(vNormal2 + vec3(bump, 0.0));
        float key = max(dot(n, normalize(vec3(0.6, -0.45, 0.5))), 0.0);
        vec3 c = vec3(0.5, 0.66, 1.0) * (0.075 + 0.25 * key * key) + 0.5 * lampLight(vWorld, n);
        // 보는 방향에 따라 반짝이는 눈 결정
        vec2 cell = floor(p * 210.0);
        float glint = step(0.99, hash(cell)) * smoothstep(0.5, 0.1, length(fract(p * 210.0) - 0.5)) * pow(max(0.0, sin(hash(cell + 4.0) * 40.0 + dot(toEye, vec3(23.0, 17.0, 11.0)) + time * 0.7)), 14.0);
        c += vec3(0.8, 0.9, 1.0) * glint * 1.6 * smoothstep(2.6, 0.6, far);
        gl_FragColor = vec4(mix(c, horizon, smoothstep(1.4, 4.8, far)), 1.0);
        ${OUTPUT}
      }`,
  }));
}

// hidden: 얼음에 비치지 않게 할 것 (작은 눈송이는 비치면 얼룩처럼 보인다)
export function ice(hidden) {
  const mesh = new Reflector(new THREE.PlaneGeometry(1.5, 1.5), {
    textureWidth: 1024, textureHeight: 640, clipBias: 0.001, multisample: 0,
    shader: {
      name: 'Ice',
      uniforms: { color: { value: null }, tDiffuse: { value: null }, textureMatrix: { value: null }, mirror: { value: 1 } },
      vertexShader: `
        uniform mat4 textureMatrix;
        varying vec4 vUv;
        varying vec3 vWorld;
        void main() {
          vUv = textureMatrix * vec4(position, 1.0);
          vec4 w = modelMatrix * vec4(position, 1.0);
          vWorld = w.xyz;
          gl_Position = projectionMatrix * viewMatrix * w;
        }`,
      fragmentShader: `
        uniform sampler2D tDiffuse;
        uniform float mirror, time;
        varying vec4 vUv;
        varying vec3 vWorld;
        ${NOISE}${LAMPS}
        // 금이 간 선: 두 번째로 가까운 점과의 거리 차이
        float crack(vec2 p) {
          vec2 i = floor(p), f = fract(p); float a = 9.0, b = 9.0;
          for (int y = -1; y <= 1; y++) for (int x = -1; x <= 1; x++) {
            vec2 g = vec2(x, y), o = vec2(hash(i + g), hash(i + g + 31.7));
            float d = length(g + o - f);
            if (d < a) { b = a; a = d; } else if (d < b) b = d;
          }
          return b - a;
        }
        void main() {
          vec2 p = vWorld.xy;
          float edge = length(p) + 0.09 * (fbm(p * 5.0 + 3.0) - 0.5);
          float alpha = 1.0 - smoothstep(${(POND - 0.05).toFixed(3)}, ${(POND - 0.015).toFixed(3)}, edge);
          if (alpha <= 0.0) discard;
          vec3 eye = normalize(cameraPosition - vWorld);
          float frost = fbm(p * 13.0 + 2.0);
          vec2 q = p + 0.05 * (vec2(noise(p * 9.0), noise(p * 9.0 + 5.0)) - 0.5);
          float lines = smoothstep(0.035, 0.0, crack(q * 5.0)) * 0.8 + smoothstep(0.05, 0.0, crack(q * 13.0 + 4.0)) * 0.22;
          vec3 c = mix(vec3(0.006, 0.018, 0.05), vec3(0.03, 0.085, 0.15), smoothstep(0.35, 0.75, frost)) + vec3(0.09, 0.2, 0.32) * lines * 0.55;
          // 얼음 표면이 살짝 거칠어 반사가 번진다
          vec2 uv = vUv.xy / vUv.w, wave = (vec2(noise(p * 60.0), noise(p * 60.0 + 9.0)) - 0.5) * 0.0025;
          vec3 seen = vec3(0.0);
          for (int i = 0; i < 6; i++) {
            float a = float(i) * 1.047 + hash(p * 900.0) * 6.28;
            seen += min(texture2D(tDiffuse, uv + wave + vec2(cos(a), sin(a) * 1.6) * 0.0005 * float(i + 1)).rgb, vec3(4.0));
          }
          float shine = 0.34 + 0.6 * pow(1.0 - max(eye.z, 0.0), 3.0);
          c += mirror * seen / 6.0 * shine * (1.0 - 0.45 * smoothstep(0.5, 0.8, frost)) + (1.0 - mirror) * vec3(0.02, 0.05, 0.1);
          c += 0.8 * lampLight(vWorld, vec3(0.0, 0.0, 1.0));
          c = mix(c, vec3(0.1, 0.14, 0.25), smoothstep(${(POND - 0.12).toFixed(3)}, ${(POND - 0.02).toFixed(3)}, edge) * 0.8);
          gl_FragColor = vec4(c, alpha);
          ${OUTPUT}
        }`,
    },
  });
  // Reflector는 값을 복사하므로 공유하는 값은 만든 뒤에 연결한다.
  for (const name of ['time', 'lamps', 'lampColors']) mesh.material.uniforms[name] = shared[name];
  mesh.material.transparent = true;
  mesh.position.z = -0.003;
  mesh.renderOrder = -5;
  const draw = mesh.onBeforeRender;
  const reflect = function (...args) { hidden.visible = false; draw.apply(this, args); hidden.visible = true; };
  mesh.onBeforeRender = reflect;
  return {
    mesh,
    setMirror(on) {
      mesh.material.uniforms.mirror.value = on ? 1 : 0;
      mesh.onBeforeRender = on ? reflect : () => {};
    },
  };
}

export function snowfall(count = 2600) {
  const seeds = new Float32Array(count * 4).map(() => Math.random());
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.BufferAttribute(new Float32Array(count * 3), 3));
  g.setAttribute('seed', new THREE.BufferAttribute(seeds, 4));
  const snow = new THREE.Points(g, new THREE.ShaderMaterial({
    transparent: true, depthWrite: false, uniforms: { ...shared, height: { value: 800 } },
    vertexShader: `
      uniform float time, height;
      attribute vec4 seed;
      varying float vAlpha;
      void main() {
        float speed = 0.05 + 0.07 * seed.w;
        vec3 p = vec3(seed.xy * 4.4 - 2.2, 1.7 * fract(seed.z - time * speed / 1.7));
        p.x += 0.05 * sin(time * 0.6 + seed.w * 40.0) + 0.03 * sin(time * 0.23);
        p.y += 0.05 * cos(time * 0.5 + seed.x * 50.0);
        vec4 v = viewMatrix * vec4(p, 1.0);
        gl_Position = projectionMatrix * v;
        float size = (0.003 + 0.006 * seed.w * seed.w) * height * 1.4 / -v.z;
        gl_PointSize = clamp(size, 1.5, 34.0);
        vAlpha = smoothstep(0.12, 0.35, -v.z) * min(1.0, 9.0 / size) * 0.85;
      }`,
    fragmentShader: `
      varying float vAlpha;
      void main() {
        float r = length(gl_PointCoord - 0.5) * 2.0;
        gl_FragColor = vec4(vec3(0.85, 0.92, 1.0), vAlpha * smoothstep(1.0, 0.1, r));
        ${OUTPUT}
      }`,
  }));
  snow.frustumCulled = false;
  snow.renderOrder = 8;
  return snow;
}
