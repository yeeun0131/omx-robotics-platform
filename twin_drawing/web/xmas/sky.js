// 밤하늘: 별, 달, 오로라, 눈 덮인 산. 큰 공 안쪽에 셰이더 하나로 그린다.
import * as THREE from 'three';
import { NOISE, OUTPUT, shared } from './paint.js';

export function sky() {
  const mesh = new THREE.Mesh(new THREE.SphereGeometry(7, 48, 32), new THREE.ShaderMaterial({
    side: THREE.BackSide, depthWrite: false, uniforms: shared,
    vertexShader: `
      varying vec3 vWorld;
      void main() { vec4 w = modelMatrix * vec4(position, 1.0); vWorld = w.xyz; gl_Position = projectionMatrix * viewMatrix * w; }`,
    fragmentShader: `
      uniform float time;
      uniform vec3 horizon;
      varying vec3 vWorld;
      ${NOISE}
      vec3 stars(vec2 p, float cell, float amount) {
        vec2 id = floor(p * cell), f = fract(p * cell) - 0.5;
        float h = hash(id);
        if (h > amount) return vec3(0.0);
        vec2 o = vec2(hash(id + 3.1), hash(id + 7.7)) * 0.7 - 0.35;
        float size = 0.03 + 0.09 * hash(id + 1.7) * hash(id + 5.3);
        float light = smoothstep(size, 0.0, length(f - o)) * (0.65 + 0.35 * sin(time * (1.0 + 3.0 * hash(id + 9.0)) + h * 90.0));
        return light * mix(vec3(0.65, 0.8, 1.0), vec3(1.0, 0.85, 0.65), hash(id + 2.2)) * 1.7;
      }
      float ridge(float x, float s) { return 0.6 * abs(noise(vec2(x * 3.0, s)) - 0.5) + 0.35 * noise(vec2(x * 7.0, s + 4.0)) + 0.08 * noise(vec2(x * 28.0, s)); }
      void main() {
        vec3 d = normalize(vWorld - cameraPosition);
        // u: 기본 시점의 정면을 0으로 하는 방위각, el: 고도(라디안)
        float u = atan(dot(d.xy, vec2(0.61, 0.79)), dot(d.xy, vec2(-0.79, 0.61))), el = asin(clamp(d.z, -1.0, 1.0));
        vec2 p = vec2(u, el);
        vec3 c = mix(horizon, vec3(0.006, 0.012, 0.05), smoothstep(0.0, 0.42, el));
        c += stars(p, 26.0, 0.35) + stars(p + 5.0, 60.0, 0.22) * 0.7;
        // 오로라: 아래가 또렷하고 위로 갈수록 옅어지는 커튼 세 겹
        for (int i = 0; i < 3; i++) {
          float k = float(i);
          float bottom = 0.075 + 0.05 * k + 0.035 * sin(u * (2.3 + k) + time * 0.09 + k * 2.0) + 0.05 * (fbm(vec2(u * 2.4 + k * 9.0, time * 0.05)) - 0.5);
          float h = el - bottom;
          float rays = 0.35 + 0.65 * noise(vec2(u * 34.0 + k * 5.0 + 1.5 * noise(vec2(u * 5.0, time * 0.15)), time * 0.35));
          float body = smoothstep(-0.006, 0.022, h) * exp(-max(h, 0.0) * 9.0) * rays * (0.35 + 0.9 * noise(vec2(u * 3.0 - time * 0.07, k * 3.0)));
          c += body * mix(vec3(0.04, 0.95, 0.5), vec3(0.45, 0.16, 0.95), smoothstep(0.02, 0.2, h)) * (0.4 - 0.07 * k);
        }
        // 달
        vec2 m = (p - vec2(-0.2, 0.15)) / 0.032;
        float r = length(m);
        float craters = 0.78 + 0.3 * fbm(m * 2.2 + 11.0);
        c = mix(c, vec3(1.25, 1.17, 0.95) * craters, smoothstep(1.02, 0.97, r));
        c += vec3(0.95, 0.85, 0.6) * (0.13 / (1.0 + r * r * 0.5)) * step(1.0, r);
        // 산 두 겹: 능선 근처에 눈이 쌓여 있다
        for (int i = 0; i < 2; i++) {
          float k = float(i), top = (0.115 - 0.05 * k) * (0.45 + ridge(u + k * 7.0, k)) + 0.012;
          float slope = noise(vec2(u * 40.0, el * 60.0 + k)) - 0.5;
          float cap = smoothstep(0.034, 0.0, top - el + 0.02 * slope);
          vec3 rock = mix(horizon * (0.9 - 0.25 * k), vec3(0.13, 0.2, 0.4), cap * (0.55 + 0.6 * smoothstep(-0.2, 0.3, slope)));
          c = mix(c, mix(horizon, rock, smoothstep(-0.02, 0.05, el)), smoothstep(0.002, -0.002, el - top));
        }
        gl_FragColor = vec4(mix(c, horizon, smoothstep(0.012, -0.012, el)), 1.0);
        ${OUTPUT}
      }`,
  }));
  mesh.renderOrder = -10;
  mesh.frustumCulled = false;
  return mesh;
}
