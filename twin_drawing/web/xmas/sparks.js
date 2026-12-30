// 반짝이 입자: 집을 때, 놓을 때, 팔이 움직일 때, 불꽃놀이. 모든 디자인에서 쓴다.
import * as THREE from 'three';
import { OUTPUT } from './paint.js';

const MAX = 1400;
export class Sparks {
  constructor(scene) {
    this.items = Array.from({ length: MAX }, () => ({ life: 0 }));
    this.next = 0;
    this.alive = false;
    const g = this.geometry = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.BufferAttribute(new Float32Array(MAX * 3), 3));
    g.setAttribute('tint', new THREE.BufferAttribute(new Float32Array(MAX * 4), 4));
    g.setAttribute('size', new THREE.BufferAttribute(new Float32Array(MAX), 1));
    this.points = new THREE.Points(g, new THREE.ShaderMaterial({
      transparent: true, depthWrite: false, blending: THREE.AdditiveBlending, uniforms: { height: { value: 800 } },
      vertexShader: `
        uniform float height;
        attribute vec4 tint;
        attribute float size;
        varying vec4 vTint;
        void main() {
          vec4 v = modelViewMatrix * vec4(position, 1.0);
          gl_Position = projectionMatrix * v;
          gl_PointSize = min(size * height * 1.4 / -v.z, 60.0);
          vTint = tint;
        }`,
      fragmentShader: `
        varying vec4 vTint;
        void main() {
          vec2 p = abs(gl_PointCoord - 0.5) * 2.0;
          float star = max(0.0, 1.0 - 9.0 * p.x * p.y - max(p.x, p.y)); // 네 갈래 별빛
          float core = smoothstep(0.45, 0.0, length(p));
          gl_FragColor = vec4(vTint.rgb * (1.0 + core), vTint.a * min(1.0, star + core));
          ${OUTPUT}
        }`,
    }));
    this.points.frustumCulled = false;
    this.points.renderOrder = 9;
    this.points.visible = false;
    scene.add(this.points);
  }

  setLook(look) { this.points.material.blending = look === 'light' ? THREE.NormalBlending : THREE.AdditiveBlending; }

  // at: 위치, colors: 색 목록, speed: 퍼지는 속도(m/s), up: 위로 향하는 속도, fall: 중력, drag: 공기 저항
  emit(at, count, { colors, speed = 0.2, up = 0, fall = 0.3, drag = 1.5, life = 1, size = 0.012, spread = 0, flat = 1 }) {
    const dir = new THREE.Vector3(), color = new THREE.Color();
    for (let i = 0; i < count; i++) {
      dir.randomDirection();
      const s = speed * (0.35 + 0.65 * Math.random());
      const it = this.items[this.next = (this.next + 1) % MAX];
      Object.assign(it, { x: at.x + (Math.random() - 0.5) * spread, y: at.y + (Math.random() - 0.5) * spread, z: at.z + (Math.random() - 0.5) * spread,
        vx: dir.x * s, vy: dir.y * s, vz: dir.z * s * flat + up, fall, drag, size, total: life * (0.6 + 0.4 * Math.random()) });
      it.life = it.total;
      color.set(colors[Math.floor(Math.random() * colors.length)]);
      [it.r, it.g, it.b] = color.toArray();
    }
    this.alive = true;
  }

  tick(dt) {
    if (!this.alive) return;
    const { position, tint, size } = this.geometry.attributes;
    this.alive = false;
    this.items.forEach((it, i) => {
      if (it.life > 0) {
        this.alive = true;
        it.life -= dt;
        const k = Math.exp(-it.drag * dt);
        it.vx *= k; it.vy *= k; it.vz = it.vz * k - it.fall * dt;
        it.x += it.vx * dt; it.y += it.vy * dt; it.z += it.vz * dt;
        if (it.z < 0.002 && it.fall) { it.z = 0.002; it.vz *= -0.3; }
        const t = Math.max(0, it.life / it.total);
        position.setXYZ(i, it.x, it.y, it.z);
        tint.setXYZW(i, it.r * 1.6, it.g * 1.6, it.b * 1.6, t * (0.75 + 0.25 * Math.sin(it.life * 40 + i)));
        size.setX(i, it.size * (0.4 + 0.6 * t));
      } else size.setX(i, 0);
    });
    this.points.visible = this.alive;
    for (const a of [position, tint, size]) a.needsUpdate = true;
  }
}

const GOLD = ['#ffd76a', '#ffb02e', '#fff3c8'];
const PARTY = [['#ff4a4a', '#ffd0c0'], ['#54f08a', '#e0ffd8'], ['#5aa8ff', '#e0f0ff'], ['#ffc84a', '#fff2c0'], ['#d070ff', '#f6dcff']];
export const effects = {
  grab: (sparks, at) => sparks.emit(at, 60, { colors: GOLD, speed: 0.32, up: 0.08, life: 0.9, size: 0.016 }),
  land: (sparks, at) => sparks.emit(at, 40, { colors: ['#dcecff', '#a8c8ff'], speed: 0.24, flat: 0.25, up: 0.03, life: 0.7, size: 0.011, spread: 0.02 }),
  dust: (sparks, at, colors) => sparks.emit(at, 3, { colors, speed: 0.03, fall: 0.05, life: 1.3, size: 0.011, spread: 0.014 }),
  firework: (sparks, at) => {
    const colors = PARTY[Math.floor(Math.random() * PARTY.length)];
    sparks.emit(at, 110, { colors, speed: 0.75, fall: 0.16, drag: 2.2, life: 1.7, size: 0.022 });
  },
};
