// 휴머노이드 화면의 디자인: dark(홀로그램) / light(일반)
import * as THREE from 'three';
import { toCreasedNormals } from 'three/addons/utils/BufferGeometryUtils.js';
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import { Reflector } from 'three/addons/objects/Reflector.js';
import { EffectComposer } from 'three/addons/postprocessing/EffectComposer.js';
import { OutputPass } from 'three/addons/postprocessing/OutputPass.js';
import { RenderPass } from 'three/addons/postprocessing/RenderPass.js';
import { ShaderPass } from 'three/addons/postprocessing/ShaderPass.js';
import { UnrealBloomPass } from 'three/addons/postprocessing/UnrealBloomPass.js';
import { ADD, depthOnly, holo } from './holo.js';

const CYAN = '#35e0ff', AMBER = '#ffa53d';
const lit = (hex, k) => new THREE.MeshBasicMaterial({ color: new THREE.Color(hex).multiplyScalar(k), side: THREE.DoubleSide });
const solid = (hex, o = {}) => new THREE.MeshPhysicalMaterial({ color: hex, roughness: 0.38, clearcoat: 0.5, clearcoatRoughness: 0.25, ...o });
function add(parent, geometry, material, x = 0, y = 0, z = 0) {
  const m = new THREE.Mesh(geometry, material);
  m.position.set(x, y, z);
  m.castShadow = m.receiveShadow = !material.isMeshBasicMaterial;
  parent.add(m);
  return m;
}
const post = (r0, r1, h) => new THREE.CylinderGeometry(r1, r0, h, 64).rotateX(Math.PI / 2);

function gridLines(cell, half) {
  const p = [], n = Math.round(half / cell); // 긴 선이 카메라 뒤에서 사라지지 않게 짧게 나눈다
  for (let i = -n; i <= n; i++) for (let k = -n; k < n; k++) p.push(i * cell, k * cell, 0, i * cell, (k + 1) * cell, 0, k * cell, i * cell, 0, (k + 1) * cell, i * cell, 0);
  return new THREE.BufferGeometry().setAttribute('position', new THREE.Float32BufferAttribute(p, 3));
}

// 깨진 색이 한 점이라도 있으면 빛 번짐이 화면 전체로 퍼뜨리므로 그 전에 지운다.
const CleanColors = { uniforms: { tDiffuse: { value: null } },
  vertexShader: 'varying vec2 vUv; void main() { vUv = uv; gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0); }',
  fragmentShader: `uniform sampler2D tDiffuse; varying vec2 vUv;
    void main() { vec3 c = texture2D(tDiffuse, vUv).rgb;
      gl_FragColor = vec4(c.r >= 0.0 && c.r < 1000.0 ? c.r : 0.0, c.g >= 0.0 && c.g < 1000.0 ? c.g : 0.0, c.b >= 0.0 && c.b < 1000.0 ? c.b : 0.0, 1.0); }` };

export function createLab(scene, camera, renderer) {
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFSoftShadowMap;
  scene.background = new THREE.Color();
  scene.fog = new THREE.Fog('#000', 3, 9);
  scene.environment = new THREE.PMREMGenerator(renderer).fromScene(new RoomEnvironment(), 0.03).texture;
  const sun = new THREE.DirectionalLight('#ffffff', 1);
  sun.position.set(2.2, -1.6, 4);
  sun.castShadow = true;
  sun.shadow.mapSize.set(2048, 2048);
  sun.shadow.normalBias = 0.004;
  sun.shadow.radius = 5;
  Object.assign(sun.shadow.camera, { left: -1.8, right: 1.8, top: 2, bottom: -1.8, near: 0.5, far: 8 });
  scene.add(sun, new THREE.HemisphereLight('#ffffff', '#8a94a0', 0.35));
  const floor = add(scene, new THREE.PlaneGeometry(30, 30), solid('#fff', { roughness: 0.9, clearcoat: 0 }));
  const grid = new THREE.LineSegments(gridLines(0.5, 7), new THREE.LineBasicMaterial({ transparent: true }));
  grid.position.z = 0.003;
  scene.add(grid);

  // ---- 홀로그램에서만 보이는 바닥 반사, 고리, 투영 빛, 빛 알갱이 ----
  const magic = new THREE.Group();
  scene.add(magic);
  const mirror = new Reflector(new THREE.PlaneGeometry(6, 6), { textureWidth: 1024, textureHeight: 640, shader: {
    name: 'LabFloor', uniforms: { color: { value: null }, tDiffuse: { value: null }, textureMatrix: { value: null } },
    vertexShader: 'uniform mat4 textureMatrix; varying vec4 vUv; varying vec2 vAt; void main() { vUv = textureMatrix * vec4(position, 1.0); vAt = position.xy; gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0); }',
    fragmentShader: `uniform sampler2D tDiffuse; varying vec4 vUv; varying vec2 vAt;
      void main() { vec2 p = vUv.xy / vUv.w; vec3 c = vec3(0.0);
        for (int i = 0; i < 7; i++) { float a = float(i) * 2.4; c += texture2D(tDiffuse, p + vec2(cos(a), sin(a)) * 0.0009 * float(i)).rgb; }
        gl_FragColor = vec4(c / 7.0, 0.3 * (1.0 - smoothstep(0.4, 2.6, length(vAt)))); }` } });
  mirror.material.transparent = true;
  mirror.position.z = 0.002;
  magic.add(mirror);
  const halo = new THREE.Group();
  halo.position.set(-0.06, 0, 0.007);
  magic.add(halo);
  for (const [r, w, k] of [[0.62, 0.007, 1.8], [0.67, 0.002, 1.2], [0.74, 0.002, 0.9]]) add(halo, new THREE.RingGeometry(r, r + w, 160), lit(CYAN, k));
  const ticks = [];
  for (let i = 0; i < 72; i++) { const a = i / 36 * Math.PI, r = i % 6 ? 0.695 : 0.68; ticks.push(Math.cos(a) * r, Math.sin(a) * r, 0, Math.cos(a) * 0.715, Math.sin(a) * 0.715, 0); }
  halo.add(new THREE.LineSegments(new THREE.BufferGeometry().setAttribute('position', new THREE.Float32BufferAttribute(ticks, 3)), new THREE.LineBasicMaterial({ color: CYAN })));
  const beam = new THREE.Mesh(new THREE.CylinderGeometry(0.72, 0.62, 0.5, 96, 1, true).rotateX(Math.PI / 2), new THREE.ShaderMaterial({ ...ADD, side: THREE.DoubleSide,
    uniforms: { color: { value: new THREE.Color(CYAN) } },
    vertexShader: 'varying float vUp; void main() { vUp = position.z / 0.5 + 0.5; gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0); }',
    fragmentShader: 'uniform vec3 color; varying float vUp; void main() { gl_FragColor = vec4(color * 0.16 * pow(clamp(1.0 - vUp, 0.0, 1.0), 2.2), 1.0); }' }));
  beam.position.z = 0.25;
  beam.renderOrder = 6;
  halo.add(beam);
  const dust = Array.from({ length: 160 }, () => { const a = Math.random() * 2 * Math.PI, r = 0.35 + Math.random() * 0.6; return [Math.cos(a) * r, Math.sin(a) * r, Math.random() * 1.75]; }).flat();
  magic.add(new THREE.Points(new THREE.BufferGeometry().setAttribute('position', new THREE.Float32BufferAttribute(dust, 3)), new THREE.PointsMaterial({ ...ADD, color: CYAN, size: 0.007 })));

  // ---- 물건을 올려 둔 쟁반과 OMX-L 받침대 ----
  const plain = solid('#eef1f4', { roughness: 0.3, clearcoat: 1 }), metal = solid('#8d97a3', { metalness: 0.9, roughness: 0.32 }), black = solid('#141a24', { roughness: 0.45, metalness: 0.3 });
  const tray = { x: 0.53, y: 0, z: 0.86, r: 0.36 };
  const furniture = [];
  const piece = (...args) => { const m = add(...args); furniture.push([m, m.material]); return m; };
  piece(scene, post(tray.r, tray.r, 0.024), plain, tray.x, tray.y, tray.z - 0.012);
  piece(scene, post(0.03, 0.022, tray.z), metal, tray.x, tray.y, tray.z / 2 - 0.012);
  piece(scene, post(0.17, 0.15, 0.02), metal, tray.x, tray.y, 0.012);
  const place = new THREE.Group();
  place.position.set(0.55, -1.02, 0);
  scene.add(place);
  piece(place, new RoundedBoxGeometry(0.5, 0.5, 0.05, 4, 0.02), plain, 0, 0, 0.72);
  piece(place, post(0.07, 0.05, 0.7), metal, 0, 0, 0.35);
  piece(place, post(0.22, 0.2, 0.03), metal, 0, 0, 0.015);
  const stand = new THREE.Group();
  stand.position.set(-0.06, 0, 0.746);
  stand.scale.setScalar(1.75); // 잘 보이도록 실제보다 크게 그린다
  place.add(stand);
  const rings = [add(place, new THREE.TorusGeometry(0.21, 0.004, 8, 80), lit(AMBER, 2.2), -0.02, 0, 0.748), add(scene, new THREE.TorusGeometry(tray.r, 0.0035, 8, 120), lit(CYAN, 1.6), tray.x, tray.y, tray.z - 0.002)];

  const composer = new EffectComposer(renderer, new THREE.WebGLRenderTarget(1, 1, { type: THREE.HalfFloatType, samples: 4 }));
  composer.addPass(new RenderPass(scene, camera));
  composer.addPass(new ShaderPass(CleanColors));
  composer.addPass(new UnrealBloomPass(new THREE.Vector2(1, 1), 0.45, 0.5, 0.3));
  composer.addPass(new OutputPass());
  return {
    glow: true, look: 'dark', stand, tray,
    resize(w, h) { composer.setPixelRatio(renderer.getPixelRatio()); composer.setSize(w, h); },
    setLook(look) {
      this.look = look;
      const dark = look === 'dark';
      const back = dark ? '#050b14' : '#93a9b6';
      scene.background.set(back);
      scene.fog.color.set(back);
      [scene.fog.near, scene.fog.far] = dark ? [3, 8] : [4, 11];
      scene.environmentIntensity = dark ? 0.35 : 0.42;
      sun.intensity = dark ? 0.8 : 2.4;
      sun.castShadow = !dark;
      floor.material.color.set(dark ? '#0a1020' : '#8ea3b0');
      floor.material.envMapIntensity = dark ? 0.2 : 1;
      grid.material.color.set(dark ? '#2f8fd0' : '#6f8898');
      grid.material.opacity = dark ? 0.32 : 0.35;
      magic.visible = dark;
      for (const [m, own] of furniture) m.material = dark ? black : own;
      for (const r of rings) r.visible = dark;
    },
    render() { if (this.glow && this.look === 'dark') composer.render(); else renderer.render(scene, camera); },
  };
}

// 메시마다 두 디자인의 재질과 모서리 선을 준비한다. paint(이름)은 { dark: 색, light: 재질 }을 돌려준다.
function dress(robot, paint, smooth) {
  const parts = [], cache = {};
  for (const [name, link] of Object.entries(robot.links)) {
    for (const mesh of link.children.filter((c) => c.isMesh)) {
      // 꺾임이 작은 곳은 부드러운 곡면으로 보이게 한다.
      if (smooth) mesh.geometry = toCreasedNormals(mesh.geometry, 0.6);
      const front = new THREE.Mesh(mesh.geometry, depthOnly);
      const lines = new THREE.LineSegments(new THREE.EdgesGeometry(mesh.geometry, 38));
      front.renderOrder = 1; mesh.renderOrder = 2; lines.renderOrder = 3;
      mesh.castShadow = mesh.receiveShadow = true;
      mesh.add(front, lines);
      parts.push({ name, mesh, front, lines });
    }
  }
  const glowing = (hex) => cache[hex] ??= [holo(hex, 0.05, 0.14), new THREE.LineBasicMaterial({ ...ADD, color: hex, opacity: 0.3 })];
  return (look) => {
    for (const { name, mesh, front, lines } of parts) {
      const { dark, light } = paint(name);
      front.visible = lines.visible = look === 'dark';
      if (look === 'dark') [mesh.material, lines.material] = glowing(dark); else mesh.material = light;
    }
  };
}

const RINGS = [[1, 0.062, 0], [2, 0.05, 0.062], [3, 0.052, 0], [4, 0.046, 0.058], [5, 0.045, 0], [6, 0.04, 0.05]]; // [관절, 반지름, 축 방향 거리]
export function dressHumanoid(robot) {
  const white = solid('#eef1f5', { roughness: 0.28, clearcoat: 1, clearcoatRoughness: 0.12 }), dark = solid('#2b3138'), hand = solid('#20262d');
  const teal = solid('#1aa6c2', { roughness: 0.35, clearcoat: 1 }), grey = solid('#c9d0d6', { roughness: 0.5 });
  let look = 'dark', mode = 'r';
  const used = (side) => mode === side || mode === 'both';
  const sideOf = (n) => (/^arm_r_link|^finger_r|right_base/.test(n) ? 'r' : /^arm_l_link|^finger_l|left_base/.test(n) ? 'l' : null);
  const apply = dress(robot, (n) => {
    const side = sideOf(n), on = side && used(side);
    const light = /finger|hx5/.test(n) ? hand : /^arm_[lr]_link[246]$|head_link1|wheel/.test(n) ? dark : /^arm_[lr]_link/.test(n) ? (on ? teal : white)
      : /head|arm|lift/.test(n) ? white : grey;
    return { dark: on ? AMBER : CYAN, light };
  }, true);
  const rings = [];
  for (const side of ['r', 'l']) for (const [j, r, away] of RINGS) {
    const { node, axis } = robot.joints[`arm_${side}_joint${j}`];
    for (const k of away ? [-1, 1] : [0]) {
      const ring = new THREE.Mesh(new THREE.TorusGeometry(r, 0.0026, 8, 64));
      ring.quaternion.setFromUnitVectors(new THREE.Vector3(0, 0, 1), axis);
      ring.position.copy(axis).multiplyScalar(k * away);
      ring.renderOrder = 4;
      node.add(ring);
      rings.push([ring, side]);
    }
  }
  const amber = lit(AMBER, 1.8), cyan = lit(CYAN, 1.8);
  const update = () => {
    apply(look);
    for (const [ring, side] of rings) { ring.visible = look === 'dark'; ring.material = used(side) ? amber : cyan; }
  };
  return { setLook(next) { look = next; update(); }, setActive(next) { mode = next; update(); } };
}

export function dressLeader(robot) {
  const orange = solid('#ff7a1f', { roughness: 0.42 });
  const apply = dress(robot, () => ({ dark: AMBER, light: orange }));
  return { setLook: apply };
}
