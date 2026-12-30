// 화면 디자인: 어두운 홀로그램, 밝은 반투명, 크리스마스 모드
import * as THREE from 'three';
import { EffectComposer } from 'three/addons/postprocessing/EffectComposer.js';
import { RenderPass } from 'three/addons/postprocessing/RenderPass.js';
import { UnrealBloomPass } from 'three/addons/postprocessing/UnrealBloomPass.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import { OutputPass } from 'three/addons/postprocessing/OutputPass.js';
import { ADD, depthOnly, holo } from './holo.js';
import { costume, HORIZON, winter } from './xmas/index.js';

function addGrid(scene, cell) {
  // 긴 선이 카메라 뒤로 넘어가면 사라지는 환경이 있어 칸마다 짧게 나눠 그린다.
  const p = [], n = Math.round(1.6 / cell);
  for (let i = -n; i <= n; i++) {
    for (let k = -n; k < n; k++) {
      const [x, y, z] = [i * cell, k * cell, (k + 1) * cell];
      p.push(x, y, 0, x, z, 0, y, x, 0, z, x, 0);
    }
  }
  const geo = new THREE.BufferGeometry().setAttribute('position', new THREE.Float32BufferAttribute(p, 3));
  const grid = new THREE.LineSegments(geo, new THREE.LineBasicMaterial({ transparent: true }));
  grid.position.z = -0.002;
  scene.add(grid);
  return grid;
}

// 디자인 모드. 로봇 색은 config.js의 colors에 모드별로 있다.
const LOOKS = {
  dark: { background: '#050b14', fine: ['#2f9fdc', 0.16], coarse: ['#5cc4f0', 0.3] },
  light: { background: '#e3eaef', fine: ['#4f6b7d', 0], coarse: ['#4f6b7d', 0.3] },
  xmas: { background: HORIZON, fine: ['#000', 0], coarse: ['#000', 0], fog: [1.7, 4.6] },
};

export function createStage(scene, camera, renderer) {
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.shadowMap.enabled = true;
  scene.background = new THREE.Color();
  scene.fog = new THREE.Fog('#000', 0.8, 2.1);
  const fine = addGrid(scene, 0.05);
  const coarse = addGrid(scene, 0.2);

  // 밝은 모드에서만 쓰는 조명과 그림자 바닥
  const daylight = new THREE.Group();
  const sun = new THREE.DirectionalLight('#ffffff', 1.3);
  sun.position.set(0.6, -0.5, 1.4);
  sun.castShadow = true;
  sun.shadow.mapSize.set(2048, 2048);
  Object.assign(sun.shadow.camera, { left: -0.8, right: 0.8, top: 0.8, bottom: -0.8, near: 0.1, far: 4 });
  const floor = new THREE.Mesh(new THREE.PlaneGeometry(6, 6), new THREE.ShadowMaterial({ opacity: 0.16 }));
  floor.receiveShadow = true;
  floor.position.z = -0.003;
  daylight.add(new THREE.HemisphereLight('#ffffff', '#9aa5ad', 1), sun, floor);
  scene.add(daylight);
  let environment = null;
  const world = winter();
  scene.add(world.group);

  // 여러 번 찍어 평균 내는 방식(MSAA)으로 가는 선의 계단 현상을 줄인다.
  const composer = new EffectComposer(renderer, new THREE.WebGLRenderTarget(1, 1, { type: THREE.HalfFloatType, samples: 4 }));
  composer.addPass(new RenderPass(scene, camera));
  const bloom = new UnrealBloomPass(new THREE.Vector2(1, 1), 0.5, 0.45, 0.25);
  composer.addPass(bloom);
  composer.addPass(new OutputPass());
  return {
    glow: true,
    look: 'dark',
    resize(w, h) {
      composer.setPixelRatio(renderer.getPixelRatio());
      composer.setSize(w, h);
      world.resize(h * renderer.getPixelRatio());
    },
    setLook(look) {
      this.look = look;
      const { background, fog = [0.8, 2.1], ...grids } = LOOKS[look];
      scene.background.set(background);
      scene.fog.color.set(background);
      [scene.fog.near, scene.fog.far] = fog;
      world.group.visible = look === 'xmas';
      for (const [grid, [color, opacity]] of [[fine, grids.fine], [coarse, grids.coarse]]) {
        grid.visible = opacity > 0;
        grid.material.color.set(color);
        grid.material.opacity = opacity;
      }
      [bloom.strength, bloom.radius, bloom.threshold] = look === 'xmas' ? [0.42, 0.6, 0.62] : [0.5, 0.45, 0.25];
      daylight.visible = look === 'light';
      if (look === 'light') environment ??= new THREE.PMREMGenerator(renderer).fromScene(new RoomEnvironment(), 0.03).texture;
      scene.environment = look === 'light' ? environment : null;
      scene.environmentIntensity = 0.75;
    },
    world,
    render() { if (this.glow && this.look !== 'light') composer.render(); else renderer.render(scene, camera); },
  };
}

// 관절 링 크기(m): [반지름, 관절 축 방향으로 떨어진 거리(0이면 가운데 하나)]
const RINGS = {
  omx_f: { joint1: [0.031, 0], joint2: [0.0146, 0.0215], joint3: [0.0146, 0.0215], joint4: [0.0115, 0.0185], joint5: [0.019, 0] },
  omx_l: { joint1: [0.026, 0], joint2: [0.0118, 0.0215], joint3: [0.0118, 0.0215], joint4: [0.0115, 0.0185], joint5: [0.019, 0] },
};

// 모드별 재질: body(면), edge(모서리 선), ring(단색 강조)
const glowing = (base, scanline) => (hex) => {
  const color = new THREE.Color(hex);
  return {
    body: holo(hex, base, scanline),
    edge: new THREE.LineBasicMaterial({ ...ADD, color, opacity: 0.32 }),
    ring: new THREE.MeshBasicMaterial({ color: color.clone().multiplyScalar(1.7) }),
  };
};
const make = {
  dark: glowing(0.05, 0.14),
  xmas: glowing(0.1, 0),
  light(hex) {
    const color = new THREE.Color(hex);
    return {
      body: new THREE.MeshPhysicalMaterial({ color: new THREE.Color('#ffffff').lerp(color, 0.9), transparent: true, opacity: 0.4,
        roughness: 0.12, clearcoat: 1, clearcoatRoughness: 0.08, depthWrite: false }),
      edge: new THREE.LineBasicMaterial({ color: new THREE.Color('#4a6577').lerp(color, 0.6), transparent: true, opacity: 0.55, depthWrite: false }),
      ring: new THREE.MeshBasicMaterial({ color, toneMapped: false }),
    };
  },
};

// 선물상자와 리본. 상자를 집을 수 있으면 모서리가 밝아진다.
const GIFT_COLORS = {
  dark: { red: '#ff4a5a', green: '#3df08a', blue: '#6f9bff', ribbon: '#ffe08a' },
  xmas: { red: '#ff3a48', green: '#2fd873', blue: '#4aa8ff', ribbon: '#ffffff' },
  light: { red: '#d8323f', green: '#1f9a58', blue: '#3d6fd0', ribbon: '#e0a020' },
};
export function dressGift(item) {
  const s = item.size, box = new THREE.BoxGeometry(s, s, s);
  const wide = new THREE.BoxGeometry(s * 1.03, s * 0.2, s * 1.03), deep = new THREE.BoxGeometry(s * 0.2, s * 1.03, s * 1.03);
  const bow = new THREE.TorusGeometry(s * 0.13, s * 0.045, 8, 20).rotateX(Math.PI / 2);
  const bodies = [new THREE.Mesh(box)], fronts = [], glass = new THREE.MeshBasicMaterial({ color: new THREE.Color(GIFT_COLORS.xmas[item.color]).multiplyScalar(0.16) });
  const ribbons = [new THREE.Mesh(wide), new THREE.Mesh(deep), new THREE.Mesh(bow), new THREE.Mesh(bow)];
  ribbons[2].position.set(-s * 0.13, 0, s * 0.6);
  ribbons[3].position.set(s * 0.13, 0, s * 0.6);
  const edges = [new THREE.LineSegments(new THREE.EdgesGeometry(box))];
  for (const m of [...bodies, ...ribbons]) {
    const front = new THREE.Mesh(m.geometry, depthOnly);
    front.renderOrder = 1;
    fronts.push(front);
    m.add(front);
    m.renderOrder = 2;
    m.castShadow = true;
  }
  edges[0].renderOrder = 3;
  item.group.add(...bodies, ...ribbons, ...edges);
  const bright = new THREE.LineBasicMaterial({ color: '#ffffff', toneMapped: false });
  let normal = bright;
  const highlight = () => { edges[0].material = item.near ? bright : normal; edges[0].scale.setScalar(item.near ? 1.12 : 1); };
  return {
    highlight,
    setLook(look) {
      const colors = GIFT_COLORS[look], body = make[look](colors[item.color]);
      const ribbon = look === 'light' ? make.light(colors.ribbon).ring : holo(colors.ribbon, 0.4);
      if (look !== 'light') body.body = holo(colors[item.color], 0.22);
      bright.color.set(look === 'light' ? '#14242e' : '#ffffff');
      for (const f of fronts) f.material = look === 'xmas' ? glass : depthOnly;
      for (const m of bodies) m.material = body.body;
      for (const m of ribbons) m.material = ribbon;
      normal = body.edge;
      normal.opacity = 1;
      highlight();
    },
  };
}

// 로봇에 선, 링, 재질을 붙이고, 디자인 모드를 바꾸는 함수를 돌려준다.
export function dressRobot(robot, colors) {
  const looks = Object.fromEntries(Object.entries(colors).map(([look, hex]) => [look, make[look](hex)]));
  const parts = { body: [], edge: [], ring: [] };
  const floorRings = [], fronts = [];
  // 크리스마스 모드에서는 배경이 비치지 않도록 앞면을 어두운 유리처럼 칠한다.
  const glass = new THREE.MeshBasicMaterial({ color: new THREE.Color(colors.xmas).multiplyScalar(0.07) });

  robot.root.traverse((o) => { if (o.isMesh) parts.body.push(o); });
  for (const m of parts.body) {
    // 앞면만 비치도록 깊이를 먼저 그린다. 그래야 내부 부품이 겹쳐 뭉개지지 않는다.
    const front = new THREE.Mesh(m.geometry, depthOnly);
    front.renderOrder = 1;
    fronts.push(front);
    const lines = new THREE.LineSegments(new THREE.EdgesGeometry(m.geometry, 35));
    lines.renderOrder = 3;
    parts.edge.push(lines);
    m.castShadow = true;
    m.renderOrder = 2;
    m.add(front, lines);
  }
  for (const [name, [radius, offset]] of Object.entries(RINGS[robot.name])) {
    const { axis, node } = robot.joints[name];
    for (const side of offset ? [-1, 1] : [0]) {
      const ring = new THREE.Mesh(new THREE.TorusGeometry(radius, 0.0012, 8, 48));
      ring.quaternion.setFromUnitVectors(new THREE.Vector3(0, 0, 1), axis);
      ring.position.copy(axis).multiplyScalar(offset * side);
      ring.renderOrder = 4;
      parts.ring.push(ring);
      node.add(ring);
    }
  }
  for (const [radius, width, opacity] of [[0.135, 0.0022, 0.9], [0.147, 0.0008, 0.5]]) {
    const ring = new THREE.Mesh(new THREE.RingGeometry(radius, radius + width, 128),
      new THREE.MeshBasicMaterial({ transparent: true, opacity }));
    ring.position.z = -0.0005;
    floorRings.push(ring);
    robot.root.add(ring);
  }
  const wear = costume(robot);
  return (look) => {
    wear(look === 'xmas');
    for (const f of fronts) f.material = look === 'xmas' ? glass : depthOnly;
    for (const r of [...parts.ring, ...floorRings]) r.visible = look !== 'xmas';
    for (const [part, objects] of Object.entries(parts)) for (const o of objects) o.material = looks[look][part];
    for (const r of floorRings) r.material.color.set(colors[look]);
  };
}
