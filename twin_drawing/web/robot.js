// URDF를 읽어 three.js 로봇으로 만드는 모듈 (OMX 모델에 필요한 기능만 구현)
import * as THREE from 'three';
import { STLLoader } from 'three/addons/loaders/STLLoader.js';

const nums = (s, d) => (s ? s.trim().split(/\s+/).map(Number) : d);

function applyOrigin(obj, el) {
  const o = el && [...el.children].find((c) => c.tagName === 'origin');
  if (!o) return;
  obj.position.set(...nums(o.getAttribute('xyz'), [0, 0, 0]));
  // URDF rpy = 고정축 X, Y, Z 순서 회전 = three.js의 'ZYX' 오일러
  obj.rotation.set(...nums(o.getAttribute('rpy'), [0, 0, 0]), 'ZYX');
}

export class Robot {
  constructor(name) {
    this.name = name;
    this.root = new THREE.Group();
    this.links = {};
    this.joints = {};
  }

  // 관절 각도(rad)를 적용한다. 그리퍼의 mimic 관절도 함께 움직인다.
  setJoint(name, value) {
    const j = this.joints[name];
    if (!j) return;
    j.value = value;
    this.showJoint(name, value);
  }

  // 기록된 각도는 두고 보이는 모습만 바꾼다. 상자를 집은 손가락에 쓴다.
  showJoint(name, value) {
    const j = this.joints[name];
    j.node.quaternion.setFromAxisAngle(j.axis, value);
    for (const m of Object.values(this.joints))
      if (m.mimic?.joint === name) this.setJoint(m.name, value * m.mimic.multiplier + m.mimic.offset);
  }

  // 로봇 베이스 기준 링크 위치(m)
  linkPosition(link) {
    this.root.updateWorldMatrix(true, true);
    const p = new THREE.Vector3().setFromMatrixPosition(this.links[link].matrixWorld);
    return this.root.worldToLocal(p);
  }
}

export async function loadRobot(name, { fetchText, fetchBuffer }) {
  const xml = new DOMParser().parseFromString(await fetchText(`models/${name}.urdf`), 'text/xml');
  const robot = new Robot(name);
  const top = [...xml.documentElement.children];
  const stl = new STLLoader();

  await Promise.all(top.filter((e) => e.tagName === 'link').map(async (el) => {
    const link = new THREE.Group();
    link.name = el.getAttribute('name');
    robot.links[link.name] = link;
    for (const v of [...el.children].filter((c) => c.tagName === 'visual')) {
      const mesh = v.querySelector('mesh');
      if (!mesh) continue;
      const geo = stl.parse(await fetchBuffer(`models/${mesh.getAttribute('filename')}`));
      const m = new THREE.Mesh(geo);
      applyOrigin(m, v);
      m.scale.set(...nums(mesh.getAttribute('scale'), [1, 1, 1]));
      link.add(m);
    }
  }));

  const children = new Set();
  for (const el of top.filter((e) => e.tagName === 'joint')) {
    const q = (t) => el.querySelector(t);
    const frame = new THREE.Group(); // 고정 오프셋
    const node = new THREE.Group();  // 관절 회전
    applyOrigin(frame, el);
    const child = q('child').getAttribute('link');
    robot.links[q('parent').getAttribute('link')].add(frame);
    frame.add(node);
    node.add(robot.links[child]);
    children.add(child);
    if (el.getAttribute('type') === 'fixed') continue;
    const mimic = q('mimic');
    robot.joints[el.getAttribute('name')] = {
      name: el.getAttribute('name'), node, value: 0,
      axis: new THREE.Vector3(...nums(q('axis')?.getAttribute('xyz'), [1, 0, 0])).normalize(),
      mimic: mimic && {
        joint: mimic.getAttribute('joint'),
        multiplier: Number(mimic.getAttribute('multiplier') ?? 1),
        offset: Number(mimic.getAttribute('offset') ?? 0),
      },
    };
  }
  for (const [n, l] of Object.entries(robot.links)) if (!children.has(n)) robot.root.add(l);
  return robot;
}
