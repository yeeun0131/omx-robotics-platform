// 휴머노이드의 손으로 집을 수 있는 물건. 집기, 들기, 놓기, 떨어지기만 계산한다.
import * as THREE from 'three';
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js';
import { depthOnly, holo } from './holo.js';

const GRIP = 0.55;  // 손을 이만큼 쥐면 집는다
const REACH = 0.095; // 손바닥 가운데에서 이 거리(m) 안에 있어야 집힌다
const GRASP = new THREE.Vector3(0.052, 0, 0.115); // 손 기준 손바닥 앞 가운데
const HALF = 0.032;

export class Things {
  constructor(scene, tray, say) {
    this.tray = tray;
    this.say = say;
    this.look = 'dark';
    const shapes = [
      [new RoundedBoxGeometry(0.06, 0.06, 0.064, 4, 0.008), '#ff5a4d', [0.555, -0.285]],
      [new THREE.SphereGeometry(HALF, 32, 22), '#ffc93c', [0.49, 0.0]],
      [new THREE.CylinderGeometry(0.029, 0.029, 0.064, 40).rotateX(Math.PI / 2), '#3ddc84', [0.555, 0.285]],
    ];
    this.items = shapes.map(([geometry, color, home]) => {
      const mesh = new THREE.Mesh(geometry), front = new THREE.Mesh(geometry, depthOnly);
      const edge = new THREE.LineSegments(new THREE.EdgesGeometry(geometry, 25));
      front.renderOrder = 1; mesh.renderOrder = 2; edge.renderOrder = 3;
      mesh.castShadow = mesh.receiveShadow = true;
      mesh.add(front, edge);
      scene.add(mesh);
      return { mesh, front, edge, home, speed: 0, gap: 0, by: null, wait: 0, near: false,
        looks: { dark: holo(color, 0.3, 0.1), light: new THREE.MeshPhysicalMaterial({ color, roughness: 0.4, clearcoat: 0.6 }) },
        line: new THREE.LineBasicMaterial({ color }), bright: new THREE.LineBasicMaterial({ color: '#ffffff' }) };
    });
    this.grips = { r: 0, l: 0 };
    this.close = { r: null, l: null };
    this.spot = new THREE.Vector3();
    this.reset();
  }

  reset() {
    for (const it of this.items) this.home(it);
  }
  home(it) {
    it.by = null; it.speed = 0; it.wait = 0;
    it.mesh.position.set(...it.home, this.tray.z + HALF);
    it.mesh.quaternion.identity();
  }

  setLook(look) {
    this.look = look;
    for (const it of this.items) { it.mesh.material = it.looks[look]; it.front.visible = look === 'dark'; }
    this.paint();
  }
  paint() {
    for (const it of this.items) {
      it.edge.visible = this.look === 'dark' || it.near;
      it.edge.material = it.near ? it.bright : it.line;
      it.edge.scale.setScalar(it.near ? 1.1 : 1);
    }
  }

  // side 손의 위치와 쥔 정도로 집기와 놓기를 판단한다.
  hold(side, palm, grip) {
    const before = this.grips[side];
    this.grips[side] = grip;
    const at = palm.localToWorld(this.spot.copy(GRASP));
    let held = this.items.find((it) => it.by === side);
    if (held && grip < GRIP - 0.12) { held.by = null; held.speed = 0; held = null; }
    const close = this.items.filter((it) => !it.by && it.mesh.position.distanceTo(at) < REACH)
      .sort((a, b) => a.mesh.position.distanceTo(at) - b.mesh.position.distanceTo(at))[0];
    if (!held && close && before < GRIP && grip >= GRIP) {
      held = close;
      held.by = side;
      held.turn = palm.getWorldQuaternion(new THREE.Quaternion()).invert().multiply(held.mesh.quaternion);
    }
    if (held) {
      held.gap = held.mesh.position.distanceTo(at);
      held.mesh.position.lerp(at, 0.5);
      held.mesh.quaternion.copy(palm.getWorldQuaternion(new THREE.Quaternion())).multiply(held.turn);
    }
this.close[side] = !held && grip < GRIP ? close : null;
    for (const it of this.items) it.near = it === this.close.r || it === this.close.l;
    this.paint();
  }

  // 놓은 물건을 떨어뜨린다. 움직이는 중이면 true.
  tick(dt) {
    let moving = false;
    for (const it of this.items) {
      const p = it.mesh.position;
      if (it.by) { moving ||= it.gap > 1e-3; continue; }
      const onTray = Math.hypot(p.x - this.tray.x, p.y - this.tray.y) < this.tray.r && p.z > this.tray.z - 0.02;
      const floor = (onTray ? this.tray.z : 0) + HALF;
      if (p.z > floor + 1e-5) {
        it.speed += 9.8 * dt;
        p.z = Math.max(floor, p.z - it.speed * dt);
        it.mesh.quaternion.slerp(new THREE.Quaternion(), 1 - Math.exp(-12 * dt));
        moving = true;
      } else if (onTray) { it.speed = 0; p.z = floor; it.mesh.quaternion.identity(); } else {
        // 바닥에 떨어진 물건은 잠시 뒤 쟁반으로 돌아온다.
        it.wait += dt;
        moving = true;
        if (it.wait > 1.2) this.home(it);
      }
    }
    const held = this.items.some((it) => it.by), near = this.items.some((it) => it.near);
    this.say(held ? '물건을 집었습니다. 손을 펴면 놓습니다.' : near ? '집을 수 있는 위치입니다. 손을 쥐세요.' : '');
    return moving;
  }
}
