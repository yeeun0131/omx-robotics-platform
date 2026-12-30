// 화면 속 OMX-F의 그리퍼로 집을 수 있는 선물상자.
// 완전한 물리 시뮬레이션이 아니라 '집기, 들기, 놓기, 떨어지기, 쌓기'만 계산한다.
import * as THREE from 'three';

const DEG = Math.PI / 180;
// size: 한 변(m), grip: 손가락이 상자 옆면에 닿는 그리퍼 각도(도). 공식 모델에서 측정한 값이다.
const GIFTS = [
  { size: 0.036, grip: 17, home: [0.215, 0.0, 0.3], color: 'red' },
  { size: 0.030, grip: 14, home: [0.185, 0.105, -0.4], color: 'green' },
  { size: 0.036, grip: 17, home: [0.185, -0.105, 0.6], color: 'blue' },
];
const PALM = 0.054;     // link5 기준 손바닥 면의 x 위치
const REACH = 0.096;    // 손가락 끝의 x 위치
const CENTER = -0.0016; // 두 손가락 사이 가운데의 y 위치
const GRAVITY = 9.8;

// 회전 q를 기준 회전 base에서 봤을 때 가장 가까운 90도 단위 회전으로 맞춘다.
function snap(q, base) {
  const m = new THREE.Matrix4().makeRotationFromQuaternion(base.clone().invert().multiply(q));
  const col = [0, 1, 2].map((i) => new THREE.Vector3().setFromMatrixColumn(m, i));
  const used = new Set();
  const out = col.slice(0, 2).map((v) => {
    const c = v.toArray();
    const k = [0, 1, 2].filter((i) => !used.has(i)).sort((a, b) => Math.abs(c[b]) - Math.abs(c[a]))[0];
    used.add(k);
    return new THREE.Vector3().setComponent(k, Math.sign(c[k]) || 1);
  });
  m.makeBasis(out[0], out[1], out[0].clone().cross(out[1]));
  return base.clone().multiply(new THREE.Quaternion().setFromRotationMatrix(m));
}

export class Gifts {
  constructor(scene, robot, draw, onChange, onEvent = () => {}) {
    this.robot = robot;
    this.draw = draw;
    this.onChange = onChange;
    this.onEvent = onEvent; // 'grab' 집음, 'land' 바닥이나 상자에 닿음, 'tower' 셋을 모두 쌓음
    this.tower = false;
    this.held = null;
    this.angle = 0;
    this.items = GIFTS.map((spec) => {
      const group = new THREE.Group();
      scene.add(group);
      return { ...spec, group, speed: 0, target: null, near: false };
    });
    this.reset();
  }

  reset() {
    this.held = null;
    for (const it of this.items) {
      const [x, y, yaw] = it.home;
      it.group.position.set(x, y + this.robot.root.position.y, it.size / 2);
      it.group.quaternion.setFromAxisAngle(new THREE.Vector3(0, 0, 1), yaw);
      it.speed = 0;
      it.target = null;
    }
    this.update(this.angle);
    this.showGripper();
    this.onChange(this);
    this.draw();
  }

  // 상자가 두 손가락 사이에 들어와 있는가
  between(it, hand) {
    const p = hand.worldToLocal(it.group.position.clone());
    const half = it.size / 2;
    return p.x > PALM + half * 0.6 && p.x < REACH && Math.abs(p.y - CENTER) < half + 0.012 && Math.abs(p.z) < half + 0.008;
  }

  // 로봇이 움직일 때마다 부른다. angle은 그리퍼 각도(도).
  update(angle) {
    const hand = this.robot.links.link5;
    hand.updateWorldMatrix(true, false);
    const before = this.angle;
    this.angle = angle;
    if (this.held && angle > this.held.grip + 2) this.release();
    if (this.held) this.carry(hand);
    else {
      const ready = this.items.filter((it) => this.between(it, hand));
      const pick = angle <= Math.max(...ready.map((it) => it.grip)) && ready.find((it) => before > it.grip && angle <= it.grip);
      for (const it of this.items) it.near = !pick && angle > it.grip && ready.includes(it);
      if (pick) this.grab(pick, hand);
    }
    this.showGripper();
    this.onChange(this);
    this.settle();
  }

  grab(it, hand) {
    const world = hand.getWorldQuaternion(new THREE.Quaternion());
    // 손가락 면에 맞춰 상자가 살짝 돌아가고 가운데로 모인다.
    const p = hand.worldToLocal(it.group.position.clone());
    p.y = CENTER;
    p.x = Math.max(p.x, PALM + it.size / 2);
    this.held = it;
    it.local = { p, q: world.clone().invert().multiply(snap(it.group.quaternion, world)) };
    it.target = null;
    it.speed = 0;
    this.carry(hand);
    this.onEvent('grab', it);
  }

  carry(hand) {
    const { group, local } = this.held;
    group.position.copy(hand.localToWorld(local.p.clone()));
    group.quaternion.copy(hand.getWorldQuaternion(new THREE.Quaternion())).multiply(local.q);
  }

  release() {
    const it = this.held;
    this.held = null;
    // 떨어지면서 가장 가까운 면이 바닥을 향하도록 바로 선다. 좌우 방향은 유지한다.
    const g = it.group;
    const axes = [0, 1, 2].map((i) => new THREE.Vector3().setComponent(i, 1).applyQuaternion(g.quaternion));
    const up = axes.sort((a, b) => Math.abs(b.z) - Math.abs(a.z))[0];
    const fix = new THREE.Quaternion().setFromUnitVectors(up, new THREE.Vector3(0, 0, Math.sign(up.z) || 1));
    it.target = fix.multiply(g.quaternion);
  }

  // 집은 상자보다 더 오므라들어 보이지 않게 손가락을 상자 옆면에서 멈춘다.
  showGripper() {
    const shown = this.held ? Math.max(this.angle, this.held.grip) : this.angle;
    this.robot.showJoint('gripper_joint_1', shown * DEG);
  }

  // 상자 아래에 있는 바닥 또는 다른 상자의 높이
  support(it) {
    const p = it.group.position;
    let top = 0;
    for (const o of this.items) {
      if (o === it || o === this.held) continue;
      const q = o.group.position, reach = (it.size + o.size) * 0.45;
      if (Math.abs(p.x - q.x) < reach && Math.abs(p.y - q.y) < reach && q.z + o.size * 0.25 < p.z) top = Math.max(top, q.z + o.size / 2);
    }
    return top;
  }

  resting(it) {
    return it === this.held || (!it.target && Math.abs(it.group.position.z - it.size / 2 - this.support(it)) < 1e-5);
  }

  checkTower() {
    const top = Math.max(...this.items.map((it) => it.group.position.z + it.size / 2));
    const full = this.items.reduce((sum, it) => sum + it.size, 0);
    const built = !this.held && top > full - 1e-3;
    if (built && !this.tower) this.onEvent('tower');
    this.tower = built;
  }

  settle() {
    if (this.falling || this.items.every((it) => this.resting(it))) return;
    this.falling = true;
    let last = performance.now();
    const step = (now) => {
      const dt = Math.min(0.03, Math.max(0, now - last) / 1000);
      last = now;
      for (const it of this.items) {
        if (this.resting(it)) continue;
        const p = it.group.position, floor = this.support(it) + it.size / 2;
        it.speed += GRAVITY * dt;
        p.z = Math.max(floor, p.z - it.speed * dt);
        if (it.target) {
          it.group.quaternion.rotateTowards(it.target, 9 * dt);
          if (it.group.quaternion.angleTo(it.target) < 1e-3) { it.group.quaternion.copy(it.target); it.target = null; }
        }
        if (p.z === floor) {
          if (it.speed > 0.15) this.onEvent('land', it);
          it.speed = 0;
        }
      }
      this.draw();
      this.falling = !this.items.every((it) => this.resting(it));
      if (this.falling) requestAnimationFrame(step);
      else { this.update(this.angle); this.checkTower(); }
    };
    requestAnimationFrame(step);
  }
}
