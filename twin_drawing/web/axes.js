// 좌표축 표시: OMX-F 베이스 기준 좌표계(X 빨강, Y 초록, Z 파랑)와 끝점(end_effector_link) 좌표계.
// 팔 링크의 자식으로 붙이므로 팔이 움직이면 끝점 축도 함께 움직인다. 화면 속 로봇만 건드린다.
import * as THREE from 'three';

function label(text, color) {
  const c = document.createElement('canvas');
  c.width = c.height = 64;
  const g = c.getContext('2d');
  g.font = 'bold 44px sans-serif';
  g.textAlign = 'center';
  g.textBaseline = 'middle';
  g.fillStyle = color;
  g.fillText(text, 32, 34);
  const s = new THREE.Sprite(new THREE.SpriteMaterial({ map: new THREE.CanvasTexture(c), depthTest: false, transparent: true }));
  s.renderOrder = 21;
  return s;
}

function makeAxes(length, withLabels) {
  const g = new THREE.Group();
  const axes = new THREE.AxesHelper(length);
  axes.material.depthTest = false; // 팔 안쪽에 가려져도 보이게
  axes.material.transparent = true;
  axes.renderOrder = 20;
  g.add(axes);
  if (withLabels) {
    [['X', '#ff5a5a', [1, 0, 0]], ['Y', '#5aff7a', [0, 1, 0]], ['Z', '#5a9aff', [0, 0, 1]]].forEach(([t, col, d]) => {
      const s = label(t, col);
      s.scale.setScalar(length * 0.35);
      s.position.set(...d.map((v) => v * length * 1.18));
      g.add(s);
    });
  }
  return g;
}

// robot: loadRobot 결과. tip: 끝점 링크 이름.
export function addAxes(robot, { tip = 'end_effector_link', baseLength = 0.09, tipLength = 0.04 } = {}) {
  const base = makeAxes(baseLength, true);
  robot.root.add(base);
  const end = makeAxes(tipLength, false);
  robot.links[tip]?.add(end);
  const set = (on) => { base.visible = end.visible = on; };
  return { set, base, tip: end };
}
